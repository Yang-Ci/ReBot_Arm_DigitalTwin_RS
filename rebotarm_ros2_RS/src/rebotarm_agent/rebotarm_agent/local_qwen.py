"""Prepare and supervise a private CPU-only llama.cpp server for the text agent."""
from __future__ import annotations

from contextlib import contextmanager
import fcntl
import hashlib
import json
import os
from pathlib import Path
import platform
import secrets
import socket
import subprocess
import tempfile
import time
import urllib.request


MODEL = "Qwen3-1.7B-Q4_K_M"
GGUF = MODEL + ".gguf"
GGUF_SHA = "b139949c5bd74937ad8ed8c8cf3d9ffb1e99c866c823204dc42c0d91fa181897"
GGUF_URL = ("https://huggingface.co/unsloth/Qwen3-1.7B-GGUF/resolve/"
            "d7f544eead698dbd1f15126ef60b45a1e1933222/" + GGUF)
BUILD = "b13742"
ARCHIVE = f"llama-{BUILD}-bin-ubuntu-x64.tar.gz"
ARCHIVE_URL = f"https://github.com/ggml-org/llama.cpp/releases/download/{BUILD}/{ARCHIVE}"
ARCHIVE_SHA = "312286b10f64a8161eb2006ac5961c0aa781c605eda7602eabd2fb41f8e8bc09"


def cache_dir() -> Path:
    cache = Path(os.environ.get("XDG_CACHE_HOME") or Path.home() / ".cache")
    return Path(os.environ.get("REBOTARM_LLM_DIR") or cache / "rebotarm/llm").expanduser().resolve()


def _verify(path: Path, expected: str) -> None:
    digest = hashlib.sha256()
    with path.open("rb") as stream:
        for block in iter(lambda: stream.read(4 << 20), b""):
            digest.update(block)
    if digest.hexdigest() != expected:
        raise ValueError(f"SHA-256 校验失败，请检查或移走文件后重试：{path}")


def _asset(directory: Path, filename: str, url: str, sha: str) -> Path:
    dest = directory / filename
    if dest.is_file():
        _verify(dest, sha)
        return dest
    partial = dest.with_suffix(dest.suffix + ".part")
    print(f"[local] 首次下载 {filename} → {directory}，支持断点续传", flush=True)
    subprocess.run([
        "curl", "--fail", "--location", "--proto", "=https", "--retry", "3",
        "--connect-timeout", "20", "--progress-bar", "--continue-at", "-",
        "--output", str(partial), url,
    ], check=True)
    _verify(partial, sha)
    partial.replace(dest)
    return dest


def prepare() -> tuple[Path, Path]:
    directory = cache_dir()
    directory.mkdir(mode=0o700, parents=True, exist_ok=True)
    with (directory / ".install.lock").open("a") as lock:
        fcntl.flock(lock, fcntl.LOCK_EX)
        if override := os.environ.get("REBOTARM_LLAMA_SERVER"):
            server = Path(override).expanduser().resolve()
        else:
            if platform.system() != "Linux" or platform.machine() != "x86_64":
                raise ValueError("此平台请用 REBOTARM_LLAMA_SERVER 指定兼容的 llama-server 可执行文件。")
            runtime = directory / f"llama-{BUILD}"
            server = runtime / "llama-server"
            if not server.is_file():
                archive = _asset(directory, ARCHIVE, ARCHIVE_URL, ARCHIVE_SHA)
                with tempfile.TemporaryDirectory(dir=directory) as tmp:
                    subprocess.run(["tar", "-xzf", str(archive), "-C", tmp], check=True)
                    (Path(tmp) / runtime.name).rename(runtime)
        if not server.is_file() or not os.access(server, os.X_OK):
            raise ValueError(f"未找到可执行的 llama-server：{server}")
        weights = _asset(directory, GGUF, GGUF_URL, GGUF_SHA)
    return server, weights


def _ready(base_url: str, key: str) -> bool:
    request = urllib.request.Request(base_url + "/models", headers={"Authorization": "Bearer " + key})
    try:
        # The local server must be reachable without a system-wide HTTP proxy.
        with urllib.request.build_opener(urllib.request.ProxyHandler({})).open(request, timeout=1) as response:
            return any(m.get("id") == MODEL for m in json.load(response).get("data", []))
    except (OSError, ValueError):
        return False


@contextmanager
def serve():
    """Own just this child process. Never reuse or terminate an existing server."""
    port = int(os.environ.get("REBOTARM_LOCAL_PORT", "18088"))
    threads = int(os.environ.get("REBOTARM_LOCAL_THREADS", str(min(os.cpu_count() or 1, 4))))
    if not 1 <= port <= 65535 or not 1 <= threads <= 256:
        raise ValueError("本地推理端口或线程数无效，请检查 REBOTARM_LOCAL_PORT 和 REBOTARM_LOCAL_THREADS。")
    with socket.socket() as probe:
        probe.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        try:
            probe.bind(("127.0.0.1", port))
        except OSError as exc:
            raise RuntimeError(f"本地推理端口 {port} 被占用。请设置 REBOTARM_LOCAL_PORT 后重试。") from exc
    server, weights = prepare()
    base_url = f"http://127.0.0.1:{port}/v1"
    key = secrets.token_urlsafe(32)
    # Keep cloud credentials and external llama.cpp defaults out of the child.
    env = {k: os.environ[k] for k in ("HOME", "PATH", "LANG", "LD_LIBRARY_PATH") if k in os.environ}
    env["LLAMA_API_KEY"] = key
    command = [
        str(server), "-m", str(weights), "-a", MODEL, "--host", "127.0.0.1", "--port", str(port),
        "-ngl", "0", "-np", "1", "-c", "4096", "-t", str(threads), "-tb", str(threads),
        "--jinja", "--reasoning", "off", "--temp", "0", "--no-webui", "--cors-origins", "localhost",
    ]
    print(f"[local] 正在加载 {weights} · CPU × {threads}", flush=True)
    with tempfile.TemporaryFile() as log:
        process = subprocess.Popen(command, env=env, stdout=log, stderr=log, start_new_session=True)
        try:
            deadline = time.monotonic() + 90
            while not _ready(base_url, key):
                if process.poll() is not None or time.monotonic() > deadline:
                    log.seek(0)
                    reason = log.read().decode(errors="replace")[-1200:].replace(key, "***")
                    raise RuntimeError(f"本地 Qwen 加载失败。{reason}")
                time.sleep(.2)
            yield base_url, key
        finally:
            if process.poll() is None:
                process.terminate()
                try:
                    process.wait(timeout=6)
                except subprocess.TimeoutExpired:
                    process.kill()
                    process.wait()


if __name__ == "__main__":
    try:
        binary, model = prepare()
        print(f"[local] llama.cpp: {binary}\n[local] {MODEL}: {model} (SHA-256 OK)")
    except (OSError, ValueError, subprocess.CalledProcessError) as exc:
        raise SystemExit(f"本地模型准备失败。{exc}") from exc
