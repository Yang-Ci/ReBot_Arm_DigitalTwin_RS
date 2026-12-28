"""Offline tests of the model boundary. No default test opens a robot connection."""
import asyncio
from hashlib import sha256
from io import BytesIO
import json
import os
from pathlib import Path
import socket
from types import SimpleNamespace
from unittest.mock import Mock

import pytest

from rebotarm_agent import local_qwen as local
from rebotarm_agent import rebotarm_text_agent as agent


def routes():
    args = agent._parse_args([
        "--provider", "both", "--http-server", "--api-key", "cloud-test-key",
        "--base-url", "https://example.org/v1", "--model", "cloud-model",
    ])
    agent._validate_provider(args)
    return agent._profiles(args, ("http://127.0.0.1:18088/v1", "private-test-key"))


def chat(profiles, text, **options):
    return asyncio.run(agent._http_handle_chat(
        profiles["local"], {"text": text, **options}, profiles))


def response(**message):
    return BytesIO(json.dumps({"choices": [{"message": message}]}).encode())


def test_provider_names_are_public_but_api_settings_are_private():
    profiles = routes()
    health = agent._agent_health(profiles)
    assert health["default_provider"] == "local"
    assert health["providers"] == [
        {"id": "local", "model": local.MODEL},
        {"id": "cloud", "model": "cloud-model"},
    ]
    assert "key" not in json.dumps(health) and "http" not in json.dumps(health)
    assert profiles["local"].temperature == 0
    assert profiles["local"].api_key != profiles["cloud"].api_key
    for provider in ("other", ["local"], None):
        assert not chat(profiles, "test", provider=provider)["ok"]
    for source in profiles:
        assert chat(profiles, "__reset__", provider=source, reset=True)["events"] == []
    profiles["local"].messages.append({"role": "user", "content": "local only"})
    chat(profiles, "__reset__", provider="cloud", reset=True)
    assert len(profiles["local"].messages) == 2 and len(profiles["cloud"].messages) == 1


@pytest.mark.parametrize("args", [
    ["--provider", "cloud", "--api-key", ""],
    ["--provider", "both", "--api-key", "k"],
    ["--provider", "cloud", "--api-key", "k", "--base-url", "http://external.example"],
])
def test_bad_cloud_config_does_not_downgrade_to_shortcuts(args):
    with pytest.raises(ValueError):
        agent._validate_provider(agent._parse_args(args))


class RecordingMCP:
    def __init__(self):
        self.calls = []

    async def __aenter__(self):
        return self

    async def __aexit__(self, *args):
        pass

    async def call_tool(self, name, arguments):
        self.calls.append((name, arguments))
        result = {"ok": True}
        if name == "pick_color":
            result.update(target={"source": "yolo-rgbd", "color": arguments["color"]},
                          verified_lift_m=.11, grasped=True)
        return SimpleNamespace(data=result)


def test_provider_switch_actually_routes_the_request_and_keeps_mcp_shared(monkeypatch):
    profiles, mcp = routes(), RecordingMCP()
    monkeypatch.setattr(agent, "Client", lambda url: mcp)
    local_open = Mock(return_value=response(content="蓝"))
    cloud_open = Mock(return_value=response(tool_calls=[
        {"function": {"name": "pick_color", "arguments": '{"color":"red"}'}}
    ]))
    monkeypatch.setattr(agent.urllib.request, "build_opener", lambda *args: SimpleNamespace(open=local_open))
    monkeypatch.setattr(agent.urllib.request, "urlopen", cloud_open)
    reply = chat(profiles, "把蓝色长方体提起来", reset=True)
    assert reply["ok"] and reply["provider"] == "local" and reply["model"] == local.MODEL
    assert reply["timing"]["model_calls"] == 1 and reply["events"][0]["via"] == "llm"
    assert "110 mm" in reply["text"]
    request = local_open.call_args.args[0]
    assert request.full_url == profiles["local"].base_url + "/chat/completions"
    assert request.get_header("Authorization") == "Bearer private-test-key"
    payload = json.loads(request.data)
    assert "grammar" in payload and "tools" not in payload and payload["max_tokens"] == 2
    assert not cloud_open.called
    reply = chat(profiles, "把红色方块悬在桌面上方", provider="cloud")
    assert reply["ok"] and reply["provider"] == "cloud" and reply["model"] == "cloud-model"
    request = cloud_open.call_args.args[0]
    assert request.get_header("Authorization") == "Bearer cloud-test-key"
    prompt = request.data.decode()
    assert "蓝色长方体提起来" not in prompt and "grammar" not in prompt
    assert [tool["function"]["name"] for tool in json.loads(prompt)["tools"]] == ["pick_color", "detect_blocks"]
    assert mcp.calls == [("pick_color", {"color": "blue"}), ("pick_color", {"color": "red"})]


@pytest.mark.parametrize("decision", ["黄", "停", "OK", "", "蓝红"])
def test_uncertain_or_wrong_local_decision_never_calls_cloud_or_robot(monkeypatch, decision):
    build = SimpleNamespace(open=Mock(return_value=response(content=decision)))
    monkeypatch.setattr(agent.urllib.request, "build_opener", lambda *args: build)
    monkeypatch.setattr(agent.urllib.request, "urlopen", lambda *a, **k: pytest.fail("unexpected cloud call"))
    monkeypatch.setattr(agent, "Client", lambda url: pytest.fail("unexpected MCP call"))
    reply = chat(routes(), "把蓝色长方体提起来")
    assert not reply["ok"] and not reply["events"] and reply["provider"] == "local"
    assert reply["timing"]["model_calls"] == 1
    build.open.side_effect = TimeoutError()
    reply = chat(routes(), "把蓝色长方体提起来")
    assert not reply["ok"] and "未响应" in reply["error"]


def test_questions_stops_and_shortcuts_do_not_spend_model_tokens(monkeypatch):
    profiles, mcp = routes(), RecordingMCP()
    monkeypatch.setattr(agent, "Client", lambda url: mcp)
    monkeypatch.setattr(agent.ChatCompletionsLLM, "complete", lambda *a, **k: pytest.fail("inference"))
    for text in ("停止抓取红色方块", "暂停提起蓝色长方体", "别把黄色圆柱抓起来", "蓝色物体在哪？", "检测桌面"):
        reply = chat(profiles, text)
        assert reply["timing"]["model_calls"] == 0
        assert reply["model"] == "" and mcp.calls[-1][0] == "detect_blocks"
    assert chat(profiles, "机械臂状态")["events"][0]["name"] == "get_robot_status"
    reply = chat(profiles, "抓取红色方块")
    assert reply["events"][0]["via"] == "builtin" and reply["timing"]["model_ms"] == 0


def test_qwen_chat_limits_tool_choice_and_rejects_unrequested_motion(monkeypatch):
    llm = agent.ChatCompletionsLLM.from_args(routes()["local"])
    tools = [{"function": {"name": name}} for name in (
        "get_robot_status", "move_to_pose", "pick_color", "detect_blocks")]
    messages = [{"role": "system", "content": "full prompt"}, {"role": "user", "content": "现在的关节角？"}]
    req, chosen = agent._local_chat_request(messages, tools)
    assert [t["function"]["name"] for t in chosen] == ["get_robot_status"]
    assert req[0]["content"] != "full prompt"
    build = SimpleNamespace(open=Mock(return_value=response(
        tool_calls=[{"function": {"name": "move_to_pose"}}])))
    monkeypatch.setattr(agent.urllib.request, "build_opener", lambda *args: build)
    with pytest.raises(ValueError):
        llm.complete(messages, tools)
    build.open.return_value = response(content='{"name":"move_to_pose"}')
    with pytest.raises(ValueError):
        llm.complete(messages, tools)


def test_stale_gripper_data_is_not_displayed_as_a_live_measurement():
    status = {"ok": True, "arm_status": {"enabled": True}, "gripper_state": {"opening_mm": 52.3},
              "topics": {"arm_status_age_sec": .4, "gripper_state_age_sec": .3}}
    assert "52.3 mm" in agent._summarize_status(status)
    status["topics"]["gripper_state_age_sec"] = 5
    assert "52.3" not in agent._summarize_status(status)
    status["topics"]["arm_status_age_sec"] = 5
    assert "未收到" in agent._summarize_status(status)


def test_cache_resumes_and_verifies_before_use(tmp_path, monkeypatch):
    content = b"example GGUF"
    digest = sha256(content).hexdigest()
    part = tmp_path / (local.GGUF + ".part")
    part.write_bytes(content[:4])

    def finish(command, check):
        assert check and "--continue-at" in command and command[-1] == local.GGUF_URL
        assert Path(command[command.index("--output") + 1]) == part
        with part.open("ab") as stream:
            stream.write(content[4:])

    monkeypatch.setattr(local.subprocess, "run", finish)
    dest = local._asset(tmp_path, local.GGUF, local.GGUF_URL, digest)
    assert dest.read_bytes() == content and not part.exists()
    monkeypatch.setattr(local.subprocess, "run", lambda *a, **k: pytest.fail("unexpected download"))
    assert local._asset(tmp_path, local.GGUF, local.GGUF_URL, digest) == dest
    dest.write_bytes(b"broken")
    with pytest.raises(ValueError, match="SHA-256"):
        local._asset(tmp_path, local.GGUF, local.GGUF_URL, digest)


def test_owned_runtime_is_loopback_only_and_closed_even_on_error(monkeypatch):
    proc = Mock()
    proc.poll.return_value = None
    start = Mock(return_value=proc)
    with socket.socket() as probe:
        probe.bind(("127.0.0.1", 0))
        port = str(probe.getsockname()[1])
        monkeypatch.setenv("REBOTARM_LOCAL_PORT", port)
        monkeypatch.setenv("DEEPSEEK_API_KEY", "cloud-test-key")
        monkeypatch.setattr(local, "prepare", lambda: (Path("llama-server"), Path(local.GGUF)))
        monkeypatch.setattr(local.subprocess, "Popen", start)
        monkeypatch.setattr(local, "_ready", lambda *a: True)
        with pytest.raises(RuntimeError, match="被占用"), local.serve():
            pytest.fail("port is occupied")
        assert not start.called
    with pytest.raises(RuntimeError, match="simulated shutdown"), local.serve() as (url, key):
        assert url == f"http://127.0.0.1:{port}/v1"
        command = start.call_args.args[0]
        env = start.call_args.kwargs["env"]
        assert "DEEPSEEK_API_KEY" not in env and env["LLAMA_API_KEY"] == key
        assert key not in command and command[command.index("--host") + 1] == "127.0.0.1"
        raise RuntimeError("simulated shutdown")
    proc.terminate.assert_called_once()
    proc.wait.assert_called_once()


@pytest.mark.skipif(os.getenv("REBOTARM_TEST_LOCAL_QWEN") != "1", reason="requires the local Qwen cache")
def test_installed_qwen_classifies_real_phrases_without_robot(monkeypatch):
    # Test with installed assets only. No network download or MCP connection.
    assert (local.cache_dir() / local.GGUF).is_file()
    monkeypatch.setattr(local.subprocess, "run", lambda *a, **k: pytest.fail("prepare the cache first"))
    with local.serve() as endpoint:
        local_args = agent._profiles(agent._parse_args(["--provider", "local"]), endpoint)["local"]
        llm = agent.ChatCompletionsLLM.from_args(local_args)
        for text, color in (("把蓝色长方体提起来", "blue"), ("让黄色圆柱脱离台面，悬在空中", "yellow"),
                            ("把红色方块悬在桌面上方", "red")):
            assert agent._resolve_intent(text, llm) == {"command": "/pick", "args": [color], "via": "llm"}
        assert llm.calls == 3
