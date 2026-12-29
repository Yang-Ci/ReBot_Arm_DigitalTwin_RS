from __future__ import annotations

import argparse
import asyncio
from contextlib import ExitStack
from copy import copy
import json
import math
import os
import re
import signal
import subprocess
import sys
import threading
import time
import urllib.error
import urllib.request
from urllib.parse import urlparse
from typing import Any
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

from fastmcp import Client

from . import local_qwen
from .sim_storage import PART_NAMES as _PART_NAMES, verified_batch, verified_placement


DEFAULT_MCP_URL = "http://127.0.0.1:8081/mcp"
DEFAULT_BASE_URL = "https://api.deepseek.com"
DEFAULT_MODEL = "deepseek-flash"
LOOPBACK = ("localhost", "127.0.0.1", "::1")
STORAGE_TOOLS = {"store_color", "store_all"}
MOTION_TOOLS = {
    "safe_home",
    "gravity_compensation_start",
    "set_gripper_opening_mm",
    "move_to_pose",
    "move_joints",
    "pick_color",
    *STORAGE_TOOLS,
    "record_replay",
}

TOOL_CATEGORIES = {
    "get_robot_status": ("状态与诊断", "#5fa8ff"),
    "diagnose_ros": ("状态与诊断", "#5fa8ff"),
    "enable_robot": ("使能控制", "#77c96b"),
    "disable_robot": ("使能控制", "#77c96b"),
    "safe_home": ("运动控制", "#33d6b0"),
    "move_to_pose": ("运动控制", "#33d6b0"),
    "move_joints": ("运动控制", "#33d6b0"),
    "ik_check": ("运动控制", "#33d6b0"),
    "set_gripper_opening_mm": ("夹爪控制", "#f2a541"),
    "gravity_compensation_status": ("重力补偿", "#a78bfa"),
    "gravity_compensation_start": ("重力补偿", "#a78bfa"),
    "gravity_compensation_stop": ("重力补偿", "#a78bfa"),
    "detect_blocks": ("视觉抓取", "#ef5a4d"),
    "pick_color": ("视觉抓取", "#ef5a4d"),
    "store_color": ("视觉抓取", "#ef5a4d"),
    "store_all": ("视觉抓取", "#ef5a4d"),
    "record_start": ("录制回放", "#e879f9"),
    "record_stop": ("录制回放", "#e879f9"),
    "record_replay": ("录制回放", "#e879f9"),
    "record_clear": ("录制回放", "#e879f9"),
}

SYSTEM_PROMPT = """你是 reBotArm 机械臂的智能控制助手。你必须使用 MCP tools 执行用户的指令，而不是解释如何执行。

## 核心规则：
1. **直接执行，不要解释**：用户说"摆姿势"就调用 move_to_pose，说"抓红色"就调用 pick_color，不要输出步骤说明或教程。
2. **使用工具获取真实信息**：用户问状态、问看到什么、问色块位置，必须调用 get_robot_status 或 detect_blocks，禁止编造数据。
3. **参数必须合理**：move_to_pose 的 x 在 [-0.4, 0.4] 之间，y 在 [-0.3, 0.3] 之间，z 在 [0.1, 0.5] 之间。
4. **抓取流程**：明确颜色时调用一次 pick_color，color 只能用 red、blue、yellow。颜色不明确时先 detect_blocks。只在工具返回 ok=true 时报告抓取成功，依据 verified_lift_m 报告实测抬升。抓取成功后保持夹持，不能宣称已经入仓。
5. **安全第一**：未知的目标或危险操作先询问用户确认。
6. **随机生成**：用户要求"摆姿势"、"动一动"等非具体指令时，每次生成不同的随机坐标，不要重复使用相同的数值。

## 可用工具：
- get_robot_status: 获取机械臂状态
- diagnose_ros: 诊断 ROS 连接
- enable_robot / disable_robot: 启用/禁用机械臂
- safe_home: 回到安全位置
- move_to_pose: 移动到指定位置（x, y, z, roll_deg, pitch_deg, yaw_deg, duration）
- move_joints: 控制关节角度
- set_gripper_opening_mm: 设置夹爪开度（0-100mm）
- detect_blocks: 检测颜色物块
- pick_color: 抓取指定颜色物块
- record_start / record_stop / record_replay: 录制/重放动作

## 回复格式：
- 直接调用工具，输出尽量少的自然语言，最多一句话说明你的操作。
- 不要输出数学公式、方框、代码块或教程。
"""


def _local_tool_names(request):
    topics = {
        "get_robot_status": r"状态|关节角|开度|反馈|在线|status",
        "diagnose_ros": r"诊断|连接|ros",
        "detect_blocks": r"看到|看见|桌面|物体|颜色|方块|圆柱|block",
        "safe_home": r"回零|零位|归零|复位|home",
        "set_gripper_opening_mm": r"夹爪|gripper",
        "move_to_pose": r"移动到|移到|坐标|位姿|move to|pose",
        "move_joints": r"关节|joint|\bj[1-6]\b",
        "ik_check": r"可达|逆解|\bik\b",
        "enable_robot": r"使能|enable",
        "disable_robot": r"失能|断使能|disable",
        "gravity_compensation": r"重力|gravity",
        "record": r"录制|回放|record|replay",
    }
    return {name for name, pattern in topics.items() if re.search(pattern, request)}


def _local_chat_request(messages, tools):
    """Keep the CPU context small and expose only tools relevant to this turn."""
    i = max(idx for idx, item in enumerate(messages) if item["role"] == "user")
    request = messages[i]["content"].lower()
    allowed = _local_tool_names(request)
    chosen = []
    for tool in tools:
        name = tool["function"]["name"]
        if _inspection_only(request) and name not in ("get_robot_status", "diagnose_ros", "detect_blocks", "ik_check",
                                                       "gravity_compensation_status"):
            continue
        if any(name == key or name.startswith(key + "_") for key in allowed):
            chosen.append(tool)
    if chosen:
        prompt = "你是机械臂助手。只调用一次匹配的工具，不可编造参数，信息不足请询问。使用工具反馈，用一句中文回复。"
        recent = messages[i:]
    else:
        prompt = ("你是 reBotArm 本地助手，可以聊天、回答问题、解释机械臂知识。用用户的语言自然简洁地回答。"
                  "闲聊无需提及机械臂。可引用对话中的仿真结果，不要编造设备状态或声称执行了动作。")
        recent = [m for m in messages[1:] if m["role"] in ("user", "assistant") and not m.get("tool_calls")][-5:]
    return [{"role": "system", "content": prompt}, *recent], chosen


class ChatCompletionsLLM:
    @classmethod
    def from_args(cls, args: argparse.Namespace) -> "ChatCompletionsLLM":
        return cls(base_url=args.base_url, api_key=args.api_key, model=args.model,
                   timeout_sec=args.timeout_sec, temperature=args.temperature,
                   local_qwen=getattr(args, "local_qwen", False))

    def __init__(
        self,
        *,
        base_url: str,
        api_key: str,
        model: str,
        timeout_sec: float,
        temperature: float,
        local_qwen: bool = False,
    ) -> None:
        self.base_url = base_url.rstrip("/")
        self.api_key = api_key
        self.model = model
        self.timeout_sec = max(float(timeout_sec), 5.0)
        self.temperature = float(temperature)
        self.local_qwen = local_qwen
        self.elapsed_sec = 0.
        self.calls = 0

    def complete(
        self,
        messages: list[dict[str, Any]],
        tools: list[dict[str, Any]],
        *,
        grammar: str | None = None,
        max_tokens: int | None = None,
        text_only: bool = False,
    ) -> dict[str, Any]:
        if text_only and tools:
            raise ValueError("Text-only conversations cannot use tools")
        if self.local_qwen and not grammar and not text_only:
            messages, tools = _local_chat_request(messages, tools)
            max_tokens = 96 if tools else 64
        payload = {
            "model": self.model,
            "messages": messages,
            "temperature": self.temperature,
        }
        if tools:
            payload.update(tools=tools, tool_choice="auto")
        if grammar:
            payload["grammar"] = grammar
        if max_tokens:
            payload["max_tokens"] = max_tokens
        if urlparse(self.base_url).hostname == "api.deepseek.com":
            # This client stores regular assistant/tool messages only. Disable
            # thinking so DeepSeek does not require reasoning_content on each
            # subsequent tool-call request.
            payload["thinking"] = {"type": "disabled"}
        body = json.dumps(payload, ensure_ascii=False).encode("utf-8")
        request = urllib.request.Request(
            f"{self.base_url}/chat/completions",
            data=body,
            headers={
                "Authorization": f"Bearer {self.api_key or 'local'}",
                "Content-Type": "application/json",
            },
            method="POST",
        )
        open_url = urllib.request.urlopen
        if self.local_qwen:
            open_url = urllib.request.build_opener(urllib.request.ProxyHandler({})).open
        start = time.monotonic()
        self.calls += 1
        try:
            with open_url(request, timeout=self.timeout_sec) as response:
                reply = json.loads(response.read().decode("utf-8"))
            if self.local_qwen and not grammar and not text_only:
                message = (reply.get("choices") or [{}])[0].get("message") or {}
                calls = message.get("tool_calls") or []
                permitted = {tool["function"]["name"] for tool in tools}
                if len(calls) > 1 or any((c.get("function") or {}).get("name") not in permitted for c in calls):
                    raise ValueError("本地模型未给出单个匹配的工具，本次指令未执行。")
                if not calls and (message.get("content") or "").lstrip().startswith(("{", "<tool_call>")):
                    raise ValueError("本地模型未生成有效的工具调用，本次指令未执行。")
            return reply
        except urllib.error.HTTPError as exc:
            advice = {
                400: "请检查模型名称和请求参数。",
                401: "请检查 API 密钥。",
                402: "请检查 API 账户余额。",
                403: "当前 API 密钥无权使用该模型。",
                404: "请检查 API 地址和模型名称。",
                429: "请求过于频繁，请稍后再试。",
            }.get(exc.code, "模型服务暂不可用，请稍后再试。")
            raise RuntimeError(f"模型请求失败（HTTP {exc.code}）。{advice}") from exc
        except (urllib.error.URLError, TimeoutError) as exc:
            reason = "本地 Qwen 服务未响应，请重启本地助手。" if self.local_qwen else "模型服务未响应，请检查网络和 API 地址。"
            raise RuntimeError(reason) from exc
        finally:
            self.elapsed_sec += time.monotonic() - start


async def run_repl(args: argparse.Namespace) -> int:
    llm = ChatCompletionsLLM.from_args(args)

    async with Client(args.mcp_url) as mcp:
        mcp_tools = await mcp.list_tools()
        tools = [_mcp_tool_to_chat_tool(tool) for tool in mcp_tools if tool.name not in STORAGE_TOOLS]
        tool_names = [tool.name for tool in mcp_tools]
        messages: list[dict[str, Any]] = [{"role": "system", "content": SYSTEM_PROMPT}]

        print(f"Connected MCP: {args.mcp_url}")
        print(f"LLM model: {args.model}")
        print(f"Tools: {', '.join(tool_names)}")
        print(
            "输入中文指令；/tools 查看工具，/status 诊断，/detect 查看色块，"
            "/pick red 抓取，/store red 单件收纳，/store all 仿真全部收纳，"
            "/gripper 100 控制夹爪，/reset 清空上下文，/exit 退出。"
            "在本地命令后加 --json 可显示原始数据。"
        )

        while True:
            try:
                user_text = input("\n你 > ").strip()
            except (EOFError, KeyboardInterrupt):
                print()
                return 0

            if not user_text:
                continue
            if user_text in {"/exit", "/quit", "exit", "quit"}:
                return 0
            if user_text == "/tools":
                print(", ".join(tool_names))
                continue
            if user_text == "/reset":
                messages = [{"role": "system", "content": SYSTEM_PROMPT}]
                print("上下文已清空。")
                continue
            if user_text == "/status":
                result = await mcp.call_tool("diagnose_ros", {})
                print(_compact_json(_mcp_result_to_json(result), limit=args.result_chars))
                continue
            if await _try_local_command(
                mcp,
                user_text,
                llm=llm,
                confirm_motion=not args.yes,
                result_chars=args.result_chars,
                verbose_tools=args.verbose_tools,
            ):
                continue

            messages.append({"role": "user", "content": user_text})
            await _run_agent_turn(
                llm,
                mcp,
                messages,
                tools,
                confirm_motion=not args.yes,
                max_rounds=args.max_tool_rounds,
                result_chars=args.result_chars,
            )


async def _run_agent_turn(
    llm: ChatCompletionsLLM,
    mcp: Client,
    messages: list[dict[str, Any]],
    tools: list[dict[str, Any]],
    *,
    confirm_motion: bool,
    max_rounds: int,
    result_chars: int,
) -> None:
    for _ in range(max(1, int(max_rounds))):
        try:
            response = llm.complete(messages, tools)
        except Exception as exc:
            print(f"\n助手 > LLM 请求失败：{exc}")
            print("提示：先检查 VM 的 DNS/网络；MCP 本地工具仍可用，例如 /status、/detect、/pick red。")
            messages.append(
                {
                    "role": "assistant",
                    "content": f"LLM request failed: {exc}",
                }
            )
            return
        choice = (response.get("choices") or [{}])[0]
        message = choice.get("message") or {}
        content = message.get("content") or ""
        tool_calls = message.get("tool_calls") or []

        if not tool_calls:
            parsed_calls = [] if llm.local_qwen else _parse_tool_calls_from_text(content)
            if parsed_calls:
                tool_calls = parsed_calls
            else:
                print(f"\n助手 > {content}")
                messages.append({"role": "assistant", "content": content})
                return

        user_text = next((m["content"] for m in reversed(messages) if m["role"] == "user"), "")
        error = _pick_call_error(user_text, tool_calls)
        if error:
            print(f"\n助手 > {error}")
            messages.append({"role": "assistant", "content": error})
            return
        if content and not _includes_pick(tool_calls):
            print(f"\n助手 > {content}")
        assistant_message = {"role": "assistant", "content": content, "tool_calls": tool_calls}
        messages.append(assistant_message)

        for call in tool_calls:
            function = call.get("function") or {}
            name = str(function.get("name") or "")
            arguments = _parse_tool_arguments(function.get("arguments"), name)
            tool_call_id = str(call.get("id") or f"tool-{int(time.time() * 1000)}")

            if not name:
                tool_result = {"ok": False, "message": "LLM emitted a tool call without a name."}
            elif confirm_motion and name in MOTION_TOOLS:
                if not _confirm_tool(name, arguments):
                    tool_result = {
                        "ok": False,
                        "tool": name,
                        "cancelled": True,
                        "message": "User declined this motion tool call.",
                    }
                else:
                    tool_result = await _call_mcp_tool(mcp, name, arguments)
            else:
                tool_result = await _call_mcp_tool(mcp, name, arguments)

            print(f"\n工具 > {name}({_compact_json(arguments, limit=260)})")
            print(f"结果 > {_compact_json(tool_result, limit=result_chars)}")
            messages.append(
                {
                    "role": "tool",
                    "tool_call_id": tool_call_id,
                    "content": _compact_json(tool_result, limit=result_chars),
                }
            )
            if name == "pick_color":
                print(_summarize_pick_color(tool_result))
                return

    print("\n助手 > 工具调用轮次已到上限，我先停在这里。")


async def _try_local_command(
    mcp: Client,
    text: str,
    *,
    llm: ChatCompletionsLLM,
    confirm_motion: bool,
    result_chars: int,
    verbose_tools: bool,
) -> bool:
    parts = text.split()
    if not parts:
        return False
    command = parts[0].lower()
    show_json = "--json" in parts or verbose_tools
    parts = [part for part in parts if part != "--json"]
    try:
        intent = _resolve_intent(text, llm)
    except (ValueError, RuntimeError, TimeoutError) as exc:
        print(f"助手 > 视觉指令未执行。{exc}")
        return True
    if intent is not None:
        command = intent["command"]
        parts = [command, *intent.get("args", [])]
        show_json = show_json or verbose_tools

    if command == "/status":
        result = await _call_mcp_tool(mcp, "get_robot_status", {})
        print(_summarize_status(result))
    elif command == "/detect":
        color = parts[1] if len(parts) > 1 else "auto"
        result = await _call_mcp_tool(mcp, "detect_blocks", {"preferred_color": color})
        print(_summarize_detect_blocks(result))
    elif command in ("/pick", "/store", "/store_held", "/store_all"):
        name, arguments = _vision_tool_request(command, parts)
        if confirm_motion and not _confirm_tool(name, arguments):
            result = {"ok": False, "tool": name, "cancelled": True}
        else:
            async def progress(done, total, message):
                print(message, flush=True)

            result = await _call_mcp_tool(mcp, name, arguments, progress=progress)
        print(_TOOL_SUMMARIES[name](result))
    elif command == "/gripper":
        if len(parts) < 2:
            print("用法：/gripper 100")
            return True
        try:
            opening_mm = float(parts[1])
        except ValueError:
            print("夹爪开度需要是数字，单位 mm。")
            return True
        arguments = {"opening_mm": opening_mm}
        if confirm_motion and not _confirm_tool("set_gripper_opening_mm", arguments):
            result = {"ok": False, "tool": "set_gripper_opening_mm", "cancelled": True}
        else:
            result = await _call_mcp_tool(mcp, "set_gripper_opening_mm", arguments)
        print(_summarize_gripper(result))
    elif command == "/pose":
        arguments = _generate_random_pose()
        if confirm_motion and not _confirm_tool("move_to_pose", arguments):
            result = {"ok": False, "tool": "move_to_pose", "cancelled": True}
        else:
            result = await _call_mcp_tool_with_retry(mcp, "move_to_pose", arguments, max_retries=3)
        print(f"助手 > 正在摆姿势...")
        print(f"工具 > move_to_pose({_compact_json(arguments, limit=200)})")
        print(_summarize_pose(result))
        if not result.get("ok"):
            print(f"结果 > {_compact_json(result, limit=2000)}")
    else:
        return False

    if show_json:
        print(_compact_json(result, limit=result_chars))
    return True


def _vision_tool_request(command, parts):
    if command == "/store_all":
        return "store_all", {}
    color = parts[1] if len(parts) > 1 else "auto"
    if command == "/detect":
        return "detect_blocks", {"preferred_color": color}
    if command == "/store_held":
        return "store_color", {"color": color, "held_only": True}
    return ("store_color" if command == "/store" else "pick_color"), {"color": color}


def _parse_builtin_intent(text: str) -> dict[str, Any] | None:
    normalized = text.strip().lower()
    compact = "".join(normalized.split())
    colors = _requested_colors(normalized)
    color = colors[0] if len(colors) == 1 else None
    detect = {"command": "/detect", "args": [color] if color else []}
    if _mentions_storage(normalized, compact) or normalized.startswith("/store_all"):
        # Never interpret a missing colour as permission to move the entire scene.
        if _inspection_only(normalized):
            return detect
        if not colors and _direct_store_all(normalized, compact):
            return {"command": "/store_all", "args": []}
        if len(colors) <= 1 and _place_held_command(normalized, compact):
            return {"command": "/store_held", "args": colors}
        if color and _direct_store_command(normalized, compact):
            return {"command": "/store", "args": [color]}
        return detect
    pick = (any(t in compact for t in ("抓", "夹取", "夹起", "夹住", "拿起", "捡起"))
            or re.search(r"\bpick\b", normalized))
    lift = color and (any(t in compact for t in ("提起", "提离", "抬起", "举起", "悬在", "悬空", "抬高", "拿离", "拎起", "举高"))
                      or re.search(r"\blift\b", normalized))
    if pick or lift:
        # Never turn a question, a negation or an ambiguous color into an automatic pick.
        if (_inspection_only(normalized)
                or len(colors) > 1
                or (not color and compact != "/pick" and
                    not any(t in compact for t in ("auto", "任意", "随便", "随机")))):
            return detect
        return {"command": "/pick" if pick else "/vision", "args": [color or "auto"]}

    if color and any(t in compact for t in ("在哪", "在哪儿", "位置", "有没有", "有吗", "吗", "？", "?")):
        return detect
    if any(
        token in compact
        for token in (
            "看到哪些",
            "看到了哪些",
            "能看到什么",
            "看到什么",
            "有哪些颜色",
            "哪些颜色",
            "检测",
            "识别",
            "色块",
            "桌面上有",
            "桌上有",
            "桌面有什么",
            "detect",
        )
    ):
        return detect

    if compact in ("/status", "status") or any(t in compact for t in (
            "机械臂状态", "机器人状态", "机械臂在线", "夹爪状态", "查询状态", "当前状态", "armstatus", "robotstatus")):
        return {"command": "/status", "args": []}
    if _inspection_only(normalized) and any(t in compact for t in ("夹爪", "运动", "姿势", "移动", "move")):
        return {"command": "/status", "args": []}

    if "打开夹爪" in compact or "张开夹爪" in compact:
        opening = _extract_number(compact, default=100.0)
        return {"command": "/gripper", "args": [str(opening)]}

    if "关闭夹爪" in compact or "闭合夹爪" in compact or "夹爪关闭" in compact:
        opening = _extract_number(compact, default=0.0)
        return {"command": "/gripper", "args": [str(opening)]}

    if compact in ("/pose", "pose") or any(token in compact for token in ("摆姿势", "摆个", "换个姿势", "随机姿势", "动一动", "随机运动")):
        return {"command": "/pose", "args": []}

    return None


_COLOR_PATTERNS = {"red": r"红|\bred\b", "blue": r"蓝|\bblue\b", "yellow": r"黄|\byellow\b"}
_STORE_ITEM = (r"(?:桌(?:面|子)?上(?:的)?)?(?:这|那)?(?:一?[个件块])?"
               r"[红蓝黄]色?的?(?:物体|物块|方块|色块|方体|正方体|长方体|圆柱体?|积木|块|那个)?")
_BIN = r"(?:收纳(?:区|仓|框|筐|盒|箱|格)?|储物区|区域|框|筐|盒子?|箱子?)"
_TO_BIN = (rf"(?:放置?|送|移)(?:到|入|进|在|至)(?:(?:对应|同色|[红蓝黄]色?)的?)?"
           rf"{_BIN}(?:里面?|内|中)?")
_TAKE = r"(?:抓(?:取|起(?:来)?|住)?|夹(?:取|起(?:来)?|住)|拿起(?:来)?|提起(?:来)?|抬起(?:来)?)"
_THEN = r"[,，]?(?:并且?|然后|接着)?再?"


def _mentions_storage(text: str, compact: str) -> bool:
    # A reference to a bin ("抓取收纳区里的红色方块") is not a request to store.
    verb = re.search(r"收纳(?!区|箱|盒|仓|框|位置)|收起来|收好|入仓|归仓|"
                     r"(?:放置?|送|移)(?:到|入|进|在|至).{0,12}(?:收纳|储物|区域|同色区|框|筐|箱|盒)", compact)
    return bool(verb or re.search(r"\bstore\b|\bput\b.*\b(?:away|bin)\b", text))


def _storage_clause(compact):
    return re.sub(r"^(?:请|麻烦|帮我|帮忙|给我|现在|先|再|然后|直接|把|将)+", "", compact).rstrip("。！!吧")


def _place_held_command(text: str, compact: str) -> bool:
    """A destination alone never authorizes picking an object off the table."""
    if re.fullmatch(r"(?:please )?put (?:it|the held (?:block|object)) (?:in|into) "
                    r"(?:its |the )?(?:(?:red|blue|yellow|matching) )?bin[.!]?", text):
        return True
    request = _storage_clause(compact)
    held = r"(?:(?:夹爪|手)(?:里|上|中)的?|(?:你)?(?:刚才|现在|已经|刚刚|正)?(?:夹着|抓着|拿着|抓住|夹住|抓起)的)"
    ref = r"(?:它|这个|那个|这件|这块)(?:物体|物块|方块|色块|积木)?"
    if re.fullmatch(rf"(?:{ref}|{held}(?:{ref}|{_STORE_ITEM}|物体|物块)?)?{_TO_BIN}", request):
        return True
    # Clarifications like “是蓝色物体放到收纳框里面，你现在已经夹取了”.
    confirmed = r"[,，。]?(?:你)?(?:现在)?(?:已经|已)(?:夹取|夹住|抓取|抓住|抓起|拿起)(?:了|啦)?"
    return bool(re.fullmatch(rf"(?:是)?{_STORE_ITEM}{_TO_BIN}{confirmed}", request))


def _direct_store_all(text: str, compact: str) -> bool:
    if re.fullmatch(r"/store(?:\s+|_)all(?:\s+--json)?", text):
        return True
    items = r"all(?: the)? (?:blocks|objects|cubes)(?: on the table)?"
    if re.fullmatch(rf"(?:please )?(?:store {items}|put {items} away)[.!]?", text):
        return True
    request = _storage_clause(compact)
    request = re.sub(r"^(?:先)?(?:自动)?(?:识别|检测)(?:一下)?", "", request)
    request = request.replace("，", "").replace(",", "")
    quantifier = r"(?:全都|全部|所有的?|都|逐个|依次|一个个|一个一个)"
    table = r"(?:(?:桌子|桌面|桌|台面)(?:上面?)?的?)?"
    objects = r"(?:物块|色块|积木|物体|方块|东西|它们)"
    action = (r"(?:收纳(?:起来|好)?|收起来|收好|入仓|归仓|"
              r"(?:收纳到|放到|放入|放进)(?:对应|同色)的?(?:收纳区|位置))")
    if not re.search(quantifier, request):
        return False
    subject = rf"{table}(?:{quantifier})?(?:这些|那些)?{objects}(?:并|然后|再)?(?:{quantifier})?"
    return bool(re.fullmatch(
        rf"(?:(?:{subject}|{quantifier})(?:抓取?(?:并|再|然后)?)?{action}|收纳(?:{subject}|全部))",
        request,
    ))


def _direct_store_command(text: str, compact: str) -> bool:
    if re.fullmatch(r"/store\s+(?:red|blue|yellow|[红蓝黄]色?)(?:\s+--json)?", text):
        return True
    item = r"(?:the )?(?:red|blue|yellow)(?: (?:block|cube|cylinder|object))?"
    bin_name = r"(?:its |the )?(?:(?:red|blue|yellow|matching) )?bin"
    if re.fullmatch(rf"(?:please )?(?:store {item}|put {item} (?:away|(?:in|into) {bin_name})|"
                    rf"pick up {item} and put it (?:in|into) {bin_name})[.!]?", text):
        return True
    action = rf"(?:收纳(?:起来|好)?|收起来|收好|入仓|归仓|{_TO_BIN})"
    request = _storage_clause(compact)
    subject = rf"(?:(?:{_TAKE}(?:一下)?)?{_STORE_ITEM}|{_STORE_ITEM}{_TAKE})"
    return bool(re.fullmatch(rf"(?:收纳(?:一下)?{_STORE_ITEM}|{subject}{_THEN}{action})", request))


def _requested_colors(text: str) -> list[str]:
    return [c for c, pattern in _COLOR_PATTERNS.items() if re.search(pattern, text, re.IGNORECASE)]


def _inspection_only(text: str) -> bool:
    compact = "".join(text.lower().split())
    compact = re.sub(r"(?:不要|别|不许)(?:松开|松手|松爪|放开|放下)", "", compact).replace("识别", "")
    return any(t in compact for t in (
        "不", "别", "请勿", "禁止", "取消", "停止", "暂停", "放弃", "无需", "能否", "是否", "可以抓", "怎么", "如何", "为什么",
        "有没有", "没抓", "吗", "?", "？", "don't", "donot", "don’t",
    )) or bool(re.search(r"\b(?:never|not|cancel|stop)\b", text, re.IGNORECASE))


def _includes_pick(calls: list[dict[str, Any]]) -> bool:
    return any((call.get("function") or {}).get("name") == "pick_color" for call in calls)


def _pick_call_error(text: str, calls: list[dict[str, Any]]) -> str | None:
    """Guard a pick proposed outside the dedicated vision command path."""
    if any((call.get("function") or {}).get("name") in STORAGE_TOOLS for call in calls):
        return "未执行收纳。请明确指定一种颜色，或发送“把桌上的物块都收纳起来”。"
    if not _includes_pick(calls):
        return None
    if len(calls) != 1 or _inspection_only(text):
        return "未执行抓取。请一次发送一条明确的抓取指令。"
    args = _parse_tool_arguments(calls[0]["function"].get("arguments"), "pick_color")
    colors = _requested_colors(text)
    if len(colors) != 1 or args.get("color") != colors[0]:
        return "未执行抓取。模型需要选择你明确指定的物体颜色。"
    return None


_VISION_PROMPT = (
    "你控制一台桌面机械臂。只调用一个工具。拿起、抬离桌面、提起或保持悬空都要调用 pick_color，"
    "一次即可完成夹取、抬升和验证。查看或询问用 detect_blocks。红色方块用 red，蓝色长方体用 blue，黄色圆柱用 yellow。"
)

_LOCAL_VISION_PROMPT = (
    "你是机械臂的视觉指令分类器。提起、举起、离开桌面、拿起、抬升、悬在空中、抓取都是要拿东西。"
    "要拿红色就答红，拿蓝色答蓝，拿黄色答黄。只看不动答查，取消或不明确答停。"
    "只回答一个字。例子：让蓝色物体悬空→蓝，提起黄色圆柱→黄，把红色方块举起来→红，红色在哪→查，别拿蓝色→停。"
)


def _local_vision_decision(llm: ChatCompletionsLLM, text: str) -> str:
    """Constrain CPU generation to one decision. MCP owns all motion parameters."""
    reply = llm.complete(
        [{"role": "system", "content": _LOCAL_VISION_PROMPT}, {"role": "user", "content": text}],
        [], grammar='root ::= "红" | "蓝" | "黄" | "查" | "停"', max_tokens=2,
    )
    message = (reply.get("choices") or [{}])[0].get("message") or {}
    decision = (message.get("content") or "").strip()
    if decision not in ("红", "蓝", "黄", "查", "停") or message.get("tool_calls"):
        raise ValueError("本地模型没有返回有效的视觉指令。")
    return decision


def _hardware_model(profiles):
    """Only the bundled CPU model is eligible in the hardware view."""
    profile = profiles.get("local")
    if getattr(profile, "local_qwen", False) and urlparse(profile.base_url).hostname in LOOPBACK:
        return profile
    return None


def _hardware_chat(profiles, payload):
    """Plain local conversation. No shared history, tools, MCP or ROS."""
    profile = _hardware_model(profiles)
    if not profile:
        return {"ok": False, "local_qwen": False}
    if not isinstance(payload, dict) or set(payload) - {"text", "history"}:
        return {"ok": False}
    text, history = payload.get("text"), payload.get("history", [])
    if (not isinstance(text, str) or not text.strip() or len(text) > 1000
            or not isinstance(history, list) or len(history) > 3):
        return {"ok": False}
    # The small local model can confuse examples in the system message with
    # previous turns. Only include console help when the question calls for it.
    prompt = (
        "你和用户进行纯文字对话。请自然、简洁地回复用户，使用用户的语言。你没有读取或控制设备的能力。"
        "用户提到“我”时指用户本人。请只根据聊天记录回答关于用户和上文的问题。"
        "如果只打过招呼就如实说，没说过的信息就答不知道。"
    )
    if re.search(r"真机|机械臂|控制|关节|夹爪|指令|姿态|你是谁|你叫什么|你能做什么"
                 r"|\b(rebotarm|robot|arm|joint|gripper|command|who are you|what can you do)\b", text, re.I):
        prompt += (
            "你是 reBotArm 的本地助手。不要编造设备状态或声称执行了动作。"
            "如被问到控制方法，网页可单独处理明确的单条指令。例如发送“机械臂状态”查看实测反馈。"
            "运动需先打开“允许控制真机”，再发送如“J2 转到 45 度”的指令并点击确认执行。"
        )
    messages = [{"role": "system", "content": prompt}]
    for turn in history:
        if not isinstance(turn, dict) or set(turn) != {"user", "assistant"}:
            return {"ok": False}
        for role in ("user", "assistant"):
            value = turn[role]
            if not isinstance(value, str) or not value.strip() or len(value) > 384:
                return {"ok": False}
            messages.append({"role": role, "content": value})
    messages.append({"role": "user", "content": text})
    return _plain_reply(ChatCompletionsLLM.from_args(profile), messages)


def _plain_reply(llm, messages):
    answer = llm.complete(messages, [], max_tokens=256, text_only=True)
    message = (answer.get("choices") or [{}])[0].get("message") or {}
    content = message.get("content")
    if (message.get("tool_calls") or message.get("function_call") or
            not isinstance(content, str) or not content.strip()):
        return {"ok": False}
    return {"ok": True, "text": content.strip()}


def _hardware_intent(profiles, payload):
    """Classify a single sentence. Never enter the chat, history, MCP or ROS paths."""
    profile = _hardware_model(profiles)
    text = payload.get("text") if isinstance(payload, dict) else None
    if not profile or not isinstance(text, str) or not 1 <= len(text) <= 120 or set(payload) != {"text"}:
        return {"ok": False}
    if re.search(r"不(?!变)|别|勿|否|吗|么|禁止|取消|停止|如果|假如|能帮|可以|请问|然后|接着|同时|[?？;；\r\n]"
                 r"|\b(not|never|don.t|can|could|would|and|if|stop|then)\b", text, re.I):
        return {"ok": False}
    categories = {"位": "preset", "关": "joint", "移": "shift", "旋": "turn", "爪": "grip", "停": "none"}
    prompt = (
        "只做单句分类，只回答一个字。中位就绪、前方工作、左侧抓取、右侧放置、检测位、零位是预设姿态，去预设姿态答位。调整某个关节角度答关，"
        "末端平移答移，末端绕轴转动答旋，调整夹爪开口答爪。疑问、否定、多个动作、"
        "不确定或其他一律答停。例：把机械臂摆到中位就绪→位，切到前方工作→位，让二号关节多转五度→关，把末端朝左边挪一厘米→移，"
        "把夹爪的开口调成30毫米→爪，不要回零→停。"
    )
    llm = ChatCompletionsLLM.from_args(profile)
    grammar = "root ::= " + " | ".join(f'"{label}"' for label in categories)
    reply = llm.complete([{"role": "system", "content": prompt}, {"role": "user", "content": text}],
                         [], grammar=grammar, max_tokens=3)
    message = (reply.get("choices") or [{}])[0].get("message") or {}
    category = categories.get((message.get("content") or "").strip())
    if message.get("tool_calls") or not category:
        return {"ok": False}
    return {"ok": True, "category": category}


def _resolve_intent(text: str, llm: ChatCompletionsLLM) -> dict[str, Any] | None:
    intent = _parse_builtin_intent(text)
    if not intent or intent["command"] != "/vision":
        return intent
    if llm.local_qwen:
        decision = _local_vision_decision(llm, text)
        if decision == "停":
            raise ValueError("本地模型未确认抓取意图，请明确指定颜色和动作。")
        if decision == "查":
            return {"command": "/detect", "args": intent["args"], "via": "llm"}
        color = {"红": "red", "蓝": "blue", "黄": "yellow"}[decision]
        if color != intent["args"][0]:
            raise ValueError("本地模型选择的颜色与用户指定的颜色不一致。")
        return {"command": "/pick", "args": [color], "via": "llm"}
    if not llm.api_key and urlparse(llm.base_url).hostname not in LOOPBACK:
        return {"command": "/pick", "args": intent["args"]}

    # Match the parameters actually accepted by the text interface. The MCP
    # planner owns approach heights, jaw opening and the complete motion.
    tools = []
    for name, param, description in (
        ("pick_color", "color", "把指定颜色的物体从桌上抓起来并悬空夹持。会自动进行视觉检测和复核，无需先检测。"),
        ("detect_blocks", "preferred_color", "仅查询桌面物体的位置，不抓取。"),
    ):
        tools.append({"type": "function", "function": {
            "name": name, "description": description,
            "parameters": {"type": "object", "properties": {
                param: {"type": "string", "enum": [*_COLOR_PATTERNS, "auto"]}},
                "required": [param]},
        }})
    response = llm.complete([{"role": "system", "content": _VISION_PROMPT},
                             {"role": "user", "content": text}], tools)
    message = (response.get("choices") or [{}])[0].get("message") or {}
    calls = message.get("tool_calls") or []
    function = calls[0].get("function", {}) if len(calls) == 1 else {}
    name = function.get("name")
    if name not in ("pick_color", "detect_blocks"):
        raise ValueError("模型未返回单个有效的视觉工具调用。")
    arguments = _parse_tool_arguments(function.get("arguments"), name)
    requested = arguments.get("color" if name == "pick_color" else "preferred_color")
    if requested != intent["args"][0]:
        raise ValueError("模型选择的颜色与用户指定的颜色不一致。")
    return {"command": "/pick" if name == "pick_color" else "/detect", "args": [requested],
            "via": "llm"}


def _extract_number(text: str, *, default: float) -> float:
    digits = []
    started = False
    for char in text:
        if char.isdigit() or (char == "." and started):
            digits.append(char)
            started = True
        elif started:
            break
    try:
        return float("".join(digits)) if digits else float(default)
    except ValueError:
        return float(default)


_VISION_ERRORS = {
    "model_error": "YOLOE 模型加载失败，请检查模型文件和推理环境",
    "inference_error": "YOLOE 推理失败，请检查相机数据和模型",
    "waiting_for_frame": "正在等待俯视相机图像",
    "stale_frame": "俯视相机图像已过期",
}


def _summarize_status(result: dict[str, Any]) -> str:
    arm = result.get("arm_status") or {}
    ages = result.get("topics") or {}
    if not result.get("ok") or not arm or (ages.get("arm_status_age_sec") or 0) > 2:
        return "助手 > 未收到最新机械臂状态，请检查仿真和 ROS 连接。"
    state = "已使能" if arm.get("enabled") else "未使能"
    parts = [state, str(arm.get("state_machine") or "状态未知"), str(arm.get("mode") or "模式未知")]
    opening = (result.get("gripper_state") or {}).get("opening_mm")
    if isinstance(opening, (float, int)) and (ages.get("gripper_state_age_sec") or 0) <= 2:
        parts.append(f"夹爪开度 {opening:.1f} mm")
    if any(arm.get("error_codes") or []):
        parts.append(f"错误码 {arm['error_codes']}")
    return "助手 > " + " · ".join(parts)


def _summarize_detect_blocks(result: dict[str, Any]) -> str:
    if not result.get("ok"):
        reason = _VISION_ERRORS.get(result.get("status"), result.get("message") or "视觉检测失败")
        return f"助手 > {reason}。"
    detections = result.get("detections") or []
    items = [item for item in detections if isinstance(item, dict) and item.get("color")]
    if not items:
        return "助手 > 当前没有检测到颜色块。"
    detector = "YOLOE " if result.get("source") == "yolo-rgbd" else ""
    lines = [f"助手 > {detector}检测到 {len(items)} 个物体，中心坐标单位为米。"]
    for item in items:
        name = _PART_NAMES.get(item["color"], item["color"])
        confidence = f' · {item["confidence"]:.0%}' if isinstance(item.get("confidence"), (int, float)) else ""
        lines.append(
            f"  - {name}{confidence}  "
            f"x={_format_number(item.get('x'))}, "
            f"y={_format_number(item.get('y'))}, "
            f"z={_format_number(item.get('z'))}"
        )
    return "\n".join(lines)


def _summarize_pick_color(result: dict[str, Any]) -> str:
    if result.get("cancelled"):
        return "助手 > 已取消抓取。"
    target = result.get("target") or {}
    color = _PART_NAMES.get(target.get("color") or result.get("color"), "目标")
    if result.get("ok"):
        lift = result.get("verified_lift_m")
        if target.get("source") == "yolo-rgbd":
            if not isinstance(lift, (int, float)) or not lift >= .035:
                return f"助手 > 未能确认{color}已抬升至少 35 mm。"
            confidence = target.get("confidence")
            score = f"YOLOE 复核置信度 {confidence:.0%}，" if isinstance(confidence, (float, int)) else ""
            return (f"助手 > 已抓起{color}，实测抬升 {lift * 1000:.0f} mm。{score}夹爪保持夹持。"
                    "要放入同色框，可以说「放到收纳仓里」。")
        return f"助手 > 已抓起{color}。"
    failed = result.get("failed_step")
    if failed == "already_holding":
        held = _PART_NAMES.get(result.get("held_color"), "物体")
        return f"助手 > 夹爪正夹着{held}。可以说「放到收纳仓里」，或点「视觉 → 放置物体」放回原位。"
    if failed == "busy":
        return "助手 > 正在抓取中，本次指令未重复执行。"
    if failed == "physics_mode":
        return "助手 > 抓取需要 MuJoCo 物理仿真模式。"
    if failed == "detect_blocks":
        reason = _VISION_ERRORS.get(result.get("status"), f"未检测到可抓取的{color}")
        return f"助手 > {reason}，机械臂未移动。"
    if failed == "refresh_detection":
        return f"助手 > {color}未通过二次视觉复核，已在下探前停止。"
    if failed == "verify_physical_lift":
        return f"助手 > 未能确认{color}成功抬升，请检查夹持情况。"
    message = result.get("message") or (f"失败步骤：{failed}" if failed else "unknown error")
    return f"助手 > 抓取{color}失败。{message}"


def _summarize_store_color(result: dict[str, Any]) -> str:
    if result.get("cancelled"):
        return "助手 > 已取消收纳。"
    if result.get("blocked"):
        return "助手 > 运动控制已锁定，未执行收纳。"
    if result.get("phase") == "pick" and not result.get("ok"):
        return _summarize_pick_color(result)
    if not result.get("ok"):
        message = result.get("message") or "请确认已更新并重启仿真和助手。"
        return f"助手 > 未完成收纳。{message}"
    color = result.get("color")
    if not verified_placement(result, color):
        return "助手 > 未能确认物体已稳定落在对应收纳区。"
    name = _PART_NAMES[color]
    if result.get("already_stored"):
        return f"助手 > {name}已在对应收纳区，未重复抓取。"
    error_mm = result["placement_error_m"] * 1000
    return f"助手 > 已将{name}放入{name[:2]}收纳区，落点距中心 {error_mm:.1f} mm。"


def _summarize_store_all(result: dict[str, Any]) -> str:
    if result.get("cancelled") or result.get("blocked"):
        return _summarize_store_color(result)
    if result.get("ok") and not verified_batch(result):
        return "助手 > 未能复核全部物块的落点，请检查收纳区。"
    items = [r for r in result.get("results") or [] if isinstance(r, dict) and r.get("ok")
             and r.get("color") in _PART_NAMES and verified_placement(r, r["color"])]
    moved = [_PART_NAMES[r["color"]] for r in items if not r.get("already_stored")]
    skipped = [_PART_NAMES[r["color"]] for r in items if r.get("already_stored")]
    if not result.get("ok"):
        previous = f"此前已确认{'、'.join(moved + skipped)}就位。" if items else ""
        failure = result.get("failure") or {}
        if failure.get("phase") == "pick" and failure.get("ok") is False:
            reason = _summarize_pick_color(failure).removeprefix("助手 > ")
        else:
            reason = failure.get("message") or result.get("message") or "请检查物块和夹爪状态。"
        color = result.get("failed_color")
        stopped = f"处理{_PART_NAMES[color]}时停止。" if color in _PART_NAMES else "未完成全部收纳。"
        return f"助手 > {previous}{stopped}{reason}"
    if not moved:
        return f"助手 > {len(items)} 件物块都已在对应收纳区，未重复抓取。"
    text = f"已将{'、'.join(moved)}放入对应收纳区。"
    if skipped:
        text += f"{'、'.join(skipped)}原本已在位，已跳过。"
    return f"助手 > {text}{len(items)} 件物块的落点均已复核。"


def _summarize_gripper(result: dict[str, Any]) -> str:
    if result.get("cancelled"):
        return "助手 > 已取消夹爪动作。"
    if result.get("ok"):
        reached = result.get("reached_opening_mm")
        if reached is not None:
            return f"助手 > 夹爪命令已发送，到达开度约 {float(reached):.1f} mm。"
        return "助手 > 夹爪命令已发送。"
    return f"助手 > 夹爪动作失败：{result.get('message', 'unknown error')}"


def _summarize_pose(result: dict[str, Any]) -> str:
    if result.get("cancelled"):
        return "助手 > 已取消摆姿势。"
    if result.get("ok"):
        final = result.get("final_pose", {}).get("position", {})
        return f"助手 > 姿势已摆好，位置: x={_format_number(final.get('x'))} y={_format_number(final.get('y'))} z={_format_number(final.get('z'))}"
    return f"助手 > 摆姿势失败：{result.get('message', 'unknown error')}"


def _generate_random_pose() -> dict[str, Any]:
    import random
    x = round(random.uniform(0.15, 0.35), 2)
    y = round(random.uniform(-0.1, 0.1), 2)
    z = round(random.uniform(0.25, 0.4), 2)
    return {
        "x": x,
        "y": y,
        "z": z,
        "roll_deg": 0.0,
        "pitch_deg": 0.0,
        "yaw_deg": round(random.uniform(-30, 30), 1),
        "duration": 2.0,
    }


async def _call_mcp_tool_with_retry(mcp, tool_name: str, arguments: dict, max_retries: int = 5) -> dict[str, Any]:
    result = await _call_mcp_tool(mcp, tool_name, arguments)
    if result.get("ok"):
        return result
    for attempt in range(max_retries - 1):
        arguments = _generate_random_pose()
        print(f"助手 > 重试中... 尝试 {attempt + 2}/{max_retries}")
        result = await _call_mcp_tool(mcp, tool_name, arguments)
        if result.get("ok"):
            return result
    return result


def _format_number(value: Any) -> str:
    try:
        return f"{float(value):.3f}"
    except (TypeError, ValueError):
        return "--"


async def _held_storage_args(mcp: Client, expected: str) -> dict[str, Any]:
    """Resolve a pronoun from the live simulation, never from chat history or the visible blocks."""
    # An already-running bridge can be holding an object across an assistant upgrade.
    # Discover its schema first, then read the current hold immediately before dispatch.
    tool = next((t for t in await mcp.list_tools() if t.name == "store_color"), None)
    if not tool:
        raise ValueError("当前 MCP 尚未加载收纳工具，请重启 RS 仿真。")
    params = _mcp_tool_to_chat_tool(tool)["function"]["parameters"]["properties"]
    status = await _call_mcp_tool(mcp, "get_robot_status", {})
    if (not status.get("ok") or status.get("namespace") != "rebot_arm_rs_sim"
            or status.get("joint_state_source") != "mujoco" or status.get("motion_mode") != "allow"):
        raise ValueError("未能确认 RS 仿真的实时夹持状态，未执行放置。")
    held = (status.get("vision") or {}).get("held_color")
    if held not in _PART_NAMES:
        raise ValueError("夹爪当前没有已确认夹持的物体。请先指定要收纳的物体，例如「收纳蓝色长方体」。")
    if expected not in ("auto", held):
        raise ValueError(f"夹爪正夹着{_PART_NAMES[held]}，只能放入同色框。已保持夹持。")
    args = {"color": held}
    if "held_only" in params:
        args["held_only"] = True
    return args


async def _call_mcp_tool(mcp: Client, name: str, arguments: dict[str, Any], *, progress=None) -> dict[str, Any]:
    place_held = name == "store_color" and arguments.get("held_only") is True
    try:
        if place_held:
            try:
                arguments = await _held_storage_args(mcp, arguments["color"])
            except ValueError as exc:
                return {"ok": False, "tool": name, "failed_step": "check_hold", "message": str(exc)}
        options = {"progress_handler": progress} if name == "store_all" and progress else {}
        result = await mcp.call_tool(name, arguments, **options)
    except Exception as exc:
        if name in STORAGE_TOOLS and re.search(r"unknown tool|tool .*not found", str(exc), re.I):
            return {"ok": False, "tool": name, "message": "当前 MCP 尚未加载收纳工具，请重启 RS 仿真。"}
        return {"ok": False, "tool": name, "message": str(exc), "error_type": exc.__class__.__name__}
    payload = _mcp_result_to_json(result)
    if name == "store_all":
        if isinstance(payload, dict) and payload.get("ok") is False:
            return payload
        if not isinstance(payload, dict) or payload.get("ok") is not True or not verified_batch(payload):
            return {"ok": False, "tool": name, "failed_step": "verify_all",
                    "message": "未能复核全部物块的落点，请检查收纳区。"}
    if name == "store_color":
        if isinstance(payload, dict) and payload.get("ok") is False:
            return payload
        if (not isinstance(payload, dict) or payload.get("ok") is not True
                or (place_held and (payload.get("steps") or [])[:1] != ["resume_hold"])
                or not verified_placement(payload, arguments.get("color"))):
            return {"ok": False, "tool": name, "failed_step": "verify_placement",
                    "message": "未能确认物体已稳定落在对应收纳区。"}
    if name == "pick_color" and isinstance(payload, dict) and payload.get("ok"):
        target = payload.get("target") or {}
        lift = payload.get("verified_lift_m")
        if target.get("source") == "yolo-rgbd" and (
            not isinstance(lift, (float, int)) or not math.isfinite(lift) or lift < .035
            or payload.get("grasped") is not True
        ):
            return {**payload, "ok": False, "failed_step": "verify_physical_lift"}
    return payload if isinstance(payload, dict) else {"ok": True, "tool": name, "result": payload}


def _confirm_tool(name: str, arguments: dict[str, Any]) -> bool:
    print(f"\n即将执行运动工具: {name} {_compact_json(arguments, limit=260)}")
    answer = input("确认执行？输入 y 继续，其它取消 > ").strip().lower()
    return answer in {"y", "yes", "是", "确认"}


def _mcp_tool_to_chat_tool(tool: Any) -> dict[str, Any]:
    name = str(getattr(tool, "name", ""))
    description = str(getattr(tool, "description", "") or f"MCP tool {name}")
    schema = (
        getattr(tool, "inputSchema", None)
        or getattr(tool, "input_schema", None)
        or getattr(tool, "parameters", None)
        or {"type": "object", "properties": {}}
    )
    schema = _plain_json(schema)
    if not isinstance(schema, dict):
        schema = {"type": "object", "properties": {}}
    schema.setdefault("type", "object")
    schema.setdefault("properties", {})
    return {
        "type": "function",
        "function": {
            "name": name,
            "description": description,
            "parameters": schema,
        },
    }


_TOOL_PARAMS = {
    "move_to_pose": {"x", "y", "z", "roll_deg", "pitch_deg", "yaw_deg", "duration"},
    "move_joints": {"joint1", "joint2", "joint3", "joint4", "joint5", "joint6", "duration"},
    "set_gripper_opening_mm": {"opening_mm"},
    "pick_color": {"color"},
    "store_color": {"color", "held_only"},
    "store_all": set(),
    "detect_blocks": {"preferred_color"},
    "get_robot_status": set(),
    "safe_home": set(),
}

def _parse_tool_arguments(value: Any, tool_name: str = "") -> dict[str, Any]:
    if isinstance(value, dict):
        parsed = value
    elif not value:
        return {}
    else:
        try:
            parsed = json.loads(str(value))
        except json.JSONDecodeError:
            return {}
    if not isinstance(parsed, dict):
        return {}
    allowed_params = _TOOL_PARAMS.get(tool_name, set())
    if allowed_params:
        return {k: v for k, v in parsed.items() if k in allowed_params}
    return parsed


def _mcp_result_to_json(result: Any) -> Any:
    structured = getattr(result, "structured_content", None)
    if structured is not None:
        return _plain_json(structured)
    data = getattr(result, "data", None)
    if data is not None:
        return _plain_json(data)

    payload: dict[str, Any] = {}
    content = getattr(result, "content", None)
    if content is not None:
        payload["content"] = [
            _plain_json(getattr(item, "text", item)) for item in list(content)
        ]
    if hasattr(result, "is_error"):
        payload["is_error"] = bool(getattr(result, "is_error"))
    return payload


def _plain_json(value: Any) -> Any:
    if hasattr(value, "model_dump"):
        value = value.model_dump()
    try:
        return json.loads(json.dumps(value, ensure_ascii=False, default=str))
    except TypeError:
        return str(value)


def _compact_json(value: Any, *, limit: int) -> str:
    text = json.dumps(_plain_json(value), ensure_ascii=False, separators=(",", ":"), default=str)
    if len(text) <= limit:
        return text
    return text[: max(int(limit) - 20, 20)] + "...<truncated>"


def _parse_tool_calls_from_text(text: str) -> list[dict[str, Any]]:
    import re
    calls = []
    text = text.strip()
    tool_pattern = r"(move_to_pose|move_joints|set_gripper_opening_mm|pick_color|detect_blocks|get_robot_status|safe_home)\s+([^;]+)"
    matches = re.finditer(tool_pattern, text, re.IGNORECASE)
    for match in matches:
        name = match.group(1).lower()
        args_text = match.group(2)
        arguments = {}
        kv_pattern = r"(\w+)\s*=\s*([\d.]+)"
        kv_matches = re.finditer(kv_pattern, args_text)
        for kv in kv_matches:
            key = kv.group(1)
            try:
                value = float(kv.group(2))
            except ValueError:
                value = kv.group(2)
            arguments[key] = value
        if arguments:
            calls.append({
                "function": {
                    "name": name,
                    "arguments": json.dumps(arguments),
                },
                "id": f"tool-{int(time.time() * 1000)}-{len(calls)}",
            })
    return calls


def _parse_args(argv: list[str] | None = None) -> argparse.Namespace:
    parser = argparse.ArgumentParser(description="Run a text LLM agent for reBotArm MCP tools.")
    parser.add_argument(
        "--provider", choices=("auto", "local", "cloud", "both"), default="auto",
        help="Start managed Qwen, cloud API, or both. Auto preserves an existing endpoint or MCP shortcuts.",
    )
    parser.add_argument("--mcp-url", default=os.getenv("REBOTARM_MCP_URL", DEFAULT_MCP_URL))
    parser.add_argument(
        "--base-url",
        default=os.getenv("REBOTARM_LLM_BASE_URL", DEFAULT_BASE_URL),
        help="OpenAI-compatible base URL.",
    )
    parser.add_argument(
        "--api-key",
        default=None,
    )
    parser.add_argument(
        "--model",
        default=os.getenv("REBOTARM_LLM_MODEL", DEFAULT_MODEL),
        help="Chat Completions model name.",
    )
    parser.add_argument("--timeout-sec", type=float, default=float(os.getenv("REBOTARM_LLM_TIMEOUT_SEC", "60")))
    parser.add_argument("--temperature", type=float, default=float(os.getenv("REBOTARM_LLM_TEMPERATURE", "0.7")))
    parser.add_argument("--max-tool-rounds", type=int, default=8)
    parser.add_argument("--result-chars", type=int, default=6000)
    parser.add_argument(
        "--verbose-tools",
        action="store_true",
        help="Print raw JSON for local MCP shortcut commands.",
    )
    parser.add_argument(
        "--yes",
        action="store_true",
        help="Do not ask before motion tools. Use only in a safe simulation.",
    )
    parser.add_argument(
        "--http-server",
        action="store_true",
        help="Run as an HTTP server for web UI integration (POST /chat).",
    )
    parser.add_argument(
        "--http-host",
        default=os.getenv("REBOTARM_AGENT_HTTP_HOST", "0.0.0.0"),
        help="HTTP server bind host.",
    )
    parser.add_argument(
        "--http-port",
        type=int,
        default=int(os.getenv("REBOTARM_AGENT_HTTP_PORT", "8082")),
        help="HTTP server bind port.",
    )
    args, _ros_args = parser.parse_known_args(argv)
    if args.api_key is None:
        host = urlparse(args.base_url).hostname or ""
        provider_key = (
            os.getenv("DEEPSEEK_API_KEY") if host == "api.deepseek.com" else
            os.getenv("OPENAI_API_KEY") if host == "api.openai.com" else
            os.getenv("DASHSCOPE_API_KEY") if host.endswith(".aliyuncs.com") else ""
        )
        args.api_key = os.getenv("REBOTARM_LLM_API_KEY") or provider_key or ""
    return args


def _profiles(args: argparse.Namespace, local_endpoint=None) -> dict[str, argparse.Namespace]:
    """Each model gets an independent conversation and credentials."""
    profiles = {}
    if local_endpoint:
        local = copy(args)
        local.base_url, local.api_key = local_endpoint
        local.provider = "local"
        local.model = local_qwen.MODEL
        local.temperature = 0.
        local.local_qwen = True
        profiles["local"] = local
    if args.provider != "local":
        remote = copy(args)
        if args.provider == "auto":
            loopback = urlparse(args.base_url).hostname in LOOPBACK
            remote.provider = "local" if loopback else ("cloud" if args.api_key else "builtin")
        else:
            remote.provider = "cloud"
        profiles[remote.provider] = remote
    return profiles


def _validate_provider(args: argparse.Namespace) -> None:
    if args.provider == "both" and not args.http_server:
        raise ValueError("双模型选择只用于网页。终端模式请指定 --provider local 或 --provider cloud。")
    if args.provider in ("cloud", "both"):
        if not args.api_key.strip():
            raise ValueError("云端 API 需要 DEEPSEEK_API_KEY 或 REBOTARM_LLM_API_KEY。"
                             "本地运行请用 ./rebotarm start agent local。")
        url = urlparse(args.base_url)
        if not url.hostname or (url.scheme != "https" and not (url.scheme == "http" and url.hostname in LOOPBACK)):
            raise ValueError("云端 API 请使用 HTTPS 地址。")


def main(argv: list[str] | None = None) -> int:
    args = _parse_args(argv)
    try:
        _validate_provider(args)
        with ExitStack() as stack:
            endpoint = None
            if args.provider in ("local", "both"):
                # Let the context manager reap its own llama-server on a launch shutdown.
                previous = signal.signal(signal.SIGTERM, lambda *_: sys.exit(143))
                stack.callback(signal.signal, signal.SIGTERM, previous)
                endpoint = stack.enter_context(local_qwen.serve())
            profiles = _profiles(args, endpoint)
            default = next(iter(profiles.values()))
            if endpoint:
                # Prime the shared prompt cache. No MCP connection or robot action.
                _local_vision_decision(ChatCompletionsLLM.from_args(default), "检测桌面的色块")
                print("[local] Qwen 已就绪，推理仅使用本机 CPU。", flush=True)
            if default.provider == "builtin":
                print("[text-agent] 未配置云端密钥。仅启用 MCP 快捷指令。"
                      "要使用本地模型，请运行 ./rebotarm start agent local。", file=sys.stderr)
            if args.http_server:
                return asyncio.run(run_http_server(default, profiles))
            return asyncio.run(run_repl(default))
    except KeyboardInterrupt:
        return 130
    except (OSError, ValueError, RuntimeError, subprocess.CalledProcessError) as exc:
        print(f"[text-agent] {exc}", file=sys.stderr)
        return 2


# ============ MCP Dashboard ============

_MCP_DASHBOARD_HTML = r"""<!DOCTYPE html>
<html lang="zh-CN">
<head>
<meta charset="utf-8"/>
<meta name="viewport" content="width=device-width, initial-scale=1"/>
<title>reBotArm MCP Dashboard</title>
<style>
:root{
  --bg:#111211;--surface:#191b1a;--surface-2:#202321;--line:rgba(255,255,255,.12);
  --text:#f4f1ea;--muted:#a7ada7;--teal:#33d6b0;--amber:#f2a541;--red:#ef5a4d;
  --green:#77c96b;--blue:#5fa8ff;--purple:#a78bfa;--pink:#e879f9;
}
*{box-sizing:border-box;margin:0;padding:0}
body{height:100vh;background:var(--bg);color:var(--text);font-family:Inter,"Segoe UI","Microsoft YaHei",Arial,sans-serif;display:flex;flex-direction:column;overflow:hidden}

/* Top bar */
.topbar{display:flex;align-items:center;justify-content:space-between;padding:12px 20px;border-bottom:1px solid var(--line);background:rgba(17,18,17,.78);backdrop-filter:blur(14px);z-index:10}
.brand{display:flex;align-items:center;gap:10px}
.brand-dot{width:10px;height:10px;border-radius:3px;background:var(--teal);box-shadow:0 0 12px rgba(51,214,176,.6)}
.brand h1{font-size:18px;font-weight:700;letter-spacing:0}
.topbar-actions{display:flex;align-items:center;gap:12px}
.lang-btn{background:rgba(255,255,255,.06);border:1px solid var(--line);color:var(--text);border-radius:6px;padding:5px 12px;font-size:12px;font-weight:600;cursor:pointer;transition:.2s}
.lang-btn:hover{border-color:var(--teal);color:var(--teal)}
.status-pill{display:inline-flex;align-items:center;gap:6px;padding:5px 12px;border-radius:999px;background:rgba(255,255,255,.06);font-size:12px;color:var(--muted);white-space:nowrap}
.status-dot{width:8px;height:8px;border-radius:999px;background:var(--red);box-shadow:0 0 10px rgba(239,90,77,.5);transition:.3s}
.status-pill.online .status-dot{background:var(--green);box-shadow:0 0 12px rgba(119,201,107,.6)}

/* Main layout */
.main{flex:1;min-height:0;display:grid;grid-template-columns:1fr 360px;overflow:hidden}

/* Tools panel (left) */
.tools-panel{display:flex;flex-direction:column;overflow:hidden;min-height:0}
.panel-header{padding:14px 20px;border-bottom:1px solid var(--line);background:var(--surface)}
.search-row{display:flex;gap:10px;align-items:center}
.search-input{flex:1;background:var(--bg);border:1px solid var(--line);border-radius:6px;padding:7px 12px;color:var(--text);font-size:13px;min-width:0}
.search-input:focus{outline:none;border-color:var(--teal)}
.btn-register{background:var(--teal);color:#111211;border:none;border-radius:6px;padding:7px 14px;font-size:12px;font-weight:700;cursor:pointer;white-space:nowrap;transition:.2s}
.btn-register:hover{opacity:.85}
.tools-container{flex:1;overflow-y:auto;padding:18px 20px}
.loading{display:flex;align-items:center;justify-content:center;height:100%;color:var(--muted);font-size:14px}

/* Category sections */
.cat-section{margin-bottom:22px}
.cat-title{display:flex;align-items:center;gap:8px;font-size:12px;font-weight:700;margin-bottom:10px;text-transform:uppercase;letter-spacing:.5px;color:var(--text)}
.cat-badge{width:10px;height:10px;border-radius:3px}
.cat-count{color:var(--muted);font-weight:400;font-size:11px;margin-left:auto}
.tools-grid{display:grid;grid-template-columns:repeat(auto-fill,minmax(280px,1fr));gap:10px}

/* Tool cards */
.tool-card{background:var(--surface-2);border:1px solid var(--line);border-radius:8px;padding:14px;transition:.2s}
.tool-card:hover{border-color:rgba(255,255,255,.22)}
.tool-card.custom{border-color:rgba(167,139,250,.3)}
.tool-head{display:flex;align-items:center;gap:6px;margin-bottom:6px;flex-wrap:wrap}
.tool-name{font-size:13px;font-weight:600;font-family:"Cascadia Mono",Consolas,monospace}
.tag{display:inline-block;font-size:10px;padding:1px 6px;border-radius:3px;font-weight:600}
.tag.motion{background:rgba(242,165,65,.15);color:var(--amber)}
.tag.custom{background:rgba(167,139,250,.15);color:var(--purple)}
.tool-desc{font-size:12px;color:var(--muted);line-height:1.4;margin-bottom:10px}
.tool-params{display:flex;flex-direction:column;gap:5px;margin-bottom:10px}
.param-row{display:flex;align-items:center;gap:8px}
.param-row label{font-size:11px;color:var(--muted);min-width:80px;font-family:"Cascadia Mono",Consolas,monospace}
.param-row input{flex:1;background:var(--bg);border:1px solid var(--line);border-radius:4px;padding:4px 8px;color:var(--text);font-size:12px;min-width:0}
.param-row input:focus{outline:none;border-color:var(--teal)}
.no-params{font-size:11px;color:var(--muted);font-style:italic;margin-bottom:10px}
.btn-call{background:var(--teal);color:#111211;border:none;border-radius:4px;padding:5px 14px;font-size:12px;font-weight:600;cursor:pointer;transition:.2s}
.btn-call:hover{opacity:.85}
.btn-call:disabled{opacity:.4;cursor:not-allowed}
.btn-del{background:rgba(239,90,77,.12);color:var(--red);border:1px solid rgba(239,90,77,.25);border-radius:4px;padding:5px 10px;font-size:11px;cursor:pointer;margin-left:6px;transition:.2s}
.btn-del:hover{background:rgba(239,90,77,.2)}

/* Chat panel (right) */
.chat-panel{border-left:1px solid var(--line);background:rgba(21,23,22,.6);backdrop-filter:blur(10px);display:flex;flex-direction:column;overflow:hidden;min-height:0}
.chat-header{padding:14px 16px;border-bottom:1px solid var(--line);font-size:13px;font-weight:700;color:var(--teal)}
.chat-log{flex:1;overflow-y:auto;padding:12px 16px;font-size:13px;line-height:1.5}
.chat-log .msg{margin-bottom:8px;padding:8px 10px;border-radius:6px;word-break:break-word}
.chat-log .msg.user{background:var(--surface-2)}
.chat-log .msg.assistant{background:rgba(51,214,176,.08);border-left:2px solid var(--teal)}
.chat-log .msg.tool{background:rgba(95,168,255,.08);border-left:2px solid var(--blue);font-family:"Cascadia Mono",Consolas,monospace;font-size:11px}
.chat-log .msg.error{background:rgba(239,90,77,.08);border-left:2px solid var(--red)}
.chat-log .msg.info{background:rgba(242,165,65,.08);border-left:2px solid var(--amber);font-size:12px}
.chat-input-row{display:flex;gap:8px;padding:12px 16px;border-top:1px solid var(--line)}
.chat-input-row input{flex:1;background:var(--bg);border:1px solid var(--line);border-radius:6px;padding:7px 12px;color:var(--text);font-size:13px;min-width:0}
.chat-input-row input:focus{outline:none;border-color:var(--teal)}
.chat-input-row button{background:var(--teal);color:#111211;border:none;border-radius:6px;padding:7px 16px;font-size:13px;font-weight:600;cursor:pointer;white-space:nowrap}
.chat-input-row button:disabled{opacity:.4;cursor:not-allowed}

/* Modal */
.modal-overlay{display:none;position:fixed;inset:0;background:rgba(0,0,0,.6);backdrop-filter:blur(4px);z-index:100;align-items:center;justify-content:center}
.modal-overlay.active{display:flex}
.modal{background:var(--surface);border:1px solid var(--line);border-radius:8px;width:min(520px,90vw);max-height:88vh;overflow-y:auto;box-shadow:0 24px 80px rgba(0,0,0,.5)}
.modal-header{display:flex;align-items:center;justify-content:space-between;padding:16px 20px;border-bottom:1px solid var(--line)}
.modal-header h2{font-size:16px;font-weight:700}
.modal-close{background:none;border:none;color:var(--muted);font-size:22px;cursor:pointer;line-height:1;padding:0 4px}
.modal-close:hover{color:var(--text)}
.modal-body{padding:16px 20px;display:flex;flex-direction:column;gap:14px}
.form-row{display:flex;flex-direction:column;gap:5px}
.form-row label{font-size:12px;font-weight:600;color:var(--text)}
.form-row input,.form-row textarea{background:var(--bg);border:1px solid var(--line);border-radius:6px;padding:8px 10px;color:var(--text);font-size:13px;font-family:inherit}
.form-row textarea{font-family:"Cascadia Mono",Consolas,monospace;font-size:12px;resize:vertical}
.form-row input:focus,.form-row textarea:focus{outline:none;border-color:var(--teal)}
.form-hint{font-size:11px;color:var(--muted)}
.modal-footer{display:flex;justify-content:flex-end;gap:10px;padding:14px 20px;border-top:1px solid var(--line)}
.btn-secondary{background:rgba(255,255,255,.06);color:var(--text);border:1px solid var(--line);border-radius:6px;padding:8px 16px;font-size:13px;cursor:pointer}
.btn-secondary:hover{border-color:rgba(255,255,255,.2)}
.btn-primary{background:var(--teal);color:#111211;border:none;border-radius:6px;padding:8px 16px;font-size:13px;font-weight:600;cursor:pointer}
.btn-primary:hover{opacity:.85}
.btn-primary:disabled{opacity:.4;cursor:not-allowed}

/* Scrollbar */
::-webkit-scrollbar{width:6px}
::-webkit-scrollbar-track{background:transparent}
::-webkit-scrollbar-thumb{background:rgba(255,255,255,.12);border-radius:3px}
::-webkit-scrollbar-thumb:hover{background:rgba(255,255,255,.2)}

@media(max-width:768px){.main{grid-template-columns:1fr;grid-template-rows:1fr 240px}.chat-panel{border-left:none;border-top:1px solid var(--line)}}
</style>
</head>
<body>

<div class="topbar">
  <div class="brand">
    <span class="brand-dot"></span>
    <h1 data-i18n="title">reBotArm MCP Dashboard</h1>
  </div>
  <div class="topbar-actions">
    <button class="lang-btn" id="lang-toggle">EN</button>
    <div class="status-pill" id="status-pill">
      <span class="status-dot"></span>
      <span id="status-text" data-i18n="status.connecting">Connecting</span>
    </div>
  </div>
</div>

<div class="main">
  <section class="tools-panel">
    <div class="panel-header">
      <div class="search-row">
        <input class="search-input" type="text" id="search" data-i18n-ph="search.ph" placeholder="Search tools..."/>
        <button class="btn-register" id="btn-register" data-i18n="btn.register">Register Tool</button>
      </div>
    </div>
    <div class="tools-container" id="tools-container">
      <div class="loading" data-i18n="loading">Loading tools...</div>
    </div>
  </section>

  <aside class="chat-panel">
    <div class="chat-header" data-i18n="chat.title">Natural Language Control</div>
    <div class="chat-log" id="chat-log"></div>
    <div class="chat-input-row">
      <input type="text" id="chat-input" data-i18n-ph="chat.placeholder" placeholder="Enter a command..." disabled/>
      <button id="chat-btn" disabled data-i18n="chat.send">Send</button>
    </div>
  </aside>
</div>

<div class="modal-overlay" id="register-modal">
  <div class="modal">
    <div class="modal-header">
      <h2 data-i18n="modal.title">Register Custom MCP Tool</h2>
      <button class="modal-close" id="modal-close">&times;</button>
    </div>
    <div class="modal-body">
      <div class="form-row">
        <label data-i18n="modal.name">Tool Name</label>
        <input type="text" id="reg-name" placeholder="my_custom_tool"/>
        <span class="form-hint" data-i18n="modal.nameHint">Lowercase, underscores, no spaces</span>
      </div>
      <div class="form-row">
        <label data-i18n="modal.desc">Description</label>
        <textarea id="reg-desc" rows="2" data-i18n-ph="modal.descPh" placeholder="What does this tool do?"></textarea>
      </div>
      <div class="form-row">
        <label data-i18n="modal.category">Category</label>
        <input type="text" id="reg-category" placeholder="Custom" data-i18n-ph="modal.catPh"/>
      </div>
      <div class="form-row">
        <label data-i18n="modal.webhook">Webhook URL</label>
        <input type="text" id="reg-webhook" placeholder="http://localhost:3000/my-tool"/>
        <span class="form-hint" data-i18n="modal.webhookHint">Tool arguments will be POSTed here as JSON</span>
      </div>
      <div class="form-row">
        <label data-i18n="modal.schema">Parameter Schema (JSON)</label>
        <textarea id="reg-params" rows="6" placeholder='{"type":"object","properties":{"value":{"type":"number","description":"..."}},"required":["value"]}'></textarea>
      </div>
    </div>
    <div class="modal-footer">
      <button class="btn-secondary" id="modal-cancel" data-i18n="modal.cancel">Cancel</button>
      <button class="btn-primary" id="modal-submit" data-i18n="modal.submit">Register</button>
    </div>
  </div>
</div>

<script>
/* ===== i18n ===== */
const LANG_KEY='rebotarm.mcp.lang';
const DICT={
  'title':{zh:'reBotArm MCP 控制台',en:'reBotArm MCP Dashboard'},
  'status.connecting':{zh:'连接中',en:'Connecting'},
  'status.connected':{zh:'已连接',en:'Connected'},
  'status.failed':{zh:'连接失败',en:'Failed'},
  'search.ph':{zh:'搜索工具...',en:'Search tools...'},
  'btn.register':{zh:'注册新工具',en:'Register Tool'},
  'loading':{zh:'正在加载工具列表...',en:'Loading tools...'},
  'loadFail':{zh:'加载失败',en:'Load failed'},
  'retry':{zh:'重试',en:'Retry'},
  'call':{zh:'调用',en:'Call'},
  'running':{zh:'执行中...',en:'Running...'},
  'motion':{zh:'运动',en:'Motion'},
  'custom':{zh:'自定义',en:'Custom'},
  'noParams':{zh:'无参数',en:'No parameters'},
  'tools':{zh:'个工具',en:'tools'},
  'chat.title':{zh:'自然语言控制',en:'Natural Language Control'},
  'chat.placeholder':{zh:'输入指令，如：回到零位、打开夹爪、抓红色方块',en:'Enter a command, e.g. go home, open gripper, pick red'},
  'chat.send':{zh:'发送',en:'Send'},
  'chat.waiting':{zh:'等待...',en:'Waiting...'},
  'callTool':{zh:'调用',en:'Call'},
  'result':{zh:'结果',en:'Result'},
  'callFail':{zh:'调用失败',en:'Call failed'},
  'delConfirm':{zh:'确定删除此工具？',en:'Delete this tool?'},
  'modal.title':{zh:'注册自定义 MCP 工具',en:'Register Custom MCP Tool'},
  'modal.name':{zh:'工具名称',en:'Tool Name'},
  'modal.nameHint':{zh:'小写字母、下划线，不含空格',en:'Lowercase, underscores, no spaces'},
  'modal.desc':{zh:'描述',en:'Description'},
  'modal.descPh':{zh:'这个工具做什么？',en:'What does this tool do?'},
  'modal.category':{zh:'分类',en:'Category'},
  'modal.catPh':{zh:'自定义',en:'Custom'},
  'modal.webhook':{zh:'Webhook URL',en:'Webhook URL'},
  'modal.webhookHint':{zh:'工具参数将以 JSON 格式 POST 到此地址',en:'Tool arguments will be POSTed here as JSON'},
  'modal.schema':{zh:'参数 Schema (JSON)',en:'Parameter Schema (JSON)'},
  'modal.cancel':{zh:'取消',en:'Cancel'},
  'modal.submit':{zh:'注册',en:'Register'},
  'regSuccess':{zh:'工具注册成功',en:'Tool registered successfully'},
  'regFail':{zh:'注册失败',en:'Registration failed'},
  'invalidJson':{zh:'JSON 格式错误',en:'Invalid JSON'},
  'fillRequired':{zh:'请填写工具名称和 Webhook URL',en:'Please fill in tool name and webhook URL'},
};
const TOOL_I18N={
  'get_robot_status':{zh:{name:'获取机器人状态',desc:'返回最新的机器人状态、关节反馈、夹爪反馈和视觉新鲜度'}},
  'diagnose_ros':{zh:{name:'ROS 诊断',desc:'检查预期的 reBotArm ROS 服务、动作和反馈话题是否可用'}},
  'enable_robot':{zh:{name:'启用机器人',desc:'启用机器人控制器。此操作本身不会发送运动目标'}},
  'disable_robot':{zh:{name:'禁用机器人',desc:'禁用机器人控制器'}},
  'safe_home':{zh:{name:'安全归位',desc:'将机械臂移动到配置的安全归位位置。需要 motion_mode=allow'}},
  'move_to_pose':{zh:{name:'移动到位姿',desc:'将末端执行器移动到笛卡尔位姿。需要 motion_mode=allow'}},
  'move_joints':{zh:{name:'移动关节',desc:'使用安全两点轨迹移动一个或多个机械臂关节（弧度）。需要 motion_mode=allow'}},
  'ik_check':{zh:{name:'IK 可达性检查',desc:'对目标位姿运行 IK 可达性检查，不执行运动'}},
  'set_gripper_opening_mm':{zh:{name:'设置夹爪开度',desc:'命令夹爪开度（毫米），0 闭合至 100 全开。需要 motion_mode=allow'}},
  'gravity_compensation_status':{zh:{name:'重力补偿状态',desc:'查询控制器端重力补偿是否激活'}},
  'gravity_compensation_start':{zh:{name:'启动重力补偿',desc:'启动控制器端重力补偿。需要 motion_mode=allow'}},
  'gravity_compensation_stop':{zh:{name:'停止重力补偿',desc:'停止控制器端重力补偿'}},
  'detect_blocks':{zh:{name:'检测方块',desc:'返回最新的模拟色块检测结果，可按颜色过滤'}},
  'pick_color':{zh:{name:'拾取色块',desc:'用"靠近-闭合-提升"序列拾取最新检测到的色块。需要 motion_mode=allow'}},
  'store_color':{zh:{name:'收纳色块',desc:'将指定颜色的物体放入同色收纳区并复核落点。仅用于 RS 物理仿真'}},
  'store_all':{zh:{name:'全部收纳',desc:'逐件识别、抓取和放置桌面物块，再复核所有收纳区。仅用于 RS 物理仿真'}},
  'record_start':{zh:{name:'开始录制',desc:'如果模拟任务服务器正在运行，则开始 MuJoCo 任务录制'}},
  'record_stop':{zh:{name:'停止录制',desc:'停止 MuJoCo 任务录制并保存已捕获的 CSV'}},
  'record_replay':{zh:{name:'回放录制',desc:'回放内存中最新的 MuJoCo 任务录制。需要 motion_mode=allow'}},
  'record_clear':{zh:{name:'清除录制',desc:'清除当前 MuJoCo 任务录制缓冲区'}},
};
const CAT_I18N={'状态与诊断':'Status & Diagnostics','使能控制':'Enable Control','运动控制':'Motion Control','夹爪控制':'Gripper Control','重力补偿':'Gravity Compensation','视觉抓取':'Vision & Pick','录制回放':'Record & Replay'};
let curLang='zh';
function t(key){const e=DICT[key];return e?e[curLang]:key;}
function tt(name){const ti=TOOL_I18N[name];return(curLang==='zh'&&ti)?ti:null;}
function catName(zh){return(curLang==='en'&&CAT_I18N[zh])?CAT_I18N[zh]:zh;}
function applyI18n(){document.querySelectorAll('[data-i18n]').forEach(el=>{const k=el.dataset.i18n;const e=DICT[k];if(e)el.textContent=e[curLang];});document.querySelectorAll('[data-i18n-ph]').forEach(el=>{const k=el.dataset.i18nPh;const e=DICT[k];if(e)el.placeholder=e[curLang];});}
function setLang(l){curLang=l;try{localStorage.setItem(LANG_KEY,l);}catch(_){}applyI18n();document.getElementById('lang-toggle').textContent=l==='zh'?'EN':'中文';if(typeof allTools!=='undefined'&&allTools.length)renderTools(allTools);}
function initLang(){try{curLang=localStorage.getItem(LANG_KEY)||'zh';}catch(_){curLang='zh';}setLang(curLang);}

/* ===== State ===== */
const MOTION_TOOLS=["safe_home","gravity_compensation_start","set_gripper_opening_mm","move_to_pose","move_joints","pick_color","store_color","store_all","record_replay"];
const PARAMS_FILTER={"move_to_pose":["x","y","z","duration"]};
let allTools=[];

/* ===== Load tools ===== */
async function loadTools(){
  try{
    const r=await fetch('/tools');
    const data=await r.json();
    if(!data.ok)throw new Error(data.error||t('loadFail'));
    allTools=data.tools||[];
    renderTools(allTools);
    const pill=document.getElementById('status-pill');
    pill.classList.add('online');
    document.getElementById('status-text').textContent=t('status.connected')+' '+allTools.length+' '+t('tools');
    document.getElementById('chat-input').disabled=false;
    document.getElementById('chat-btn').disabled=false;
  }catch(e){
    document.getElementById('tools-container').innerHTML='<div class="loading" style="color:var(--red)">'+t('loadFail')+': '+e.message+'<br><button onclick="loadTools()" style="margin-top:8px;background:var(--teal);border:none;border-radius:4px;padding:4px 12px;cursor:pointer">'+t('retry')+'</button></div>';
    document.getElementById('status-text').textContent=t('status.failed');
  }
}

/* ===== Render tools ===== */
function renderTools(tools){
  const filter=document.getElementById('search').value.toLowerCase();
  const filtered=filter?tools.filter(tl=>{const ti=TOOL_I18N[tl.name];const dn=(ti&&ti.zh)?ti.zh.name:tl.name;const dd=(ti&&ti.zh)?ti.zh.desc:tl.description;return dn.toLowerCase().includes(filter)||dd.toLowerCase().includes(filter);}):tools;
  const cats={};
  filtered.forEach(t=>{
    const info=t.category||['Other','#a7ada7'];
    const cn=info[0];
    if(!cats[cn])cats[cn]={color:info[1],tools:[]};
    cats[cn].tools.push(t);
  });
  let html='';
  for(const[name,info]of Object.entries(cats)){
 html+='<div class="cat-section"><div class="cat-title"><span class="cat-badge" style="background:'+info.color+'"></span>'+catName(name)+'<span class="cat-count">'+info.tools.length+' '+t('tools')+'</span></div><div class="tools-grid">';
    for(const tool of info.tools){
     const isMotion=MOTION_TOOLS.includes(tool.name)||tool.is_motion;
      const isCustom=tool.custom;
      const tInfo=tt(tool.name);
      const dn=tInfo&&tInfo.zh?tInfo.zh.name:tool.name;
      const dd=tInfo&&tInfo.zh?tInfo.zh.desc:(tool.description||'');
      html+='<div class="tool-card'+(isCustom?' custom':'')+'"><div class="tool-head"><span class="tool-name">'+dn+'</span>';
      if(isMotion)html+='<span class="tag motion">'+t('motion')+'</span>';
      if(isCustom)html+='<span class="tag custom">'+t('custom')+'</span>';
      html+='</div><div class="tool-desc">'+dd+'</div>';
      const params=tool.parameters&&tool.parameters.properties||{};
      const req=tool.parameters&&tool.parameters.required||[];
      if(Object.keys(params).length>0){
        html+='<div class="tool-params">';
        const allowed=PARAMS_FILTER[tool.name];const paramEntries=allowed?Object.entries(params).filter(([k])=>allowed.includes(k)):Object.entries(params);for(const[pn,pi]of paramEntries){
          const isReq=req.includes(pn);
          const def=pi.default!==undefined?pi.default:'';
          const pt=pi.type||'string';
          html+='<div class="param-row"><label>'+pn+(isReq?'*':'')+'</label><input type="'+(pt==='number'||pt==='integer'?'number':'text')+'" data-tool="'+tool.name+'" data-param="'+pn+'" value="'+def+'" placeholder="'+pt+'"/></div>';
        }
        html+='</div>';
      }else{
        html+='<div class="no-params">'+t('noParams')+'</div>';
      }
      html+='<button class="btn-call" onclick="callTool(\''+tool.name+'\')">'+t('call')+'</button>';
      if(isCustom)html+='<button class="btn-del" onclick="delTool(\''+tool.name+'\')">&times;</button>';
      html+='</div>';
    }
    html+='</div></div>';
  }
  document.getElementById('tools-container').innerHTML=html||'<div class="loading">'+t('noParams')+'</div>';
}

/* ===== Call tool ===== */
async function callTool(name){
  const inputs=document.querySelectorAll('input[data-tool="'+name+'"]');
  const args={};
  inputs.forEach(inp=>{
    const val=inp.value.trim();
    if(val==='')return;
    const pt=inp.placeholder;
    if(pt==='number'||pt==='integer')args[inp.dataset.param]=parseFloat(val);
    else if(pt==='boolean')args[inp.dataset.param]=val==='true';
    else args[inp.dataset.param]=val;
  });
  const btn=event.target;
  btn.disabled=true;
 btn.textContent=t('running');
  addLog('tool',t('callTool')+' '+(tt(name)?tt(name).zh.name:name)+'('+JSON.stringify(args)+')');
 try{
   const r=await fetch('/call_tool',{method:'POST',headers:{'Content-Type':'application/json'},body:JSON.stringify({name,arguments:args})});
   const data=await r.json();
    addLog('tool',(tt(name)?tt(name).zh.name:name)+' '+t('result')+': '+JSON.stringify(data).slice(0,500));
 }catch(e){
    addLog('error',t('callFail')+': '+e.message);
  }
  btn.disabled=false;
  btn.textContent=t('call');
}

/* ===== Delete custom tool ===== */
async function delTool(name){
  if(!confirm(t('delConfirm')))return;
  try{
    await fetch('/unregister_tool',{method:'POST',headers:{'Content-Type':'application/json'},body:JSON.stringify({name})});
    loadTools();
  }catch(e){addLog('error',e.message);}
}

/* ===== Chat ===== */
function addLog(type,text){
  const log=document.getElementById('chat-log');
  const div=document.createElement('div');
  div.className='msg '+type;
  div.textContent=text;
  log.appendChild(div);
  log.scrollTop=log.scrollHeight;
}
async function sendChat(){
  const input=document.getElementById('chat-input');
  const btn=document.getElementById('chat-btn');
  const text=input.value.trim();
  if(!text)return;
  addLog('user',text);
  input.value='';
  btn.disabled=true;
  btn.textContent=t('chat.waiting');
  try{
    const r=await fetch('/chat',{method:'POST',headers:{'Content-Type':'application/json'},body:JSON.stringify({text})});
    const data=await r.json();
    if(data.ok){
      addLog('assistant',data.text||'(no response)');
      if(data.events){
        for(const ev of data.events){
          if(ev.type==='tool')addLog('tool',(tt(ev.name)?tt(ev.name).zh.name:ev.name)+'('+JSON.stringify(ev.arguments)+') -> '+JSON.stringify(ev.result).slice(0,300));
          else if(ev.type==='error')addLog('error',ev.message);
          else if(ev.type==='info')addLog('info',ev.message);
        }
      }
    }else{
      addLog('error',data.error||'Request failed');
    }
  }catch(e){
    addLog('error',e.message);
  }
  btn.disabled=false;
  btn.textContent=t('chat.send');
}

/* ===== Register modal ===== */
function openModal(){document.getElementById('register-modal').classList.add('active');}
function closeModal(){document.getElementById('register-modal').classList.remove('active');}

async function submitRegistration(){
  const name=document.getElementById('reg-name').value.trim();
  const desc=document.getElementById('reg-desc').value.trim();
  const cat=document.getElementById('reg-category').value.trim()||t('modal.catPh');
  const webhook=document.getElementById('reg-webhook').value.trim();
  const paramsRaw=document.getElementById('reg-params').value.trim();
  if(!name||!webhook){alert(t('fillRequired'));return;}
  let params={};
  if(paramsRaw){
    try{params=JSON.parse(paramsRaw);}catch(e){alert(t('invalidJson')+': '+e.message);return;}
  }
  const btn=document.getElementById('modal-submit');
  btn.disabled=true;
  try{
    const r=await fetch('/register_tool',{method:'POST',headers:{'Content-Type':'application/json'},body:JSON.stringify({name,description:desc,category:cat,webhook_url:webhook,parameters:params})});
    const data=await r.json();
    if(data.ok){
      addLog('info',t('regSuccess')+': '+name);
      closeModal();
      loadTools();
      ['reg-name','reg-desc','reg-category','reg-webhook','reg-params'].forEach(id=>document.getElementById(id).value='');
    }else{
      alert(t('regFail')+': '+(data.error||''));
    }
  }catch(e){
    alert(t('regFail')+': '+e.message);
  }
  btn.disabled=false;
}

/* ===== Wire up ===== */
document.getElementById('lang-toggle').addEventListener('click',()=>setLang(curLang==='zh'?'en':'zh'));
document.getElementById('search').addEventListener('input',()=>renderTools(allTools));
document.getElementById('btn-register').addEventListener('click',openModal);
document.getElementById('modal-close').addEventListener('click',closeModal);
document.getElementById('modal-cancel').addEventListener('click',closeModal);
document.getElementById('modal-submit').addEventListener('click',submitRegistration);
document.getElementById('register-modal').addEventListener('click',e=>{if(e.target.id==='register-modal')closeModal();});
document.getElementById('chat-btn').addEventListener('click',sendChat);
document.getElementById('chat-input').addEventListener('keydown',e=>{if(e.key==='Enter')sendChat();});

initLang();
loadTools();
</script>
</body>
</html>
"""


# Per-request custom-tool registry (name -> definition).
# Custom tools are user-defined MCP tools backed by a webhook URL.
_CUSTOM_TOOLS: list[dict[str, Any]] = []


async def _http_register_tool(payload: dict[str, Any]) -> dict[str, Any]:
    """Register a user-defined MCP tool backed by a webhook URL."""
    name = str(payload.get("name", "")).strip()
    if not name:
        return {"ok": False, "error": "missing tool name"}
    webhook_url = str(payload.get("webhook_url", "")).strip()
    if not webhook_url:
        return {"ok": False, "error": "missing webhook_url"}
    description = str(payload.get("description", "") or "")
    category = str(payload.get("category", "") or "Custom")
    parameters = payload.get("parameters") or {}
    if isinstance(parameters, str):
        try:
            parameters = json.loads(parameters)
        except json.JSONDecodeError as exc:
            return {"ok": False, "error": f"invalid parameters JSON: {exc}"}
    # Remove any existing tool with the same name, then append.
    _CUSTOM_TOOLS[:] = [t for t in _CUSTOM_TOOLS if t["name"] != name]
    _CUSTOM_TOOLS.append({
        "name": name,
        "description": description,
        "category": (category, "#a78bfa"),
        "parameters": parameters,
        "webhook_url": webhook_url,
        "custom": True,
    })
    return {"ok": True, "name": name}


async def _http_unregister_tool(payload: dict[str, Any]) -> dict[str, Any]:
    """Remove a previously registered custom tool by name."""
    name = str(payload.get("name", "")).strip()
    before = len(_CUSTOM_TOOLS)
    _CUSTOM_TOOLS[:] = [t for t in _CUSTOM_TOOLS if t["name"] != name]
    removed = before - len(_CUSTOM_TOOLS)
    return {"ok": True, "removed": removed}


async def _http_list_tools(args: argparse.Namespace) -> dict[str, Any]:
    """List MCP tools with categories for the dashboard."""
    try:
        async with Client(args.mcp_url) as mcp:
            mcp_tools = await mcp.list_tools()
            tools = []
            for tool in mcp_tools:
                name = str(getattr(tool, "name", ""))
                cat_info = TOOL_CATEGORIES.get(name, ("其他", "#a7ada7"))
                chat_tool = _mcp_tool_to_chat_tool(tool)
                tools.append({
                    "name": name,
                    "description": str(getattr(tool, "description", "") or ""),
                    "parameters": chat_tool["function"]["parameters"],
                    "category": cat_info,
                    "is_motion": name in MOTION_TOOLS,
                })
        # Append user-registered custom tools.
        for ct in _CUSTOM_TOOLS:
            tools.append({
                "name": ct["name"],
                "description": ct["description"],
                "parameters": ct.get("parameters") or {"type": "object", "properties": {}},
                "category": ct["category"],
                "is_motion": False,
                "custom": True,
            })
        return {"ok": True, "tools": tools}
    except Exception as exc:
        return {"ok": False, "error": str(exc)}


async def _http_call_tool(args: argparse.Namespace, payload: dict[str, Any]) -> dict[str, Any]:
    """Call a single MCP tool directly."""
    name = str(payload.get("name", "")).strip()
    arguments = payload.get("arguments") or {}
    if not name:
        return {"ok": False, "error": "missing tool name"}
    # Check if this is a user-registered custom tool (webhook-backed).
    custom = next((t for t in _CUSTOM_TOOLS if t["name"] == name), None)
    if custom:
        try:
            req_data = json.dumps(arguments).encode("utf-8")
            req = urllib.request.Request(
                custom["webhook_url"],
                data=req_data,
                headers={"Content-Type": "application/json"},
                method="POST",
            )
            with urllib.request.urlopen(req, timeout=30) as resp:
                body = resp.read().decode("utf-8", errors="replace")
                try:
                    result = json.loads(body)
                except json.JSONDecodeError:
                    result = {"raw": body}
                return {"ok": True, "result": result, "custom": True}
        except urllib.error.URLError as exc:
            return {"ok": False, "error": f"webhook call failed: {exc}", "custom": True}
        except Exception as exc:
            return {"ok": False, "error": str(exc), "custom": True}
    try:
        async with Client(args.mcp_url) as mcp:
            result = await _call_mcp_tool(mcp, name, arguments)
            return result
    except Exception as exc:
        return {"ok": False, "error": str(exc)}


# ============ HTTP Server mode ============

def _agent_health(profiles) -> dict[str, Any]:
    # Expose only public names. URLs, API keys and conversations stay server-side.
    return {
        "ok": True, "service": "rebotarm-text-agent", "default_provider": next(iter(profiles)),
        "providers": [{"id": key, "model": "" if key == "builtin" else profile.model}
                      for key, profile in profiles.items()],
    }


_TOOL_SUMMARIES = {
    "pick_color": _summarize_pick_color, "store_color": _summarize_store_color, "store_all": _summarize_store_all,
    "detect_blocks": _summarize_detect_blocks, "get_robot_status": _summarize_status,
    "set_gripper_opening_mm": _summarize_gripper,
}


def _tool_reply(events, name, arguments, result, via):
    text = _TOOL_SUMMARIES[name](result).removeprefix("助手 > ")
    events.append({"type": "tool", "name": name, "arguments": arguments, "via": via, "result": result})
    events.append({"type": "assistant", "content": text})
    response = {"ok": bool(result.get("ok")), "text": text, "events": events}
    if not response["ok"]:
        response["error"] = text
    return response


async def _http_handle_chat(args: argparse.Namespace, payload: dict[str, Any], profiles=None, *, progress=None) -> dict[str, Any]:
    """Select a preconfigured provider. Never switch to a cloud service on failure."""
    profiles = profiles or _profiles(args)
    provider = payload.get("provider", next(iter(profiles)))
    if not isinstance(provider, str) or provider not in profiles:
        return {"ok": False, "error": "所选模型未启用，请重新连接 AI 助手。", "events": []}
    profile = profiles[provider]
    llm = ChatCompletionsLLM.from_args(profile)
    started = time.monotonic()
    result = await _http_chat_turn(profile, payload, llm, progress=progress)
    result["provider"] = provider
    result["model"] = profile.model if llm.calls else ""
    result["timing"] = {"model_ms": round(llm.elapsed_sec * 1000), "model_calls": llm.calls,
                        "total_ms": round((time.monotonic() - started) * 1000)}
    return result


async def _http_chat_turn(args, payload, llm, *, progress=None):
    user_text = str(payload.get("text") or payload.get("message") or "").strip()
    reset = bool(payload.get("reset", False))
    if not user_text:
        return {"ok": False, "error": "empty text"}

    if reset or not hasattr(args, "messages"):
        args.messages = [{"role": "system", "content": SYSTEM_PROMPT}]
    if reset and user_text == "__reset__":
        return {"ok": True, "text": "", "events": []}

    events: list[dict[str, Any]] = []
    final_text = ""

    try:
        intent = _resolve_intent(user_text, llm)
    except (ValueError, RuntimeError, TimeoutError) as exc:
        return {"ok": False, "error": f"视觉指令未执行。{exc}", "events": []}
    # Casual local chat does not depend on the simulation or MCP being
    # started. Keep the same per-provider history and the normal tool filter.
    if not intent and llm.local_qwen and not _local_tool_names(user_text.lower()):
        turn = {"role": "user", "content": user_text}
        messages, _ = _local_chat_request([*args.messages, turn], [])
        try:
            reply = _plain_reply(llm, messages)
        except (ValueError, RuntimeError, TimeoutError) as exc:
            return {"ok": False, "error": str(exc), "events": []}
        if not reply["ok"]:
            return {"ok": False, "error": "本地模型没有返回文本。", "events": []}
        answer = {"role": "assistant", "content": reply["text"]}
        args.messages.extend([turn, answer])
        return {**reply, "events": [{"type": "assistant", "content": reply["text"]}]}
    async with Client(args.mcp_url) as mcp:
        if intent is not None:
            command = intent["command"]
            parts = [command, *intent.get("args", [])]
            if command == "/pose":
                arguments = _generate_random_pose()
                result = await _call_mcp_tool_with_retry(mcp, "move_to_pose", arguments, max_retries=5)
                events.append({"type": "assistant", "content": "正在摆姿势..."})
                events.append({
                    "type": "tool",
                    "name": "move_to_pose",
                    "via": "builtin",
                    "arguments": arguments,
                    "result": result,
                })
                if result.get("ok"):
                    final = result.get("final_pose", {}).get("position", {})
                    final_text = f"姿势已摆好，位置: x={_format_number(final.get('x'))} y={_format_number(final.get('y'))} z={_format_number(final.get('z'))}"
                else:
                    final_text = f"摆姿势失败：{result.get('message', 'unknown error')}"
                events.append({"type": "assistant", "content": final_text})
                return {"ok": bool(result.get("ok")), "text": final_text, "events": events}
            elif command == "/status":
                result = await _call_mcp_tool(mcp, "get_robot_status", {})
                return _tool_reply(events, "get_robot_status", {}, result, "builtin")
            elif command in ("/detect", "/pick", "/store", "/store_held", "/store_all"):
                name, arguments = _vision_tool_request(command, parts)
                result = await _call_mcp_tool(mcp, name, arguments, progress=progress)
                reply = _tool_reply(events, name, arguments, result, intent.get("via", "builtin"))
                if llm.local_qwen:
                    # Local follow-up questions can refer to prior observations, never use them for motion.
                    args.messages.extend([{"role": "user", "content": user_text},
                                          {"role": "assistant", "content": reply["text"]}])
                return reply
            elif command == "/gripper":
                if len(parts) >= 2:
                    try:
                        opening_mm = float(parts[1])
                        arguments = {"opening_mm": opening_mm}
                        result = await _call_mcp_tool(mcp, "set_gripper_opening_mm", arguments)
                        return _tool_reply(events, "set_gripper_opening_mm", arguments, result, "builtin")
                    except ValueError:
                        pass

        if not args.api_key and urlparse(args.base_url).hostname not in LOOPBACK:
            return {"ok": False, "error": "LLM API key not configured. Set DEEPSEEK_API_KEY or REBOTARM_LLM_API_KEY."}

        mcp_tools = await mcp.list_tools()
        tools = [_mcp_tool_to_chat_tool(tool) for tool in mcp_tools if tool.name not in STORAGE_TOOLS]

        args.messages.append({"role": "user", "content": user_text})

        for _ in range(max(1, int(args.max_tool_rounds))):
            try:
                response = llm.complete(args.messages, tools)
            except Exception as exc:
                events.append({"type": "error", "message": str(exc)})
                return {"ok": False, "error": str(exc), "events": events}

            choice = (response.get("choices") or [{}])[0]
            message = choice.get("message") or {}
            content = message.get("content") or ""
            tool_calls = message.get("tool_calls") or []

            error = _pick_call_error(user_text, tool_calls)
            if error:
                args.messages.append({"role": "assistant", "content": error})
                return {"ok": False, "error": error, "events": events}
            if content and not _includes_pick(tool_calls):
                events.append({"type": "assistant", "content": content})
                final_text = content

            if not tool_calls:
                if content:
                    args.messages.append({"role": "assistant", "content": content})
                break

            assistant_message = {"role": "assistant", "content": content, "tool_calls": tool_calls}
            args.messages.append(assistant_message)

            for call in tool_calls:
                function = call.get("function") or {}
                name = str(function.get("name") or "")
                arguments = _parse_tool_arguments(function.get("arguments"), name)
                tool_call_id = str(call.get("id") or f"tool-{int(time.time() * 1000)}")

                if not name:
                    tool_result = {"ok": False, "message": "LLM emitted a tool call without a name."}
                else:
                    tool_result = await _call_mcp_tool(mcp, name, arguments)

                args.messages.append({
                    "role": "tool",
                    "tool_call_id": tool_call_id,
                    "content": _compact_json(tool_result, limit=args.result_chars),
                })
                if name == "pick_color" or (llm.local_qwen and name in (
                    "get_robot_status", "set_gripper_opening_mm", "detect_blocks"
                )):
                    return _tool_reply(events, name, arguments, tool_result, "llm")
                events.append({"type": "tool", "name": name, "arguments": arguments,
                               "via": "llm", "result": tool_result})
        else:
            events.append({"type": "info", "message": "工具调用轮次已到上限。"})

    return {"ok": True, "text": final_text, "events": events}


class _ChatHTTPHandler(BaseHTTPRequestHandler):
    server_args: argparse.Namespace = None  # set in run_http_server
    profiles: dict[str, argparse.Namespace] = {}
    chat_lock = threading.Lock()

    def log_message(self, format, *args):  # noqa: A002
        sys.stderr.write("[text-agent-http] " + (format % args) + "\n")

    def _write_json(self, status: int, payload: dict[str, Any]) -> None:
        body = json.dumps(payload, ensure_ascii=False).encode("utf-8")
        self.send_response(status)
        self.send_header("Content-Type", "application/json; charset=utf-8")
        self.send_header("Content-Length", str(len(body)))
        self.send_header("Access-Control-Allow-Origin", "*")
        self.send_header("Access-Control-Allow-Methods", "GET, POST, OPTIONS")
        self.send_header("Access-Control-Allow-Headers", "Content-Type")
        self.end_headers()
        self.wfile.write(body)

    def _serve_chat(self, payload):
        # Only switch to a stream once an MCP tool actually reports progress.
        # Plain JSON clients and all other chat turns keep the existing contract.
        streaming = False

        def event(data):
            try:
                self.wfile.write((json.dumps(data, ensure_ascii=False) + "\n").encode("utf-8"))
                self.wfile.flush()
            except OSError:
                # A closed browser must not interrupt an in-flight gripper operation.
                pass

        async def notify(done, total, message):
            nonlocal streaming
            if not streaming:
                streaming = True
                self.send_response(200)
                self.send_header("Content-Type", "application/x-ndjson; charset=utf-8")
                self.send_header("Cache-Control", "no-store")
                self.send_header("Access-Control-Allow-Origin", "*")
                self.send_header("Connection", "close")
                self.end_headers()
            event({"type": "progress", "done": done, "total": total, "message": message})

        progress = notify if "application/x-ndjson" in self.headers.get("Accept", "") else None
        try:
            result = asyncio.run(_http_handle_chat(self.server_args, payload, self.profiles, progress=progress))
        except Exception as exc:
            if not streaming:
                raise
            result = {"ok": False, "error": str(exc)}
        if streaming:
            event({"type": "result", "data": result})
        else:
            self._write_json(200, result)

    def do_OPTIONS(self):  # noqa: N802
        self._write_json(204, {})

    def _write_html(self, status: int, body: bytes) -> None:
        self.send_response(status)
        self.send_header("Content-Type", "text/html; charset=utf-8")
        self.send_header("Content-Length", str(len(body)))
        self.end_headers()
        self.wfile.write(body)

    def do_GET(self):  # noqa: N802
        if self.path == "/" or self.path == "/dashboard":
            self._write_html(200, _MCP_DASHBOARD_HTML.encode("utf-8"))
        elif self.path == "/health":
            self._write_json(200, _agent_health(self.profiles))
        elif self.path == "/hardware-intent":
            self._write_json(200, {"local_qwen": _hardware_model(self.profiles) is not None})
        elif self.path == "/tools":
            result = asyncio.run(_http_list_tools(self.server_args))
            self._write_json(200, result)
        else:
            self._write_json(404, {"ok": False, "error": "not found"})

    def do_POST(self):  # noqa: N802
        if self.path not in ("/chat", "/hardware-chat", "/hardware-intent", "/call_tool", "/register_tool", "/unregister_tool"):
            self._write_json(404, {"ok": False, "error": "not found"})
            return
        try:
            length = int(self.headers.get("Content-Length", "0"))
            raw = self.rfile.read(length) if length > 0 else b"{}"
            payload = json.loads(raw.decode("utf-8"))
        except Exception as exc:
            self._write_json(400, {"ok": False, "error": f"invalid json: {exc}"})
            return

        try:
            if self.path in ("/chat", "/hardware-chat", "/hardware-intent"):
                if not self.chat_lock.acquire(blocking=False):
                    self._write_json(200, {"ok": False, "error": "上一条指令仍在执行，本次未重复发送。"})
                    return
                try:
                    if self.path == "/hardware-intent":
                        return self._write_json(200, _hardware_intent(self.profiles, payload))
                    if self.path == "/hardware-chat":
                        return self._write_json(200, _hardware_chat(self.profiles, payload))
                    return self._serve_chat(payload)
                finally:
                    self.chat_lock.release()
            elif self.path == "/register_tool":
                result = asyncio.run(_http_register_tool(payload))
            elif self.path == "/unregister_tool":
                result = asyncio.run(_http_unregister_tool(payload))
            else:
                result = asyncio.run(_http_call_tool(self.server_args, payload))
        except Exception as exc:
            self._write_json(500, {"ok": False, "error": str(exc)})
            return

        self._write_json(200, result)


async def run_http_server(args: argparse.Namespace, profiles) -> int:
    host = str(getattr(args, "http_host", "0.0.0.0"))
    port = int(getattr(args, "http_port", 8082))

    _ChatHTTPHandler.server_args = args
    _ChatHTTPHandler.profiles = profiles
    httpd = ThreadingHTTPServer((host, port), _ChatHTTPHandler)
    print(f"[text-agent-http] listening on http://{host}:{port}/ (dashboard) /chat (llm) /tools (list) /call_tool (invoke) /register_tool /unregister_tool", flush=True)
    print("[text-agent-http] models:", _agent_health(profiles)["providers"], flush=True)

    loop = asyncio.get_event_loop()

    def _serve():
        httpd.serve_forever()

    serve_task = loop.run_in_executor(None, _serve)
    try:
        await asyncio.Event().wait()  # run forever
    except KeyboardInterrupt:
        pass
    finally:
        httpd.shutdown()
        httpd.server_close()
        serve_task.cancel()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
