import json
import math
import threading
import time
from types import SimpleNamespace
from unittest.mock import patch

import pytest

from rebotarm_agent import rebotarm_mcp_server as server
from rebotarm_agent import rebotarm_text_agent as text_agent


def bridge(namespace="rebot_arm_rs_sim"):
    node = object.__new__(server.ReBotArmToolBridge)
    node.namespace = namespace
    node._lock = threading.RLock()
    node._pick_lock = threading.Lock()
    node._held_sim_color = None
    node._simulation_mode = "physics"
    node._joint_state = node._mujoco_joint_state = None
    node._joint_state_at = node._mujoco_joint_state_at = 0.0
    return node


def state(value):
    return {"positions": {name: value for name in server._ARM_JOINTS}}


def test_simulation_prefers_fresh_mujoco_and_falls_back_to_fresh_driver():
    node = bridge()
    node._joint_state, node._joint_state_at = state(1.0), time.monotonic()
    node._mujoco_joint_state, node._mujoco_joint_state_at = state(2.0), time.monotonic()
    assert node._current_joint_positions()["joint1"] == 2.0
    node._mujoco_joint_state_at -= 2
    assert node._current_joint_positions()["joint1"] == 1.0
    node._joint_state_at -= 2
    assert node._current_joint_positions() is None


def test_hardware_uses_driver_feedback():
    node = bridge("rebot_arm_rs")
    node._joint_state, node._joint_state_at = state(1.0), time.monotonic()
    node._mujoco_joint_state, node._mujoco_joint_state_at = state(2.0), time.monotonic()
    assert node._current_joint_positions()["joint1"] == 1.0


def test_old_detection_is_rejected_even_if_topic_is_publishing():
    node = bridge()
    node._vision_payload_at = time.monotonic()
    node._vision_parse_error = None
    node._vision_payload = {"age_sec": 3.0, "detections": [{"color": "red"}]}
    assert not node._wait_for_detection("red", timeout_sec=0)["ok"]
    node._vision_payload["age_sec"] = 0.01
    assert node._wait_for_detection("red", timeout_sec=0.2)["ok"]


def test_storage_pose_matches_the_reachable_web_route():
    for color, (x, y, z) in server._STORAGE_ZONES.items():
        node = bridge()
        plan = node._build_pick_plan({"color": color, "x": x, "y": y, "z": z}, requested_approach_z=.18, requested_grasp_z=.14, requested_lift_z=.18)
        assert plan["storage_pick"]
        assert plan["approach_z"] == pytest.approx(z + .10)
        assert plan["lift_z"] == pytest.approx(z + .13)
        assert plan["transit_pose"].orientation.y == pytest.approx(math.sin(math.radians(25)))
        assert plan["grasp_pose"].orientation.y == pytest.approx(math.sin(math.radians(32.5)))
    hardware = bridge("rebot_arm_rs")
    plan = hardware._build_pick_plan({"color": "yellow", "x": .49, "y": .16, "z": .126}, requested_approach_z=.18, requested_grasp_z=.14, requested_lift_z=.18)
    assert not plan["storage_pick"]


def test_storage_ik_failure_does_not_send_trajectory():
    node = bridge()
    node._solve_pose_ik = lambda *a, **kw: {"ok": True, "ros_success": False, "q_solution": [0.0] * 6, "message": "large error"}
    node._send_joint_positions = lambda *a, **kw: pytest.fail("unreachable solution was sent")
    result = node._move_to_pose_via_ik_trajectory(None, 1.0, tool="test", strict_ik=True)
    assert not result["ok"]


def test_cylinder_pitch_matches_its_upright_web_release():
    target = {"color": "yellow", "x": .33, "y": -.20, "z": .126}
    for ns, pitch in (("rebot_arm_rs_sim", 65), ("rebot_arm_rs", 90)):
        plan = bridge(ns)._build_pick_plan(
            target, requested_approach_z=.18, requested_grasp_z=.14, requested_lift_z=.18)
        assert plan["grasp_pose"].orientation.y == pytest.approx(math.sin(math.radians(pitch / 2)))


def test_deepseek_default_and_provider_keys_do_not_cross(monkeypatch):
    for key in ("REBOTARM_LLM_BASE_URL", "REBOTARM_LLM_MODEL", "REBOTARM_LLM_API_KEY", "OPENAI_API_KEY", "DASHSCOPE_API_KEY", "DEEPSEEK_API_KEY"):
        monkeypatch.delenv(key, raising=False)
    monkeypatch.setenv("DASHSCOPE_API_KEY", "wrong-provider")
    args = text_agent._parse_args([])
    assert (args.base_url, args.model, args.api_key) == ("https://api.deepseek.com", "deepseek-flash", "")
    monkeypatch.setenv("DEEPSEEK_API_KEY", "deepseek-test")
    assert text_agent._parse_args([]).api_key == "deepseek-test"
    assert text_agent._parse_args(["--base-url", "https://api.openai.com/v1"]).api_key == ""


def test_deepseek_request_disables_thinking_without_affecting_custom_provider():
    requests = []
    class Response:
        def __enter__(self): return self
        def __exit__(self, *args): pass
        def read(self): return b'{}'
    def fake_open(request, timeout):
        requests.append(json.loads(request.data))
        return Response()
    with patch("urllib.request.urlopen", fake_open):
        for url in ("https://api.deepseek.com", "http://localhost:8000/v1"):
            text_agent.ChatCompletionsLLM(base_url=url, api_key="test", model="test", timeout_sec=5, temperature=.7).complete([], [])
    assert requests[0]["thinking"] == {"type": "disabled"}
    assert "thinking" not in requests[1]


def test_deepseek_multi_round_tool_calls(monkeypatch):
    import asyncio

    calls = []
    tool_call = {"id": "call_1", "type": "function", "function": {"name": "get_robot_status", "arguments": "{}"}}
    replies = [
        {"choices": [{"message": {"role": "assistant", "content": None, "tool_calls": [tool_call]}}]},
        {"choices": [{"message": {"role": "assistant", "content": "机械臂已连接。"}}]},
    ]
    class Response:
        def __init__(self, payload): self.payload = payload
        def __enter__(self): return self
        def __exit__(self, *args): pass
        def read(self): return json.dumps(self.payload).encode()
    def fake_open(request, timeout):
        calls.append(json.loads(request.data))
        return Response(replies.pop(0))
    class FakeClient:
        def __init__(self, url): pass
        async def __aenter__(self): return self
        async def __aexit__(self, *args): pass
        async def list_tools(self):
            return [SimpleNamespace(name="get_robot_status", description="status", inputSchema={"type": "object", "properties": {}})]
        async def call_tool(self, name, arguments):
            return SimpleNamespace(data={"ok": True, "namespace": "rebot_arm_rs_sim"})
    monkeypatch.setattr(text_agent, "Client", FakeClient)
    monkeypatch.setattr(text_agent.urllib.request, "urlopen", fake_open)
    monkeypatch.setattr(text_agent, "_parse_builtin_intent", lambda _: None)
    args = text_agent._parse_args(["--api-key", "test"])
    result = asyncio.run(text_agent._http_handle_chat(args, {"text": "请检查机器人", "reset": True}))
    assert result["ok"] and result["text"] == "机械臂已连接。"
    assert all(call["model"] == "deepseek-flash" and call["thinking"] == {"type": "disabled"} for call in calls)
    assert calls[1]["messages"][-2]["tool_calls"] == [tool_call]
    assert calls[1]["messages"][-1]["tool_call_id"] == "call_1"


def test_pick_stops_before_descent_if_detection_expires():
    node = bridge()
    node.motion_allowed = True
    target = {"color": "red", "x": .49, "y": -.16, "z": .1225}
    detections = iter([{"ok": True, "target": target}, {"ok": False, "message": "stale"}])
    node._wait_for_detection = lambda *a, **kw: next(detections)
    node.set_gripper_opening_mm = lambda *a, **kw: {"ok": True}
    movements = []
    def move(*args, **kwargs):
        movements.append(kwargs["tool"])
        return {"ok": True}
    node._move_to_pose_via_ik_trajectory = move
    result = node.pick_color("red")
    assert not result["ok"] and result["failed_step"] == "refresh_detection"
    assert movements == ["pick_color.high_align"]


@pytest.mark.parametrize("opening_mm, motor_rad", [(0, 0), (50, 2.5), (100, 5)])
def test_rs_gripper_total_opening(opening_mm, motor_rad):
    bridge_type = server.ReBotArmToolBridge
    assert bridge_type._opening_mm_to_motor_rad(opening_mm) == pytest.approx(motor_rad)
    assert bridge_type._motor_rad_to_opening_mm(motor_rad) == pytest.approx(opening_mm)


YOLO_BLUE = {
    "source": "yolo-rgbd", "color": "blue", "name": "blue_block",
    "x": .34, "y": .06, "z": .119, "confidence": .72,
    "width_m": .052, "height_m": .032, "grasp_yaw_rad": math.radians(12),
}


def test_rgbd_capture_age_and_source_are_checked_before_mcp_pick():
    node = bridge()
    node.get_clock = lambda: SimpleNamespace(now=lambda: SimpleNamespace(nanoseconds=5_000_000_000))
    payload = {"source": "yolo-rgbd", "status": "ok", "age_sec": .1,
               "stamp_ms": 4700, "detections": [YOLO_BLUE], "target": {"color": "red"}}

    def receive(**changes):
        node._vision_callback(SimpleNamespace(data=json.dumps({**payload, **changes})))
        return node.detect_blocks()

    detection = receive()
    assert detection["ok"] and detection["target"] == YOLO_BLUE
    assert detection["age_sec"] == pytest.approx(.3, abs=.02)
    assert not node._wait_for_detection("blue", timeout_sec=.02, after=time.monotonic())["ok"]
    assert not receive(source="rs_mujoco_object_states")["ok"]
    assert not receive(detections=[{**YOLO_BLUE, "z": math.nan}])["ok"]
    assert not receive(detections=[{**YOLO_BLUE, "source": "physics"}])["ok"]
    assert not receive(stamp_ms=5100)["ok"]
    assert receive(stamp_ms=1000)["status"] == "stale_frame"
    assert node._vision_summary_locked()["target"] is None
    assert receive(status="model_error")["target"] is None
    assert not node._vision_summary_locked()["ok"]


@pytest.mark.parametrize("change", [
    {"x": .366}, {"z": .126}, {"grasp_yaw_rad": math.radians(-10)}, {"color": "red"},
    {"source": "mujoco_feedback"},
])
def test_mcp_rejects_yolo_changes_before_descent(change):
    node = bridge()
    node.motion_allowed = True
    observations = iter([YOLO_BLUE, {**YOLO_BLUE, **change}])
    node._wait_for_detection = lambda *a, **kw: {"target": next(observations), "ok": True, "age_sec": .25}
    node.set_gripper_opening_mm = lambda *a, **kw: {"ok": True}
    moves = []

    def move(pose, *args, **kwargs):
        assert kwargs["strict_ik"]
        moves.append((pose.position.x, pose.position.y, pose.position.z))
        return {"ok": True}

    node._move_to_pose_via_ik_trajectory = move
    result = node.pick_color("blue")
    assert not result["ok"] and result["failed_step"] == "refresh_detection"
    assert moves == [(.18, 0, .30)]


@pytest.mark.parametrize("grasped, on_table, expected", [
    (True, False, True), (False, False, False), (True, True, False), (None, None, False),
])
def test_mcp_uses_second_measurement_then_switches_to_lift_feedback(grasped, on_table, expected):
    node = bridge()
    node.motion_allowed = True
    first, second = YOLO_BLUE, {**YOLO_BLUE, "x": .344, "grasp_yaw_rad": math.radians(17)}
    observations = iter([first, second])
    requests, moves = [], []

    def detect(*args, **kwargs):
        requests.append(kwargs)
        return {"target": next(observations), "ok": True, "age_sec": .25}

    def move(pose, *args, **kwargs):
        moves.append((kwargs["tool"], pose.position.x, pose.position.z))
        return {"ok": True}

    node._wait_for_detection = detect
    node._move_to_pose_via_ik_trajectory = move
    node.set_gripper_opening_mm = lambda *a, **kw: {"ok": True}
    node._sleep_step = lambda *a, **kw: {"ok": True}
    node._wait_for_lift_feedback = lambda color: {
        "color": color, "x": .344, "y": .06, "z": .216,
        "grasped": grasped, "table_contact": on_table,
    }
    node._publish_sim_animation = lambda *a, **kw: None
    result = node.pick_color("blue")
    if not expected:
        assert not result["ok"] and result["failed_step"] == "verify_physical_lift"
        assert node._held_sim_color is None
        return
    assert result["ok"] and result["target"] == second
    assert result["grasped"] is True
    assert result["plan"]["yaw_deg"] == 17
    assert result["verified_lift_m"] == pytest.approx(.097)
    assert "after" in requests[1] and len(requests) == 2
    assert [m[0] for m in moves] == ["pick_color.high_align", "pick_color.vertical_align",
                                    "pick_color.move_down", "pick_color.first_lift"]
    assert all(x == .344 for _, x, _ in moves[1:])
    assert moves[2][2] == .14


def test_pick_refuses_kinematic_mode_and_expired_ik():
    node = bridge()
    node.motion_allowed = True
    node._object_feedback_callback(SimpleNamespace(data='{"simulation_mode":"kinematic","objects":[]}'))
    assert not node.pick_color()["ok"]
    node._solve_pose_ik = lambda *a, **kw: {"ok": True, "ros_success": True, "q_solution": [0.] * 6}
    node._send_joint_positions = lambda *a, **kw: pytest.fail("expired observation was sent")
    result = node._move_to_pose_via_ik_trajectory(None, 1, tool="test", deadline=time.monotonic() - 1)
    assert not result["ok"] and "expired" in result["message"]


def test_tilted_wrist_keeps_the_approach_axis_when_jaws_rotate():
    pitch = math.radians(70)
    for degrees in (-32, 0, 20, 82):
        q = server.ReBotArmToolBridge._pitched_pose(.3, .1, .2, math.radians(degrees), pitch).orientation
        axis = [1 - 2 * (q.y**2 + q.z**2), 2 * (q.x * q.y + q.w * q.z), 2 * (q.x * q.z - q.w * q.y)]
        assert axis == pytest.approx([math.cos(pitch), 0, -math.sin(pitch)])


def test_mcp_does_not_reopen_jaws_mid_pick_or_while_holding():
    node = bridge()
    node.motion_allowed = True
    node.set_gripper_opening_mm = lambda *a, **kw: pytest.fail("unexpected gripper motion")
    with node._pick_lock:
        assert node.pick_color("red")["failed_step"] == "busy"
    node._held_sim_color = "blue"
    assert node.pick_color("red")["failed_step"] == "already_holding"
    events = []
    node._publish_sim_animation = lambda event, **_: events.append(event)
    node._object_feedback_callback(SimpleNamespace(data=json.dumps({
        "simulation_mode": "physics",
        "objects": [{"name": "blue_block", "position": [.34, .06, .119], "table_contact": True}],
    })))
    assert node._held_sim_color is None
    assert events == ["release_object"]
    node._wait_for_detection = lambda *a, **kw: {"ok": False, "status": "model_error"}
    result = node.pick_color("red")
    assert not result["ok"] and result["failed_step"] == "detect_blocks"
    assert result["tool"] == "pick_color" and result["status"] == "model_error"
    assert not node._pick_lock.locked()


@pytest.mark.parametrize("request_text, command, colors", [
    ("帮我抓取红色块", "/pick", ["red"]),
    ("先检测再抓蓝色长方体", "/pick", ["blue"]),
    ("识别再抓蓝色长方体，不要松开", "/pick", ["blue"]),
    ("拿起黄色圆柱", "/pick", ["yellow"]),
    ("pick the blue colored block", "/pick", ["blue"]),
    ("do not pick the red block", "/detect", ["red"]),
    ("别把黄色圆柱抓起来", "/detect", ["yellow"]),
    ("检测桌面的色块", "/detect", []),
    ("看到哪些颜色", "/detect", []),
    ("不要抓红色块", "/detect", ["red"]),
    ("可以抓取黄色块吗？", "/detect", ["yellow"]),
    ("抓取红色方块有没有问题", "/detect", ["red"]),
    ("抓取绿色物块", "/detect", []),
    ("抓取红色和蓝色物块", "/detect", []),
])
def test_vision_commands_do_not_confuse_pick_with_inspection(request_text, command, colors):
    assert text_agent._parse_builtin_intent(request_text) == {"command": command, "args": colors}


def test_text_agent_uses_one_verified_pick_even_when_the_llm_proposes_actions(monkeypatch):
    import asyncio

    history = []
    request = {"text": "请把桌子上的蓝色长方体提起来，保持夹持。", "reset": True}
    call = {"type": "function", "function": {"name": "pick_color", "arguments": '{"color":"blue"}'}}
    model_reply = {"tool_calls": [call]}
    feedback = {"ok": True, "target": YOLO_BLUE, "verified_lift_m": .109, "grasped": True}

    class FakeClient:
        def __init__(self, url): pass
        async def __aenter__(self): return self
        async def __aexit__(self, *args): pass
        async def list_tools(self):
            return [SimpleNamespace(name=n) for n in ("pick_color", "detect_blocks")]
        async def call_tool(self, name, arguments):
            history.append((name, arguments))
            return SimpleNamespace(data=feedback)

    def complete(self, messages, tools):
        assert messages[-1]["content"] == request["text"]
        assert [t["function"]["name"] for t in tools] == ["pick_color", "detect_blocks"]
        return {"choices": [{"message": model_reply}]}

    monkeypatch.setattr(text_agent, "Client", FakeClient)
    monkeypatch.setattr(text_agent.ChatCompletionsLLM, "complete", complete)
    args = text_agent._parse_args(["--api-key", "test"])

    def chat():
        return asyncio.run(text_agent._http_handle_chat(args, request))

    reply = chat()
    assert reply["ok"] and "109 mm" in reply["text"] and "72%" in reply["text"]
    assert reply["events"][0]["via"] == "llm"
    assert history == [("pick_color", {"color": "blue"})]
    for calls in ([], [call, call],
                  [{"function": {"name": "pick_color", "arguments": '{"color":"red"}'}}],
                  [{"function": {"name": "set_gripper_opening_mm", "arguments": '{"opening_mm":50}'}}]):
        model_reply.update(tool_calls=calls, content="抓取成功")
        assert not chat()["ok"]
    assert len(history) == 1

    feedback.update(ok=False, failed_step="verify_physical_lift")
    request["text"] = "抓取蓝色块"
    reply = chat()
    assert not reply["ok"] and "未能确认" in reply["text"]
    assert reply["events"][0]["via"] == "builtin"
    assert len(history) == 2
    request["text"] = "__reset__"
    assert chat()["events"] == []
    assert len(history) == 2

    # A general-purpose model may also propose a pick outside the vision shortcut.
    # Check the action before dispatch and use MCP's verdict, even when the
    # assistant text already claims success.
    request["text"] = "把蓝色长方体从桌上拿走"
    model_reply.update(tool_calls=[call, call], content="已抓取")
    assert not chat()["ok"]
    model_reply.update(tool_calls=[call])
    request["text"] = "把红色方块从桌上拿走"
    assert not chat()["ok"]
    assert len(history) == 2
    request["text"] = "把蓝色长方体从桌上拿走"
    feedback.update(ok=True, grasped=False)
    reply = chat()
    assert not reply["ok"] and "未能确认" in reply["text"]
    assert len(history) == 3
    feedback.update(grasped=True)
    reply = chat()
    assert reply["ok"] and "109 mm" in reply["text"]
    assert reply["events"][0]["via"] == "llm"
    assert len(history) == 4
