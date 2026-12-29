"""Storage must ground the requested colour in fresh vision and verify the final pose."""
import asyncio
from io import BytesIO
import json
import threading
import time
from types import SimpleNamespace
from unittest.mock import AsyncMock, MagicMock, Mock, call

import pytest

from rebotarm_agent import rebotarm_mcp_server as server
from rebotarm_agent import rebotarm_text_agent as agent
from rebotarm_agent import sim_storage as storage


RED = {"source": "yolo-rgbd", "color": "red", "x": .241, "y": -.299, "z": .1225}
STORED = {**RED, "x": .495, "y": -.16}
REQUEST = "帮我把红色的物体收纳起来"
ALL_REQUEST = "帮我把桌子上的物块都收纳起来"


@pytest.mark.parametrize("text, color", [
    (REQUEST, "red"), ("请把桌面上的蓝色长方体放入对应的收纳区。", "blue"),
    ("抓取黄色圆柱并收纳", "yellow"), ("收纳红色方块", "red"), ("把蓝色的收起来吧", "blue"),
    ("把蓝色长方体抓起来放到蓝色框里", "blue"), ("请把黄色圆柱抓起来，然后放入黄色框内。", "yellow"),
    ("把红色方块拿起来，放进红色收纳框里", "red"), ("pick up the blue block and put it in the blue bin", "blue"),
    ("/store yellow", "yellow"), ("put the red block away", "red"), ("store the blue block", "blue"),
])
def test_explicit_store_request(text, color):
    assert agent._parse_builtin_intent(text) == {"command": "/store", "args": [color]}


@pytest.mark.parametrize("text, args", [
    ("放到收纳仓里面", []), ("把它放到同色框里", []), ("放到红框里", ["red"]),
    ("把夹爪里的蓝色物体放进收纳筐里", ["blue"]), ("put it in the bin", []),
    ("是蓝色物体放到收纳框里面 你现在已经夹取了", ["blue"]),
])
def test_only_the_object_in_the_gripper_can_be_placed(text, args):
    assert agent._parse_builtin_intent(text) == {"command": "/store_held", "args": args}
    assert agent._vision_tool_request("/store_held", ["/store_held", *args]) == (
        "store_color", {"color": args[0] if args else "auto", "held_only": True})


@pytest.mark.parametrize("text", [
    "不要收纳红色物块", "会收纳红色的物体吗", "红色收纳区在哪", "如何收纳红色方块",
    "解释一下收纳红色方块的步骤", "帮我把红色和蓝色方块收纳起来", "收纳红色和绿色物块",
    "把它收起来", "黄色圆柱已入仓", "把红色方块放到蓝色收纳区", "收纳蓝色物块，不要松开",
    "把蓝色长方体抓起来放到红色框里", "把蓝色方块放到绿色框里", "别放到收纳仓里面", "可以放到蓝色框里吗？",
    "放到蓝色框里但不要松爪", "pick up the blue block and put it in the red bin",
    "do not store the red block", "could you put the yellow cylinder away?", "/store auto",
    "不要把桌子上的物块都收纳起来", "帮我把桌面上的物块都收纳起来好吗？",
    "解释一下全部收纳的流程", "把红色的物块都收起来", "把红色和蓝色全部收纳",
    "把桌子上的物块收起来", "全部收纳，先不要松爪", "全部收纳然后打开夹爪", "store all green blocks",
])
def test_ambiguous_or_non_command_never_moves(text):
    assert agent._parse_builtin_intent(text)["command"] == "/detect"


def test_picking_from_a_bin_does_not_mean_storing_and_model_cannot_add_release():
    assert agent._parse_builtin_intent("抓取收纳区里的红色方块") == {"command": "/pick", "args": ["red"]}
    unsolicited = {"function": {"name": "store_color", "arguments": '{"color":"red"}'}}
    assert agent._pick_call_error("你不知道吗", [unsolicited])
    assert agent._pick_call_error("整理一下", [{"function": {"name": "store_all", "arguments": "{}"}}])


@pytest.mark.parametrize("text", [
    ALL_REQUEST, "请把桌上的所有物块收好！", "麻烦帮我将桌面上的物体全部收纳起来吧", "全部收纳",
    "把桌上的积木逐个抓取并收纳", "先识别桌上的物块，然后一个一个抓取收纳", "收纳所有色块",
    "/store all", "/store_all --json", "store all the blocks on the table", "put all objects away",
])
def test_only_explicit_all_requests_authorize_batch(text):
    assert agent._parse_builtin_intent(text) == {"command": "/store_all", "args": []}
    assert "store_all" in agent.MOTION_TOOLS
    assert agent._vision_tool_request("/store_all", ["/store_all"]) == ("store_all", {})


def test_web_chat_uses_one_store_call_and_remembers_observations_locally(monkeypatch):
    profiles = agent._profiles(agent._parse_args(["--provider", "local"]), ("http://localhost:1/v1", "test"))
    client = MagicMock()
    client.__aenter__.return_value = client
    result = {"ok": True, "tool": "store_color", "color": "red", "target": RED, "final_target": STORED,
              "verified_lift_m": .113, "verified_placement": True, "grasped": False, "table_contact": True,
              "placement_error_m": .005, "already_stored": False}
    client.call_tool = AsyncMock(side_effect=[
        SimpleNamespace(data={"ok": True, "detections": [RED]}), SimpleNamespace(data=result),
        SimpleNamespace(data={**result, "already_stored": True, "verified_lift_m": None}),
    ])
    monkeypatch.setattr(agent, "Client", lambda url: client)
    monkeypatch.setattr(agent.ChatCompletionsLLM, "complete", lambda *a, **k: pytest.fail("unexpected model call"))

    def chat(text):
        return asyncio.run(agent._http_handle_chat(profiles["local"], {"text": text}, profiles))

    assert chat("检测桌面")["ok"]
    reply = chat(REQUEST)
    assert reply["ok"] and "红色收纳区" in reply["text"] and "5.0 mm" in reply["text"]
    assert reply["timing"]["model_calls"] == 0 and reply["events"][0]["via"] == "builtin"
    assert client.call_tool.call_args_list == [
        call("detect_blocks", {"preferred_color": "auto"}), call("store_color", {"color": "red"})]
    messages = profiles["local"].messages + [{"role": "user", "content": "你不知道吗"}]
    context, tools = agent._local_chat_request(messages, [])
    assert not tools and any("0.241" in m["content"] for m in context)
    assert context[-2]["content"] == reply["text"]
    assert "未重复抓取" in chat(REQUEST)["text"]


@pytest.mark.parametrize("change", [
    {"grasped": True}, {"table_contact": False}, {"verified_lift_m": .015}, {"verified_placement": False},
    {"placement_error_m": float("nan")}, {"placement_error_m": .025}, {"final_target": RED},
    {"final_target": {**STORED, "color": "blue"}}, {"final_target": {**STORED, "source": "mujoco_feedback"}},
])
def test_no_false_success_for_invalid_mcp_result(change):
    result = {"ok": True, "color": "red", "target": RED, "final_target": STORED, "verified_lift_m": .11,
              "verified_placement": True, "grasped": False, "table_contact": True, "placement_error_m": .005,
              **change}
    mcp = SimpleNamespace(call_tool=AsyncMock(return_value=SimpleNamespace(data=result)))
    reply = asyncio.run(agent._call_mcp_tool(mcp, "store_color", {"color": "red"}))
    assert not reply["ok"] and reply["failed_step"] == "verify_placement"
    assert "已将" not in agent._summarize_store_color(reply)


@pytest.fixture
def arm(monkeypatch):
    node = object.__new__(server.ReBotArmToolBridge)
    node.namespace = "rebot_arm_rs_sim"
    node.motion_allowed = True
    node._lock, node._pick_lock = threading.RLock(), threading.Lock()
    node._held_sim_color = node._held_sim_pick = None
    node._arm_status = dict(enabled=True, mode="fake_rs_pos_vel", control_loop_active=True, state_machine="IDLE")
    node._mujoco_joint_state = {"positions": {"gripper_joint1": .05, "gripper_joint2": .05}}
    node._object_feedback_callback(SimpleNamespace(data=json.dumps({
        "simulation_mode": "physics", "grasp_tcp": [.18, 0., .3],
        "objects": [{"name": "red_cube", "position": [.241, -.299, .1225], "grasped": False,
                     "table_contact": True, "linear_speed_mps": 0.}],
    })))
    node._wait_for_detection = Mock(return_value={"ok": True, "count": 1, "target": RED})
    node._pick_color_once = Mock(side_effect=AssertionError("unexpected pick"))
    node._move_to_pose_via_ik_trajectory = Mock(side_effect=AssertionError("unexpected move"))
    node.set_gripper_opening_mm = Mock(side_effect=AssertionError("unexpected gripper command"))
    now = time.monotonic()

    def tick(duration):
        nonlocal now
        now += duration
        node._object_feedback_at = node._mujoco_joint_state_at = node._arm_status_at = now

    tick(0)
    monkeypatch.setattr(storage, "time", SimpleNamespace(monotonic=lambda: now, sleep=tick))
    return node


def test_simulation_only_and_no_reentry(arm):
    arm.motion_allowed = False
    assert arm.store_color("red")["blocked"]
    arm.motion_allowed = True
    arm.namespace = "rebot_arm_rs"
    assert arm.store_color("red")["failed_step"] == "request"
    arm.namespace = "rebot_arm_rs_sim"
    assert arm.store_color("auto")["failed_step"] == "request"
    with arm._pick_lock:
        assert arm.store_color("red")["failed_step"] == "busy"
    arm._simulation_mode = "kinematic"
    assert arm.store_color("red")["failed_step"] == "physics_mode"
    arm._simulation_mode = "physics"
    arm._arm_status["mode"] = "real"
    assert arm.store_color("red")["failed_step"] == "driver"
    arm._arm_status["mode"] = "fake_rs_pos_vel"
    arm._object_feedback_at -= 1
    assert arm.store_color("red")["failed_step"] == "feedback"
    arm._wait_for_detection.assert_not_called()
    assert not arm._pick_lock.locked()


def test_no_fallback_pick_if_hold_disappears_before_the_lock(arm):
    result = arm.store_color("red", held_only=True)
    assert not result["ok"] and result["failed_step"] == "not_holding"
    arm._wait_for_detection.assert_not_called()
    arm._pick_color_once.assert_not_called()
    arm._move_to_pose_via_ik_trajectory.assert_not_called()
    arm.set_gripper_opening_mm.assert_not_called()
    assert not arm._pick_lock.locked()


def test_skip_only_if_fresh_unique_detection_and_stable_table_contact(arm):
    arm._wait_for_detection.return_value = {"ok": True, "count": 2, "target": RED}
    assert arm.store_color("red")["failed_step"] == "detect_blocks"
    arm._wait_for_detection.return_value = {"ok": True, "count": 1, "target": STORED}
    assert arm.store_color("red")["failed_step"] == "verify_placement"
    arm._object_feedback["red_cube"]["position"] = [.495, -.16, .1225]
    result = arm.store_color("red")
    assert result["ok"] and result["already_stored"] and not result["steps"]
    assert storage.verified_placement(result, "red")
    assert all(c.kwargs["after"] > 0 for c in arm._wait_for_detection.call_args_list)


@pytest.mark.parametrize("scenario", ["resume", "lost", "unsupported", "unconfirmed", "other_color"])
def test_only_release_when_supported_then_recheck_from_observation_pose(arm, scenario):
    obj = arm._object_feedback["red_cube"]
    obj.update(grasped=True, table_contact=False, position=[.241, -.299, .235])
    arm._grasp_tcp = (.241, -.299, .25)
    arm._held_sim_color = "blue" if scenario == "other_color" else "red"
    arm._held_sim_pick = {"target": RED, "verified_lift_m": .1125, "plan": {"storage_pick": False}}
    arm._wait_for_detection.return_value = {"ok": scenario != "unconfirmed", "count": 1, "target": STORED}

    def move(pose, duration, *, tool, strict_ik):
        assert strict_ik
        p = pose.position
        arm._grasp_tcp = (p.x, p.y, p.z)
        if tool.endswith("transfer"):
            obj.update(position=[p.x, p.y, p.z - .015], grasped=scenario != "lost")
        if tool.endswith("lower"):
            obj.update(position=[p.x, p.y, .1225], table_contact=scenario != "unsupported")
        return {"ok": True}

    def opening(mm, **_):
        assert obj["table_contact"]
        arm._mujoco_joint_state["positions"] = dict(gripper_joint1=mm/2000, gripper_joint2=mm/2000)
        obj["grasped"] = False
        return {"ok": True}

    arm._mujoco_joint_state["positions"] = dict(gripper_joint1=.022, gripper_joint2=.022)
    arm._move_to_pose_via_ik_trajectory.side_effect = move
    arm.set_gripper_opening_mm.side_effect = opening
    result = arm.store_color("red", held_only=True)
    if scenario in ("lost", "unsupported", "other_color"):
        assert not result["ok"]
        assert result["failed_step"] == {"lost": "transfer", "unsupported": "support",
                                         "other_color": "already_holding"}[scenario]
        arm.set_gripper_opening_mm.assert_not_called()
        return
    assert [c.args[0] for c in arm.set_gripper_opening_mm.call_args_list] == [48., 52., 56., 100.]
    assert result["steps"] == ["resume_hold", "transfer", "lower", "release", "clear", "retreat", "observe"]
    if scenario == "unconfirmed":
        assert not result["ok"] and result["failed_step"] == "verify_placement"
    else:
        assert result["ok"] and storage.verified_placement(result, "red")


def _in_bin(color):
    x, y, z = storage.STORAGE_ZONES[color]
    return dict(source="yolo-rgbd", color=color, x=x, y=y, z=z, confidence=.65)


def _frame(*targets):
    return {"ok": True, "source": "yolo-rgbd", "count": len(targets), "detections": list(targets)}


def _placed(color, skipped=False):
    target = _in_bin(color)
    return dict(ok=True, color=color, target=target, final_target=target, already_stored=skipped,
                verified_lift_m=None if skipped else .112, verified_placement=True, placement_error_m=.001,
                table_contact=True, grasped=False)


def _holding_client(*, legacy=False, steps=None, **status_changes):
    client = MagicMock()
    client.__aenter__.return_value = client
    fields = {"color": {"type": "string"}}
    if not legacy:
        fields["held_only"] = {"type": "boolean"}
    tool = SimpleNamespace(name="store_color", inputSchema={"type": "object", "properties": fields})
    client.list_tools = AsyncMock(return_value=[tool])
    status = dict(ok=True, motion_mode="allow", namespace="rebot_arm_rs_sim", joint_state_source="mujoco",
                  vision={"held_color": "blue"})
    status.update(status_changes)
    result = dict(_placed("blue"), steps=steps if steps is not None else ["resume_hold", "transfer", "release", "observe"])
    client.call_tool = AsyncMock(side_effect=[SimpleNamespace(data=status), SimpleNamespace(data=result)])
    return client


@pytest.mark.parametrize("legacy", [False, True])
def test_follow_up_after_web_chat_reset_uses_live_hold_without_redetection(monkeypatch, legacy):
    client = _holding_client(legacy=legacy)
    monkeypatch.setattr(agent, "Client", lambda url: client)
    monkeypatch.setattr(agent.ChatCompletionsLLM, "complete", lambda *a, **k: pytest.fail("unexpected model call"))
    profiles = agent._profiles(agent._parse_args(["--provider", "local"]), ("http://localhost:1/v1", "test"))
    payload = {"text": "放到收纳仓里面", "reset": True}
    reply = asyncio.run(agent._http_handle_chat(profiles["local"], payload, profiles))
    assert reply["ok"] and "已将蓝色长方体放入蓝色收纳区" in reply["text"]
    assert reply["timing"]["model_calls"] == 0 and reply["events"][0]["via"] == "builtin"
    arguments = {"color": "blue"} if legacy else {"color": "blue", "held_only": True}
    assert client.call_tool.call_args_list == [call("get_robot_status", {}), call("store_color", arguments)]


@pytest.mark.parametrize("change", [
    {"vision": {}}, {"vision": {"held_color": "red"}}, {"motion_mode": "read_only"},
    {"namespace": "rebot_arm_rs"}, {"joint_state_source": "driver"}, {"ok": False},
])
def test_unconfirmed_or_wrong_hold_never_dispatches_motion(change):
    client = _holding_client(**change)
    reply = asyncio.run(agent._call_mcp_tool(client, "store_color", {"color": "blue", "held_only": True}))
    assert not reply["ok"] and reply["failed_step"] == "check_hold"
    client.call_tool.assert_awaited_once_with("get_robot_status", {})


@pytest.mark.parametrize("steps", [[], ["pick", "transfer", "release", "observe"]])
def test_follow_up_requires_verified_resume(steps):
    client = _holding_client(steps=steps)
    reply = asyncio.run(agent._call_mcp_tool(client, "store_color", {"color": "auto", "held_only": True}))
    assert not reply["ok"] and reply["failed_step"] == "verify_placement"


@pytest.fixture
def table(arm):
    for color, name in storage.SIM_OBJECTS.items():
        arm._object_feedback[name] = dict(arm._object_feedback["red_cube"], name=name,
                                         position=list(storage.STORAGE_ZONES[color]))
    return arm


def test_batch_uses_new_frames_between_picks_and_keeps_one_lock(table, monkeypatch):
    red, blue, yellow = map(_in_bin, ("red", "blue", "yellow"))
    # A block already in its bin is checked first. Confidence/order changes between scans.
    frames = iter([
        _frame(dict(red, x=.24, confidence=.91), blue, dict(yellow, x=.33)),
        _frame(blue, dict(yellow, x=.33, confidence=.95), dict(red, x=.24)),
        _frame(yellow, blue, dict(red, x=.23)), _frame(blue, red, yellow)])
    progress, order = [], []

    def scan(color, *, after, timeout_sec):
        assert color == "auto" and after > 0
        return next(frames)

    def store(job):
        assert job.arm._pick_lock.locked()
        assert job.arm.pick_color("blue")["failed_step"] == "busy"
        assert job.arm.store_all()["failed_step"] == "busy"
        assert job.arm._motion_blocked("move_to_pose")["failed_step"] == "busy"
        order.append(job.color)
        return _placed(job.color, skipped=job.color == "blue")

    table._wait_for_detection.side_effect = scan
    monkeypatch.setattr(storage.StorageJob, "run", store)
    result = table.store_all(lambda n, total, message: progress.append((n, total, message)))
    assert result["ok"] and storage.verified_batch(result)
    assert order == ["blue", "yellow", "red"]
    assert {n for n, total, _ in progress if total == 3} == {0, 1, 2, 3}
    assert "蓝色长方体原本已在位" in agent._summarize_store_all(result)
    assert not table._pick_lock.locked()


def test_batch_already_stored_verifies_every_target_without_sending_motion(table):
    targets = [_in_bin(c) for c in storage.SIM_OBJECTS]

    def scan(color, *, after, timeout_sec):
        if color == "auto":
            return _frame(*targets)
        return {"ok": True, "count": 1, "target": _in_bin(color)}

    table._wait_for_detection.side_effect = scan
    result = table.store_all()
    assert result["ok"] and all(i["already_stored"] and not i["steps"] for i in result["results"])
    assert "未重复抓取" in agent._summarize_store_all(result)
    table._pick_color_once.assert_not_called()


def test_batch_frees_an_occupied_bin_first_and_stops_if_bins_are_swapped(table):
    red, blue = _in_bin("red"), _in_bin("blue")
    wrong_bin = dict(blue, y=red["y"], confidence=.5)
    table._wait_for_detection.return_value = _frame(dict(RED, confidence=.95), wrong_bin)
    batch = storage.BatchStorage(table)
    batch.expected = batch.inventory()
    assert batch.scan(batch.expected)["color"] == "blue"
    table._wait_for_detection.return_value = _frame(dict(red, y=blue["y"]), wrong_bin)
    assert table.store_all()["failed_step"] == "occupied_bin"
    table._pick_color_once.assert_not_called()


def test_batch_refuses_wrong_namespace_busy_held_and_stale_input(table):
    table.namespace = "rebot_arm_rs"
    assert table.store_all()["failed_step"] == "request"
    table.namespace = "rebot_arm_rs_sim"
    table.motion_allowed = False
    assert table.store_all()["blocked"]
    table.motion_allowed = True
    table._simulation_mode = "kinematic"
    assert table.store_all()["failed_step"] == "physics_mode"
    table._simulation_mode = "physics"
    table._held_sim_color = "blue"
    assert table.store_all()["failed_step"] == "already_holding"
    table._held_sim_color = None
    table._object_feedback["yellow_cylinder"]["grasped"] = True
    assert table.store_all()["failed_step"] == "already_holding"
    table._object_feedback["yellow_cylinder"]["grasped"] = False
    table._object_feedback_at -= 1.
    assert table.store_all()["failed_step"] == "feedback"
    table._wait_for_detection.assert_not_called()
    assert not table._pick_lock.locked()


@pytest.mark.parametrize("frame", [
    {"ok": False, "status": "stale_frame"}, _frame(), _frame(RED, RED),
    _frame(dict(RED, source="mujoco_feedback")), _frame(dict(RED, color="green")),
])
def test_batch_never_uses_missing_ambiguous_or_non_visual_targets(table, frame):
    table._wait_for_detection.return_value = frame
    result = table.store_all()
    assert not result["ok"] and result["failed_step"] == "detect_blocks"
    assert not result["results"] and not table._pick_lock.locked()
    table._pick_color_once.assert_not_called()


@pytest.mark.parametrize("cause", ["occluded", "failed_lift", "drift", "lost_view"])
def test_batch_stops_at_first_failure_and_cannot_claim_complete(table, monkeypatch, cause):
    targets = [_in_bin(c) for c in storage.SIM_OBJECTS]
    order = []

    def scan(*a, **kw):
        if cause == "occluded":
            return _frame(targets[0])
        if len(order) == 3:
            if cause == "drift":
                table._object_feedback["red_cube"]["position"][0] -= .05
            if cause == "lost_view":
                return _frame(*targets[:2])
        return _frame(*targets)

    def store(job):
        order.append(job.color)
        if cause == "failed_lift" and job.color == "blue":
            return dict(ok=False, color="blue", phase="pick", failed_step="verify_physical_lift")
        return _placed(job.color)

    table._wait_for_detection.side_effect = scan
    monkeypatch.setattr(storage.StorageJob, "run", store)
    result = table.store_all()
    assert not result["ok"] and not storage.verified_batch(result)
    assert not table._pick_lock.locked()
    summary = agent._summarize_store_all(result)
    assert "红色方块" in summary and "均已复核" not in summary
    if cause == "occluded":
        assert order == ["red"] and result["failed_step"] == "detect_blocks"
    elif cause == "failed_lift":
        assert order == ["red", "blue"] and result["failed_color"] == "blue"
        assert "蓝色长方体" in summary and "抬升" in summary
    else:
        assert result["failed_step"] == "verify_all"


def test_chat_routes_batch_once_without_model_and_rejects_an_incomplete_report(monkeypatch):
    profiles = agent._profiles(agent._parse_args(["--provider", "local"]), ("http://localhost:1/v1", "test"))
    client = MagicMock()
    client.__aenter__.return_value = client
    result = dict(ok=True, expected=["red", "blue"], results=[_placed("red"), _placed("blue")],
                  verified_all=True, final_detections=[_in_bin("red"), _in_bin("blue")])
    updates = AsyncMock()

    async def invoke(name, args, *, progress_handler):
        assert name == "store_all" and args == {}
        await progress_handler(1, 2, "正在抓取蓝色长方体。")
        return SimpleNamespace(data=result)

    client.call_tool = AsyncMock(side_effect=invoke)
    monkeypatch.setattr(agent, "Client", lambda url: client)
    monkeypatch.setattr(agent.ChatCompletionsLLM, "complete", lambda *a, **k: pytest.fail("unexpected inference"))

    def chat():
        return asyncio.run(agent._http_handle_chat(profiles["local"], {"text": ALL_REQUEST}, profiles, progress=updates))

    reply = chat()
    assert reply["ok"] and reply["timing"]["model_calls"] == 0
    assert client.call_tool.await_count == 1 and reply["events"][0]["via"] == "builtin"
    updates.assert_awaited_once_with(1, 2, "正在抓取蓝色长方体。")
    result["final_detections"] = [_in_bin("red"), _in_bin("red")]
    assert not chat()["ok"]
    result["final_detections"][1] = _in_bin("blue")
    result["results"][1]["grasped"] = True
    assert not chat()["ok"]


@pytest.mark.parametrize("opt_in, sends_progress", [(False, True), (True, False), (True, True)])
def test_chat_http_stream_is_opt_in_and_includes_a_final_result(monkeypatch, opt_in, sends_progress):
    response = {"ok": True, "text": "已完成复核。"}

    async def chat(args, payload, profiles, *, progress):
        if progress and sends_progress:
            await progress(1, 3, "放置中")
        return response

    monkeypatch.setattr(agent, "_http_handle_chat", chat)
    handler = object.__new__(agent._ChatHTTPHandler)
    handler.headers = {"Accept": "application/x-ndjson" if opt_in else "application/json"}
    handler.wfile = BytesIO()
    handler.send_response, handler.send_header, handler.end_headers = Mock(), Mock(), Mock()
    handler._serve_chat({"text": ALL_REQUEST})
    lines = [json.loads(line) for line in handler.wfile.getvalue().splitlines()]
    if opt_in and sends_progress:
        assert lines == [{"type": "progress", "done": 1, "total": 3, "message": "放置中"},
                         {"type": "result", "data": response}]
    else:
        assert lines == [response]
    handler.send_response.assert_called_once_with(200)
