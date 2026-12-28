"""Storage must ground the requested colour in fresh vision and verify the final pose."""
import asyncio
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


@pytest.mark.parametrize("text, color", [
    (REQUEST, "red"), ("请把桌面上的蓝色长方体放入对应的收纳区。", "blue"),
    ("抓取黄色圆柱并收纳", "yellow"), ("收纳红色方块", "red"), ("把蓝色的收起来吧", "blue"),
    ("/store yellow", "yellow"), ("put the red block away", "red"), ("store the blue block", "blue"),
])
def test_explicit_store_request(text, color):
    assert agent._parse_builtin_intent(text) == {"command": "/store", "args": [color]}


@pytest.mark.parametrize("text", [
    "不要收纳红色物块", "会收纳红色的物体吗", "红色收纳区在哪", "如何收纳红色方块",
    "解释一下收纳红色方块的步骤", "帮我把红色和蓝色方块收纳起来", "收纳红色和绿色物块",
    "把它收起来", "黄色圆柱已入仓", "把红色方块放到蓝色收纳区", "收纳蓝色物块，不要松开",
    "do not store the red block", "could you put the yellow cylinder away?", "/store auto",
])
def test_ambiguous_or_non_command_never_moves(text):
    assert agent._parse_builtin_intent(text)["command"] == "/detect"


def test_picking_from_a_bin_does_not_mean_storing_and_model_cannot_add_release():
    assert agent._parse_builtin_intent("抓取收纳区里的红色方块") == {"command": "/pick", "args": ["red"]}
    unsolicited = {"function": {"name": "store_color", "arguments": '{"color":"red"}'}}
    assert agent._pick_call_error("你不知道吗", [unsolicited])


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
    result = arm.store_color("red")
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
