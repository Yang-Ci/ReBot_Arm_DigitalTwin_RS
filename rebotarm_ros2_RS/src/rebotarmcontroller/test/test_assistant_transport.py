"""Exercise the web wire format with in-process rosbridge, no WebSocket or motors."""
import json
from queue import Queue
import threading
from types import SimpleNamespace
import uuid

import numpy as np
import pytest
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.context import Context
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node

from rebotarmcontroller.assistant_motion import AssistantMotion
from rebotarmcontroller.leader_policy import JOINT_NAMES


def test_supervised_rosbridge_action(monkeypatch):
    protocol = pytest.importorskip("rosbridge_library.rosbridge_protocol")
    monkeypatch.delenv("ROS_LOCALHOST_ONLY", raising=False)
    monkeypatch.setenv("ROS_AUTOMATIC_DISCOVERY_RANGE", "OFF")
    monkeypatch.delenv("ROS_STATIC_PEERS", raising=False)
    context = Context()
    context.init(args=[], domain_id=186)
    namespace = "offline_test_" + uuid.uuid4().hex
    path = "/" + namespace + "/assistant/"
    action = path + "follow_joint_trajectory"
    heartbeat = path + "heartbeat"
    node = Node(namespace, context=context)
    node.reentrant_group = ReentrantCallbackGroup()
    node.publish_arm_status = lambda **kwargs: None
    writes, finishes = [], []

    def step(axes, q, v):
        writes.append(q.copy())
        return q, v

    fake = SimpleNamespace(
        joint_names=JOINT_NAMES, enabled=True, teleop_owned=False, state_machine="IDLE",
        has_gripper=True, gripper_close_position=0., gripper_open_position=5.,
        teleop_limits=[(-2., 2.)]*6, assistant_step=step, assistant_begin=lambda *args: None,
        assistant_finish=lambda axes, success: finishes.append(success),
    )
    controller = AssistantMotion(node, fake, namespace)
    bridge = protocol.RosbridgeProtocol(namespace, node, {"send_action_goals_in_new_thread": True})
    packets = Queue()
    bridge.outgoing = lambda msg, *args: packets.put(json.loads(msg))

    def send(**msg):
        bridge.incoming(json.dumps(msg))

    executor = MultiThreadedExecutor(num_threads=4, context=context)
    executor.add_node(node)
    worker = threading.Thread(target=executor.spin, daemon=True)
    worker.start()
    try:
        send(op="advertise", topic=heartbeat, type="std_msgs/msg/String")
        for mode in ("complete", "disconnect", "cancel"):
            writes.clear()
            points = [
                {"positions": [q], "velocities": [0.], "accelerations": [], "effort": [],
                 "time_from_start": {"sec": i, "nanosec": 0}}
                for i, q in enumerate([2., 2.3])
            ]
            send(op="send_action_goal", id=mode, action=action, feedback=True,
                 action_type="control_msgs/action/FollowJointTrajectory",
                 args={"trajectory": {"joint_names": ["gripper"], "points": points}})
            pulses = 0
            while True:
                packet = packets.get(timeout=5)
                assert packet.get("id") == mode, packet
                if packet["op"] == "action_result":
                    break
                assert packet["op"] == "action_feedback"
                token = packet["values"]["header"]["frame_id"]
                assert len(token) == 24
                if pulses == 0:
                    assert not writes
                if mode == "complete" or pulses == 0:
                    send(op="publish", topic=heartbeat, msg={"data": token})
                elif mode == "cancel" and pulses == 1:
                    send(op="cancel_action_goal", id=mode, action=action)
                pulses += 1
            assert packet["result"] is True, packet
            assert finishes[-1] == (mode == "complete")
            if mode == "complete":
                assert packet["status"] == 4 and packet["values"]["error_code"] == 0
                np.testing.assert_allclose(writes[-1], [2.3])
            else:
                assert packet["status"] == (6 if mode == "disconnect" else 5)
                assert packet["values"]["error_string"] == ("heartbeat" if mode == "disconnect" else "cancelled")
                assert writes[-1][0] < 2.3
    finally:
        bridge.finish()
        executor.shutdown(timeout_sec=5)
        worker.join(timeout=5)
        controller._server.destroy()
        node.destroy_node()
        context.shutdown()
