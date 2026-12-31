from __future__ import annotations

from pathlib import Path
import csv
import math
import threading
import time

from control_msgs.action import FollowJointTrajectory
from geometry_msgs.msg import Pose, PoseStamped
import mujoco
import numpy as np
import rclpy
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from rebotarm_msgs.action import MoveToPose
from rebotarm_msgs.msg import JointPosVelCmd
from rebotarm_msgs.srv import MoveToPoseIK
from rebotarmcontroller.trajectory_feedback import trajectory_feedback
from rebotarmcontroller.trajectory_profiles import retime_cubic_hermite, timed_references
from sensor_msgs.msg import JointState
from std_srvs.srv import Trigger
from trajectory_msgs.msg import JointTrajectoryPoint

from .kinematics import ARM_JOINTS as _ARM_JOINTS, ArmKinematics
from .mujoco_sync import GRASP_TCP_OFFSET, find_default_model
from .wrist_cameras import load_with_wrist_camera


class RsTaskServer(Node):
    """RS Cartesian IK, smooth joint trajectories, and task recording."""

    def __init__(self) -> None:
        super().__init__("rebotarm_rs_task_server")
        self.callback_group = ReentrantCallbackGroup()

        self.declare_parameter("arm_namespace", "rebot_arm_rs_sim")
        self.declare_parameter("model_path", "")
        self.declare_parameter("joint_state_topic", "")
        self.declare_parameter("target_pose_topic", "")
        self.declare_parameter("tcp_body", "gripper_end")
        self.declare_parameter("tcp_offset", list(GRASP_TCP_OFFSET))
        self.declare_parameter("command_hz", 60.0)
        self.declare_parameter("record_hz", 30.0)
        self.declare_parameter("max_joint_speed", 1.0)
        self.declare_parameter("ik_tolerance", 0.006)
        self.declare_parameter("ik_orientation_tolerance", 0.06)
        self.declare_parameter("ik_orientation_weight", 0.6)
        self.declare_parameter("ik_max_nfev", 600)
        self.declare_parameter("records_dir", "")

        self.namespace = str(self.get_parameter("arm_namespace").value).strip("/")
        self.joint_state_topic = str(
            self.get_parameter("joint_state_topic").value
            or f"/{self.namespace}/joint_states"
        )
        self.target_pose_topic = str(
            self.get_parameter("target_pose_topic").value
            or f"/{self.namespace}/mujoco/target_pose"
        )
        self.command_hz = max(float(self.get_parameter("command_hz").value), 10.0)
        self.record_hz = max(float(self.get_parameter("record_hz").value), 1.0)
        self.max_joint_speed = max(
            float(self.get_parameter("max_joint_speed").value), 0.05
        )
        self.ik_tolerance = max(float(self.get_parameter("ik_tolerance").value), 0.001)
        self.ik_orientation_tolerance = max(
            float(self.get_parameter("ik_orientation_tolerance").value), 0.01
        )
        self.ik_orientation_weight = max(
            float(self.get_parameter("ik_orientation_weight").value), 0.0
        )
        self.ik_max_nfev = max(int(self.get_parameter("ik_max_nfev").value), 100)
        records_dir = str(self.get_parameter("records_dir").value).strip()
        self.records_dir = (
            Path(records_dir).expanduser()
            if records_dir
            else Path.home() / ".ros" / "rebotarm_rs_records"
        )

        requested_model = str(self.get_parameter("model_path").value).strip()
        self.model_path = (
            Path(requested_model).expanduser().resolve()
            if requested_model
            else find_default_model()
        )
        self.model = load_with_wrist_camera(self.model_path)
        self.kinematics = ArmKinematics(
            self.model,
            str(self.get_parameter("tcp_body").value),
            self.get_parameter("tcp_offset").value,
            tolerance=self.ik_tolerance,
            orientation_tolerance=self.ik_orientation_tolerance,
            orientation_weight=self.ik_orientation_weight,
            max_nfev=self.ik_max_nfev,
        )

        reliable = QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE)
        self.command_pubs = {
            name: self.create_publisher(
                JointPosVelCmd,
                f"/{self.namespace}/joints/{name}/cmd/pos_vel",
                reliable,
            )
            for name in _ARM_JOINTS
        }
        self.target_pose_pub = self.create_publisher(
            PoseStamped, self.target_pose_topic, reliable
        )

        self._state_lock = threading.RLock()
        self._current_q = np.zeros(6, dtype=np.float64)
        self._last_target = np.zeros(3, dtype=np.float64)
        self._record_cancel = threading.Event()
        self._recording = False
        self._record_started = 0.0
        self._record_samples: list[dict[str, float]] = []

        self.create_subscription(
            JointState,
            self.joint_state_topic,
            self._joint_state_callback,
            qos_profile_sensor_data,
            callback_group=self.callback_group,
        )
        self.create_timer(
            1.0 / self.record_hz,
            self._record_timer,
            callback_group=self.callback_group,
        )
        self.create_service(
            MoveToPoseIK,
            f"/{self.namespace}/move_to_pose_ik",
            self._handle_ik,
            callback_group=self.callback_group,
        )
        self.create_service(
            Trigger,
            f"/{self.namespace}/mujoco/record/start",
            self._record_start,
            callback_group=self.callback_group,
        )
        self.create_service(
            Trigger,
            f"/{self.namespace}/mujoco/record/stop",
            self._record_stop,
            callback_group=self.callback_group,
        )
        self.create_service(
            Trigger,
            f"/{self.namespace}/mujoco/record/replay",
            self._record_replay,
            callback_group=self.callback_group,
        )
        self.create_service(
            Trigger,
            f"/{self.namespace}/mujoco/record/clear",
            self._record_clear,
            callback_group=self.callback_group,
        )

        self.move_server = ActionServer(
            self,
            MoveToPose,
            f"/{self.namespace}/move_to_pose",
            execute_callback=self._execute_move,
            goal_callback=self._accept_goal,
            cancel_callback=self._accept_cancel,
            callback_group=self.callback_group,
        )
        self.trajectory_server = ActionServer(
            self,
            FollowJointTrajectory,
            f"/{self.namespace}/follow_joint_trajectory",
            execute_callback=self._execute_trajectory,
            goal_callback=self._accept_goal,
            cancel_callback=self._accept_cancel,
            callback_group=self.callback_group,
        )
        self.get_logger().info(
            "RS task server ready: "
            f"namespace=/{self.namespace}, model={self.model_path}, "
            f"tcp_offset={self.kinematics.offset.tolist()}"
        )

    def _clamp_joint(self, index, value):
        return float(np.clip(value, self.kinematics.lower[index], self.kinematics.upper[index]))

    def _joint_state_callback(self, msg: JointState) -> None:
        values = dict(zip(msg.name, msg.position))
        with self._state_lock:
            for index, name in enumerate(_ARM_JOINTS):
                value = values.get(name)
                if value is not None and math.isfinite(float(value)):
                    self._current_q[index] = self._clamp_joint(index, float(value))

    @staticmethod
    def _accept_goal(_request):
        return GoalResponse.ACCEPT

    @staticmethod
    def _accept_cancel(_goal_handle):
        return CancelResponse.ACCEPT

    def _handle_ik(self, request, response):
        target = self._pose_xyz(request.target_pose)
        target_mat = self._pose_matrix(request.target_pose)
        solution, pos_error, orientation_error = self.kinematics.solve(
            target, self._current_positions(), target_mat
        )
        response.q_solution = solution.tolist()
        response.success = bool(self.kinematics.reached(pos_error, orientation_error))
        response.message = (
            f"RS IK {'success' if response.success else 'best effort'}, "
            f"position={pos_error * 1000.0:.1f} mm, orientation={orientation_error:.4f}"
        )
        return response

    def _execute_move(self, goal_handle):
        request = goal_handle.request
        target = self._pose_xyz(request.target_pose)
        target_mat = self._pose_matrix(request.target_pose)
        start = self._current_positions()
        solution, pos_error, orientation_error = self.kinematics.solve(target, start, target_mat)
        result = MoveToPose.Result()
        if not self.kinematics.reached(pos_error, orientation_error):
            goal_handle.abort()
            result.success = False
            result.message = (
                f"RS IK failed: position={pos_error * 1000.0:.1f} mm, "
                f"orientation={orientation_error:.4f}"
            )
            result.final_pose = self._fk_pose_msg(start)
            return result

        # Retain the minimum duration for a single Cartesian move only.
        duration = max(0.2, float(request.duration))
        ok = self._run_path(
            [start, solution],
            [0.0, duration],
            goal_handle=goal_handle,
            move_feedback=True,
        )
        result.final_pose = self._fk_pose_msg(self._current_positions())
        if not ok:
            goal_handle.canceled()
            result.success = False
            result.message = "RS Cartesian motion canceled"
            return result
        goal_handle.succeed()
        result.success = True
        result.message = f"RS Cartesian references sent, IK error={pos_error * 1000.0:.1f} mm"
        return result

    def _execute_trajectory(self, goal_handle):
        trajectory = goal_handle.request.trajectory
        result = FollowJointTrajectory.Result()
        try:
            positions, times = self._expand_trajectory(
                list(trajectory.joint_names), list(trajectory.points)
            )
        except ValueError as exc:
            goal_handle.abort()
            result.error_code = FollowJointTrajectory.Result.INVALID_GOAL
            result.error_string = str(exc)
            return result

        ok = self._run_path(
            positions, times, goal_handle=goal_handle, joint_names=list(trajectory.joint_names)
        )
        if not ok:
            goal_handle.canceled()
            result.error_code = FollowJointTrajectory.Result.INVALID_GOAL
            result.error_string = "trajectory canceled"
            return result
        goal_handle.succeed()
        result.error_code = FollowJointTrajectory.Result.SUCCESSFUL
        result.error_string = "RS trajectory references sent"
        return result

    def _expand_trajectory(
        self, names: list[str], points: list[JointTrajectoryPoint]
    ) -> tuple[list[np.ndarray], list[float]]:
        if not names or not points:
            raise ValueError("trajectory requires joint_names and points")
        if len(names) != len(set(names)):
            raise ValueError("trajectory joint_names contain duplicates")
        if not set(names).issubset(_ARM_JOINTS):
            raise ValueError("trajectory contains unknown RS joints")

        columns = [_ARM_JOINTS.index(name) for name in names]
        current = self._current_positions()
        path = [current]
        times = [0.0]
        for point in points:
            if len(point.positions) != len(names):
                raise ValueError("trajectory positions length does not match joint_names")
            next_q = current.copy()
            next_q[columns] = point.positions
            np.clip(next_q, self.kinematics.lower, self.kinematics.upper, out=next_q)
            stamp = point.time_from_start
            requested = float(stamp.sec) + float(stamp.nanosec) * 1e-9
            if len(path) == 1 and requested == 0.0 and np.array_equal(current, next_q):
                continue
            path.append(next_q)
            times.append(requested)
        return path, times

    def _run_path(
        self,
        path: list[np.ndarray],
        times: list[float],
        *,
        goal_handle=None,
        move_feedback: bool = False,
        joint_names: list[str] | None = None,
        cancel: threading.Event | None = None,
    ) -> bool:
        # Only the recording service uses the recording cancel event.
        # Action cancellation belongs to its goal, not to all active tasks.
        requested = times
        times, velocities = retime_cubic_hermite(path, requested, velocity_limit=self.max_joint_speed)
        columns = [_ARM_JOINTS.index(name) for name in joint_names] if joint_names else []
        for elapsed, q, qd in timed_references(
            path, times, velocities, period=1.0 / self.command_hz
        ):
            if cancel is not None and cancel.is_set():
                return False
            if goal_handle is not None and goal_handle.is_cancel_requested:
                return False
            self._publish_targets(q)
            if move_feedback and goal_handle is not None:
                feedback = MoveToPose.Feedback()
                feedback.current_pose = self._fk_pose_msg(self._current_positions())
                feedback.progress = elapsed / times[-1] if times[-1] else 1.0
                feedback.time_elapsed = elapsed
                goal_handle.publish_feedback(feedback)
            elif columns:
                feedback = trajectory_feedback(
                    self.get_clock().now().to_msg(), joint_names, elapsed, times, requested,
                    q[columns], qd[columns], self._current_positions()[columns],
                )
                goal_handle.publish_feedback(feedback)
        # Only joint_states updates the measured position. Commands can lead
        # the driver by several ticks, especially when it is rate-limited.
        return True

    def _publish_targets(self, q: np.ndarray) -> None:
        stamp = self.get_clock().now().to_msg()
        for index, name in enumerate(_ARM_JOINTS):
            msg = JointPosVelCmd()
            msg.pos = self._clamp_joint(index, float(q[index]))
            msg.vlim = self.max_joint_speed
            msg.stamp = stamp
            self.command_pubs[name].publish(msg)

    def _fk_pose_msg(self, q: np.ndarray) -> Pose:
        position, rotation = self.kinematics.forward(q)
        quat = np.zeros(4, dtype=np.float64)
        mujoco.mju_mat2Quat(quat, rotation.reshape(9))
        pose = Pose()
        pose.position.x, pose.position.y, pose.position.z = position.tolist()
        pose.orientation.w = float(quat[0])
        pose.orientation.x = float(quat[1])
        pose.orientation.y = float(quat[2])
        pose.orientation.z = float(quat[3])
        return pose

    def _record_timer(self) -> None:
        with self._state_lock:
            if not self._recording:
                return
            sample = {"t": time.monotonic() - self._record_started}
            sample.update({name: float(value) for name, value in zip(_ARM_JOINTS, self._current_q)})
            self._record_samples.append(sample)

    def _record_start(self, _request, response):
        with self._state_lock:
            self._record_samples = []
            self._record_started = time.monotonic()
            self._recording = True
        response.success = True
        response.message = "RS task recording started"
        return response

    def _record_stop(self, _request, response):
        with self._state_lock:
            self._recording = False
            samples = list(self._record_samples)
        if not samples:
            response.success = False
            response.message = "No RS task samples recorded"
            return response
        self.records_dir.mkdir(parents=True, exist_ok=True)
        path = self.records_dir / f"rs_record_{time.strftime('%Y%m%d_%H%M%S')}.csv"
        with path.open("w", newline="", encoding="utf-8") as stream:
            writer = csv.DictWriter(stream, fieldnames=["t", *_ARM_JOINTS])
            writer.writeheader()
            writer.writerows(samples)
        response.success = True
        response.message = f"Saved {len(samples)} RS samples to {path}"
        return response

    def _record_replay(self, _request, response):
        with self._state_lock:
            samples = list(self._record_samples)
            self._recording = False
            if len(samples) < 2:
                response.success = False
                response.message = "Need at least two RS samples to replay"
                return response
            # Never clear the event a previous playback thread still observes.
            self._record_cancel.set()
            cancel = self._record_cancel = threading.Event()
        path = [self._current_positions()]
        path.extend(np.array([sample[name] for name in _ARM_JOINTS]) for sample in samples)
        times = [0.0] + [float(sample["t"]) for sample in samples]
        threading.Thread(
            target=self._run_path, args=(path, times), kwargs={"cancel": cancel}, daemon=True
        ).start()
        response.success = True
        response.message = f"Replaying {len(samples)} RS samples"
        return response

    def _record_clear(self, _request, response):
        with self._state_lock:
            self._record_cancel.set()
            self._recording = False
            self._record_samples = []
        response.success = True
        response.message = "RS task recording cleared"
        return response

    def _current_positions(self) -> np.ndarray:
        with self._state_lock:
            return self._current_q.copy()

    @staticmethod
    def _pose_xyz(pose: Pose) -> np.ndarray:
        return np.array([pose.position.x, pose.position.y, pose.position.z], dtype=np.float64)

    @staticmethod
    def _pose_matrix(pose: Pose) -> np.ndarray | None:
        quat = np.array(
            [pose.orientation.w, pose.orientation.x, pose.orientation.y, pose.orientation.z],
            dtype=np.float64,
        )
        norm = float(np.linalg.norm(quat))
        if norm < 1e-8:
            return None
        quat /= norm
        if np.allclose(quat, [1.0, 0.0, 0.0, 0.0], atol=1e-5):
            return None
        matrix = np.zeros(9, dtype=np.float64)
        mujoco.mju_quat2Mat(matrix, quat)
        return matrix.reshape(3, 3)


def main(args=None) -> None:
    rclpy.init(args=args)
    node = RsTaskServer()
    executor = MultiThreadedExecutor(num_threads=4)
    executor.add_node(node)
    try:
        executor.spin()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        executor.shutdown()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
