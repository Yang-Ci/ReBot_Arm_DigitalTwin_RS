"""Verified pick-and-store for the three fixed, colour-matched RS simulation bins."""
from __future__ import annotations

from dataclasses import dataclass
import math
import time

# The same object centre coordinates as the web console, in base-frame metres.
STORAGE_ZONES = {"red": (.49, -.16, .1225), "blue": (.49, 0., .119), "yellow": (.49, .16, .126)}
SIM_OBJECTS = {"red": "red_cube", "blue": "blue_block", "yellow": "yellow_cylinder"}
PLACEMENT_TOLERANCE = .018


def detected_in_zone(target, color):
    if not isinstance(target, dict) or color not in STORAGE_ZONES:
        return False
    zone = STORAGE_ZONES[color]
    return (target.get("source") == "yolo-rgbd" and target.get("color") == color
            and all(type(target.get(k)) in (int, float) for k in "xyz")
            and math.hypot(target["x"] - zone[0], target["y"] - zone[1]) <= .020
            and abs(target["z"] - zone[2]) <= .003)


def verified_placement(result, color):
    """Don't report success for a pick alone, an old agent or a different colour."""
    error = result.get("placement_error_m")
    lift = result.get("verified_lift_m")
    initial = result.get("target")
    return (result.get("color") == color and result.get("verified_placement") is True
            and isinstance(initial, dict) and initial.get("source") == "yolo-rgbd" and initial.get("color") == color
            and result.get("grasped") is False and result.get("table_contact") is True
            and type(error) in (float, int) and 0 <= error <= PLACEMENT_TOLERANCE
            and (result.get("already_stored") is True
                 or (type(lift) in (float, int) and math.isfinite(lift) and lift >= .035))
            and detected_in_zone(result.get("final_target"), color))


class StorageError(Exception):
    def __init__(self, step, message):
        super().__init__(message)
        self.step = step


@dataclass(frozen=True)
class Measurement:
    stamp: float
    tcp: tuple
    opening_mm: float
    position: tuple
    grasped: bool
    supported: bool
    speed: float

    def error(self, zone):
        return math.dist(self.position[:2], zone[:2])

    def stable(self, zone, *, released=False):
        # A tilted block rests on one edge until the fingers open.
        tolerance = .003 if released else .008
        return self.supported and self.speed < .025 and abs(self.position[2] - zone[2]) <= tolerance


class StorageJob:
    """Called only under the bridge's pick lock. Never plan a pick from body positions."""

    def __init__(self, bridge, color):
        self.arm = bridge
        self.color = color
        self.zone = STORAGE_ZONES[color]
        self.steps = []
        self.pick = {}

    def sample(self):
        arm = self.arm
        with arm._lock:
            now = time.monotonic()
            if arm.namespace != "rebot_arm_rs_sim" or arm._simulation_mode != "physics" or not arm.motion_allowed:
                raise StorageError("physics_mode", "收纳只适用于已允许控制的 MuJoCo 物理仿真。")
            status = arm._arm_status or {}
            if (now - arm._arm_status_at > 2 or not status.get("enabled") or not status.get("control_loop_active")
                    or status.get("error_codes")
                    or not status.get("mode", "").startswith("fake_rs_")
                    or status.get("state_machine") not in ("IDLE", "LOWLEVEL_STREAMING")):
                raise StorageError("driver", "仿真驱动未就绪，请检查使能和控制模式。")
            stamp = arm._object_feedback_at
            obj = arm._object_feedback.get(SIM_OBJECTS[self.color])
            pos = (arm._mujoco_joint_state or {}).get("positions", {})
            gap = [pos.get(f"gripper_joint{i}") for i in (1, 2)]
            tcp = arm._grasp_tcp
            speed = arm._finite_float((obj or {}).get("linear_speed_mps"), -1)
            if (not obj or now - stamp > .5 or now - arm._mujoco_joint_state_at > .5 or not tcp or speed < 0
                    or not all(isinstance(obj.get(k), bool) for k in ("grasped", "table_contact"))
                    or any(v is None or not math.isfinite(v) for v in gap)):
                raise StorageError("feedback", "缺少实时仿真反馈，请确认已更新并启动 RS 物理仿真。")
            return Measurement(stamp, tcp, sum(gap) * 1000, tuple(obj["position"]),
                               obj["grasped"], obj["table_contact"], speed)

    def wait(self, predicate, *, timeout, stable=0., delay=0.):
        start = time.monotonic()
        since = None
        while time.monotonic() - start < timeout:
            frame = self.sample()
            if frame.stamp > start + delay and predicate(frame):
                if since is None:
                    since = frame.stamp
                if frame.stamp - since >= stable:
                    return frame
            else:
                since = None
            time.sleep(.03)
        return None

    def move(self, step, xyz, pitch, duration=1.0):
        self.sample()
        pose = self.arm._pitched_pose(*xyz, 0., math.radians(pitch))
        result = self.arm._move_to_pose_via_ik_trajectory(
            pose, duration, tool=f"store_color.{step}", strict_ik=True)
        if not result.get("ok"):
            raise StorageError(step, "仿真机械臂未到达预定位置，已停止后续动作。")
        self.steps.append(step)
        # Table contact can stop descent before the nominal grasp TCP is reached.
        def reached(frame):
            return math.dist(frame.tcp, xyz) <= .008 or (
                step in ("lower", "seat") and frame.stable(self.zone)
                and frame.error(self.zone) <= .012 and math.dist(frame.tcp, xyz) <= .025)

        frame = self.wait(reached, timeout=1.6, stable=.09, delay=.12)
        if not frame:
            raise StorageError(step, "抓取点未稳定到位，已停止后续动作。")
        return frame

    def detect(self, *, after_release=False):
        result = self.arm._wait_for_detection(self.color, timeout_sec=4., after=time.monotonic())
        target = result.get("target") or {}
        if (not result.get("ok") or target.get("source") != "yolo-rgbd"
                or target.get("color") != self.color or result.get("count") != 1):
            if after_release:
                raise StorageError("verify_placement", "夹爪已松开，但视觉未确认物体落点，请检查俯视画面。")
            raise StorageError("detect_blocks", "没有检测到唯一匹配的物体，请检查俯视画面和遮挡。")
        return result

    def verify(self, target, *, already=False):
        frame = self.wait(lambda f: f.stable(self.zone, released=True) and not f.grasped
                          and f.error(self.zone) <= PLACEMENT_TOLERANCE, timeout=.8, stable=.12)
        if not frame or not detected_in_zone(target, self.color):
            raise StorageError("verify_placement", "未能确认物体稳定落在对应收纳区，请检查俯视画面。")
        return {"ok": True, "tool": "store_color", "color": self.color, "already_stored": already,
                "target": self.pick.get("target", target), "final_target": target,
                "verified_lift_m": self.pick.get("verified_lift_m"), "verified_placement": True,
                "placement_error_m": round(frame.error(self.zone), 5), "table_contact": True,
                "grasped": False, "steps": self.steps}

    def align(self, frame, pitch, *, high):
        for attempt in range(3):
            x, y, z = frame.position
            error = frame.error(self.zone)
            if high and (not frame.grasped or frame.supported or z < self.zone[2] + .025):
                raise StorageError("transfer", "转移途中未确认夹持，已停止放置。")
            if not high and (not (frame.grasped or frame.supported) or abs(z - self.zone[2]) > .025):
                raise StorageError("lower", "物体未到达收纳区桌面，已停止松开夹爪。")
            if error <= .006:
                return frame
            if attempt == 2 or error > .040:
                raise StorageError("align", "物体偏离收纳区，已停止放置。")
            tx, ty, tz = frame.tcp
            frame = self.move("align", (tx + self.zone[0]-x, ty + self.zone[1]-y, tz), pitch)

    def release(self):
        # Contact must persist across separate physics samples before opening.
        for attempt in range(5):
            supported = self.wait(lambda f: f.stable(self.zone), timeout=.65, stable=.12)
            if supported:
                break
            frame = self.sample()
            if (attempt == 4 or not frame.grasped or frame.supported or frame.error(self.zone) > .012
                    or frame.tcp[2] - .003 < .115):
                raise StorageError("support", "物体未稳定接触收纳区桌面，夹爪未松开。")
            self.move("seat", (*frame.tcp[:2], frame.tcp[2] - .003), self.place_pitch)
        openings = [supported.opening_mm + delta for delta in (4, 8, 12) if supported.opening_mm + delta < 98]
        for mm in [*openings, 100.]:
            before = self.sample()
            if not before.stable(self.zone) or before.error(self.zone) > .012:
                raise StorageError("support", "物体未稳定在收纳区，已停止继续张开夹爪。")
            if not self.arm.set_gripper_opening_mm(mm, guard_motion=False).get("ok"):
                raise StorageError("release", "夹爪张开指令失败。")
            frame = self.wait(lambda f: abs(f.opening_mm - mm) < 2.5, timeout=4.5, stable=.16)
            if not frame:
                raise StorageError("release", "未收到夹爪张开到位的反馈。")
        self.steps.append("release")
        if frame.grasped or not frame.stable(self.zone) or frame.error(self.zone) > PLACEMENT_TOLERANCE:
            raise StorageError("release", "未确认物体松开后稳定落桌，已停止抬升。")
        return frame

    def run(self):
        try:
            return self.store()
        except StorageError as exc:
            return {"ok": False, "tool": "store_color", "color": self.color, "failed_step": exc.step,
                    "message": str(exc), "steps": self.steps}

    def store(self):
        frame = self.sample()
        with self.arm._lock:
            held = self.arm._held_sim_color
            prior = self.arm._held_sim_pick
            occupied = any(obj.get("grasped") for obj in self.arm._object_feedback.values())
        if held or occupied:
            if held != self.color or not prior or not frame.grasped or frame.supported:
                raise StorageError("already_holding", "夹爪正占用或夹持状态不明，未自动松开。")
            self.pick = prior
            self.steps.append("resume_hold")
        else:
            initial = self.detect()
            if detected_in_zone(initial["target"], self.color):
                return self.verify(initial["target"], already=True)
            self.sample()
            self.pick = self.arm._pick_color_once(self.color, .18, .14, .18, 1.4, initial=initial)
            if not self.pick.get("ok"):
                return {**self.pick, "tool": "store_color", "color": self.color, "phase": "pick"}
            self.steps.append("pick")
        frame = self.sample()
        if not frame.grasped or frame.supported or frame.position[2] < self.zone[2] + .025:
            raise StorageError("transfer", "物体没有稳定夹在夹爪中，已停止转移。")
        self.place_pitch = 65 if self.color == "yellow" or self.pick["plan"]["storage_pick"] else 72
        # Preserve the measured offset between the fingers and the object. Re-measure
        # after changing the wrist angle, then align again near the support surface.
        x, y, z = self.zone
        high = (x + frame.tcp[0] - frame.position[0], y + frame.tcp[1] - frame.position[1], z + .13)
        frame = self.align(self.move("transfer", high, 50, 1.4), 50, high=True)
        low = tuple(d + t - o for d, t, o in zip((x, y, z-.0005), frame.tcp, frame.position))
        self.align(self.move("lower", low, self.place_pitch), self.place_pitch, high=False)
        frame = self.release()
        self.move("clear", (*frame.tcp[:2], frame.tcp[2]+.05), 60)
        self.move("retreat", (*high[:2], z+.11), 50)
        self.move("observe", (.18, 0., .30), 50, 1.4)
        return self.verify(self.detect(after_release=True)["target"])
