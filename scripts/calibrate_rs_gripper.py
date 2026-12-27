#!/usr/bin/env python3
"""Read-only B601-RS J7 calibration. Width is the full gap between the pads in mm."""
from __future__ import annotations

import argparse
import csv
from datetime import datetime, timezone
import json
import math
from pathlib import Path
from statistics import fmean, median
import time

TOPIC = "/rebot_arm_rs/gripper/state"
WINDOW_NS = 600_000_000
FIELDS = ("time_utc", "source", "direction", "motor_rad", "width_mm",
          "span_rad", "messages", "status_code")


def number(value):
    result = float(value)
    if not math.isfinite(result):
        raise ValueError("请输入有限数值")
    return result


def width(value):
    mm = number(value)
    if mm < 0:
        raise ValueError("净开口不能为负数")
    return mm


def fit(rows):
    """Fit total opening = a * motor angle + b, including the measured zero offset."""
    if len(rows) < 2:
        return None
    q = [row["motor_rad"] for row in rows]
    w = [row["width_mm"] for row in rows]
    x, y = fmean(q), fmean(w)
    xx = sum((v - x) ** 2 for v in q)
    if xx < 1e-12:
        return None
    a = sum((v - x) * (u - y) for v, u in zip(q, w)) / xx
    b = y - a * x
    errors = [u - (a * v + b) for v, u in zip(q, w)]
    result = dict(points=len(q), measured_motor_rad=[min(q), max(q)],
                  measured_width_mm=[min(w), max(w)], slope_mm_per_rad=a,
                  intercept_mm=b, rmse_mm=math.sqrt(fmean(e * e for e in errors)),
                  max_abs_error_mm=max(map(abs, errors)), residuals_mm=errors)
    if min(q) <= 5 <= max(q):
        result["width_at_5_rad_mm"] = 5 * a + b
    return result


def report(rows):
    result = {"formula": "width_mm = slope_mm_per_rad * motor_rad + intercept_mm",
              "all": fit(rows)}
    for direction in ("opening", "closing"):
        result[direction] = fit([row for row in rows if row["direction"] == direction])
    # Compare the two fitted lines only where both directions were measured.
    opening, closing = result["opening"], result["closing"]
    if opening and closing:
        lo = max(line["measured_motor_rad"][0] for line in (opening, closing))
        hi = min(line["measured_motor_rad"][1] for line in (opening, closing))
        if lo < hi:
            da = opening["slope_mm_per_rad"] - closing["slope_mm_per_rad"]
            db = opening["intercept_mm"] - closing["intercept_mm"]
            result["direction_comparison"] = dict(
                overlap_rad=[lo, hi], max_fit_difference_mm=max(abs(da * q + db) for q in (lo, hi)))
    return result


def display(result):
    if result["all"] is None:
        print("至少需要两个不同角度的测量点。")
        return
    lo, hi = result["all"]["measured_motor_rad"]
    wlo, whi = result["all"]["measured_width_mm"]
    print(f"本次实测范围 {lo:.5f} 至 {hi:.5f} rad，净开口 {wlo:.2f} 至 {whi:.2f} mm")
    for key, label in (("all", "全部"), ("opening", "张开"), ("closing", "闭合")):
        line = result[key]
        if not line:
            continue
        a, b = line["slope_mm_per_rad"], line["intercept_mm"]
        print(f"{label} {line['points']} 点   总开口 mm = {a:.5f} × 角度 rad {b:+.4f}"
              f"   RMSE {line['rmse_mm']:.3f} mm   最大误差 {line['max_abs_error_mm']:.3f} mm")
        if "width_at_5_rad_mm" in line:
            print(f"  5 rad 对应的拟合开口 {line['width_at_5_rad_mm']:.2f} mm")
    line = result["all"]
    if "width_at_5_rad_mm" not in line:
        print("未覆盖 5 rad，不外推该点。")
    if line["points"] == 2:
        print("两点只能确定直线，需更多测量点检查误差。")
    if "direction_comparison" in result:
        gap = result["direction_comparison"]["max_fit_difference_mm"]
        print(f"重叠范围内张开与闭合拟合线最大差值 {gap:.3f} mm")
    print("对照斜率（总开口 mm/rad）   M1 × 16 齿 16.000   RS STEP 16.933   当前 ROS 20.000")


def load_rows(path):
    with path.open(encoding="utf-8-sig", newline="") as stream:
        rows = []
        for row in csv.DictReader(stream):
            row["motor_rad"] = number(row["motor_rad"])
            row["width_mm"] = width(row["width_mm"])
            row["direction"] = row.get("direction") or "unknown"
            rows.append(row)
        return rows


def save(directory, rows):
    # Replace only complete files. An interrupted input leaves prior points on disk.
    path = directory / "points.csv"
    tmp = directory / "points.csv.tmp"
    with tmp.open("w", encoding="utf-8", newline="") as stream:
        writer = csv.DictWriter(stream, fieldnames=FIELDS)
        writer.writeheader()
        writer.writerows(rows)
    tmp.replace(path)
    result = report(rows)
    tmp = directory / "fit.json.tmp"
    tmp.write_text(json.dumps(result, indent=2, allow_nan=False) + "\n", encoding="utf-8")
    tmp.replace(directory / "fit.json")
    return result


def summarize(samples):
    # Header stamps are publisher times. Multiple messages can share one CAN read.
    if len(samples) < 3 or samples[-1][0] - samples[0][0] < WINDOW_NS:
        raise ValueError("有效反馈不足，请检查真机控制器和话题，再重新采样。")
    angles = [s[1] for s in samples]
    return dict(motor_rad=median(angles), span_rad=max(angles) - min(angles),
                messages=len(angles), status_code=samples[-1][2])


class RosReader:
    def __init__(self, rclpy, topic, message_type):
        from rclpy.qos import QoSProfile, ReliabilityPolicy

        self.ros = rclpy
        self.node = rclpy.create_node("rs_gripper_calibration")
        self.samples = []
        self.start_ns = 0
        qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.node.create_subscription(message_type, topic, self.receive, qos)

    def receive(self, msg):
        stamp = msg.header.stamp.sec * 1_000_000_000 + msg.header.stamp.nanosec
        if msg.joint_name != "gripper" or not math.isfinite(msg.position):
            return
        if stamp < self.start_ns or (self.samples and stamp <= self.samples[-1][0]):
            return
        self.samples.append((stamp, msg.position, msg.status_code))

    def capture(self):
        self.samples.clear()
        self.start_ns = self.node.get_clock().now().nanoseconds
        start = time.monotonic()
        while self.ros.ok() and time.monotonic() - start < 3:
            self.ros.spin_once(self.node, timeout_sec=.1)
            if self.samples and self.samples[-1][0] - self.samples[0][0] >= WINDOW_NS:
                break
        return summarize(self.samples)


def collect(directory, reader, source):
    rows = []
    direction = "opening"
    print(f"数据目录 {directory.resolve()}\n仅记录反馈，不控制电机。卡尺量两侧硅胶垫之间的总净开口。")
    print("o 张开方向   c 闭合方向   u 撤销上一点   q 结束。切换方向只改变记录标签。")
    try:
        while True:
            label = "张开" if direction == "opening" else "闭合"
            prompt = "输入角度(rad)和总开口(mm)，空格分隔" if not reader else "静止后回车采样"
            cmd = input(f"[{label} #{len(rows)+1}] {prompt} > ").strip().lower()
            if cmd == "q":
                break
            if cmd in ("o", "c"):
                direction = "opening" if cmd == "o" else "closing"
                continue
            if cmd == "u":
                if rows:
                    rows.pop()
                    save(directory, rows)
                    print("已撤销上一点。")
                continue
            stamp = datetime.now(timezone.utc).isoformat()
            try:
                if reader:
                    if cmd:
                        print("回车采样，或输入 o / c / u / q。")
                        continue
                    print("采集中，请保持开口不变……", flush=True)
                    sample = reader.capture()
                    print(f"J7 {sample['motor_rad']:.6f} rad   波动 {sample['span_rad']:.5f} rad"
                          f"   {sample['messages']} 条消息   状态码 {sample['status_code']}")
                    if sample["span_rad"] > .01:
                        print("角度波动偏大，建议回车跳过并重测。")
                    value = input("输入总净开口 mm，直接回车跳过 > ").strip()
                    if not value:
                        continue
                    mm = width(value)
                else:
                    angle, value = cmd.replace(",", " ").split()
                    sample = dict(motor_rad=number(angle))
                    mm = width(value)
            except ValueError as exc:
                print(f"本点未保存。{exc}")
                continue
            rows.append(dict(time_utc=stamp, source=source, direction=direction,
                             width_mm=mm, **sample))
            result = save(directory, rows)
            print(f"已保存 #{len(rows)}   {sample['motor_rad']:.6f} rad   {mm:.3f} mm")
            if result["all"]:
                print(f"当前总开口斜率 {result['all']['slope_mm_per_rad']:.4f} mm/rad")
    except (KeyboardInterrupt, EOFError):
        print()
    if rows:
        display(report(rows))
        print(f"已保存 {directory / 'points.csv'} 和 {directory / 'fit.json'}")


def main():
    parser = argparse.ArgumentParser(description="B601-RS 夹爪只读标定。默认从本机 ROS 2 读取 J7 反馈。")
    mode = parser.add_mutually_exclusive_group()
    mode.add_argument("--manual", action="store_true", help="手动输入电机角度和卡尺读数，无需 ROS")
    mode.add_argument("--fit", type=Path, metavar="CSV", help="重新拟合已有 CSV，不连接 ROS")
    parser.add_argument("--topic", default=TOPIC, help=f"原始 JointMotorState 话题，默认 {TOPIC}")
    parser.add_argument("--output", type=Path, default=Path("calibration/rs_gripper"),
                        help="每次采样在此目录下新建时间戳子目录")
    args = parser.parse_args()
    if args.fit:
        try:
            rows = load_rows(args.fit)
        except (OSError, ValueError, KeyError, TypeError, csv.Error) as exc:
            parser.error(f"无法读取 {args.fit}，需要 motor_rad 和 width_mm 两列。{exc}")
        display(report(rows))
        return
    directory = args.output / datetime.now().strftime("%Y%m%d-%H%M%S-%f")
    if args.manual:
        directory.mkdir(parents=True)
        collect(directory, None, "manual")
        return
    try:
        import rclpy
        from rclpy.executors import ExternalShutdownException
        from rebotarm_msgs.msg import JointMotorState
    except ImportError as exc:
        parser.error(f"{exc}。请在真机电脑仓库根目录执行 source scripts/rs_env.sh，或使用 --manual。")
    rclpy.init(args=[])
    reader = None
    try:
        reader = RosReader(rclpy, args.topic, JointMotorState)
        print(f"订阅 {args.topic}，等待 J7 反馈……", flush=True)
        try:
            sample = reader.capture()
        except ValueError as exc:
            parser.error(f"{exc} 可用 ros2 topic info {args.topic} 核对。")
        print(f"当前 J7 {sample['motor_rad']:.6f} rad。先确认读数会随实际开口变化。")
        directory.mkdir(parents=True)
        collect(directory, reader, args.topic)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if reader:
            reader.node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
