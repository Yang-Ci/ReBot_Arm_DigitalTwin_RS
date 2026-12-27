"""Joint trajectory feedback shared by the hardware and MuJoCo action servers."""
from bisect import bisect_right

from control_msgs.action import FollowJointTrajectory


def _source_time(elapsed, times, requested):
    """Map a sample back to the recording, preserving pauses after a stretched move."""
    end = bisect_right(times, elapsed)
    if end == 0:
        return requested[0]
    if end == len(times):
        return requested[-1]
    fraction = (elapsed - times[end - 1]) / (times[end] - times[end - 1])
    return requested[end - 1] + fraction * (requested[end] - requested[end - 1])


def _set_duration(duration, seconds):
    duration.sec, duration.nanosec = divmod(round(float(seconds) * 1e9), 1_000_000_000)


def trajectory_feedback(
    stamp, names, elapsed, times, requested, target, speed, positions, velocities=None
):
    feedback = FollowJointTrajectory.Feedback()
    feedback.header.stamp = stamp
    feedback.joint_names = names
    # The desired point identifies the source waypoint for auxiliary tracks
    # (e.g. the gripper). Actual time includes per-segment speed corrections.
    _set_duration(feedback.desired.time_from_start, _source_time(elapsed, times, requested))
    _set_duration(feedback.actual.time_from_start, elapsed)
    feedback.desired.positions = target.tolist()
    feedback.desired.velocities = speed.tolist()
    feedback.actual.positions = positions.tolist()
    feedback.error.positions = (target - positions).tolist()
    if velocities is not None:
        feedback.actual.velocities = velocities.tolist()
        feedback.error.velocities = (speed - velocities).tolist()
    return feedback
