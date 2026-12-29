import math
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, call

from rebotarmcontroller.leader_policy import LeaderMapping, LeaderSampler, TeleopLease


class LeaderPolicyTests(unittest.TestCase):
    def test_wiki_direction_and_gripper_scale(self):
        mapping = LeaderMapping([0] * 7, [0] * 6, 0, absolute=True)
        mapping.map([0, 0, -20, 0, 0, 0, 20])
        targets, gripper = mapping.map([0, 0, -30, 0, 0, 0, 30])
        self.assertAlmostEqual(targets[2], math.pi / 6)
        self.assertAlmostEqual(gripper, math.pi)

    def test_relative_first_frame_preserves_follower_and_gripper(self):
        leader = [10, 20, -30, 5, 10, 0, 20]
        follower = [0.2, 0.5, 0.6, 0.1, 0.2, 0.3]
        mapping = LeaderMapping(leader, follower, 2.0)
        targets, gripper = mapping.map(leader)
        self.assertEqual(targets, follower)
        self.assertEqual(gripper, 2.0)
        moved = leader[:]
        moved[2] -= 5
        self.assertAlmostEqual(mapping.map(moved)[0][2], 0.6 + math.radians(5))

    def test_limits_nan_jump_and_missing_frames(self):
        mapping = LeaderMapping([0] * 7, [2.79, 0, 0, 0, 0, 0], 4.9)
        targets, grip = mapping.map([20, 0, 0, 0, 0, 0, 20])
        self.assertEqual(targets[0], 2.8)
        self.assertEqual(grip, 5.0)
        with self.assertRaises(ValueError):
            mapping.map([60, 0, 0, 0, 0, 0, 20])
        with self.assertRaises(ValueError):
            mapping.map([float('nan')] * 7)
        with self.assertRaises(ValueError):
            mapping.map([0] * 6)

    def test_staggered_zero_confirmation_never_stalls_the_moving_axis(self):
        bus = Mock()
        sampler = LeaderSampler(bus)
        bus.set_loss_threshold.assert_called_once_with(1)
        samples = {i: SimpleNamespace(angle_deg=0, reliable=True) for i in range(7)}
        bus.sync_monitor.return_value = samples
        self.assertEqual(sampler.read(), [0] * 7)
        # With offsets, there is never a frame with all reliable bits set.
        for step in range(1, 121):
            samples[0].angle_deg = step / 10
            for i in range(1, 7):
                samples[i].reliable = (step + i) % 30 == 0
            self.assertEqual(sampler.read(), [step / 10] + [0] * 6)
        bus.sync_monitor.assert_called_with(list(range(7)))
        self.assertEqual(bus.sync_monitor.call_count, 121)

    def test_filtered_zero_crossing_rechecks_only_moving_arm_axes_once(self):
        bus = Mock()
        sampler = LeaderSampler(bus)
        ids = list(range(7))

        def frame(a, b, grip, held=False):
            values = [0., 20., -30., a, b, 5., grip]
            return {i: SimpleNamespace(angle_deg=v, reliable=not held or i not in (0, 3, 4, 6))
                    for i, v in enumerate(values)}

        bus.sync_monitor.side_effect = [
            frame(11.2, -7, 10), frame(6.3, -3, 5),
            frame(6.3, -3, 5, True),
            {3: SimpleNamespace(angle_deg=-1.7, reliable=True),
             4: SimpleNamespace(angle_deg=-3, reliable=False)},
            frame(-5.1, -3, 5),  # J4 continues on the other side of zero.
        ]
        self.assertEqual(sampler.read()[3], 11.2)
        self.assertEqual(sampler.read()[3], 6.3)
        self.assertEqual(sampler.read(), [0, 20, -30, -1.7, -3, 5, 5])
        self.assertEqual(sampler.held, [1, 0, 0, 0, 2, 0, 1])
        self.assertEqual(sampler.read()[3], -5.1)
        self.assertEqual(bus.sync_monitor.call_args_list,
                         [call(ids), call(ids), call(ids), call([3, 4]), call(ids)])

    def test_crossing_recheck_never_guesses_zero_or_uses_invalid_data(self):
        for bad, error in [(None, RuntimeError),
                           (SimpleNamespace(angle_deg=0., reliable=False), RuntimeError),
                           (SimpleNamespace(angle_deg=float('nan'), reliable=True), ValueError),
                           (RuntimeError('packet lost'), RuntimeError)]:
            with self.subTest(bad=bad):
                bus = Mock()
                sampler = LeaderSampler(bus)
                values = {i: SimpleNamespace(angle_deg=0., reliable=True) for i in range(7)}
                bus.sync_monitor.return_value = values
                values[3].angle_deg = 11.2
                sampler.read()
                values[3].angle_deg = 6.3
                sampler.read()
                values[3].reliable = False
                bus.sync_monitor.side_effect = [values, bad if isinstance(bad, Exception) else {3: bad}]
                with self.assertRaises(error):
                    sampler.read()
                self.assertEqual(sampler.confirmed[3], 6.3)
                bus.sync_monitor.assert_called_with([3])

    def test_zero_filter_holds_only_a_confirmed_value_for_at_most_29_reads(self):
        bus = Mock()
        sampler = LeaderSampler(bus)
        samples = {i: SimpleNamespace(angle_deg=i, reliable=True) for i in range(7)}
        bus.sync_monitor.return_value = samples
        samples[3].reliable = False
        with self.assertRaisesRegex(RuntimeError, "servo 3"):
            sampler.read()
        samples[3].reliable = True
        self.assertEqual(sampler.read(), list(range(7)))
        samples[3].reliable = False
        for _ in range(29):
            self.assertEqual(sampler.read(), list(range(7)))
        with self.assertRaisesRegex(RuntimeError, "unconfirmed"):
            sampler.read()
        samples[3].reliable = True
        samples[3].angle_deg = 0
        self.assertEqual(sampler.read()[3], 0)
        samples[3].reliable = False
        samples[3].angle_deg = 1
        with self.assertRaisesRegex(RuntimeError, "unconfirmed"):
            sampler.read()

    def test_lost_packet_missing_or_nonfinite_angle_never_yields_a_pose(self):
        bus = Mock()
        sampler = LeaderSampler(bus)
        samples = {i: SimpleNamespace(angle_deg=i, reliable=True) for i in range(7)}
        bus.sync_monitor.return_value = samples
        sampler.read()
        samples[6].angle_deg = float("nan")
        with self.assertRaises(ValueError):
            sampler.read()
        del samples[6]
        with self.assertRaisesRegex(RuntimeError, "missing sample"):
            sampler.read()
        bus.sync_monitor.side_effect = RuntimeError("servo 6 lost 1 consecutive responses")
        with self.assertRaisesRegex(RuntimeError, "servo 6 lost"):
            sampler.read()

    def test_lease_rejects_wrong_owner_stale_and_replayed_frames(self):
        now = [10.0]
        lease = TeleopLease(lambda: now[0])
        session = lease.acquire()
        with self.assertRaises(RuntimeError):
            lease.acquire()
        with self.assertRaises(RuntimeError):
            lease.heartbeat('other')
        lease.sample(session, 1, 10.0)
        with self.assertRaises(RuntimeError):
            lease.sample(session, 1, 10.0)
        now[0] += 1.01
        with self.assertRaises(RuntimeError):
            lease.sample(session, 2, 10.0)
        now[0] += 0.1
        self.assertEqual(lease.expired(), 'leader sample timed out')

    def test_paused_lease_still_requires_browser_heartbeat(self):
        now = [1.0]
        lease = TeleopLease(lambda: now[0])
        session = lease.acquire()
        lease.paused = True
        now[0] += 0.5
        self.assertFalse(lease.expired())
        lease.heartbeat(session)
        now[0] += 3.01
        self.assertEqual(lease.expired(), 'browser heartbeat timed out')
        lease.release('timeout')
        with self.assertRaises(RuntimeError):
            lease.heartbeat(session)

    def test_direct_lease_does_not_replay_backlog_or_refresh_on_duplicate_time(self):
        now = [5.0]
        lease = TeleopLease(lambda: now[0])
        token = lease.acquire(direct=True)
        lease.sample(token, 1, 4.99)
        now[0] += .01
        for at in (4.99, 4.988, 4.95, 5.02, float('nan')):
            with self.assertRaises(RuntimeError):
                lease.sample(token, 2, at)
        self.assertEqual((lease.last_seq, lease.last_sample), (1, 4.99))
        now[0] = 5.1
        self.assertEqual(lease.expired(), 'leader sample timed out')


if __name__ == '__main__':
    unittest.main()
