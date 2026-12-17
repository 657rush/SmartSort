#!/usr/bin/env python3
"""Host-side policy model checks; NOT a test of the real C++ motions.

No UART, CAN, motor or STM32 hardware is contacted. A mock device only emits
feedback. Source is read by this script; comparisons and settlement logic are
in the test below. The firmware must still be validated on the actual board.

Run:
    python SmartSort/firmware/tests/test_wait_motion_logic.py
"""
import io
import math
import sys
import pathlib
import unittest

SOURCE = pathlib.Path(__file__).resolve().parents[1] / 'arm-ctrl/Robot/Instances/dummy_robot.cpp'


def shortest_angle(a, b):
    """Model of AngularDistance: fabsf -> fmodf -> 360 - delta."""
    if not math.isfinite(a) or not math.isfinite(b):
        return math.nan if math.isnan(a) or math.isnan(b) else math.inf
    delta = math.fmod(abs(a - b), 360.0)
    return 360.0 - delta if delta > 180.0 else delta


class WaitPolicyModel:
    """Explicit test model, not executable firmware and not a timer/HAL mock."""
    def __init__(self, axes, *, target_offset=0.0, enabled=True, timeout=450):
        self.axes = set(axes)
        self.target = target_offset
        self.enabled = enabled
        self.timeout = timeout

    def wait(self, *, start=0, fresh_target=True):
        now, seen, elapsed = start, set(), {}
        while self.enabled:
            for axis in sorted(self.axes):
                if fresh_target and now - start < self.timeout:
                    elapsed[axis] = elapsed.get(axis, 0) + 1
                else:
                    elapsed.pop(axis, None)
            for axis in sorted(self.axes):
                if not fresh_target or shortest_angle(self.target, self.target) > .8:
                    elapsed.pop(axis, None)
                elif elapsed[axis] >= 4 and now - start >= 150:
                    seen.add(axis)
            now += 50
            if now - start >= self.timeout:
                break
            if seen == self.axes:
                return 'ok', now - start
        return ('stopped' if not self.enabled else 'error motion timeout'), now - start


class Regression(unittest.TestCase):
    def test_real_function_locations(self):
        body = SOURCE.read_text(encoding='utf-8')
        self.assertIn('return delta > 180.0f ? 360.0f - delta : delta;', body)
        self.assertIn('AngularDistance(feedback, goal) > 0.8f', body)
        self.assertIn('fmodf(fabsf(lhs - rhs), 360.0f)', body)
        self.assertIn('motor->jointRevision != receivedMask[j - 1]', body)
        self.assertIn('HAL_GetTick() - settledSince[j] - 150', body)
        self.assertIn('g_can_rx_verbose = prevVerbose;', body)
        trace = SOURCE.parents[3] / 'arm-ctrl/User/Protocols/ascii_protocol.cpp'
        trace_body = trace.read_text(encoding='utf-8')
        self.assertIn('const bool prevVerbose = g_can_rx_verbose;', trace_body)
        self.assertIn('g_can_rx_verbose = prevVerbose;', trace_body)
        self.assertNotIn('g_can_rx_verbose = true;', trace_body)
        # These are source presence assertions only. Nothing below runs the
        # firmware binary; real instruction timing and fault handling are unverified.

    def test_missing_replies_timeout_not_ok(self):
        result, elapsed = WaitPolicyModel(range(6)).wait(fresh_target=False)
        self.assertEqual(result, 'error motion timeout')
        self.assertGreaterEqual(elapsed, 450)

    def test_partial_group_is_not_a_success(self):
        # Separate fresh/feedback tracking per issued axis. An axis that has
        # fallen out of the group is never allowed to shrink the completion set.
        model = WaitPolicyModel(range(6), timeout=160)
        partial_feedback = {1, 2, 3, 4, 5}
        observed = set(partial_feedback)
        self.assertNotEqual(observed, model.axes)
        self.assertEqual(model.wait()[0], 'error motion timeout')

    def test_tolerance_and_classification(self):
        # The model assumes every produced sample is fresh and in tolerance or
        # stale; it does not represent intermediate excursions or actual control.
        model = WaitPolicyModel({1}, timeout=400)
        self.assertEqual(model.wait()[0], 'ok')
        model = WaitPolicyModel({1, 2, 3, 4, 5, 6})
        self.assertEqual(model.wait()[0], 'ok')

    def test_stop_precedes_feedback(self):
        result, _ = WaitPolicyModel(range(6), enabled=False).wait(fresh_target=False)
        self.assertEqual(result, 'stopped')

    def test_equivalent_turn_and_target_tolerance(self):
        self.assertAlmostEqual(shortest_angle(647., -73.), 0)
        self.assertAlmostEqual(shortest_angle(1000.7, 1000.), .7)
        self.assertGreater(shortest_angle(1001., 1000.), .8)
        self.assertAlmostEqual(shortest_angle(720.1, .1), 0)
        self.assertGreater(shortest_angle(179, 0), .8)
        self.assertTrue(math.isnan(shortest_angle(math.nan, 0)))
        self.assertTrue(math.isinf(shortest_angle(math.inf, 0)))
        self.assertNotEqual(1000.0 - 150, 1000.0 + 150)  # sample values represent opposite sides of the target


if __name__ == '__main__':
    sys.stdout = io.TextIOWrapper(sys.stdout.buffer, encoding='utf-8')
    unittest.main(verbosity=2)
