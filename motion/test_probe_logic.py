"""位置模式松紧探测的无硬件单元测试。"""

from __future__ import annotations

import unittest
from unittest.mock import patch

import numpy as np

from motion import motion_runtime as mr
from motion.calibrate_probe import build_calibration


def _baseline() -> dict:
    return {
        "sample_count": 10,
        "median": {
            "fb_joint_cToq": np.zeros(7),
            "fb_joint_sToq": np.zeros(7),
            "est_joint_force": np.zeros(7),
            "est_cart_fn": np.zeros(6),
        },
        "mad": {
            "fb_joint_cToq": np.ones(7) * 0.01,
            "fb_joint_sToq": np.ones(7) * 0.01,
            "est_joint_force": np.ones(7) * 0.01,
            "est_cart_fn": np.ones(6) * 0.01,
        },
        "valid_signal_count": {},
        "gripper_pos": 0.0,
    }


def _snapshot(*, load: float = 0.0, gripper_pos: float = 0.0) -> dict:
    return {
        "state": 1,
        "err_code": 0,
        "fb_joint_cToq": np.ones(7) * load,
        "fb_joint_sToq": np.ones(7) * load,
        "est_joint_force": np.ones(7) * load,
        "est_cart_fn": np.ones(6) * load,
        "gripper_pos": gripper_pos,
    }


class ProbeClassificationTests(unittest.TestCase):
    def test_any_free_direction_means_loose(self) -> None:
        records = [{"status": "FREE"}, {"status": "TENSION"}]
        verdict, reason = mr.classify_probe_directions(
            records,
            calibration={},
            mode="classify",
        )
        self.assertEqual((verdict, reason), ("loose", "free_direction"))

    def test_free_direction_after_tension_means_loose(self) -> None:
        verdict, reason = mr.classify_probe_directions(
            [{"status": "TENSION"}, {"status": "FREE"}],
            calibration={},
            mode="classify",
        )
        self.assertEqual((verdict, reason), ("loose", "free_direction"))

    def test_free_segment_before_late_tension_means_loose(self) -> None:
        records = [
            {
                "status": "TENSION",
                "segments": [{"status": "FREE"}, {"status": "TENSION"}],
            },
            {"status": "TENSION", "segments": [{"status": "TENSION"}]},
        ]
        verdict, reason = mr.classify_probe_directions(
            records,
            calibration={},
            mode="classify",
        )
        self.assertEqual((verdict, reason), ("loose", "free_direction"))

    def test_single_tension_is_incomplete(self) -> None:
        verdict, reason = mr.classify_probe_directions(
            [{"status": "TENSION"}],
            calibration={},
            mode="classify",
        )
        self.assertEqual((verdict, reason), ("unknown", "incomplete_probe"))

    def test_two_tension_directions_are_tight_and_marked_both_blocked(self) -> None:
        verdict, reason = mr.classify_probe_directions(
            [{"status": "TENSION"}, {"status": "TENSION"}],
            calibration={},
            mode="classify",
        )
        self.assertEqual((verdict, reason), ("tight", "both_blocked"))

    def test_ambiguous_is_unknown(self) -> None:
        verdict, reason = mr.classify_probe_directions(
            [{"status": "AMBIGUOUS"}, {"status": "AMBIGUOUS"}],
            calibration={"max_expected_slack_mm": 5.0},
            mode="classify",
        )
        self.assertEqual((verdict, reason), ("unknown", "ambiguous_or_invalid"))

    def test_invalid_takes_priority_over_free(self) -> None:
        verdict, reason = mr.classify_probe_directions(
            [{"status": "FREE"}, {"status": "INVALID"}],
            calibration={},
            mode="classify",
        )
        self.assertEqual((verdict, reason), ("unknown", "ambiguous_or_invalid"))


class ProbeMonitorTests(unittest.TestCase):
    def setUp(self) -> None:
        self._old_consecutive = mr.CONFIG["probe_event_consecutive"]
        self._old_slip = mr.CONFIG["probe_gripper_slip_pos"]
        mr.CONFIG["probe_event_consecutive"] = 3
        mr.CONFIG["probe_gripper_slip_pos"] = 50

    def tearDown(self) -> None:
        mr.CONFIG["probe_event_consecutive"] = self._old_consecutive
        mr.CONFIG["probe_gripper_slip_pos"] = self._old_slip

    def test_requires_consecutive_load_samples(self) -> None:
        baseline = _baseline()
        thresholds = {key: np.ones_like(value) for key, value in baseline["median"].items()}
        monitor = mr._ProbeMonitor(baseline, thresholds)
        monitor(_snapshot(load=2.0))
        monitor(_snapshot(load=0.0))
        monitor(_snapshot(load=2.0))
        monitor(_snapshot(load=2.0))
        with self.assertRaises(mr.ProbeStopRequested):
            monitor(_snapshot(load=2.0))

    def test_record_mode_logs_load_without_threshold_stop(self) -> None:
        baseline = _baseline()
        thresholds = {key: np.ones_like(value) for key, value in baseline["median"].items()}
        monitor = mr._ProbeMonitor(baseline, thresholds, event_enabled=False)
        for _ in range(5):
            monitor(_snapshot(load=100.0))
        self.assertGreater(monitor.max_score, 1.0)
        self.assertEqual(monitor.consecutive, 0)

    def test_persistent_event_uses_time_and_sample_count(self) -> None:
        baseline = _baseline()
        thresholds = {key: np.ones_like(value) for key, value in baseline["median"].items()}
        monitor = mr._ProbeMonitor(
            baseline,
            thresholds,
            required_consecutive=3,
            required_duration_s=0.2,
        )
        monitor(_snapshot(load=2.0) | {"timestamp": 10.0})
        monitor(_snapshot(load=2.0) | {"timestamp": 10.1})
        with self.assertRaises(mr.ProbeStopRequested):
            monitor(_snapshot(load=2.0) | {"timestamp": 10.25})

    def test_gripper_slip_is_invalid(self) -> None:
        baseline = _baseline()
        thresholds = {key: np.ones_like(value) for key, value in baseline["median"].items()}
        monitor = mr._ProbeMonitor(baseline, thresholds)
        with self.assertRaises(mr.ProbeFeedbackInvalid):
            monitor(_snapshot(gripper_pos=100.0))

    def test_missing_signal_is_invalid(self) -> None:
        baseline = _baseline()
        thresholds = {key: np.ones_like(value) for key, value in baseline["median"].items()}
        monitor = mr._ProbeMonitor(baseline, thresholds)
        sample = _snapshot()
        sample["est_cart_fn"] = None
        with self.assertRaises(mr.ProbeFeedbackInvalid):
            monitor(sample)

    def test_non_position_robot_state_is_invalid(self) -> None:
        baseline = _baseline()
        thresholds = {key: np.ones_like(value) for key, value in baseline["median"].items()}
        monitor = mr._ProbeMonitor(baseline, thresholds)
        sample = _snapshot()
        sample["state"] = 2
        with self.assertRaises(mr.ProbeFeedbackInvalid):
            monitor(sample)

    def test_calibrated_scalar_threshold_is_applied_to_vector_signal(self) -> None:
        baseline = _baseline()
        thresholds = mr._probe_signal_thresholds(
            baseline,
            {"signal_thresholds": {"est_cart_fn": 2.0}},
        )
        scores = mr._probe_signal_scores(
            _snapshot(load=0.0) | {"est_cart_fn": np.array([2.0, 0.0, 0.0, 0.0, 0.0, 0.0])},
            baseline,
            thresholds,
        )
        self.assertAlmostEqual(scores["est_cart_fn"], 1.0)

    def test_disabled_calibration_signals_are_not_fallback_enabled(self) -> None:
        baseline = _baseline()
        thresholds = mr._probe_signal_thresholds(
            baseline,
            {
                "signal_thresholds": {"fb_joint_sToq": 1.5},
                "disabled_signals": ["fb_joint_cToq", "est_cart_fn"],
            },
        )
        self.assertEqual(sorted(thresholds), ["est_joint_force", "fb_joint_sToq"])


class ProbeCalibrationTests(unittest.TestCase):
    def test_build_calibration_uses_loose_peak_distribution(self) -> None:
        def log(peak: float) -> dict:
            return {
                "schema_version": 1,
                "baseline": {"median": {"fb_joint_sToq": [0.0] * 7}},
                "directions": [
                    {
                        "segments": [
                            {
                                "status": "FREE",
                                "samples": [{"fb_joint_sToq": [peak] * 7}],
                            },
                        ]
                    }
                ],
            }

        def tight_log(peak: float) -> dict:
            return {
                "schema_version": 1,
                "baseline": {"median": {"fb_joint_sToq": [0.0] * 7}},
                "directions": [
                    {
                        "segments": [
                            {
                                "status": "TENSION",
                                "samples": [{"fb_joint_sToq": [peak] * 7}],
                            },
                        ]
                    }
                ],
            }

        calibration = build_calibration(
            [log(1.0), log(1.2), log(0.8)],
            [tight_log(5.0)],
            max_expected_slack_mm=5.0,
        )
        self.assertIn("fb_joint_sToq", calibration["signal_thresholds"])
        self.assertGreaterEqual(calibration["signal_thresholds"]["fb_joint_sToq"], 1.2)
        self.assertEqual(calibration["max_expected_slack_mm"], 5.0)

    def test_calibration_ignores_late_loose_tension(self) -> None:
        def log(free_peak: float, late_peak: float) -> dict:
            return {
                "schema_version": 1,
                "baseline": {"median": {"fb_joint_sToq": [0.0] * 7}},
                "directions": [
                    {
                        "segments": [
                            {"status": "FREE", "samples": [{"fb_joint_sToq": [free_peak] * 7}]},
                            {"status": "TENSION", "samples": [{"fb_joint_sToq": [late_peak] * 7}]},
                        ]
                    }
                ],
            }

        tight = {
            "schema_version": 1,
            "baseline": {"median": {"fb_joint_sToq": [0.0] * 7}},
            "directions": [
                {"segments": [{"status": "TENSION", "samples": [{"fb_joint_sToq": [3.0] * 7}]}]}
            ],
        }
        calibration = build_calibration(
            [log(1.0, 20.0), log(1.1, 30.0)],
            [tight],
            max_expected_slack_mm=5.0,
        )
        self.assertLess(calibration["signal_thresholds"]["fb_joint_sToq"], 2.0)


class ProbeBaselineTests(unittest.TestCase):
    def test_baseline_rejects_unstable_feedback(self) -> None:
        samples = []
        for index in range(10):
            sample = _snapshot(load=0.0)
            if index >= 7:
                sample["fb_joint_sToq"] = np.ones(7) * 100.0
            samples.append(sample)
        with patch.dict(
            mr.CONFIG,
            {"probe_baseline_jump_sigma": 12.0, "probe_baseline_outlier_ratio": 0.2},
        ):
            with self.assertRaises(mr.ProbeFeedbackInvalid):
                mr._probe_baseline(samples)

    def test_baseline_rejects_missing_feedback_signal(self) -> None:
        samples = [_snapshot(load=0.0) for _ in range(10)]
        for sample in samples:
            sample["est_cart_fn"] = None
        with self.assertRaises(mr.ProbeFeedbackInvalid):
            mr._probe_baseline(samples)


class ProbeDirectionFlowTests(unittest.TestCase):
    def test_tension_in_first_direction_still_probes_second_direction(self) -> None:
        baseline = _baseline()
        segment_results = [
            {
                "status": "TENSION",
                "reason": "load_threshold",
                "progress": 0.4,
                "onset_progress_mm": 0.4,
            },
            {
                "status": "FREE",
                "reason": "segment_complete",
                "progress": 1.0,
                "onset_progress_mm": None,
            },
        ]
        with patch.dict(
            mr.CONFIG,
            {
                "probe_mode": "classify",
                "probe_step_schedule_mm": (1.0,),
                "probe_mm": 1.0,
            },
        ), patch.object(mr, "read_flange_xyzabc", return_value=[0.0] * 6), patch.object(
            mr, "_capture_probe_samples", return_value=[_snapshot()]
        ), patch.object(mr, "_probe_baseline", return_value=baseline), patch.object(
            mr, "_load_probe_calibration", return_value={}
        ), patch.object(mr, "_probe_signal_thresholds", return_value={}), patch.object(
            mr, "_probe_one_segment", side_effect=segment_results
        ) as probe_segment, patch.object(mr, "_return_to_pose") as return_to_pose, patch.object(
            mr, "_probe_write_log"
        ):
            verdict = mr.run_z_loose_probe(
                object(),
                object(),
                object(),
                arm="B",
                arm_index=1,
                hold_xyzabc=[0.0] * 6,
            )

        self.assertEqual(verdict, "loose")
        self.assertEqual(probe_segment.call_count, 2)
        self.assertEqual(return_to_pose.call_count, 2)


class ProbeSamplingTests(unittest.TestCase):
    def test_cart_wait_passes_gripper_to_feedback_sampler(self) -> None:
        robot = object()
        kk = object()
        dcss = object()
        gripper = object()
        snapshot = {"pose_xyzabc": np.zeros(6)}
        with patch.object(mr, "read_probe_feedback", return_value=snapshot) as read:
            self.assertTrue(
                mr.wait_cart_near(
                    robot,
                    kk,
                    dcss,
                    0,
                    [0.0] * 6,
                    tol_mm=0.1,
                    timeout_s=0.1,
                    sample_callback=lambda _: None,
                    sample_gripper=gripper,
                )
            )
        read.assert_called_once_with(robot, kk, dcss, 0, gripper)

    def test_probe_baseline_failure_returns_unknown_and_logs(self) -> None:
        with patch.dict(mr.CONFIG, {"probe_mode": "record"}), patch.object(
            mr, "read_flange_xyzabc", return_value=[0.0] * 6
        ), patch.object(
            mr,
            "_capture_probe_samples",
            side_effect=mr.ProbeFeedbackInvalid("subscribe failed"),
        ), patch.object(mr, "_probe_write_log") as write_log:
            verdict = mr.run_z_loose_probe(
                object(),
                object(),
                object(),
                arm="B",
                arm_index=1,
                hold_xyzabc=[0.0] * 6,
            )
        self.assertEqual(verdict, "unknown")
        record = write_log.call_args.args[0]
        self.assertEqual(record["baseline_samples"], [])
        self.assertIn("baseline_invalid", record["error"])


if __name__ == "__main__":
    unittest.main()
