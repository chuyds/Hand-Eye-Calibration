"""从已标注的探测记录生成位置模式负载阈值。

用法示例：
    python -m motion.calibrate_probe \
        --loose-dir data/probe_runs/losse_3 data/probe_runs/losse_4 \
        --tight-dir data/probe_runs/tight_3 data/probe_runs/tight_4 \
        --output data/probe_calibration.json \
        --max-expected-slack-mm 5
"""

from __future__ import annotations

import argparse
import json
from pathlib import Path

import numpy as np

from motion.motion_runtime import _PROBE_SIGNAL_KEYS


def _load_logs(directory: Path) -> list[dict]:
    logs: list[dict] = []
    for path in sorted(directory.glob("*.json")):
        try:
            data = json.loads(path.read_text(encoding="utf-8"))
        except (OSError, json.JSONDecodeError) as exc:
            raise RuntimeError(f"无法读取探测记录 {path}: {exc}") from exc
        if not isinstance(data, dict) or data.get("schema_version") != 1:
            raise RuntimeError(f"探测记录格式不支持: {path}")
        logs.append(data)
    return logs


def _signal_peaks(
    logs: list[dict],
    key: str,
    *,
    segment_statuses: set[str] | None = None,
) -> np.ndarray:
    """Return one peak per run, optionally restricted to segment statuses.

    Loose records can become loaded after their slack is consumed. Those late
    samples must not be used to define the FREE response distribution.
    """
    peaks: list[float] = []
    for log in logs:
        baseline = log.get("baseline", {}).get("median", {}).get(key)
        if baseline is None:
            continue
        center = np.asarray(baseline, dtype=np.float64).reshape(-1)
        run_peak = 0.0
        for direction in log.get("directions", []):
            for segment in direction.get("segments", []):
                if segment_statuses is not None and segment.get("status") not in segment_statuses:
                    continue
                for sample in segment.get("samples", []):
                    value = sample.get(key)
                    if value is None:
                        continue
                    vector = np.asarray(value, dtype=np.float64).reshape(-1)
                    if vector.size != center.size or not np.all(np.isfinite(vector)):
                        continue
                    delta = vector - center
                    if key == "est_cart_fn":
                        signal_value = float(np.linalg.norm(delta[:3]))
                    else:
                        signal_value = float(np.max(np.abs(delta)))
                    run_peak = max(run_peak, signal_value)
        if run_peak > 0.0:
            peaks.append(run_peak)
    return np.asarray(peaks, dtype=np.float64)


def build_calibration(
    loose_logs: list[dict],
    tight_logs: list[dict],
    *,
    max_expected_slack_mm: float,
) -> dict:
    if not loose_logs or not tight_logs:
        raise ValueError("loose 和 tight 记录都至少需要一份")
    if not np.isfinite(max_expected_slack_mm) or max_expected_slack_mm < 0:
        raise ValueError("max_expected_slack_mm 必须是有限非负数")
    signal_thresholds: dict[str, float] = {}
    disabled_signals: list[str] = []
    diagnostics: dict[str, dict[str, float | int | str]] = {}
    for key in _PROBE_SIGNAL_KEYS:
        free_peaks = _signal_peaks(loose_logs, key, segment_statuses={"FREE"})
        tight_peaks = _signal_peaks(tight_logs, key, segment_statuses={"TENSION"})
        if free_peaks.size == 0 or tight_peaks.size == 0:
            disabled_signals.append(key)
            diagnostics[key] = {
                "loose_peak_count": int(free_peaks.size),
                "tight_peak_count": int(tight_peaks.size),
                "loose_peak_q95": 0.0,
                "tight_peak_min": float(np.min(tight_peaks)) if tight_peaks.size else 0.0,
                "threshold": 0.0,
                "enabled": 0,
                "reason": "insufficient_labeled_segments",
            }
            continue
        free_median = float(np.median(free_peaks))
        free_mad = float(np.median(np.abs(free_peaks - free_median)))
        free_q95 = float(np.percentile(free_peaks, 95.0))
        threshold = max(free_q95, free_median + 3.0 * 1.4826 * free_mad)
        tight_min = float(np.min(tight_peaks))
        separation_ratio = float(tight_min / max(threshold, 1e-9))
        if tight_min <= threshold or separation_ratio < 1.05:
            disabled_signals.append(key)
            enabled = 0
            reason = "insufficient_separation"
        else:
            signal_thresholds[key] = max(threshold, 1e-9)
            enabled = 1
            reason = "separated"
        diagnostics[key] = {
            "loose_peak_count": int(free_peaks.size),
            "tight_peak_count": int(tight_peaks.size),
            "loose_peak_q95": free_q95,
            "tight_peak_min": tight_min,
            "threshold": signal_thresholds.get(key, max(threshold, 1e-9)),
            "separation_ratio": separation_ratio,
            "enabled": enabled,
            "reason": reason,
        }
    if not signal_thresholds:
        raise ValueError("记录中没有松/紧分离的反馈信号")
    return {
        "schema_version": 1,
        "signal_thresholds": signal_thresholds,
        "disabled_signals": disabled_signals,
        "max_expected_slack_mm": float(max_expected_slack_mm),
        "loose_log_count": len(loose_logs),
        "tight_log_count": len(tight_logs),
        "diagnostics": diagnostics,
    }


def parse_arguments() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description="Generate probe thresholds from labeled traces.")
    parser.add_argument(
        "--loose-dir",
        type=Path,
        nargs="+",
        required=True,
        help="一个或多个已知松线缆 JSON 记录目录",
    )
    parser.add_argument(
        "--tight-dir",
        type=Path,
        nargs="+",
        required=True,
        help="一个或多个已知紧线缆 JSON 记录目录",
    )
    parser.add_argument("--output", type=Path, required=True, help="输出 probe_calibration.json")
    parser.add_argument(
        "--max-expected-slack-mm",
        type=float,
        required=True,
        help="现场确认的已连接线缆最大松弛长度（mm）",
    )
    return parser.parse_args()


def main() -> None:
    args = parse_arguments()
    loose_logs = [log for directory in args.loose_dir for log in _load_logs(directory)]
    tight_logs = [log for directory in args.tight_dir for log in _load_logs(directory)]
    calibration = build_calibration(
        loose_logs,
        tight_logs,
        max_expected_slack_mm=args.max_expected_slack_mm,
    )
    args.output.parent.mkdir(parents=True, exist_ok=True)
    args.output.write_text(
        json.dumps(calibration, ensure_ascii=False, indent=2),
        encoding="utf-8",
    )
    print(f"[probe-calibration] wrote {args.output}")
    for key, item in calibration["diagnostics"].items():
        print(
            f"[probe-calibration] {key}: threshold={item['threshold']:.6g} "
            f"loose_q95={item['loose_peak_q95']:.6g} "
            f"tight_min={item['tight_peak_min']:.6g} "
            f"enabled={bool(item.get('enabled', 0))}"
        )


if __name__ == "__main__":
    main()
