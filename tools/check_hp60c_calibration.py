"""Evaluate a sanitized HP60C plane, edge and frame timestamp summary."""

import argparse
import json
import math
import re
import sys
from pathlib import Path
from statistics import fmean

ROOT = Path(__file__).resolve().parents[1]
if __name__ == "__main__":
    sys.dont_write_bytecode = True
sys.path.insert(0, str(ROOT / "src"))

from rover_perception.geometry import CameraIntrinsics, check_rgb_depth_sync, raw_to_depth_m

SYNTHETIC_LABEL = "[SYNTHETIC / 离线合成输入，非实车结果]"
_PRIVATE_PATH = re.compile(r"[/\\]+(?:users|home)[/\\]+", re.IGNORECASE)
_SENSITIVE_SUFFIX = re.compile(r"\.(?:pem|key)(?=$|[^\w.-])", re.IGNORECASE)


def reject_private_metadata(value: object) -> None:
    """Scan both JSON keys and values without echoing sensitive strings."""
    if isinstance(value, dict):
        for key, item in value.items():
            reject_private_metadata(key)
            reject_private_metadata(item)
    elif isinstance(value, list):
        for item in value:
            reject_private_metadata(item)
    elif isinstance(value, str):
        if _PRIVATE_PATH.search(value) or _SENSITIVE_SUFFIX.search(value):
            raise ValueError("private path or sensitive file suffix in input metadata")


def _finite(value: object, field: str) -> float:
    if type(value) not in (int, float) or not math.isfinite(value):
        raise ValueError(f"{field} must be a finite number")
    return value


def _list(value: object, field: str) -> list:
    if not isinstance(value, list):
        raise ValueError(f"{field} must be a list")
    return value


def _uv(value: object) -> tuple[float, float]:
    if not isinstance(value, list) or len(value) != 2:
        raise ValueError("expected a two-coordinate pixel list")
    return _finite(value[0], "u"), _finite(value[1], "v")


def _percentile_95(values: list[float]) -> float | None:
    if not values:
        return None
    ordered = sorted(values)
    position = 0.95 * (len(ordered) - 1)
    low = math.floor(position)
    high = math.ceil(position)
    return ordered[low] + (ordered[high] - ordered[low]) * (position - low)


def evaluate_hp60c_capture(
    data: dict,
    *,
    max_depth_error_m: float = 0.08,
    max_edge_offset_px: float = 2.0,
    max_skew_ms: float = 33.0,
) -> dict:
    if not isinstance(data, dict):
        raise ValueError("capture must be a JSON object")
    reject_private_metadata(data)
    for field, limit in (("max_depth_error_m", max_depth_error_m),
                         ("max_edge_offset_px", max_edge_offset_px), ("max_skew_ms", max_skew_ms)):
        if _finite(limit, field) < 0:
            raise ValueError(f"{field} must be nonnegative")
    calibration_id = data.get("calibration_id")
    if not isinstance(calibration_id, str) or not calibration_id.strip():
        raise ValueError("calibration_id must be nonempty text")
    # The scalar depth conversion needs scale and limits only.
    intrinsics = CameraIntrinsics(
        1, 1, 0, 0, 1, 1,
        _finite(data.get("depth_scale_m_per_unit"), "depth_scale_m_per_unit"),
        _finite(data.get("min_depth_m"), "min_depth_m"),
        _finite(data.get("max_depth_m"), "max_depth_m"), calibration_id,
    )

    trials = []
    unit_mismatch = False
    for trial in _list(data.get("plane_trials"), "plane_trials"):
        if not isinstance(trial, dict):
            raise ValueError("each plane trial must be an object")
        distance = _finite(trial.get("true_distance_m"), "true_distance_m")
        if distance <= 0:
            raise ValueError("true_distance_m must be positive")
        raw_samples = _list(trial.get("raw_depth_samples"), "raw_depth_samples")
        if any(type(raw) not in (int, float) for raw in raw_samples):
            raise ValueError("raw_depth_samples must contain numbers")

        # Use the finite raw readings before applying the calibrated depth limits.
        finite_raw = [raw for raw in raw_samples if math.isfinite(raw)]
        if finite_raw:
            ratio = fmean(finite_raw) * intrinsics.depth_scale_m_per_unit / distance
            unit_mismatch |= 500 <= ratio <= 2000 or 0.0005 <= ratio <= 0.002

        errors = []
        for raw in raw_samples:
            depth_m = raw_to_depth_m(raw, intrinsics)
            if depth_m is not None:
                errors.append(depth_m - distance)
        absolute_errors = [abs(error) for error in errors]
        trials.append({
            "true_distance_m": distance,
            "sample_count": len(raw_samples),
            "valid_count": len(errors),
            "invalid_ratio": (len(raw_samples) - len(errors)) / len(raw_samples) if raw_samples else None,
            "mean_error_m": fmean(absolute_errors) if errors else None,
            "signed_bias_m": fmean(errors) if errors else None,
            "max_error_m": max(absolute_errors, default=None),
        })

    offsets = []
    for pair in _list(data.get("edge_alignment_pairs"), "edge_alignment_pairs"):
        if not isinstance(pair, dict):
            raise ValueError("each edge alignment pair must be an object")
        offset = math.dist(_uv(pair.get("rgb_uv")), _uv(pair.get("depth_uv")))
        offsets.append(_finite(offset, "edge offset"))
    max_offset = max(offsets, default=None)

    skews = []
    out_of_sync = 0
    for pair in _list(data.get("frame_pair_stamps_ns"), "frame_pair_stamps_ns"):
        if not isinstance(pair, list) or len(pair) != 2:
            raise ValueError("expected two ROS nanosecond stamps per frame pair")
        sync = check_rgb_depth_sync(*pair, max_skew_ms=max_skew_ms)
        skews.append(sync.skew_ms)
        out_of_sync += not sync.in_sync

    recommended = (
        bool(trials and offsets and skews) and not unit_mismatch
        and all(trial["valid_count"] and trial["max_error_m"] <= max_depth_error_m for trial in trials)
        and max_offset <= max_edge_offset_px and out_of_sync == 0
    )
    return {
        "calibration_id": calibration_id,
        "plane_trials": trials,
        "depth_unit_mismatch_suspected": unit_mismatch,
        "edge_alignment": {"mean_offset_px": fmean(offsets) if offsets else None, "max_offset_px": max_offset},
        "frame_sync": {"mean_skew_ms": fmean(skews) if skews else None,
                       "p95_skew_ms": _percentile_95(skews), "max_skew_ms": max(skews, default=None),
                       "out_of_sync_count": out_of_sync},
        "recommended_depth_registered": recommended,
    }


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("capture", type=Path)
    parser.add_argument("--json", action="store_true")
    args = parser.parse_args()
    try:
        data = json.loads(args.capture.read_text(encoding="utf-8"))
    except (OSError, ValueError):
        print("ERROR: cannot read capture JSON", file=sys.stderr)
        return 1
    try:
        result = evaluate_hp60c_capture(data)
    except (ValueError, OverflowError) as error:
        print(f"ERROR: {error}", file=sys.stderr)
        return 1

    if args.json:
        print(json.dumps({"label": SYNTHETIC_LABEL, **result}, ensure_ascii=False))
    else:
        print(SYNTHETIC_LABEL)
        print(f"calibration_id={result['calibration_id']}")
        for trial in result["plane_trials"]:
            print(" ".join(f"{key}={value}" for key, value in trial.items()))
        for key in ("depth_unit_mismatch_suspected", "edge_alignment", "frame_sync",
                    "recommended_depth_registered"):
            print(f"{key}={result[key]}")
    return 0 if result["recommended_depth_registered"] else 1


if __name__ == "__main__":
    sys.stdout.reconfigure(encoding="utf-8")
    raise SystemExit(main())
