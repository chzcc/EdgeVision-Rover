"""Validate a shareable M1 index without opening any referenced recordings.

Partial collections may use records with sample_id and status, or S01..S04
keys with a status string or record. Times use numeric ROS stamps or offsets.
"""

import argparse
import json
import math
import re
import sys
from pathlib import Path

_REQUIRED = ("sample_id", "commit", "calibration_id", "clock", "start", "end",
             "topics", "truth", "quality", "replay")
_TOPIC_FIELDS = ("topic", "type", "qos", "message_count", "frame_id")
_PRIVATE_PATH = re.compile(r"(?:[a-z]:)?[/\\]+(?:users|home)[/\\]+", re.I)
_SENSITIVE_FILE = re.compile(r"\.(?:pem|key)(?=$|[\s?#,;])", re.I)
_UNCOLLECTED = {"uncollected", "未验证", "未采集", "unverified"}
_SAMPLES = {"S01", "S02", "S03", "S04"}
_STATUS_FIELDS = {"status", "collection_status", "sample_status", "collection", "state"}
_TRUTH_FIELDS = {
    "static_truth", "motion_truth", "movement_truth", "dynamic_truth", "trajectory",
    "trajectory_truth", "motion_verified", "motion_truth_verified", "verified",
    "static", "motion", "trajectory_verified", "静止真值", "运动真值",
}


def _scan_metadata(data: dict, errors: list[str]) -> None:
    """Join status and truth by sample, even when recorded in separate sections."""
    missing = set()
    claimed = set()

    def scan(value, sample, field="", in_truth=False):
        in_truth = in_truth or field in _TRUTH_FIELDS
        if isinstance(value, dict):
            identifier = value.get("sample_id", value.get("id"))
            if isinstance(identifier, str) and ("sample_id" in value or identifier in _SAMPLES):
                sample = identifier
            if value.get("collected") is False:
                missing.add(sample)
            for key, child in value.items():
                if key in _SAMPLES:
                    # A keyed table changes the sample, preserving the column's meaning.
                    scan(child, key, field if field == "truth" else "status", in_truth)
                else:
                    scan(child, sample, key, in_truth)
            return
        if isinstance(value, list):
            for item in value:
                scan(item, sample, field, in_truth)
            return
        if isinstance(value, str):
            if _PRIVATE_PATH.search(value):
                errors.append("private user path in metadata")
            if _SENSITIVE_FILE.search(value.strip()):
                errors.append("sensitive file suffix in metadata")
            if field in ("uncollected", "uncollected_samples"):
                missing.add(value)
            label = value.strip().lower()
            if label in _UNCOLLECTED:
                if field in _STATUS_FIELDS or field == "truth":
                    missing.add(sample)
                return
            if label in ("", "false", "unknown"):
                return
            if label in ("static_truth", "静止真值") or (
                field in ("truth", "truth_type", "truth_status")
                and label in ("verified", "已验证", "static", "静止")
            ):
                claimed.add(sample)
        if in_truth and value is not None and value is not False:
            claimed.add(sample)

    scan(data, None)
    if missing & claimed:
        errors.append("uncollected sample cannot have static_truth or verified motion truth")


def validate_index(data: dict) -> list[str]:
    if not isinstance(data, dict):
        return ["index must be a JSON object"]
    errors = [f"missing field: {key}" for key in _REQUIRED if key not in data]
    start, end = data.get("start"), data.get("end")
    if not all(type(t) is int or (type(t) is float and math.isfinite(t)) for t in (start, end)):
        errors.append("start and end must be finite numbers")
    elif end < start:
        errors.append("end must be >= start")

    topics = data.get("topics")
    if not isinstance(topics, list) or not topics:
        errors.append("topics must be a non-empty list")
    else:
        for i, item in enumerate(topics):
            if not isinstance(item, dict):
                errors.append(f"topics[{i}] must be an object")
                continue
            for key in _TOPIC_FIELDS:
                if key not in item:
                    errors.append(f"topics[{i}] missing field: {key}")
            count = item.get("message_count")
            if type(count) is not int or count < 0:
                errors.append(f"topics[{i}].message_count must be a nonnegative integer")
            for key in ("topic", "type", "frame_id"):
                if key in item and not isinstance(item[key], str):
                    errors.append(f"topics[{i}].{key} must be a string")
            if "qos" in item and not isinstance(item["qos"], (str, dict)):
                errors.append(f"topics[{i}].qos must be a string or object")

    _scan_metadata(data, errors)
    return errors


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("index", type=Path)
    args = parser.parse_args()
    try:
        data = json.loads(args.index.read_text(encoding="utf-8"))
    except (OSError, ValueError) as exc:
        print(f"ERROR: cannot read index ({type(exc).__name__})", file=sys.stderr)
        return 1
    errors = validate_index(data)
    for message in errors:
        print(f"ERROR: {message}", file=sys.stderr)
    if errors:
        return 1
    print("OK: M1 dataset index")
    return 0


if __name__ == "__main__":
    sys.exit(main())
