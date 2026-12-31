"""Compare two JSON frame logs (arrays or objects containing a frames array).

End-to-end time sums serial stages per frame. Frame age includes queueing.
Percentiles interpolate between adjacent sorted samples at (n - 1) * p.
Agreement is one-to-one matches divided by the larger run's detection count.
Deltas are candidate minus reference, with reference self-agreement of 1.
"""

import argparse
import json
import math
import re
import sys
from collections import defaultdict
from pathlib import Path
from statistics import fmean

_PRIVATE = re.compile(r"[/\\]+(?:users|home)[/\\]+|\.(?:pem|key)\b", re.I)


def _scan(value):
    if isinstance(value, dict):
        for key, item in value.items():
            _scan(key)
            _scan(item)
    elif isinstance(value, (list, tuple)):
        for item in value:
            _scan(item)
    elif isinstance(value, str) and _PRIVATE.search(value):
        raise ValueError("private path or sensitive filename in inference log")


def _number(value):
    return type(value) in (int, float) and math.isfinite(value)


def _text(value):
    return isinstance(value, str) and bool(value.strip())


def _index(frames):
    _scan(frames)
    if isinstance(frames, dict):
        frames = frames.get("frames")
    if not isinstance(frames, (list, tuple)) or not frames:
        raise ValueError("expected a nonempty frame array")
    indexed = {}
    for frame in frames:
        if not isinstance(frame, dict) or not _text(frame.get("frame_id")):
            raise ValueError("expected a frame with a nonempty frame_id")
        if frame["frame_id"] in indexed:
            raise ValueError("duplicate frame_id")
        capture, consume = frame.get("capture_stamp_ns"), frame.get("consume_stamp_ns")
        if type(capture) is not int or type(consume) is not int or consume < capture:
            raise ValueError("expected ordered integer capture and consume stamps")
        stages = frame.get("stage_ms")
        if not isinstance(stages, dict) or not stages or any(
            not _text(k) or not _number(v) or v < 0 for k, v in stages.items()
        ):
            raise ValueError("expected named nonnegative stage timings")
        memory, dropped = frame.get("peak_rss_mib", 0), frame.get("dropped_frames", 0)
        if not _number(memory) or memory < 0 or type(dropped) is not int or dropped < 0:
            raise ValueError("invalid memory or dropped frame measurement")
        if not isinstance(frame.get("detections"), list):
            raise ValueError("expected detections array")
        for item in frame["detections"]:
            if not isinstance(item, dict) or not _text(item.get("category")):
                raise ValueError("missing detection category")
            box = item.get("bbox")
            if (not isinstance(box, (list, tuple)) or len(box) != 4 or not all(map(_number, box))
                    or box[0] >= box[2] or box[1] >= box[3]):
                raise ValueError("expected a finite, positive area bbox")
            if not _number(item.get("score")) or not 0 <= item["score"] <= 1:
                raise ValueError("expected a score in [0, 1]")
        indexed[frame["frame_id"]] = frame
    return indexed


def _iou(a, b):
    width = max(0, min(a[2], b[2]) - max(a[0], b[0]))
    height = max(0, min(a[3], b[3]) - max(a[1], b[1]))
    intersection = width * height
    area_a = (a[2] - a[0]) * (a[3] - a[1])
    area_b = (b[2] - b[0]) * (b[3] - b[1])
    return intersection / (area_a + area_b - intersection)


def _match(ref, cand, threshold):
    pairs = []
    for i, a in enumerate(ref):
        for j, b in enumerate(cand):
            if a["category"] == b["category"]:
                overlap = _iou(a["bbox"], b["bbox"])
                if overlap >= threshold:
                    pairs.append((overlap, i, j))
    used_ref, used_cand = set(), set()
    for overlap, i, j in sorted(pairs, reverse=True):
        if i not in used_ref and j not in used_cand:
            used_ref.add(i)
            used_cand.add(j)
            yield overlap


def _percentiles(samples):
    ordered = sorted(samples)

    def percentile(p):
        index = (len(ordered) - 1) * p
        lower = int(index)
        return ordered[lower] + (index - lower) * (ordered[math.ceil(index)] - ordered[lower])

    return {"p50_ms": percentile(0.50), "p95_ms": percentile(0.95)}


def _summary(frames):
    stages = defaultdict(list)
    totals, ages, stamps, memory, drops = [], [], [], [], []
    for frame in frames:
        for stage, elapsed in frame["stage_ms"].items():
            stages[stage].append(elapsed)
        totals.append(math.fsum(frame["stage_ms"].values()))
        stamps.append(frame["consume_stamp_ns"])
        ages.append((frame["consume_stamp_ns"] - frame["capture_stamp_ns"]) / 1e6)
        if "peak_rss_mib" in frame:
            memory.append(frame["peak_rss_mib"])
        if "dropped_frames" in frame:
            drops.append(frame["dropped_frames"])
    span = max(stamps) - min(stamps)
    return {
        "stages": {stage: _percentiles(times) for stage, times in stages.items()},
        "end_to_end": _percentiles(totals),
        "frame_age_p95_ms": _percentiles(ages)["p95_ms"],
        "effective_fps": (len(stamps) - 1) * 1e9 / span if span else None,
        "peak_rss_mib": max(memory, default=None),
        "dropped_frames": sum(drops) if drops else None,
    }


def compare_runs(reference_frames, candidate_frames, *, iou_threshold=0.5, min_agreement=0.95) -> dict:
    """Align by frame ID and retain missing frames even if their detection list is empty."""
    for threshold in (iou_threshold, min_agreement):
        if not _number(threshold) or not 0 <= threshold <= 1:
            raise ValueError("thresholds must be in [0, 1]")
    ref, cand = _index(reference_frames), _index(candidate_frames)
    ref_count = cand_count = 0
    overlaps, mismatches = [], []
    for key in sorted(ref.keys() | cand.keys()):
        a = ref[key]["detections"] if key in ref else []
        b = cand[key]["detections"] if key in cand else []
        ref_count += len(a)
        cand_count += len(b)
        matches = list(_match(a, b, iou_threshold))
        overlaps.extend(matches)
        if key not in ref or key not in cand or not len(a) == len(b) == len(matches):
            mismatches.append(key)

    denominator = max(ref_count, cand_count)
    agreement = len(overlaps) / denominator if denominator else 1.0
    baseline, candidate = _summary(ref.values()), _summary(cand.values())
    old = baseline["end_to_end"]["p95_ms"]
    new = candidate["end_to_end"]["p95_ms"]
    old_mem, new_mem = baseline["peak_rss_mib"], candidate["peak_rss_mib"]
    return {
        "reference": baseline, "candidate": candidate,
        "agreement_rate": agreement, "mean_iou": fmean(overlaps) if overlaps else None,
        "matched_detections": len(overlaps), "reference_detections": ref_count,
        "candidate_detections": cand_count, "mismatched_frame_ids": mismatches,
        "speedup_ratio": old / new if new else None,
        "frame_age_delta_ms": candidate["frame_age_p95_ms"] - baseline["frame_age_p95_ms"],
        "memory_delta_mib": new_mem - old_mem if None not in (new_mem, old_mem) else None,
        "agreement_delta": agreement - 1.0,
        "is_negative_result": new > old or agreement < min_agreement,
    }


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("reference", type=Path)
    parser.add_argument("candidate", type=Path)
    parser.add_argument("--json", action="store_true")
    args = parser.parse_args()
    try:
        report = compare_runs(json.loads(args.reference.read_text(encoding="utf-8-sig")),
                              json.loads(args.candidate.read_text(encoding="utf-8-sig")))
    except OSError:
        parser.error("unable to read input logs")
    except ValueError as error:
        parser.error(str(error))
    if args.json:
        print(json.dumps(report, ensure_ascii=False, allow_nan=False))
    else:
        for key, value in report.items():
            print(f"{key}: {value}")
    return 0


if __name__ == "__main__":
    sys.stdout.reconfigure(encoding="utf-8")
    raise SystemExit(main())
