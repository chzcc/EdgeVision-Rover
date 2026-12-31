"""Score the 18-column trial log using the first-edition evaluation protocol."""

import argparse
import csv
import json
import math
import re
import sys
from collections import defaultdict
from itertools import zip_longest
from pathlib import Path
from statistics import fmean

LABEL = "[SYNTHETIC / 合成数据，非实车结果]"
FIELDS = (
    "layout", "round", "run_id", "commit", "map_id", "revision", "budget_s", "truth_id",
    "confirmed_id", "search_status", "return_requested", "return_status", "manual_takeover",
    "time_to_confirm_s", "total_s", "path_m", "evidence_id", "notes",
)
_PRIVATE = re.compile(r"[/\\]+(?:users|home)[/\\]+|\.(?:pem|key)\b", re.I)
_CLARIFICATIONS = {"NEEDS_CLARIFICATION", "NEED_CLARIFICATION", "CLARIFICATION_REQUESTED",
                   "REQUEST_CLARIFICATION", "CLARIFICATION_REQUIRED", "AMBIGUOUS"}


def _flag(cell: str) -> bool | None:
    value = cell.strip().lower()
    if not value:
        return None
    if value in {"true", "yes", "1"}:
        return True
    if value in {"false", "no", "0"}:
        return False
    raise ValueError("invalid trial flag")


def _measurement(cell: str) -> float | None:
    if not cell.strip():
        return None
    value = float(cell)
    if not math.isfinite(value) or value < 0:
        raise ValueError("expected finite nonnegative measurement")
    return value


def _rate(count: int, total: int) -> float | None:
    return count / total if total else None


def _confirmation(count: int, total: int) -> dict:
    return {"correct": count, "total": total, "correct_confirmation_rate": _rate(count, total)}


def _mean_saving(pairs, field: str) -> float | None:
    savings = []
    for a, b in pairs:
        first = _measurement(a.get(field, ""))
        revisit = _measurement(b.get(field, ""))
        if first is not None and revisit is not None:
            savings.append(first - revisit)
    return fmean(savings) if savings else None


def score_rows(rows: list[dict[str, str]]) -> dict:
    totals = dict.fromkeys("ABC", 0)
    correct = dict.fromkeys("ABC", 0)
    false_present = false_d = takeovers = clarifications = 0
    autonomous = requested = returned = 0
    pairs = defaultdict(lambda: {"A": [], "B": []})

    for line, row in enumerate(rows, 2):
        if any(not isinstance(cell, str) or _PRIVATE.search(cell) for cell in row.values()):
            raise ValueError(f"row {line}: malformed or private cell")
        r = row.get("round")
        if r not in ("A", "B", "C", "D"):
            raise ValueError(f"row {line}: unknown round")
        status = row.get("search_status", "")
        truth = row.get("truth_id", "")
        confirmed = row.get("confirmed_id", "")
        success = status == "CONFIRMED" and bool(truth.strip()) and confirmed == truth
        manual = _flag(row.get("manual_takeover", ""))
        returning = _flag(row.get("return_requested", ""))
        home = row.get("return_status") == "SUCCEEDED"
        takeovers += manual is True
        clarifications += status in _CLARIFICATIONS
        requested += returning is True
        returned += returning is True and home
        if r == "D":
            false_d += status == "CONFIRMED" or bool(confirmed)
            continue

        totals[r] += 1
        correct[r] += success
        false_present += status == "CONFIRMED" and not success
        if success and manual is False and (returning is False or home):
            autonomous += 1
        if r in ("A", "B"):
            layout = row.get("layout", "")
            if not layout.strip():
                raise ValueError(f"row {line}: missing layout for pairing")
            pairs[layout][r].append(row if success else None)

    # Repeated trials within a layout pair in input order, including failures.
    successful_pairs = []
    failures = 0
    for group in pairs.values():
        for a, b in zip_longest(group["A"], group["B"]):
            if a is None or b is None:
                failures += 1
            else:
                successful_pairs.append((a, b))

    total = sum(totals.values())
    return {
        "by_round": {r: _confirmation(correct[r], totals[r]) for r in totals},
        "target_present": _confirmation(sum(correct.values()), total),
        "false_confirmations_target_present": false_present,
        "false_confirmations_d": false_d,
        "manual_takeovers": takeovers,
        "clarifications_requested": clarifications,
        "autonomous_completed": autonomous,
        "autonomous_completion_rate": _rate(autonomous, total),
        "return_succeeded": returned,
        "return_requested_count": requested,
        "return_success_rate": _rate(returned, requested),
        "paired_success_count": len(successful_pairs),
        "unpaired_failure_count": failures,
        "mean_time_saved_s": _mean_saving(successful_pairs, "time_to_confirm_s"),
        "mean_path_saved_m": _mean_saving(successful_pairs, "path_m"),
    }


def score_csv(path: Path) -> dict:
    with path.open(encoding="utf-8-sig", newline="") as stream:
        reader = csv.DictReader(stream, strict=True)
        if reader.fieldnames != list(FIELDS):
            raise ValueError("expected the exact header from examples/trials.csv")
        return score_rows(list(reader))


def print_summary(scores: dict) -> None:
    counts = {**scores["by_round"], "A+B+C": scores["target_present"]}
    print("Correct confirmations:", "  ".join(
        f"{r} {c['correct']}/{c['total']}" for r, c in counts.items()
    ))
    print(f"False confirmations: A+B+C {scores['false_confirmations_target_present']}, "
          f"D {scores['false_confirmations_d']}  |  Takeovers {scores['manual_takeovers']}  |  "
          f"Clarifications {scores['clarifications_requested']}")
    print(f"Autonomous: {scores['autonomous_completed']}/{counts['A+B+C']['total']}  |  "
          f"Returns: {scores['return_succeeded']}/{scores['return_requested_count']}")
    time = scores["mean_time_saved_s"]
    path = scores["mean_path_saved_m"]
    print(f"A/B pairs: {scores['paired_success_count']} successful, "
          f"{scores['unpaired_failure_count']} failed or incomplete  |  "
          f"Mean savings: {time if time is not None else 'N/A'} s, "
          f"{path if path is not None else 'N/A'} m")


def main() -> int:
    parser = argparse.ArgumentParser(description=LABEL)
    parser.add_argument("csv", type=Path)
    parser.add_argument("--json", action="store_true")
    args = parser.parse_args()
    try:
        scores = score_csv(args.csv)
    except (ValueError, OSError, csv.Error) as exc:
        parser.error(f"{LABEL} {exc}")
    if args.json:
        print(json.dumps({"label": LABEL, **scores}, ensure_ascii=False))
    else:
        print(LABEL)
        print_summary(scores)
    return 0


if __name__ == "__main__":
    sys.stdout.reconfigure(encoding="utf-8")
    raise SystemExit(main())
