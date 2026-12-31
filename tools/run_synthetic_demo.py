"""Run the A1 synthetic suite without a ROS installation."""

import argparse
import csv
import json
import sys
from dataclasses import asdict
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
if __name__ == "__main__":
    sys.dont_write_bytecode = True
    sys.path.insert(0, str(ROOT))
sys.path.insert(0, str(ROOT / "src"))

from rover_memory.replay import run_four_round_synthetic_suite
from tools.score_trials import FIELDS, LABEL, print_summary, score_rows


def main() -> int:
    parser = argparse.ArgumentParser(description=LABEL)
    parser.add_argument("--out-csv", type=Path)
    parser.add_argument("--json", action="store_true")
    args = parser.parse_args()
    suite = run_four_round_synthetic_suite()
    scores = score_rows(suite.rows)
    if args.out_csv:
        with args.out_csv.open("w", encoding="utf-8", newline="") as stream:
            writer = csv.DictWriter(stream, fieldnames=FIELDS)
            writer.writeheader()
            writer.writerows(suite.rows)

    if args.json:
        print(json.dumps({"label": LABEL, **asdict(suite), "scores": scores}, ensure_ascii=False))
        return 0

    print(LABEL)
    for name, data in (("Single-frame", suite.baseline_metrics), ("Multi-view", suite.fusion_metrics)):
        print(f"{name}: {data['instance_count']} instances, {data['duplicate_count']} duplicates, "
              f"{data['wrong_merge_count']} wrong merges, "
              f"{data['matched_truth_count']}/{data['total_truth_count']} matched, "
              f"mean/max error {data['mean_position_error_m']:.6f}/{data['max_position_error_m']:.6f} m")
    for row in suite.rows:
        time = row["time_to_confirm_s"] or "N/A"
        print(f"{row['round']}: {row['search_status']}  id={row['confirmed_id'] or '-'}  "
              f"confirm={time} s  path={row['path_m']} m  return={row['return_status']}")
    steps = []
    for event in suite.traces["C"]:
        if "query" in event:
            steps.append(event["query"])
        else:
            steps.append(f"{event['verify']} ({event['reason']}, {event['state']})")
    print("C trace:", " -> ".join(steps))
    print_summary(scores)
    return 0


if __name__ == "__main__":
    sys.stdout.reconfigure(encoding="utf-8")
    raise SystemExit(main())
