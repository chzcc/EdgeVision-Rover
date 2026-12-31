"""Run the A3 synthetic RGB-D and search experiments from a source checkout."""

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

from rover_perception.sim_rgbd import run_multilayout_simulation
from tools.score_trials import FIELDS, print_summary

LABEL = "[SYNTHETIC SIMULATION / 合成仿真验证，非实车结果]"


def _error(value):
    return "N/A" if value is None else f"{value:.6f}"


def main() -> int:
    parser = argparse.ArgumentParser(description=LABEL)
    parser.add_argument("--layouts", type=int, default=5)
    parser.add_argument("--seed", type=int, default=42)
    parser.add_argument("--out-csv", type=Path)
    parser.add_argument("--json", action="store_true")
    args = parser.parse_args()
    if args.layouts <= 0:
        parser.error("layouts must be positive")
    suite = run_multilayout_simulation(args.layouts, args.seed)
    if args.out_csv:
        with args.out_csv.open("w", encoding="utf-8", newline="") as stream:
            writer = csv.DictWriter(stream, fieldnames=FIELDS)
            writer.writeheader()
            writer.writerows(suite.rows)
    if args.json:
        print(json.dumps({"label": LABEL, **asdict(suite)}, ensure_ascii=False))
        return 0

    print(LABEL)
    print(f"{suite.layout_count} layouts, {len(suite.rows)} trials, seed {suite.seed}, scripted times")
    for data in suite.distance_tiers.values():
        print(f"{data['distance_m']} m: {data['valid_count']}/{data['sample_count']} valid, "
              f"mean/max error {_error(data['mean_error_m'])}/{_error(data['max_error_m'])} m")
    for phase, stats in suite.loop_closure.items():
        for method in ("single_frame", "fusion"):
            data = stats[method]
            print(f"{phase} {method}: {data['matched_truth_count']}/{data['total_truth_count']} "
                  f"matched, {data['duplicate_count']} duplicates, {data['wrong_merge_count']} "
                  f"wrong merges, mean 3D error {_error(data['mean_position_error_m'])} m")
    print_summary(suite.scores)
    return 0


if __name__ == "__main__":
    sys.stdout.reconfigure(encoding="utf-8")
    raise SystemExit(main())
