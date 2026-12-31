"""Run the offline synthetic visual comparisons from a source checkout."""

import argparse
import json
import os
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
if __name__ == "__main__":
    sys.dont_write_bytecode = True
sys.path[:0] = [str(ROOT), str(ROOT / "src")]

from rover_perception.pointcloud import write_ascii_ply
from rover_perception.visual_sim import reconstruct_visual_scene

LABEL = "[SYNTHETIC VISUAL SIM / 合成视觉仿真，非实机画面]"


def _number(value):
    return "N/A" if value is None else f"{value:.6f}"


def _summary(report):
    print(LABEL)
    print(f"{report['view_count']} views, {report['width']}x{report['height']}, seed {report['seed']}")
    for method, stats in report["depth_ablation"].items():
        print(f"Depth {method}: {stats['sufficient_count']}/{stats['count']} sufficient, "
              f"mean/max error {_number(stats['mean_error_m'])}/{_number(stats['max_error_m'])} m, "
              f"mean background rejected {_number(stats['mean_bg_rejected_ratio'])}")
    for method, stats in report["color_ablation"].items():
        print(f"HSV {method}: {stats['correct']}/{stats['total']} correct, "
              f"accuracy {_number(stats['accuracy'])}")
    cloud = report["point_cloud"]
    print(f"Cloud: {cloud['before_count']} -> {cloud['after_count']} voxels, "
          f"mean surface error {_number(cloud['surface_error_before_m'])} -> "
          f"{_number(cloud['surface_error_after_m'])} m")
    for phase in ("fusion_before", "fusion_after"):
        stats = report[phase]
        print(f"{phase} rev={stats['revision']}: {stats['instance_count']} instances, "
              f"{stats['duplicate_count']} duplicates, {stats['wrong_merge_count']} wrong merges, "
              f"mean 3D error {_number(stats['mean_position_error_m'])} m")


def main() -> int:
    parser = argparse.ArgumentParser(usage=f"{LABEL}\n%(prog)s [options]")
    parser.add_argument("--width", type=int, default=80)
    parser.add_argument("--height", type=int, default=60)
    parser.add_argument("--seed", type=int, default=42)
    parser.add_argument("--out-ply", type=Path)
    parser.add_argument("--json", action="store_true")
    args = parser.parse_args()
    if args.width <= 0 or args.height <= 0:
        parser.error(f"{LABEL} width and height must be positive")
    try:
        if args.out_ply:
            out_path = args.out_ply.resolve()
            if out_path.is_relative_to(ROOT) or Path(os.path.abspath(args.out_ply)).is_relative_to(ROOT):
                parser.error(f"{LABEL} --out-ply must be outside the repository")
        report, cloud = reconstruct_visual_scene(seed=args.seed, width=args.width, height=args.height,
                                                voxel_size_m=0.05)
        if args.out_ply:
            write_ascii_ply(cloud, out_path)
    except OSError as exc:
        parser.error(f"{LABEL} PLY export failed ({exc.strerror})")
    if args.json:
        print(json.dumps({"label": LABEL, **report}, ensure_ascii=False, allow_nan=False))
    else:
        _summary(report)
    return 0


if __name__ == "__main__":
    sys.stdout.reconfigure(encoding="utf-8")
    sys.stderr.reconfigure(encoding="utf-8")
    raise SystemExit(main())
