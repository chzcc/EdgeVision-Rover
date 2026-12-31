"""End-to-end synthetic trials, scoring edge cases and CLI round trips."""

import csv
import json
import subprocess
import sys
import tempfile
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
sys.path.insert(0, str(ROOT / "src"))

from rover_memory.replay import run_four_round_synthetic_suite
from tools.score_trials import score_csv, score_rows

HEADER = (ROOT / "examples/trials.csv").read_text(encoding="utf-8").strip().split(",")
LABEL = "[SYNTHETIC / 合成数据，非实车结果]"


class ReplayTests(unittest.TestCase):
    def test_four_rounds(self):
        suite = run_four_round_synthetic_suite("layout-x", "dev-x")
        a, b, c, d = suite.rows
        self.assertEqual([row["round"] for row in suite.rows], list("ABCD"))
        self.assertEqual(len({row["map_id"] for row in suite.rows}), 1)
        for row in suite.rows:
            self.assertEqual(list(row), HEADER)
            self.assertEqual((row["layout"], row["commit"]), ("layout-x", "dev-x"))
        self.assertEqual(suite.baseline_metrics["duplicate_count"], 2)
        self.assertEqual(suite.fusion_metrics["instance_count"], 4)
        self.assertEqual(suite.fusion_metrics["matched_truth_count"], 4)
        self.assertEqual(suite.fusion_metrics["wrong_merge_count"], 0)
        self.assertEqual(suite.fusion_metrics["duplicate_count"], 0)

        for row in (a, b, c):
            self.assertEqual(row["search_status"], "CONFIRMED")
            self.assertTrue(row["truth_id"])
            self.assertEqual(row["confirmed_id"], row["truth_id"])
            self.assertEqual(row["return_status"], "SUCCEEDED")
            query, check = suite.traces[row["round"]][-2:]
            self.assertEqual(query, {"query": "CANDIDATE", "ids": [check["instance_id"]]})
            self.assertGreater(check["frame_stamp_ns"], check["settled_stamp_ns"])
            self.assertEqual(check["evidence_id"], row["evidence_id"])
        self.assertEqual(suite.traces["A"][0]["query"], "UNKNOWN")
        self.assertEqual(suite.traces["A"][1], suite.traces["B"][0])
        self.assertIn("寻找靠近座椅的红书包，拍照返回", b["notes"])
        self.assertNotEqual(a["evidence_id"], b["evidence_id"])
        for field in ("path_m", "time_to_confirm_s"):
            self.assertLess(float(b[field]), float(a[field]))

        initial, stale, negative, retry, found, fresh = suite.traces["C"]
        self.assertEqual(initial, suite.traces["B"][0])
        self.assertEqual(stale["evidence_id"], b["evidence_id"])
        self.assertLessEqual(stale["frame_stamp_ns"], stale["settled_stamp_ns"])
        self.assertEqual((stale["verify"], stale["reason"], stale["state"]),
                         ("INSUFFICIENT", "STALE_FRAME_BEFORE_SETTLED", "ACTIVE"))
        self.assertGreater(negative["frame_stamp_ns"], negative["settled_stamp_ns"])
        self.assertEqual((negative["verify"], negative["state"]), ("REJECTED", "PENDING_RECHECK"))
        self.assertEqual(retry, {"query": "UNKNOWN", "ids": []})
        self.assertNotEqual(found["ids"], initial["ids"])
        self.assertEqual(fresh["verify"], "CONFIRMED")
        self.assertEqual(d["search_status"], "NOT_FOUND_IN_BUDGET")
        self.assertEqual(d["total_s"], d["budget_s"])
        self.assertEqual((d["truth_id"], d["confirmed_id"], d["time_to_confirm_s"]), ("", "", ""))
        self.assertEqual(suite.traces["D"][-1]["query"], "UNKNOWN")
        self.assertEqual(score_rows(suite.rows)["false_confirmations_d"], 0)

    def test_cli_csv_and_json(self):
        def run(script, *args):
            result = subprocess.run([sys.executable, script, *args], cwd=ROOT,
                                    capture_output=True, text=True, encoding="utf-8")
            self.assertEqual(result.returncode, 0, result.stderr)
            self.assertIn(LABEL, result.stdout)
            return result.stdout

        self.assertIn("NOT_FOUND_IN_BUDGET", run("tools/run_synthetic_demo.py"))
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "trials.csv"
            demo = json.loads(run("tools/run_synthetic_demo.py", "--out-csv", path, "--json"))
            with path.open(encoding="utf-8", newline="") as stream:
                reader = csv.DictReader(stream)
                self.assertEqual(reader.fieldnames, HEADER)
                self.assertEqual(list(reader), demo["rows"])
            scores = json.loads(run("tools/score_trials.py", path, "--json"))
            self.assertEqual(scores.pop("label"), LABEL)
            self.assertEqual(scores, demo["scores"])
            self.assertEqual(scores["paired_success_count"], 1)
            self.assertEqual(scores["target_present"]["correct"], 3)


class ScoringTests(unittest.TestCase):
    def setUp(self):
        self.a, self.b, self.c, self.d = run_four_round_synthetic_suite().rows

    def test_denominators_and_failures(self):
        rows = [
            self.a, dict(self.b, confirmed_id="wrong"),
            dict(self.c, search_status="TIMEOUT", confirmed_id=""),
            dict(self.c, search_status="CANCELLED", confirmed_id="", manual_takeover="1"),
            dict(self.c, search_status="NEEDS_CLARIFICATION", confirmed_id=""),
            self.d, dict(self.d, search_status="CONFIRMED", confirmed_id="other"),
        ]
        scores = score_rows(rows)
        self.assertEqual(scores["target_present"],
                         {"correct": 1, "total": 5, "correct_confirmation_rate": 0.2})
        self.assertEqual([scores["by_round"][r]["correct_confirmation_rate"] for r in "ABC"],
                         [1, 0, 0])
        for field in ("manual_takeovers", "clarifications_requested",
                      "false_confirmations_target_present", "false_confirmations_d"):
            self.assertEqual(scores[field], 1)
        self.assertIsNone(score_rows([self.d])["target_present"]["correct_confirmation_rate"])
        invalid = [dict(self.a, truth_id="", confirmed_id=""), dict(self.b, truth_id=" target")]
        self.assertEqual(score_rows(invalid)["target_present"]["correct"], 0)

    def test_return_and_autonomy_are_independent(self):
        scores = score_rows([dict(self.a, return_status="FAILED"),
                             dict(self.b, manual_takeover="true"),
                             dict(self.c, return_requested="false", return_status="")])
        self.assertEqual(scores["target_present"]["correct_confirmation_rate"], 1)
        self.assertEqual(scores["autonomous_completion_rate"], 1 / 3)
        self.assertEqual(scores["return_requested_count"], 2)
        self.assertEqual(scores["return_succeeded"], 1)
        self.assertEqual(scores["return_success_rate"], 0.5)

    def test_paired_savings_and_missing_values(self):
        empty = score_rows([dict(self.a, time_to_confirm_s=""), dict(self.b, path_m="")])
        self.assertEqual(empty["paired_success_count"], 1)
        self.assertIsNone(empty["mean_time_saved_s"])
        self.assertIsNone(empty["mean_path_saved_m"])
        scores = score_rows([
            self.a, dict(self.a, layout="second", path_m="0", time_to_confirm_s=""),
            dict(self.b, layout="failed", confirmed_id="", search_status="TIMEOUT"),
            dict(self.b, layout="second"), self.b, dict(self.a, layout="failed"),
            dict(self.a, layout="missing"),
        ])
        self.assertEqual(scores["paired_success_count"], 2)
        self.assertEqual(scores["unpaired_failure_count"], 2)
        self.assertEqual(scores["mean_time_saved_s"], 24)
        self.assertEqual(scores["mean_path_saved_m"], 0)

    def test_repeated_layout_keeps_failed_pair_in_order(self):
        scores = score_rows([
            dict(self.a, search_status="TIMEOUT", confirmed_id=""), self.a,
            dict(self.b, time_to_confirm_s="5"), self.b,
        ])
        self.assertEqual(scores["paired_success_count"], 1)
        self.assertEqual(scores["unpaired_failure_count"], 1)
        self.assertEqual(scores["mean_time_saved_s"], 24)

    def test_invalid_csv_and_privacy(self):
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "trials.csv"
            for fields in (HEADER[:-1], HEADER[::-1], HEADER + ["notes"]):
                path.write_text(",".join(fields), encoding="utf-8")
                with self.assertRaises(ValueError):
                    score_csv(path)
            for field, value in (("notes", r"C:\Users\sample"), ("commit", "/Users/sample"),
                                 ("map_id", "/home/sample"), ("evidence_id", "a.PEM"),
                                 ("layout", "see a.key here")):
                with path.open("w", encoding="utf-8", newline="") as stream:
                    writer = csv.DictWriter(stream, fieldnames=HEADER)
                    writer.writeheader()
                    writer.writerow({**self.a, field: value})
                with self.subTest(field=field), self.assertRaisesRegex(ValueError, "private"):
                    score_csv(path)
