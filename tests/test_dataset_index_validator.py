import json
import subprocess
import sys
import tempfile
import unittest
from pathlib import Path

from tools.validate_dataset_index import validate_index


class IndexTests(unittest.TestCase):
    def setUp(self):
        self.index = {
            "sample_id": "S01", "commit": "abc123", "calibration_id": "cal",
            "clock": "ROS", "start": 10, "end": 20,
            "topics": [{"topic": "/rgb", "type": "sensor_msgs/msg/Image",
                        "qos": {"reliability": "best_effort"}, "message_count": 3,
                        "frame_id": "optical"}],
            "truth": {"target": "plane"}, "quality": {"drops": 0},
            "replay": {"isolated": True},
        }

    def test_required_fields_and_interval(self):
        self.assertEqual(validate_index(self.index), [])
        self.assertEqual(validate_index(dict(self.index, end=10)), [])
        for key in self.index:
            with self.subTest(key=key):
                partial = self.index.copy()
                del partial[key]
                self.assertIn(key, " ".join(validate_index(partial)))
        for end in (9, "later", None, float("nan")):
            self.assertTrue(validate_index(dict(self.index, end=end)))

    def test_topic_schema(self):
        topic = self.index["topics"][0]
        for key in topic:
            with self.subTest(key=key):
                partial = topic.copy()
                del partial[key]
                self.assertIn(key, " ".join(validate_index(dict(self.index, topics=[partial]))))
        for topics in (None, {}, [], [None], [dict(topic, message_count=-1)]):
            self.assertTrue(validate_index(dict(self.index, topics=topics)))

    def test_private_values_recursively_blocked_without_echo(self):
        for private in (r"C:\Users\example\file", "D:/Users/example/", "/Users/example",
                        "file:///home/example", "test.PEM", "sample.key"):
            with self.subTest(private=private):
                self.index["replay"]["nested"] = [1, {"note": private}]
                errors = validate_index(self.index)
                self.assertTrue(errors)
                self.assertNotIn(private, " ".join(errors))

    def test_partial_collection(self):
        samples = {"S01": "collected", "S02": "collected", "S03": "uncollected", "S04": "未验证"}
        self.index["samples"] = samples
        self.assertEqual(validate_index(self.index), [])
        self.index["truth"]["S03"] = {"static_truth": {"xyz_m": [0, 0, 0]}}
        self.assertTrue(validate_index(self.index))
        del self.index["truth"]["S03"]
        records = [{"sample_id": key, "status": status} for key, status in samples.items()]
        self.index["samples"] = records
        self.assertEqual(validate_index(self.index), [])
        for claim in ({"static_truth": True}, {"motion_truth": "已验证"},
                      {"truth": {"trajectory": "verified"}}, {"truth": "static_truth"}):
            with self.subTest(claim=claim):
                records[-1] = {"sample_id": "S04", "status": "未验证", **claim}
                self.assertTrue(validate_index(self.index))

    def test_separate_status_and_truth_tables(self):
        self.index["collection_status"] = {"S03": "uncollected", "S04": "collected"}
        self.index["motion_truth"] = {"S03": "未验证", "S04": "verified"}
        self.assertEqual(validate_index(self.index), [])
        self.index["motion_truth"]["S03"] = "verified"
        self.assertTrue(validate_index(self.index))
        self.index["motion_truth"]["S03"] = False
        self.index["static_truth"] = {"S03": [0, 0, 0]}
        self.assertTrue(validate_index(self.index))

    def test_cli(self):
        script = Path(__file__).resolve().parents[1] / "tools" / "validate_dataset_index.py"
        with tempfile.TemporaryDirectory() as directory:
            index = Path(directory) / "index.json"
            for content, code in ((json.dumps(self.index), 0), ("{}", 1), ("{", 1)):
                index.write_text(content, encoding="utf-8")
                result = subprocess.run([sys.executable, str(script), str(index)],
                                        capture_output=True, text=True)
                self.assertEqual(result.returncode, code, result.stderr)
                if code:
                    self.assertIn("ERROR:", result.stderr)
                else:
                    self.assertIn("OK:", result.stdout)
