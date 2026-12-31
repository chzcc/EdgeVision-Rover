"""Check the v0 wire draft without a ROS installation."""

import re
import shlex
import sys
import unittest
import xml.etree.ElementTree as ET
from dataclasses import fields
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "src"))

from rover_memory.types import KeyframePose, QueryStatus, VerifyRequest, VerifyStatus

PACKAGE = ROOT / "src/rover_interfaces"
DEPS = {"builtin_interfaces", "geometry_msgs", "std_msgs"}
SCHEMAS = {
    "msg/KeyframePose.msg": (
        "string map_id uint32 revision string keyframe_id builtin_interfaces/Time stamp "
        "geometry_msgs/Pose camera_to_map string calibration_id",
    ),
    "msg/ObjectCandidate.msg": (
        "string instance_id string category string color geometry_msgs/Point position_m "
        "float32 position_uncertainty_m string[] reference_ids string reason "
        "builtin_interfaces/Time evidence_stamp float32 clip_score",
    ),
    "srv/QueryObjects.srv": (
        "string task_id string map_id uint32 revision string raw_instruction string category "
        "string color string near_category float32 near_m bool include_pending_recheck",
        "uint8 STATUS_CANDIDATE=0 uint8 STATUS_AMBIGUOUS=1 uint8 STATUS_UNKNOWN=2 "
        "uint8 STATUS_STALE_MAP=3 uint8 status ObjectCandidate[] candidates string message",
    ),
    "srv/VerifyObservation.srv": (
        "string task_id uint32 attempt string instance_id string map_id uint32 revision "
        "builtin_interfaces/Time settled_stamp",
        "uint8 STATUS_CONFIRMED=0 uint8 STATUS_REJECTED=1 uint8 STATUS_INSUFFICIENT=2 "
        "uint8 STATUS_STALE_MAP=3 uint8 status builtin_interfaces/Time frame_stamp "
        "string evidence_id string reason",
    ),
    "action/SearchObject.action": (
        "string task_id string instruction float32 budget_s bool return_home",
        "string search_status string return_status string confirmed_instance_id string evidence_id "
        "string detail",
        "string task_id string stage string[] candidate_ids float32 elapsed_s",
    ),
}


def _source(name):
    return re.sub(r"#.*", "", (PACKAGE / name).read_text(encoding="utf-8"))


def _sections(name):
    parts = re.split(r"(?m)^[ \t]*---[ \t]*$", _source(name))
    return [[line.split() for line in part.splitlines() if line.strip()] for part in parts]


class InterfaceContractTests(unittest.TestCase):
    def test_manifest(self):
        xml = (PACKAGE / "package.xml").read_text(encoding="utf-8")
        package = ET.fromstring(xml)
        self.assertEqual((package.tag, package.get("format")), ("package", "3"))
        self.assertEqual(package.findtext("name"), "rover_interfaces")
        self.assertIn("v0 draft pending M1 joint freeze", xml)
        self.assertEqual(package.findtext("member_of_group"), "rosidl_interface_packages")
        self.assertEqual(package.findtext("export/build_type"), "ament_cmake")
        self.assertEqual({item.text for item in package.findall("depend")}, DEPS)
        self.assertEqual({item.text for item in package.findall("buildtool_depend")},
                         {"ament_cmake", "rosidl_default_generators"})
        self.assertEqual(package.findtext("exec_depend"), "rosidl_default_runtime")

    def test_registration_and_isolation(self):
        cmake = _source("CMakeLists.txt")
        self.assertIn("project(rover_interfaces)", cmake)
        for name in DEPS | {"ament_cmake", "rosidl_default_generators"}:
            self.assertIn(f"find_package({name} REQUIRED)", cmake)
        calls = re.findall(r"rosidl_generate_interfaces\s*\(([^)]*)\)", cmake)
        self.assertEqual(len(calls), 1)
        args = shlex.split(calls[0])
        self.assertEqual(args[0], "${PROJECT_NAME}")
        split = args.index("DEPENDENCIES")
        self.assertCountEqual(args[1:split], SCHEMAS)
        self.assertCountEqual(args[split + 1:], DEPS)
        paths = [p.relative_to(PACKAGE).as_posix() for p in PACKAGE.rglob("*")
                 if p.suffix in {".msg", ".srv", ".action", ".idl"}]
        self.assertCountEqual(paths, SCHEMAS)
        for name in paths:
            self.assertNotRegex(_source(name), r"(?i)cmd_vel|Twist|actuator|servo|motor|chassis")

    def test_exact_sections_types_fields_and_constants(self):
        for name, sections in SCHEMAS.items():
            with self.subTest(name=name):
                expected = []
                for section in sections:
                    tokens = section.split()
                    expected.append([tokens[i:i + 2] for i in range(0, len(tokens), 2)])
                self.assertEqual(_sections(name), expected)

    def test_offline_records_and_status_codes(self):
        for path, record in (("msg/KeyframePose.msg", KeyframePose),
                             ("srv/VerifyObservation.srv", VerifyRequest)):
            names = {name + ("_ns" if kind == "builtin_interfaces/Time" else "")
                     for kind, name in _sections(path)[0]}
            self.assertEqual(names, {field.name for field in fields(record)})
        for path, enum in (("srv/QueryObjects.srv", QueryStatus),
                           ("srv/VerifyObservation.srv", VerifyStatus)):
            constants = [value for kind, value in _sections(path)[1] if "=" in value]
            self.assertEqual(constants, [f"STATUS_{item.value}={i}" for i, item in enumerate(enum)])
