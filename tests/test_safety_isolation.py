"""Offline modules must remain isolated from motion and actuator publishers."""

import io
import re
import tokenize
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
FORBIDDEN = re.compile(
    r"\bcmd_vel\w*|\bTwist(?:Stamped)?\b|\b(?:create_publisher|publish|Publisher)\s*[(<]"
    r"|\bros2\s+topic\s+pub\b|\b(?:actuator|servo|motor|chassis)_(?:cmd|command|control)\b",
    re.IGNORECASE,
)


class IsolationTests(unittest.TestCase):
    def test_no_control_publishers(self):
        for directory in ("src/rover_perception", "src/rover_memory", "tools"):
            for path in (ROOT / directory).rglob("*"):
                if path.suffix not in {".py", ".sh", ".cpp", ".hpp", ".cu", ".h", ".cc"}:
                    continue
                if path.resolve() == Path(__file__).resolve():
                    continue
                with self.subTest(path=path.relative_to(ROOT).as_posix()):
                    source = path.read_text(encoding="utf-8")
                    if path.suffix == ".py":
                        tokens = tokenize.generate_tokens(io.StringIO(source).readline)
                        source = tokenize.untokenize(t for t in tokens if t.type != tokenize.COMMENT)
                    elif path.suffix == ".sh":
                        source = re.sub(r"(?m)^\s*#.*$", "", source)
                        source = source.replace("\\\n", "")
                    self.assertNotRegex(source, FORBIDDEN)
