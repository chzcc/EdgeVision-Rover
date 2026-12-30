"""Offline checks for project documents and the synthetic query contract."""

import json
import math
import re
from pathlib import Path
from urllib.parse import unquote, urlsplit


ROOT = Path(__file__).resolve().parents[1]


def check_links() -> int:
    files = [ROOT / "README.md", ROOT / "CONTRIBUTING.md"]
    for folder in ("docs", ".github"):
        files.extend((ROOT / folder).rglob("*.md"))
    count = 0
    for source in files:
        text = source.read_text(encoding="utf-8")
        for raw in re.findall(r"\]\(([^)]+)\)", text):
            link = urlsplit(raw)
            if link.scheme or link.netloc or not link.path:
                continue
            target = (source.parent / unquote(link.path)).resolve()
            if not target.is_relative_to(ROOT) or not target.is_file():
                raise ValueError(f"{source.relative_to(ROOT)}: broken file link {raw}")
            count += 1
    return count


def query_snapshot(snapshot: dict, request: dict) -> tuple[str, list[str]]:
    """Check an already parsed query against a synthetic static map."""
    if any(snapshot[key] != request[key] for key in ("map_id", "revision")):
        return "STALE_MAP", []

    query = request["query"]
    objects = snapshot["objects"]
    matches = []
    for obj in objects:
        if obj["category"] != query["category"]:
            continue
        if "color" in query and query["color"] != obj["color"]:
            continue
        if "near" in query and not any(
            ref["id"] != obj["id"]
            and ref["category"] == query["near"]
            and math.dist(obj["xyz_m"][:2], ref["xyz_m"][:2]) <= query["near_m"]
            for ref in objects
        ):
            continue
        matches.append(obj["id"])
    if not matches:
        return "UNKNOWN", []
    return ("CANDIDATE" if len(matches) == 1 else "AMBIGUOUS"), sorted(matches)


def check_examples() -> int:
    source = ROOT / "examples" / "search_cases.json"
    data = json.loads(source.read_text(encoding="utf-8"))
    ids = [obj["id"] for obj in data["objects"]]
    if len(ids) != len(set(ids)):
        raise ValueError("Duplicate object ID")
    observed = set()
    for case in data["cases"]:
        actual = query_snapshot(data, case)
        expected = (case["status"], sorted(case["ids"]))
        if actual != expected:
            raise ValueError(f"{case['name']}: expected {expected}, got {actual}")
        observed.add(actual[0])
    required = {"CANDIDATE", "UNKNOWN", "AMBIGUOUS", "STALE_MAP"}
    if required - observed:
        raise ValueError(f"Missing cases for {required - observed}")
    return len(data["cases"])


if __name__ == "__main__":
    print(f"OK: {check_links()} local document links")
    print(f"OK: {check_examples()} synthetic object queries")
