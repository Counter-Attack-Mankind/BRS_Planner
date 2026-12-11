#!/usr/bin/env python3
"""Static package/schema checks only; not a substitute for a Noetic build."""
import ast
import pathlib
import xml.etree.ElementTree as ET
root = pathlib.Path(__file__).resolve().parents[1]
names = set()
for p in root.glob("*/package.xml"):
    doc = ET.parse(p).getroot()
    name = doc.findtext("name")
    assert name and name not in names, str(p)
    names.add(name)
    assert doc.findtext("buildtool_depend") == "catkin", str(p)
    for f in p.parent.glob("launch/*.launch"):
        ET.parse(f)
for p in (root / "tools").glob("*.py"):
    ast.parse(p.read_text(encoding="utf-8"), filename=str(p))
msg = root / "pocket_planner_msgs"
assert (msg / "srv/PlanPath.srv").read_text().split() == ["string", "request_json", "---", "string", "response_json"]
for filename in ["PathSample.msg", "PathEvent.msg", "PathPiece.msg", "PlannedPath.msg"]:
    assert (msg / "msg" / filename).is_file()
for pkg, method in [("brs_planner", "BRS"), ("ha_star_planner", "HA")]:
    p = root / pkg
    if not p.exists(): continue
    text = (p / "CMakeLists.txt").read_text()
    assert "POCKET_METHOD" in text and method in text
    assert (p / "src/planner_node.cpp").read_bytes() == (root / "common/planner_node.cpp").read_bytes()
print("PASS: XML, common message/service structure, Python syntax, identical node source")
print("NOT RUN: catkin build, ROS graph, RViz, physical trials")
