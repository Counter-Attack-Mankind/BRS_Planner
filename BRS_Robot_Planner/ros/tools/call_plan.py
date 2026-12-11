#!/usr/bin/env python3
"""Send one request JSON and save/print the exact JSON service response."""
import argparse
import json
import pathlib
import rospy
from pocket_planner_msgs.srv import PlanPath

p = argparse.ArgumentParser()
p.add_argument("request", type=pathlib.Path)
p.add_argument("--service", default="/brs/plan")
p.add_argument("--out", type=pathlib.Path)
a = p.parse_args()
request = a.request.read_text(encoding="utf-8-sig")
json.loads(request)
rospy.init_node("pocket_plan_client", anonymous=True)
rospy.wait_for_service(a.service, timeout=30)
response = rospy.ServiceProxy(a.service, PlanPath)(request).response_json
parsed = json.loads(response)
if a.out:
    a.out.write_text(json.dumps(parsed, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
print(json.dumps(parsed, ensure_ascii=False, indent=2))
raise SystemExit(0 if parsed.get("success", False) else 2)
