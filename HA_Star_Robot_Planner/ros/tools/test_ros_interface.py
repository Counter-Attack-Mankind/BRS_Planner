#!/usr/bin/env python3
"""Check one ROS node using geometry only; never sends actuator commands."""
import argparse
import json
import pathlib
import threading
import time
import rospy
from nav_msgs.msg import Path
from pocket_planner_msgs.msg import PlannedPath
from pocket_planner_msgs.srv import PlanPath

p = argparse.ArgumentParser()
p.add_argument("request", type=pathlib.Path)
p.add_argument("--namespace", default="/brs")
p.add_argument("--require-success", action="store_true")
a = p.parse_args()
ns = "/" + a.namespace.strip("/")
rospy.init_node("pocket_contract_check", anonymous=True)
lock = threading.Lock()
last = {}

def save(key):
    def callback(message):
        with lock:
            last[key] = message
    return callback

sub_full = rospy.Subscriber(ns + "/planned_path", PlannedPath, save("full"), queue_size=5)
sub_path = rospy.Subscriber(ns + "/path", Path, save("path"), queue_size=5)
rospy.wait_for_service(ns + "/plan", timeout=30)
call = rospy.ServiceProxy(ns + "/plan", PlanPath)

def wait_pair(seq):
    end = time.monotonic() + 10
    while time.monotonic() < end and not rospy.is_shutdown():
        with lock:
            full, path = last.get("full"), last.get("path")
            if full and path and full.header.seq == seq and path.header.seq == seq:
                return full, path
        time.sleep(0.02)
    raise AssertionError("Matching complete result and RViz path not received")

valid = json.loads(call(a.request.read_text(encoding="utf-8-sig")).response_json)
full, path = wait_pair(valid["ros_sequence"])
assert full.success == valid["success"] and full.status == valid["status"]
assert json.loads(full.response_json) == valid
assert full.header.frame_id == valid["frame_id"]
assert len(full.samples) == len(valid.get("samples", []))
assert len(full.events) == len(valid.get("events", []))
assert len(full.pieces) == len(valid.get("pieces", []))
if a.require_success:
    assert valid["success"], valid
if valid["success"]:
    assert len(full.samples) >= 2 and path.poses
    assert all(x.direction in (-1, 1) for x in full.samples)
bad = json.loads(call("{").response_json)
full, path = wait_pair(bad["ros_sequence"])
assert not bad["success"] and not full.success
assert not full.samples and not full.events and not full.pieces and not path.poses
assert bad["ros_sequence"] != valid["ros_sequence"]
print("PASS: common service schema, complete result, sequence association, invalid-input empty-path clearing")
