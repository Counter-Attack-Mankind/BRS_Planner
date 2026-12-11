#!/usr/bin/env python3
"""Stage native sources and exported headers into the catkin core package."""
import argparse
import pathlib
import shutil

p = argparse.ArgumentParser()
p.add_argument("--root", type=pathlib.Path, default=pathlib.Path(__file__).resolve().parents[2])
args = p.parse_args()
root = args.root.resolve()
src = root / "core"
dst = root / "ros" / "pocket_planner_core"
if not (src / "include/pocket_planner/planner.hpp").is_file():
    raise SystemExit("Native core is not ready: " + str(src))
shutil.copytree(src, dst / "native_sources", dirs_exist_ok=True,
                ignore=shutil.ignore_patterns("build", "__pycache__", "*.exe", "*.o", "*.a", "*.dll"))
shutil.copytree(src / "include", dst / "include", dirs_exist_ok=True)
print("Staged", dst)
