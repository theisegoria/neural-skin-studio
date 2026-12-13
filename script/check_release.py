#!/usr/bin/env python3
"""Build the real runtime, compare all sample-arm handles and check portable playback."""
import json
from pathlib import Path
import subprocess
import tempfile

ROOT = Path(__file__).resolve().parent.parent
BUILD = ROOT / "build"
CLI = ROOT / ".build/release/neural-skin"
PROJECT = ROOT / "Examples/Sample.nskinproject"


def run(*args):
    return subprocess.run(args, cwd=ROOT, check=True, stdout=subprocess.PIPE).stdout.decode().strip()


def main():
    BUILD.mkdir(exist_ok=True)
    run("swift", "build", "-j", "3", "-c", "release", "--product", "neural-skin")
    with tempfile.TemporaryDirectory(dir=BUILD, prefix="release-") as scratch:
        temp = Path(scratch)
        model, checker = temp/"Arm.nskinmodel", temp/"check-release"
        run(CLI, "train", PROJECT, "--out", model, "--dents")
        run("xcrun", "clang++", "-std=c++17", "-O2", "-Wall", "-Wextra", "-Werror",
            "Runtime/check_release.cpp", "-o", checker)
        handles = int(json.loads(run(CLI, "check-dents", PROJECT))["handles"])
        rows = []
        for i in range(handles):
            with tempfile.TemporaryDirectory(dir=temp) as case:
                output = Path(case)/"data"
                row = json.loads(run(CLI, "dent-release", PROJECT, "--out", output, "--handle", str(i)))
                rows.append(row)
                print("handle", i, run(checker, model, output), flush=True)
        for options in (["--moving"], ["--refine"], ["--drag","1500"]):
            with tempfile.TemporaryDirectory(dir=temp) as case:
                output = Path(case)/"data"
                report = json.loads(run(CLI, "dent-release", PROJECT, "--out", output, *options))
                print(options, run(checker, model, output))
                print(json.dumps(report,sort_keys=True))
        print("Total handles", len(rows))
        for name, target in [("periodRelativeError",0.2),("settlingTimeRatio",1.2),
                             ("rmsErrorMeters",None),("maxErrorMeters",None)]:
            values = sorted(r[name] for r in rows if name in r)
            print(name, "available", len(values))
            if values:
                print("min / median / max", values[0], values[len(values)//2], values[-1])
            if target:
                print("within proposed limit", sum(v <= target for v in values), "of", len(rows))
        print("Both timing limits", sum(r.get("periodRelativeError",9) <= 0.2 and
              r.get("settlingTimeRatio",9) <= 1.2 for r in rows), "of", len(rows))


if __name__ == "__main__":
    main()
