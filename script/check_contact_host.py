"""Offline fixed-site force, delayed host and multiple-contact checks for the Dents fixture."""

import argparse
import json
import math
from pathlib import Path
import statistics
import subprocess
import tempfile


def require(ok, message):
    if not ok:
        raise SystemExit(message)


def run(*args):
    return subprocess.run(args, text=True, stdout=subprocess.PIPE, check=True).stdout


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("cli", type=Path, help="Built neural-skin command")
    parser.add_argument("--out", type=Path, required=True, help="New evidence directory")
    args = parser.parse_args()
    root = Path(__file__).resolve().parents[1]
    cli, out = args.cli.resolve(), args.out.resolve()
    arm = root / "Examples/Dents.nskinproject"
    out.mkdir(exist_ok=False, parents=True)
    (root / "build").mkdir(exist_ok=True)
    with tempfile.TemporaryDirectory(prefix="contact-check-", dir=root / "build") as work:
        model = Path(work) / "Arm.nskinmodel"
        host = Path(work) / "check-host"
        run(cli, "train", arm, "--out", model, "--reactions")
        run("xcrun", "clang", "-std=c99", "-O2", "-Wall", "-Wextra", "-Werror",
            root / "Runtime/check_host.c", "-o", host)
        coupled = Path(work) / "check-contacts"
        run("xcrun", "clang", "-std=c99", "-O2", "-Wall", "-Wextra", "-Werror",
            root / "Runtime/check_contacts.c", "-o", coupled)
        rows, vectors, fitted = [], [], None
        for depth in range(1, 21):
            if depth in (8, 16):
                continue
            csv = out / f"sites-{depth}.csv"
            vectors.append(csv)
            text = run(cli, "check-reactions", arm, "--off-handle", "--profile",
                       "--depth-mm", str(depth), "--vectors", csv)
            (out / f"sites-{depth}.json").write_text(text)
            study = json.loads(text)
            samples = study["results"]
            require(len(samples) == study["handleCount"] == 77 and not study["uncoveredHandles"]
                    and not study["trainingDepth"] and study["depthMM"] == depth,
                    "Unexpected coverage or a training depth appeared in the evaluation.")
            current = [(row["vertex"], row["metersPerNewton"], row["profile"]) for row in samples]
            require(len({v for v, _, _ in current}) == 77 and (not fitted or current == fitted),
                    "Site or profile changed with test depth.")
            fitted = current
            for row in samples:
                force = row["referenceN"]
                require(row["offsetMM"] > 0 and row["jointDistanceMM"] >= 50 and force > 0
                        and row["minimumDeterminant"] > 0 and row["residual"] <= 0.001,
                        "Invalid off-handle reference solution.")
                for key in ("nearest", "calibrated", "fitted"):
                    error = abs(row[key + "N"] / force - 1)
                    require(math.isclose(error, row[key + "Error"], abs_tol=1e-9)
                            and (error <= 0.2) == row[key + "Passed"], "Inconsistent force error.")
            rows.extend(samples)
        trace = run(host, model, *vectors)
        (out / "host.txt").write_text(trace)
        require(trace.count("sites=77 ") == 18 and "lagged handle=52 rate=240 mass=2 steps=3 " in trace
                and "light-lagged handle=52 rate=60 mass=0.05 steps=1 " in trace,
                "The two original unstable controls must remain visible.")
        steps = run(coupled, model, *vectors)
        (out / "contacts.txt").write_text(steps)
        lines = steps.splitlines()
        require(sum(line.startswith("slide rate=") and line.endswith("complete=1") for line in lines) == 4
                and sum(line.startswith(("two-bodies ", "two-bodies-light ", "hinged"))
                        and line.endswith("stable=1") for line in lines) == 4
                and any(line.startswith("two-bodies-lagged ") and line.endswith("stable=0") for line in lines),
                "The multiple-contact holds, sliding laps and the lagged control must all be reported.")
        require(sum(line.startswith("friction-draws ") and line.endswith("ok=1") for line in lines) == 1
                and sum(line.startswith("friction") and line.endswith("stable=1") for line in lines) == 10,
                "The friction draws and the ten friction holds must all be reported.")
        # The blended sliding compliance at the same fixed sites, against the same reference.
        blended = [float(line.split("blendedN=")[1].split()[0]) for line in lines if line.startswith("site ")]
        require(len(blended) == len(rows), "The blended loads do not cover the off-handle sites.")
        for row, load in zip(rows, blended):
            row["blendedError"] = abs(load / row["referenceN"] - 1)
        summary = {"samples": len(rows), "profileDepthsMM": [8, 16],
                   "maximumResidual": max(x["residual"] for x in rows),
                   "minimumDeterminant": min(x["minimumDeterminant"] for x in rows),
                   "peakSwiftCDifferenceN": max(float(s.split("=")[-1]) for s in trace.splitlines()
                                                if s.startswith("sites="))}
        for key in ("nearest", "blended", "calibrated", "fitted"):
            errors = sorted(row[key + "Error"] for row in rows)
            summary[key] = {"passed": sum(e <= 0.2 for e in errors),
                            "median": statistics.median(errors),
                            "p95": errors[math.ceil(0.95 * len(errors)) - 1], "peak": max(errors)}
        report = json.dumps(summary, sort_keys=True, indent=2, allow_nan=False)
        (out / "summary.json").write_text(report + "\n")
        print(report)
        require(summary["fitted"]["passed"] == len(rows), "At least one profile missed 20%.")


if __name__ == "__main__":
    main()
