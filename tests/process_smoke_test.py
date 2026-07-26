import argparse
import contextlib
import json
import pathlib
import subprocess
import sys
import tempfile


ROOT = pathlib.Path(__file__).resolve().parents[1]


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("kind", choices=("landing", "monte-carlo", "realtime"))
    parser.add_argument("--sim", required=True)
    parser.add_argument("--fsw", required=True)
    parser.add_argument("--output-dir", type=pathlib.Path)
    args = parser.parse_args()
    context = contextlib.nullcontext(args.output_dir) if args.output_dir \
        else tempfile.TemporaryDirectory(prefix=f"prometheus-{args.kind}-")
    with context as directory:
        output = pathlib.Path(directory)
        output.mkdir(parents=True, exist_ok=True)
        if args.kind == "landing":
            summary = output / "landing.json"
            command = [
                sys.executable, ROOT / "tools" / "run_lab.py",
                "--sim", args.sim,
                "--fsw", args.fsw,
                "--scenario", ROOT / "scenarios" / "powered_descent.scn",
                "--output", output / "landing.h5",
                "--summary", summary,
                "--repeat", "2",
            ]
        elif args.kind == "monte-carlo":
            command = [
                sys.executable, ROOT / "tools" / "run_monte_carlo.py",
                "--sim", args.sim,
                "--fsw", args.fsw,
                "--scenario", ROOT / "scenarios" / "powered_descent.scn",
                "--runs", "2",
                "--workers", "2",
                "--seed", "23004",
                "--fault-probability", "0",
                "--replay-count", "1",
                "--bootstrap", "50",
                "--output", output / "monte-carlo.json",
                "--trajectories", output / "monte-carlo.npz",
            ]
        else:
            command = [
                sys.executable, ROOT / "tools" / "run_realtime.py",
                "--sim", args.sim,
                "--fsw", args.fsw,
                "--scenario", ROOT / "scenarios" / "powered_descent.scn",
                "--output", output / "realtime.json",
                "--artifact-dir", output / "realtime-artifacts",
                "--instances", "1",
                "--soak-seconds", "0.1",
                "--unpaced",
            ]
        subprocess.run([str(value) for value in command], check=True)
        if args.kind == "landing":
            result = json.loads(summary.read_text(encoding="utf-8"))
            if not result["touchdown"] or not result["constraints_satisfied"]:
                raise RuntimeError("powered descent did not reach a valid touchdown")


if __name__ == "__main__":
    main()
