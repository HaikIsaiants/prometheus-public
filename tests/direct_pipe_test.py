import argparse
import json
import pathlib
import subprocess
import sys
import tempfile

import h5py


ROOT = pathlib.Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "tools"))

from run_monte_carlo import direct_once


def legacy(sim, fsw, scenario, output, summary):
    subprocess.run([
        sys.executable,
        ROOT / "tools" / "run_lab.py",
        "--sim", sim,
        "--fsw", fsw,
        "--scenario", scenario,
        "--output", output,
        "--summary", summary,
        "--no-telemetry",
    ], check=True, capture_output=True, text=True)


def load(path):
    return json.loads(path.read_text(encoding="utf-8"))


def scenario(path, name, faulted, duration=None):
    values = {
        "name": name,
        "engine_failure_index": "0" if faulted else "-1",
        "engine_failure_time_ns": "1000000000",
        "engine_failure_scale": "0.8" if faulted else "1",
    }
    if duration:
        values["duration_ns"] = duration
    lines = []
    for line in (ROOT / "scenarios" / "powered_descent.scn").read_text(encoding="utf-8").splitlines():
        key = line.split("=", 1)[0]
        lines.append(f"{key}={values[key]}" if key in values else line)
    path.write_text("\n".join(lines) + "\n", encoding="utf-8")


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--sim", required=True)
    parser.add_argument("--fsw", required=True)
    args = parser.parse_args()
    with tempfile.TemporaryDirectory(prefix="prometheus-direct-") as directory:
        root = pathlib.Path(directory)
        for name, faulted, duration in (("nominal", False, None), ("faulted", True, "2000000000")):
            scenario_path = root / f"{name}.scn"
            scenario(scenario_path, f"direct_pipe_{name}", faulted, duration)
            legacy_summary = root / f"{name}-legacy.json"
            direct_summary = root / f"{name}-direct.json"
            telemetry = root / f"{name}.h5" if not faulted else None
            legacy(args.sim, args.fsw, scenario_path, root / f"{name}-legacy.h5", legacy_summary)
            direct_once(args.sim, args.fsw, scenario_path, direct_summary, telemetry)
            if load(legacy_summary) != load(direct_summary):
                raise RuntimeError(f"{name} direct-pipe result mismatch")
        replay = root / "nominal-replay.json"
        direct_once(args.sim, args.fsw, root / "nominal.scn", replay)
        if load(root / "nominal-direct.json") != load(replay):
            raise RuntimeError("direct-pipe replay mismatch")
        with h5py.File(root / "nominal.h5", "r") as telemetry:
            stored_hash = telemetry.attrs["telemetry_hash"]
            if isinstance(stored_hash, bytes):
                stored_hash = stored_hash.decode()
            if stored_hash != load(root / "nominal-direct.json")["telemetry_hash"]:
                raise RuntimeError("direct-pipe telemetry mismatch")
        try:
            direct_once(root / "missing-simulator", args.fsw, root / "nominal.scn", root / "missing.json")
        except FileNotFoundError:
            pass
        else:
            raise RuntimeError("direct-pipe startup failure was not detected")


if __name__ == "__main__":
    main()
