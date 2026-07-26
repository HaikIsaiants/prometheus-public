import argparse
import json
import pathlib
import subprocess
import sys
import tempfile


ROOT = pathlib.Path(__file__).resolve().parents[1]


def load(path):
    return json.loads(path.read_text(encoding="utf-8"))


def run(sim, fsw, name, directory):
    summary = directory / f"{name}.json"
    process = subprocess.run([
        sys.executable,
        ROOT / "tools" / "run_lab.py",
        "--sim", sim,
        "--fsw", fsw,
        "--scenario", ROOT / "scenarios" / "powered_descent.scn",
        "--output", directory / f"{name}.h5",
        "--summary", summary,
        "--repeat", "2",
    ], check=True, capture_output=True, text=True)
    first = load(summary)
    second = load(directory / f"{name}.repeat2.json")
    if first != second or first["telemetry_hash"] != process.stdout.strip():
        raise RuntimeError(f"{name} replay mismatch")
    return first


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--sim", required=True)
    parser.add_argument("--cpp-fsw", required=True)
    parser.add_argument("--rust-fsw", required=True)
    parser.add_argument("--compare-fsw", required=True)
    args = parser.parse_args()
    with tempfile.TemporaryDirectory(prefix="prometheus-rust-process-") as directory:
        root = pathlib.Path(directory)
        results = {
            "C++": run(args.sim, args.cpp_fsw, "cpp", root),
            "Rust": run(args.sim, args.rust_fsw, "rust", root),
            "comparison": run(args.sim, args.compare_fsw, "compare", root),
        }
        reference = results["C++"]
        for name, result in results.items():
            if result["telemetry_hash"] != reference["telemetry_hash"] or result != reference:
                raise RuntimeError(f"{name} flight software result mismatch")


if __name__ == "__main__":
    main()
