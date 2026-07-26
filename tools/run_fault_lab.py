import argparse
import json
import pathlib
import subprocess
import sys

from evidence import evidence_hash, file_hash, json_hash


def options():
    parser = argparse.ArgumentParser()
    parser.add_argument("--sim", required=True)
    parser.add_argument("--fsw", required=True)
    parser.add_argument("--manifest", type=pathlib.Path, required=True)
    parser.add_argument("--output", type=pathlib.Path, required=True)
    parser.add_argument("--repeat", type=int, default=2)
    return parser.parse_args()


def command(args, case, root):
    name = case["name"]
    return [
        sys.executable,
        str(pathlib.Path(__file__).with_name("run_lab.py")),
        "--sim",
        args.sim,
        "--fsw",
        args.fsw,
        "--scenario",
        str(root / case["scenario"]),
        "--output",
        str(args.output / f"{name}.h5"),
        "--summary",
        str(args.output / f"{name}.json"),
        "--repeat",
        str(args.repeat),
    ]


def validate(case, summary):
    expected = {
        "injected_fault_mask": case["expected_injected_fault_mask"],
        "flight_fault_mask": case["expected_flight_fault_mask"],
        "touchdown": case["expect_touchdown"],
    }
    if {key: summary[key] for key in expected} != expected:
        raise RuntimeError(f"{case['name']} produced unexpected fault behavior")


def main():
    args = options()
    manifest = json.loads(args.manifest.read_text(encoding="utf-8"))
    root = args.manifest.parent.parent
    if manifest.get("schema_version") != 1 or args.repeat < 1:
        raise ValueError("invalid fault campaign")
    args.output.mkdir(parents=True, exist_ok=True)
    results = []
    for case in manifest["cases"]:
        process = subprocess.run(command(args, case, root), check=True, capture_output=True, text=True)
        summary = json.loads((args.output / f"{case['name']}.json").read_text(encoding="utf-8"))
        validate(case, summary)
        artifacts = []
        for index in range(args.repeat):
            suffix = "" if index == 0 else f".repeat{index + 1}"
            telemetry = args.output / f"{case['name']}{suffix}.h5"
            summary_path = args.output / f"{case['name']}{suffix}.json"
            artifacts.append({
                "telemetry_sha256": file_hash(telemetry),
                "summary_sha256": file_hash(summary_path),
            })
        results.append({"name": case["name"], "telemetry_hash": process.stdout.strip(),
                        "artifacts": artifacts, "summary": summary})
    inputs = {
        "manifest_sha256": file_hash(args.manifest),
        "sim_sha256": file_hash(args.sim),
        "fsw_sha256": file_hash(args.fsw),
        "harness_sha256": file_hash(pathlib.Path(__file__)),
        "lab_harness_sha256": file_hash(pathlib.Path(__file__).with_name("run_lab.py")),
        "scenarios": {
            case["name"]: file_hash(root / case["scenario"])
            for case in manifest["cases"]
        },
    }
    report = {
        "schema_version": 1,
        "experiment": "fault_campaign",
        "input_hash": json_hash(inputs),
        "input_manifest": inputs,
        "repeat": args.repeat,
        "cases": results,
    }
    report["evidence_sha256"] = evidence_hash(report)
    path = args.output / "fault_campaign.json"
    path.write_text(json.dumps(report, indent=2) + "\n", encoding="utf-8")
    print(path)


if __name__ == "__main__":
    main()
