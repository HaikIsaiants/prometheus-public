import argparse
import json
import os
import pathlib
import subprocess
import sys
import tempfile
import zipfile

from evidence import evidence_hash, file_hash


def options():
    parser = argparse.ArgumentParser()
    parser.add_argument("archive", type=pathlib.Path)
    parser.add_argument("--report", type=pathlib.Path)
    return parser.parse_args()


def extract_verified(archive_path, root):
    root = pathlib.Path(root).resolve()
    with zipfile.ZipFile(archive_path) as archive:
        for info in archive.infolist():
            # Resolve archive paths before extraction to block traversal entries.
            target = (root / info.filename).resolve()
            if root != target and root not in target.parents:
                raise RuntimeError("release archive path escapes extraction root")
            path = pathlib.Path(archive.extract(info, root))
            mode = info.external_attr >> 16 & 0o777
            if mode:
                path.chmod(mode)
    manifest_path = root / "release_manifest.json"
    manifest = json.loads(manifest_path.read_text(encoding="utf-8"))
    expected = {item["path"]: item["sha256"] for item in manifest["files"]}
    actual = {
        path.relative_to(root).as_posix(): file_hash(path)
        for path in root.rglob("*")
        if path.is_file() and path != manifest_path
    }
    if actual != expected:
        raise RuntimeError("release manifest verification failed")
    return manifest, manifest_path


def verify(archive):
    with tempfile.TemporaryDirectory(prefix="Prometheus package ") as temporary:
        root = pathlib.Path(temporary)
        _, manifest_path = extract_verified(archive, root)
        executable_suffix = ".exe" if os.name == "nt" else ""
        sim = root / "bin" / f"prometheus_sim{executable_suffix}"
        fsw = root / "bin" / f"prometheus_fsw{executable_suffix}"
        output = root / "smoke"
        output.mkdir()
        telemetry = output / "landing.h5"
        summary = output / "landing.json"
        viewer = output / "landing.html"
        environment = os.environ.copy()
        # Remove MSYS paths so smoke tests load the bundled DLL set.
        environment["PATH"] = os.pathsep.join(
            value for value in environment.get("PATH", "").split(os.pathsep)
            if "msys64" not in value.lower()
        )
        subprocess.run([
            sys.executable,
            str(root / "tools" / "run_lab.py"),
            "--sim", str(sim),
            "--fsw", str(fsw),
            "--scenario", str(root / "scenarios" / "powered_descent.scn"),
            "--output", str(telemetry),
            "--summary", str(summary),
            "--repeat", "2",
        ], check=True, env=environment)
        subprocess.run([sys.executable, str(root / "tools" / "view_telemetry.py"), str(telemetry),
                        "--output", str(viewer), "--max-frames", "120"], check=True, env=environment)
        subprocess.run([sys.executable, str(root / "tools" / "verify_viewer.py"), str(viewer),
                        "--telemetry", str(telemetry)], check=True, env=environment)
        runs = []
        for index in range(2):
            suffix = "" if index == 0 else ".repeat2"
            run_telemetry = output / f"landing{suffix}.h5"
            run_summary = output / f"landing{suffix}.json"
            summary_value = json.loads(run_summary.read_text(encoding="utf-8"))
            if not summary_value["touchdown"] or not summary_value["constraints_satisfied"]:
                raise RuntimeError("packaged powered descent did not reach a valid touchdown")
            runs.append({
                "telemetry_sha256": file_hash(run_telemetry),
                "telemetry_hash": summary_value["telemetry_hash"],
                "summary_sha256": file_hash(run_summary),
            })
        result = {
            "schema_version": 1,
            "archive_sha256": file_hash(archive),
            "release_manifest_sha256": file_hash(manifest_path),
            "executables": {"sim_sha256": file_hash(sim), "fsw_sha256": file_hash(fsw)},
            "runs": runs,
            "viewer_sha256": file_hash(viewer),
        }
        result["evidence_sha256"] = evidence_hash(result)
    return result


def main():
    args = options()
    result = verify(args.archive)
    if args.report:
        args.report.parent.mkdir(parents=True, exist_ok=True)
        args.report.write_text(json.dumps(result, indent=2) + "\n", encoding="utf-8")
    print(json.dumps(result, separators=(",", ":")))


if __name__ == "__main__":
    main()
