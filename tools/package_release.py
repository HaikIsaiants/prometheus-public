import argparse
import json
import pathlib
import shutil
import tempfile
import zipfile

from evidence import file_hash


def options():
    parser = argparse.ArgumentParser()
    parser.add_argument("--build-dir", type=pathlib.Path, required=True)
    parser.add_argument("--output", type=pathlib.Path, required=True)
    parser.add_argument("--source-root", type=pathlib.Path, default=pathlib.Path(__file__).parent.parent)
    return parser.parse_args()


def copy_tree(source, destination):
    shutil.copytree(source, destination, ignore=shutil.ignore_patterns("__pycache__", "*.pyc"))


def write_zip(root, output):
    with zipfile.ZipFile(output, "w", compression=zipfile.ZIP_DEFLATED, compresslevel=9) as archive:
        # Fixed timestamps and sorted paths make archive bytes reproducible.
        for path in sorted((item for item in root.rglob("*") if item.is_file()),
                           key=lambda item: item.relative_to(root).as_posix()):
            name = path.relative_to(root).as_posix()
            info = zipfile.ZipInfo(name, (1980, 1, 1, 0, 0, 0))
            info.compress_type = zipfile.ZIP_DEFLATED
            mode = 0o100755 if name.startswith("bin/") else 0o100644
            info.external_attr = mode << 16
            archive.writestr(info, path.read_bytes())


def main():
    args = options()
    root = args.source_root.resolve()
    build = args.build_dir.resolve()
    output = args.output.resolve()
    output.parent.mkdir(parents=True, exist_ok=True)
    with tempfile.TemporaryDirectory(prefix="prometheus-package-") as temporary:
        package = pathlib.Path(temporary) / "Prometheus"
        binary = package / "bin"
        binary.mkdir(parents=True)
        candidates = [build / "bin" / "prometheus_sim.exe", build / "bin" / "prometheus_fsw.exe",
                      build / "bin" / "prometheus_sim", build / "bin" / "prometheus_fsw"]
        executables = [path for path in candidates if path.is_file()]
        if len(executables) != 2:
            raise RuntimeError("release executables are missing")
        for path in executables:
            shutil.copy2(path, binary / path.name)
        for path in sorted((build / "bin").glob("*.dll")):
            shutil.copy2(path, binary / path.name)
        copy_tree(root / "config", package / "config")
        copy_tree(root / "scenarios", package / "scenarios")
        copy_tree(root / "tools", package / "tools")
        copy_tree(root / "benchmarks", package / "benchmarks")
        for name in ("README.md", "architecture.md"):
            shutil.copy2(root / name, package / name)
        entries = [
            {"path": path.relative_to(package).as_posix(), "sha256": file_hash(path)}
            for path in sorted((item for item in package.rglob("*") if item.is_file()),
                               key=lambda item: item.relative_to(package).as_posix())
        ]
        manifest = {
            "schema_version": 1,
            "name": "Prometheus",
            "version": "0.1.0",
            "files": entries,
        }
        (package / "release_manifest.json").write_text(json.dumps(manifest, indent=2) + "\n", encoding="utf-8")
        write_zip(package, output)
    print(json.dumps({"archive": str(output), "sha256": file_hash(output)}, separators=(",", ":")))


if __name__ == "__main__":
    main()
