import filecmp
import pathlib
import subprocess
import sys
import tempfile


ROOT = pathlib.Path(__file__).resolve().parents[1]


def main():
    with tempfile.TemporaryDirectory() as directory:
        output = pathlib.Path(directory)
        subprocess.run([sys.executable, str(ROOT / "tools" / "generate_guidance_model.py"), str(output)], check=True)
        for name in ("guidance_model.c", "guidance_model.h"):
            if not filecmp.cmp(output / name, ROOT / "guidance" / "generated" / name, shallow=False):
                raise RuntimeError(f"generated guidance model drifted: {name}")


if __name__ == "__main__":
    main()
