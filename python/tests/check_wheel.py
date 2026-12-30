"""Build a wheel, verify its notices, then test an isolated installation."""

import os
from pathlib import Path
import subprocess
import sys
from tempfile import TemporaryDirectory
import venv
from zipfile import ZipFile


ROOT = Path(__file__).resolve().parents[2]


def check_notices(wheel):
    notices = [ROOT / name for name in ("LICENSE", "NOTICE", "THIRD_PARTY_NOTICES.md")]
    notices.extend((ROOT / "docs/licenses").glob("*.txt"))
    with ZipFile(wheel) as archive:
        (metadata,) = (p for p in archive.namelist() if p.endswith(".dist-info/METADATA"))
        prefix = metadata.removesuffix("METADATA") + "licenses/"
        for notice in notices:
            path = prefix + notice.relative_to(ROOT).as_posix()
            if archive.read(path) != notice.read_bytes():
                raise ValueError(f"Incorrect wheel notice: {path}")


def main():
    with TemporaryDirectory(prefix="voxengine-wheel-") as tmp:
        work = Path(tmp).resolve()
        subprocess.run([sys.executable, "-m", "pip", "wheel", "--no-deps",
                        "--wheel-dir", str(work), str(ROOT)], check=True, cwd=work)
        (wheel,) = work.glob("voxengine-*.whl")
        check_notices(wheel)
        env = work / "venv"
        venv.EnvBuilder(with_pip=True).create(env)
        python = env / ("Scripts/python.exe" if os.name == "nt" else "bin/python")
        subprocess.run([python, "-I", "-m", "pip", "install", "--no-index",
                        "--no-deps", wheel], check=True, cwd=work)
        subprocess.run([python, "-I", "-B", "-m", "unittest", "discover",
                        "-s", ROOT / "python/tests", "-v"], check=True, cwd=work)


if __name__ == "__main__":
    main()
