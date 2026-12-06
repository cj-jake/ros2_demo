"""Build an installable source archive from this checkout, without simulator assets."""

import argparse
import hashlib
from pathlib import Path
import tarfile
import tempfile


def build_archive(output: Path, recording: Path | None = None, compiled_prefix: Path | None = None):
    deploy = Path(__file__).resolve().parent
    root = deploy.parent
    files = {name: deploy / name for name in ("pyproject.toml", "install.sh", "README.md",
                                               "calibration.example.json")}
    for name in ("__init__.py", "replay.py", "guard.py", "calibration.py", "verify.py"):
        files[f"deploy/{name}"] = deploy / name
    if (root / "vision.py").is_file():
        files["vision.py"] = root / "vision.py"
    elif (root / "vision/__init__.py").is_file():
        for path in (root / "vision").glob("*"):
            if path.suffix not in (".py", ".json", ".md") or not path.is_file():
                continue
            files[str(path.relative_to(root))] = path
    else:
        raise ValueError("expected shared detector at vision.py or vision/__init__.py")
    # Only ship sources, never a machine-specific colcon build/install tree.
    ros = root / "ros"
    excluded = {"build", "install", "log", "__pycache__", ".pytest_cache"}
    for path in ros.rglob("*"):
        if (path.is_file() and not path.is_symlink() and path.suffix != ".pyc"
                and not any(part.startswith(".") or part in excluded for part in path.relative_to(ros).parts)):
            files[str(path.relative_to(root))] = path
    if recording is not None:
        if recording.suffix != ".npz" or not recording.is_file():
            raise ValueError("recording must be an existing .npz file")
        files["sample.npz"] = recording
    if compiled_prefix is not None:
        for name in ("base_guard", "pick_mission"):
            if not (compiled_prefix / "lib/mobile_pick" / name).is_file():
                raise ValueError(f"compiled mobile_pick executable missing: {name}")
        for path in compiled_prefix.rglob("*"):
            if path.is_file() and not path.is_symlink() and "__pycache__" not in path.parts:
                files[f"ros-prefix/{path.relative_to(compiled_prefix)}"] = path
    output.parent.mkdir(parents=True, exist_ok=True)
    with tempfile.TemporaryDirectory(dir=output.parent) as staging:
        digest = Path(staging) / "SHA256SUMS"
        digest.write_text("".join(f"{hashlib.sha256(path.read_bytes()).hexdigest()}  {name}\n"
                                  for name, path in sorted(files.items())))
        files[digest.name] = digest
        tmp = Path(staging) / "bundle.tar.gz"
        with tarfile.open(tmp, mode="w:gz") as archive:
            for name, path in sorted(files.items()):
                archive.add(path, f"robot-deploy/{name}", recursive=False)
        tmp.replace(output)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("output", type=Path)
    parser.add_argument("--recording", type=Path, help="include this recorded frame as sample.npz")
    parser.add_argument("--compiled-prefix", type=Path,
                        help="include the built C++ mobile_pick colcon package prefix")
    args = parser.parse_args()
    try:
        build_archive(args.output, args.recording, args.compiled_prefix)
    except (ValueError, OSError) as exc:
        parser.exit(2, f"archive build failed: {exc}\n")
    print(args.output)


if __name__ == "__main__":
    main()
