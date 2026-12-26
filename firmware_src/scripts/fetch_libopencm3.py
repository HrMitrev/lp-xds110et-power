#!/usr/bin/env python3
"""
Fetch libopencm3 (msp432e4 branch) into firmware_src/third_party/libopencm3.

Clones (or updates) https://github.com/HrMitrev/libopencm3.git tracking
the `msp432e4` branch into firmware_src/third_party/libopencm3/.
"""

import argparse
import os
import shutil
import stat
import subprocess
import sys
import tempfile
from pathlib import Path

LOCM3_REPO_URL = "https://github.com/HrMitrev/libopencm3.git"
LOCM3_DEFAULT_BRANCH = "msp432e4"


def is_locm3_present(dest_dir: Path) -> bool:
    """Return True if expected libopencm3 MSP432E4 sources exist in dest_dir."""
    return (
        (dest_dir / "include" / "libopencm3" / "msp432" / "e4" / "usb.h").is_file()
        and (dest_dir / "lib" / "msp432" / "e4" / "systemcontrol.c").is_file()
        and (dest_dir / "scripts" / "irq2nvic_h").is_file()
    )


def _clear_readonly_and_retry(func, path, _exc) -> None:
    os.chmod(path, stat.S_IWRITE)
    func(path)


def _rmtree(path: Path, ignore_errors: bool = False) -> None:
    try:
        if sys.version_info >= (3, 12):
            shutil.rmtree(path, onexc=_clear_readonly_and_retry)
        else:
            shutil.rmtree(path, onerror=_clear_readonly_and_retry)
    except OSError:
        if not ignore_errors:
            raise


def _run_git(args: list[str], cwd: Path | None = None) -> str:
    cmd = ["git", *args]
    res = subprocess.run(cmd, cwd=cwd, check=True, text=True, capture_output=True)
    return res.stdout.strip()


def fetch_libopencm3(
    dest_dir: Path,
    repo_url: str = LOCM3_REPO_URL,
    branch: str = LOCM3_DEFAULT_BRANCH,
    ref: str | None = None,
    depth: int = 1,
    update: bool = False,
    force: bool = False,
) -> None:
    if not force and is_locm3_present(dest_dir):
        if not update:
            rev = ""
            if (dest_dir / ".git").exists():
                try:
                    rev = (
                        f" ({_run_git(['rev-parse', '--short', 'HEAD'], cwd=dest_dir)})"
                    )
                except subprocess.CalledProcessError:
                    pass
            print(
                f"libopencm3 sources already exist in {dest_dir}{rev}. Skipping download."
            )
            return

        if not (dest_dir / ".git").exists():
            raise RuntimeError(
                f"{dest_dir} exists but is not a git checkout; re-run with --force to replace it."
            )

        print(f"Updating libopencm3 ({branch}) in {dest_dir}...")
        fetch_args = ["fetch", "origin", ref or branch]
        if depth > 0:
            fetch_args.insert(1, f"--depth={depth}")
        _run_git(fetch_args, cwd=dest_dir)
        _run_git(
            ["checkout", "FETCH_HEAD" if ref else f"origin/{branch}"], cwd=dest_dir
        )
        rev = _run_git(["rev-parse", "--short", "HEAD"], cwd=dest_dir)
        print(f"libopencm3 updated to {rev} in {dest_dir}.")
        return

    dest_dir.parent.mkdir(parents=True, exist_ok=True)
    staging_parent = Path(
        tempfile.mkdtemp(prefix=".locm3_staging_", dir=dest_dir.parent)
    )
    staging_dir = staging_parent / "libopencm3"
    try:
        print(f"Cloning libopencm3 ({repo_url}, branch '{branch}')...")
        clone_args = [
            "clone",
            "--branch",
            branch,
            "--single-branch",
        ]
        if depth > 0 and not ref:
            clone_args.extend(["--depth", str(depth)])
        clone_args.extend([repo_url, str(staging_dir)])

        subprocess.run(["git", *clone_args], check=True)

        if ref:
            print(f"Checking out requested ref '{ref}'...")
            _run_git(["checkout", ref], cwd=staging_dir)

        if not is_locm3_present(staging_dir):
            raise RuntimeError(
                f"Cloned repository from {repo_url} (branch '{branch}') is missing expected MSP432E4 files"
            )

        rev = _run_git(["rev-parse", "--short", "HEAD"], cwd=staging_dir)
        if dest_dir.exists():
            _rmtree(dest_dir)
        staging_dir.rename(dest_dir)
        print(f"libopencm3 ({branch} @ {rev}) successfully fetched to {dest_dir}.")
    finally:
        _rmtree(staging_parent, ignore_errors=True)


def main() -> int:
    parser = argparse.ArgumentParser(
        description="Fetch libopencm3 (msp432e4 branch) into firmware_src/third_party/libopencm3."
    )
    parser.add_argument(
        "--dest",
        type=Path,
        default=Path(__file__).resolve().parents[1] / "third_party" / "libopencm3",
        help="Destination directory (default: firmware_src/third_party/libopencm3)",
    )
    parser.add_argument(
        "--repo",
        default=LOCM3_REPO_URL,
        help=f"Git repository URL (default: {LOCM3_REPO_URL})",
    )
    parser.add_argument(
        "--branch",
        default=LOCM3_DEFAULT_BRANCH,
        help=f"Git branch to fetch (default: {LOCM3_DEFAULT_BRANCH})",
    )
    parser.add_argument(
        "--ref",
        default=None,
        help="Optional commit SHA or tag to check out after cloning/fetching",
    )
    parser.add_argument(
        "--depth",
        type=int,
        default=1,
        help="Shallow clone depth (0 for full history; default: 1)",
    )
    parser.add_argument(
        "--update",
        action="store_true",
        help="Fetch and update an existing checkout in-place",
    )
    parser.add_argument(
        "--force",
        action="store_true",
        help="Delete and re-clone existing libopencm3 sources",
    )
    args = parser.parse_args()
    fetch_libopencm3(
        dest_dir=args.dest,
        repo_url=args.repo,
        branch=args.branch,
        ref=args.ref,
        depth=args.depth,
        update=args.update,
        force=args.force,
    )
    return 0


if __name__ == "__main__":
    sys.exit(main())
