#!/usr/bin/env python3
"""Stamp CI development builds with a commit-distance based version."""

from __future__ import annotations

import argparse
import re
import subprocess
from pathlib import Path


PROJECT_VERSION_RE = re.compile(r'(?m)^version\s*=\s*"(?P<version>[^"]+)"')
PACKAGE_VERSION_RE = re.compile(r'(?m)^__version__\s*=\s*"(?P<version>[^"]+)"')
DEV_VERSION_RE = re.compile(r"^(?P<prefix>.+)\.dev(?P<number>\d+)$")
GIT_PROJECT_VERSION_RE = r"^[[:space:]]*version[[:space:]]*="


def read_version(text: str, pattern: re.Pattern[str], source: Path) -> str:
    match = pattern.search(text)
    if not match:
        raise RuntimeError(f"Could not find version in {source}")
    return match.group("version")


def version_at_distance(base_version: str, distance: int) -> str:
    if distance < 0:
        raise ValueError("distance must be non-negative")

    match = DEV_VERSION_RE.match(base_version)
    if not match:
        return base_version

    dev_number = int(match.group("number")) + distance
    return f"{match.group('prefix')}.dev{dev_number}"


def git_output(root: Path, *args: str) -> str:
    result = subprocess.run(
        ["git", *args],
        cwd=root,
        check=True,
        capture_output=True,
        text=True,
    )
    return result.stdout.strip()


def head_project_version(root: Path, pyproject: Path) -> str | None:
    relative_path = pyproject.relative_to(root).as_posix()
    try:
        head_text = git_output(root, "show", f"HEAD:{relative_path}")
    except subprocess.CalledProcessError:
        return None
    return read_version(head_text, PROJECT_VERSION_RE, pyproject)


def distance_since_version_change(root: Path, pyproject: Path, base_version: str) -> int:
    # An uncommitted base-version bump is already the next baseline.
    if head_project_version(root, pyproject) != base_version:
        return 0

    relative_path = pyproject.relative_to(root).as_posix()
    version_revision = git_output(
        root,
        "log",
        "--format=%H",
        "-n",
        "1",
        "-G",
        GIT_PROJECT_VERSION_RE,
        "--",
        relative_path,
    )
    if not version_revision:
        return 0

    count = git_output(root, "rev-list", "--first-parent", "--count", f"{version_revision}..HEAD")
    return int(count)


def replace_version(text: str, pattern: re.Pattern[str], version: str, source: Path) -> str:
    replaced, count = pattern.subn(
        lambda match: match.group(0).replace(match.group("version"), version), text, count=1
    )
    if count != 1:
        raise RuntimeError(f"Could not update version in {source}")
    return replaced


def write_versions(pyproject: Path, package_init: Path, version: str) -> None:
    pyproject.write_text(
        replace_version(pyproject.read_text(), PROJECT_VERSION_RE, version, pyproject)
    )
    package_init.write_text(
        replace_version(package_init.read_text(), PACKAGE_VERSION_RE, version, package_init)
    )


def main() -> None:
    parser = argparse.ArgumentParser(
        description="Generate the development version for the current CI checkout."
    )
    parser.add_argument(
        "--write",
        action="store_true",
        help="Update pyproject.toml and airbot_calib.__version__ for this checkout.",
    )
    args = parser.parse_args()

    root = Path(__file__).resolve().parents[1]
    pyproject = root / "pyproject.toml"
    package_init = root / "src" / "airbot_calib" / "__init__.py"

    base_version = read_version(pyproject.read_text(), PROJECT_VERSION_RE, pyproject)
    distance = distance_since_version_change(root, pyproject, base_version)
    build_version = version_at_distance(base_version, distance)

    if args.write:
        write_versions(pyproject, package_init, build_version)

    print(build_version)


if __name__ == "__main__":
    main()
