#!/usr/bin/env python3
"""Check release versions and optional local dependency checkouts."""

import argparse
import re
import subprocess
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent


def git(*args, cwd=ROOT):
    return subprocess.run(
        ["git", *args], cwd=cwd, check=True, capture_output=True, text=True
    ).stdout.strip()


def check(dev=False, tag=None, deb=None):
    version = (ROOT / "VERSION").read_text().strip()
    if not re.fullmatch(r"\d+\.\d+\.\d+", version):
        raise ValueError(f"invalid VERSION: {version!r}")
    module = (ROOT / "MODULE.bazel").read_text()
    match = re.search(
        r'module\(\s*name\s*=\s*"whl_fast_lio2",\s*version\s*=\s*"([^"]+)"', module
    )
    if not match or match.group(1) != version:
        raise ValueError("MODULE.bazel version must match VERSION")

    repos = (ROOT / "deps.repos").read_text()
    for module_name, checkout in (
        ("wheelos_core", "core"),
        ("wheelos_msgs", "wheelos_msgs"),
    ):
        pin = re.search(
            rf'git_override\(\s*module_name\s*=\s*"{module_name}",\s*'
            r'commit\s*=\s*"([0-9a-f]{40})"',
            module,
        )
        manifest = re.search(
            rf"(?m)^  {checkout}:\s*\n(?:    [^\n]*\n)*?"
            r"    version: ([0-9a-f]{40})\s*$",
            repos,
        )
        if not pin or not manifest or pin.group(1) != manifest.group(1):
            raise ValueError(
                f"{module_name} pins differ in MODULE.bazel and deps.repos"
            )
        if dev:
            path = ROOT / "pkgs" / checkout
            if not (path / ".git").exists():
                raise ValueError(f"missing checkout {path}; import deps.repos first")
            actual = git("rev-parse", "HEAD", cwd=path)
            if actual != pin.group(1):
                raise ValueError(f"{path} is at {actual}, expected {pin.group(1)}")
            if git("status", "--porcelain", "--untracked-files=normal", cwd=path):
                print(f"warning: {path} has local changes", file=sys.stderr)

    if tag is not None:
        if tag != f"v{version}":
            raise ValueError(f"release tag must be v{version}, not {tag!r}")
        if git("status", "--porcelain", "--untracked-files=normal"):
            raise ValueError("tagged release requires a clean checkout")
        if git("rev-parse", f"refs/tags/{tag}^{{commit}}") != git("rev-parse", "HEAD"):
            raise ValueError("release tag does not identify HEAD")

    if deb is not None:
        fields = subprocess.run(
            ["dpkg-deb", "-f", str(deb), "Package", "Version", "Architecture"],
            check=True,
            capture_output=True,
            text=True,
        ).stdout.splitlines()
        if fields != [
            "Package: wheelos-fast-lio2",
            f"Version: {version}",
            "Architecture: amd64",
        ]:
            raise ValueError(f"unexpected Debian metadata: {fields}")
    return version


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "--dev", action="store_true", help="check local source revisions"
    )
    parser.add_argument("--tag", help="require a clean checkout of this release tag")
    parser.add_argument("--deb", type=Path, help="check candidate package metadata")
    args = parser.parse_args()
    try:
        print(check(dev=args.dev, tag=args.tag, deb=args.deb))
    except (OSError, ValueError, subprocess.CalledProcessError) as error:
        print(f"build check failed: {error}", file=sys.stderr)
        return 1
    return 0


if __name__ == "__main__":
    sys.exit(main())
