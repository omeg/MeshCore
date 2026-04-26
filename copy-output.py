#!/usr/bin/env python3
# Disclaimer: AI-generated (Claude), reviewed manually
"""Post-build action: copy the produced firmware artifact into ./build/.

Filename: <env>-<YYYYMMDD-HHMMSS>-<firmware_version>.<ext>
Keeps only the 5 most recent archives per environment; older ones are deleted.
"""

from datetime import datetime
from pathlib import Path
import shutil

Import("env")

KEEP_COUNT = 5
ARCHIVE_DIR_NAME = "build"

def _firmware_version(env) -> str:
    """Pull FIRMWARE_VERSION out of the env's defines."""
    for item in env.get("CPPDEFINES", []):
        if isinstance(item, tuple) and len(item) == 2 and item[0] == "FIRMWARE_VERSION":
            # Value may be wrapped in escaped quotes (e.g. '\\"v1.15.0\\"').
            return item[1].replace('\\"', "").strip('"')
        if item == "FIRMWARE_VERSION":
            return ""
    return "unknown"


# Highest-priority artifact wins. .zip is the nRF52 DFU package (preferred over
# .uf2 for OTA); .bin/.hex are raw fallbacks.
def _find_artifact(build_dir: Path, progname: str) -> tuple[Path, str] | None:
    candidates = [
        (f"{progname}.zip", "zip"),
        (f"{progname}.uf2", "uf2"),
        (f"{progname}.bin", "bin"),
        (f"{progname}.hex", "hex"),
    ]
    for name, ext in candidates:
        path = build_dir / name
        if path.exists():
            return path, ext
    return None


def _archive(source, target, env):
    build_dir = Path(env.subst("$BUILD_DIR"))
    progname = env.subst("$PROGNAME")
    env_name = env["PIOENV"]

    found = _find_artifact(build_dir, progname)
    if found is None:
        print(f"copy-output: no firmware artifact found in {build_dir}")
        return
    artifact, ext = found

    archive_dir = Path(env["PROJECT_DIR"]) / ARCHIVE_DIR_NAME
    archive_dir.mkdir(exist_ok=True)

    version = _firmware_version(env) or "unknown"
    timestamp = datetime.now().strftime("%Y%m%d-%H%M%S")
    dest = archive_dir / f"{env_name}-{timestamp}-{version}.{ext}"
    shutil.copy2(artifact, dest)
    print(f"copy-output: {artifact.name} -> {dest.relative_to(env['PROJECT_DIR'])}")

    # Prune older archives for this env, keeping the newest KEEP_COUNT by mtime.
    existing = sorted(
        archive_dir.glob(f"{env_name}-*"),
        key=lambda p: p.stat().st_mtime,
        reverse=True,
    )
    for stale in existing[KEEP_COUNT:]:
        try:
            stale.unlink()
            print(f"copy-output: pruned {stale.name}")
        except OSError as exc:
            print(f"copy-output: failed to prune {stale.name}: {exc}")


env.AddPostAction("buildprog", _archive)
