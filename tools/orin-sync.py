#!/usr/bin/env python3
"""Mac -> Orin source synchronization; standard library, ssh and rsync only."""
import argparse
import datetime
import fnmatch
import hashlib
import json
import os
from pathlib import Path
import shlex
import subprocess
import sys
import uuid

ROOT = Path(os.environ.get("ORIN_SYNC_LOCAL_ROOT", Path(__file__).resolve().parents[1]))
HOST = os.environ.get("ORIN_SYNC_HOST", "orinnano-super")
REMOTE = os.environ.get("ORIN_SYNC_REMOTE_ROOT", "/home/jetson/project")
STATE = ROOT / ".orin-sync"
BASELINE = STATE / "baseline.json"
SSH = ["ssh", "-o", "BatchMode=yes", "-o", "ConnectTimeout=12",
       "-o", "ServerAliveInterval=10", "-o", "ServerAliveCountMax=3"]
EXCLUDES = [
    ".git", ".orin-sync", ".rsync-partial", ".DS_Store",
    "__pycache__", "*.pyc", "*.pyo", ".venv", "venv", "node_modules",
    ".build", "DerivedData", "xcuserdata",
    ".env", ".env.*", ".runtime", ".tools", "recordings", "*.log", "*.pid",
    "*.o", "*.ko", "*.cmd", "*.mod", "*.mod.c", "Module.symvers", "modules.order",
    "usb-cam/focus-settings.json", "usb-cam/focus-settings.tmp",
    "usb-cam/focus-check.jpg", "usb-cam/focus-preview.jpg",
    "lane-preview/settings.json", "lane-preview/settings.tmp",
    "cv-drive/settings.json", "cv-drive/settings.tmp",
    "cv-drive/drive-settings.json", "cv-drive/drive-settings.tmp",
    "cv-drive/detector.json", "cv-drive/detector.tmp",
    "cv-drive/imu.json", "cv-drive/imu.tmp",
    "cv-drive/race-start.json", "cv-drive/race-start.tmp",
    "wifi-setup/access.json",
]


def excluded(relative):
    return any(fnmatch.fnmatchcase(relative if "/" in pattern else relative.split("/")[-1],
                                  pattern) for pattern in EXCLUDES)


def scan(root):
    root = Path(root)
    if not root.is_dir() or root.is_symlink():
        raise RuntimeError("Project directory is missing or is a symlink: " + str(root))
    result = {}
    for directory, dirs, files in os.walk(root):
        dirs[:] = sorted(d for d in dirs if not excluded(
            (Path(directory) / d).relative_to(root).as_posix()))
        for name in dirs + sorted(files):
            path = Path(directory) / name
            relative = path.relative_to(root).as_posix()
            if excluded(relative):
                continue
            if path.is_symlink():
                raise RuntimeError("Source symlinks require manual review: " + relative)
            if path.is_dir():
                result[relative] = {"kind": "directory"}
            elif path.is_file():
                digest = hashlib.sha256()
                with path.open("rb") as handle:
                    for chunk in iter(lambda: handle.read(1024 * 1024), b""):
                        digest.update(chunk)
                result[relative] = {"kind": "file", "sha256": digest.hexdigest(),
                                    "executable": bool(path.stat().st_mode & 0o111)}
            else:
                raise RuntimeError("Unsupported source file: " + relative)
    return result


def remote_scan():
    # Run this same scanner remotely, without installing dependencies or saving a file.
    result = subprocess.run(
        SSH + [HOST, "python3 - --scan " + shlex.quote(REMOTE)],
        input=Path(__file__).read_text(), text=True, capture_output=True, timeout=90)
    if result.returncode:
        raise RuntimeError("Remote scan failed:\n" + result.stderr.strip())
    return json.loads(result.stdout)


def save_baseline(remote):
    STATE.mkdir(mode=0o700, exist_ok=True)
    temp = STATE / "baseline.tmp"
    temp.write_text(json.dumps({"host": HOST, "remote": REMOTE, "files": remote},
                               ensure_ascii=False, indent=2) + "\n")
    temp.replace(BASELINE)


def differences(local, remote, base):
    pending = sorted(p for p in local if local[p] != remote.get(p))
    conflicts = sorted(p for p in pending if remote.get(p) != base.get(p))
    remote_only = sorted(set(remote) - set(local))
    return pending, conflicts, remote_only


def show(label, paths):
    print("{}: {}".format(label, len(paths)), flush=True)
    for path in paths:
        print("  " + path, flush=True)


def main():
    if len(sys.argv) == 3 and sys.argv[1] == "--scan":
        print(json.dumps(scan(sys.argv[2]), ensure_ascii=False, sort_keys=True))
        return 0
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("action", choices=["init", "status", "push", "verify"])
    args = parser.parse_args()
    # This command belongs on the Mac, never inside the production project on Orin.
    if sys.platform != "darwin":
        raise RuntimeError("Run this synchronization command on the Mac.")
    import fcntl
    STATE.mkdir(mode=0o700, exist_ok=True)
    with (STATE / "lock").open("w") as lock:
        try:
            fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        except BlockingIOError:
            raise RuntimeError("Another synchronization command is running.")
        local, remote = scan(ROOT), remote_scan()
        if args.action == "init":
            if BASELINE.exists():
                raise RuntimeError("Baseline already exists; use status or push.")
            mismatches = [p for p in remote if remote[p] != local.get(p)]
            if mismatches:
                show("Initial copy differs; resolve before initializing", mismatches)
                return 2
            save_baseline(remote)
            print("Initial remote baseline saved. Local additions may now be pushed.")
            return 0
        if not BASELINE.exists():
            raise RuntimeError("No baseline. Complete the initial copy and run init.")
        saved = json.loads(BASELINE.read_text())
        if saved["host"] != HOST or saved["remote"] != REMOTE:
            raise RuntimeError("Destination does not match the saved baseline.")
        pending, conflicts, remote_only = differences(local, remote, saved["files"])
        show("Local paths awaiting synchronization", pending)
        show("Remote modifications blocking overwrite", conflicts)
        show("Remote-only paths preserved (no automatic deletion)", remote_only)
        if args.action == "status":
            return 2 if conflicts else 0
        if args.action == "verify":
            if pending:
                return 1
            print("All included local paths match Orin (SHA-256 and executable flag).")
            return 0
        if conflicts:
            raise RuntimeError("Remote changes found. Compare and merge them on the Mac "
                               "before pushing; the baseline has not been reset.")
        if not pending:
            save_baseline(remote)
            print("Already synchronized.")
            return 0
        stamp = datetime.datetime.now(datetime.timezone.utc).strftime("%Y%m%dT%H%M%SZ")
        backup = REMOTE.rstrip("/") + "-sync-backups/" + stamp + "-" + uuid.uuid4().hex[:8]
        command = ["rsync", "-rlptz", "--checksum", "--itemize-changes",
                   "--delay-updates", "--partial-dir=.rsync-partial", "--timeout=45",
                   "--backup", "--backup-dir=" + backup, "-e", shlex.join(SSH)]
        for pattern in EXCLUDES:
            command += ["--exclude", "/" + pattern if "/" in pattern else pattern]
        command += [str(ROOT) + "/", HOST + ":" + shlex.quote(REMOTE.rstrip("/") + "/")]
        print("Overwrite backups: " + HOST + ":" + backup, flush=True)
        subprocess.run(command, check=True, timeout=1800)
        after_local, after_remote = scan(ROOT), remote_scan()
        if after_local != local:
            raise RuntimeError("Local files changed during transfer. Run status and push again.")
        remaining = [p for p in local if local[p] != after_remote.get(p)]
        if remaining:
            show("Verification failed", remaining)
            return 1
        save_baseline(after_remote)
        print("Synchronization complete; SHA-256 verification passed.", flush=True)
        return 0


if __name__ == "__main__":
    try:
        sys.exit(main())
    except (OSError, RuntimeError, subprocess.SubprocessError, ValueError) as error:
        print("ERROR: " + str(error), file=sys.stderr)
        sys.exit(1)
