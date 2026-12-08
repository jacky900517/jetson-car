#!/usr/bin/env python3
"""Integration checks using isolated temporary folders on Mac and Orin.

Requires SSH access to orinnano-super. Does not touch the vehicle project.
"""
import importlib.util
import json
import os
from pathlib import Path
import shlex
import subprocess
import sys
import tempfile

SCRIPT = Path(__file__).with_name("orin-sync.py")
spec = importlib.util.spec_from_file_location("orin_sync", SCRIPT)
sync = importlib.util.module_from_spec(spec)
spec.loader.exec_module(sync)


def remote(command):
    return subprocess.check_output(sync.SSH + ["orinnano-super", command], text=True).strip()


def run(env, action, success=True):
    result = subprocess.run([sys.executable, str(SCRIPT), action], env=env,
                            capture_output=True, text=True, timeout=60)
    if (result.returncode == 0) != success:
        raise AssertionError(result.stdout + result.stderr)
    return result


def main():
    outer = remote("mktemp -d /tmp/orin-sync-test.XXXXXXXX")
    assert outer.startswith("/tmp/orin-sync-test.")
    destination = outer + "/project"
    try:
        with tempfile.TemporaryDirectory(prefix="orin-sync-test-") as directory:
            root = Path(directory)
            (root / "sample.py").write_text("original\n")
            (root / "usb-cam").mkdir()
            (root / "usb-cam" / "focus-settings.json").write_text('{"focus": 1}\n')
            remote("mkdir " + shlex.quote(destination))
            subprocess.run(["rsync", "-az", "-e", shlex.join(sync.SSH),
                            directory + "/", "orinnano-super:" + destination + "/"],
                           check=True, capture_output=True)
            env = dict(os.environ, ORIN_SYNC_LOCAL_ROOT=directory,
                       ORIN_SYNC_REMOTE_ROOT=destination, ORIN_SYNC_HOST="orinnano-super")
            run(env, "init")
            (root / "sample.py").write_text("updated on Mac\n")
            (root / "usb-cam" / "focus-settings.json").write_text('{"focus": 9}\n')
            (root / "added.txt").write_text("new file\n")
            run(env, "status")
            assert remote("cat " + shlex.quote(destination + "/sample.py")) == "original"
            run(env, "push")
            run(env, "verify")
            assert remote("cat " + shlex.quote(destination + "/sample.py")) == "updated on Mac"
            assert json.loads(remote("cat " + shlex.quote(
                destination + "/usb-cam/focus-settings.json")))["focus"] == 1
            backups = remote("find " + shlex.quote(destination + "-sync-backups") +
                             " -name sample.py").splitlines()
            assert len(backups) == 1
            assert remote("cat " + shlex.quote(backups[0])) == "original"
            print("PASS: dry status, push, checksum verification, exclusions, overwrite backup")

            (root / "added.txt").unlink()
            run(env, "push")
            assert remote("cat " + shlex.quote(destination + "/added.txt")) == "new file"
            print("PASS: local deletion does not delete remote files")

            remote("printf 'remote edit\\n' > " + shlex.quote(destination + "/sample.py"))
            baseline = (root / ".orin-sync" / "baseline.json").read_bytes()
            blocked = run(env, "push", success=False)
            assert "Remote changes found" in blocked.stderr
            assert remote("cat " + shlex.quote(destination + "/sample.py")) == "remote edit"
            assert (root / ".orin-sync" / "baseline.json").read_bytes() == baseline
            print("PASS: remote edits block overwrite and preserve baseline")

            (root / "sample.py").write_text("remote edit\n")
            run(env, "push")
            (root / "sample.py").write_text("next Mac edit\n")
            run(env, "push")
            run(env, "verify")
            print("PASS: explicit reconciliation allows later synchronization")

            baseline = (root / ".orin-sync" / "baseline.json").read_bytes()
            offline = run(dict(env, ORIN_SYNC_HOST="orin-sync-test.invalid"),
                          "push", success=False)
            assert "Remote scan failed" in offline.stderr
            assert (root / ".orin-sync" / "baseline.json").read_bytes() == baseline
            print("PASS: connection failure reports failure and preserves baseline")
    finally:
        remote("rm -rf -- " + shlex.quote(outer))


if __name__ == "__main__":
    main()
