#!/usr/bin/env python3
"""Pull new cv-drive recordings and run logs from the Orin to this Mac (one pass, then exit).

Run on demand after a test ("跑完了": recording stopped, UART disconnected). The Orin lists finished
recordings (after "停止錄影" and the MP4 conversion) and run logs (saved at "中斷 UART") at
GET /api/exports; anything newer than the cutoff in the state file and not yet here is
downloaded over HTTP (no SSH, so the Tailscale SSH re-check never blocks it).

Files, sorted by time in OUTPUT:
    <UTC>-overlay.mp4   camera | mask, as on the page
    <UTC>-raw.mp4       clean camera frames
    <UTC>-run<N>.json   run log (+ drive settings, IMU state, lap map hash)

    python3 tools/mac-run-sync.py [--since 2026-11-03T00:00:00Z]
"""
import argparse
from datetime import datetime, timezone
import json
import os
from pathlib import Path
import sys
import urllib.request

ORIN = "http://100.101.163.127:8084"
OUTPUT = Path.home() / "Datasets" / "jetson-car-runs"
STATE = OUTPUT / ".sync-state.json"
TIMEOUT = 4


def fetch(path, timeout=TIMEOUT):
    with urllib.request.urlopen(ORIN + path, timeout=timeout) as response:
        return response.read()


def download(path, target, expected=None):
    if target.exists() and (expected is None or target.stat().st_size == expected):
        return False
    partial = target.with_name(target.name + ".partial")
    with urllib.request.urlopen(ORIN + path, timeout=30) as response, partial.open("wb") as output:
        while chunk := response.read(1 << 20):
            output.write(chunk)
    if expected is not None and partial.stat().st_size != expected:
        partial.unlink()
        raise IOError(f"{path}: {partial.stat().st_size if partial.exists() else 0} of {expected} bytes")
    partial.replace(target)
    return True


def stamp(name):
    """20261103T100717Z-xxxxxxxx / 20261103T100720Z-run3 -> aware datetime."""
    return datetime.strptime(name[:16], "%Y%m%dT%H%M%SZ").replace(tzinfo=timezone.utc)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--since", help="ISO time; only items after it (default: first run of this script)")
    args = parser.parse_args()
    OUTPUT.mkdir(parents=True, exist_ok=True)
    state = json.loads(STATE.read_text()) if STATE.exists() else {}
    if args.since:
        state["since"] = args.since
    state.setdefault("since", datetime.now(timezone.utc).isoformat())
    STATE.write_text(json.dumps(state, indent=1))
    since = datetime.fromisoformat(state["since"].replace("Z", "+00:00"))
    try:
        exports = json.loads(fetch("/api/exports"))
    except OSError:
        return 0  # Orin off or cv-drive not running: try again next time
    got = []
    for run in exports.get("runs", []):
        if stamp(run["name"]) >= since and download(f"/runs/{run['name']}.json", OUTPUT / f"{run['name']}.json",
                                                    run.get("bytes")):
            got.append(run["name"])
    for rec in exports.get("recordings", []):
        if stamp(rec["name"]) < since:
            continue
        when = rec["name"][:16]
        pairs = [(rec["name"], "raw", rec.get("clean_bytes"))]
        if rec.get("compare"):
            pairs.append((rec["compare"], "overlay", rec.get("compare_bytes")))
        for name, kind, size in pairs:
            if download(f"/recordings/{name}.mp4", OUTPUT / f"{when}-{kind}.mp4", size):
                got.append(f"{when}-{kind}")
    if got:
        print(datetime.now().isoformat(timespec="seconds"), "downloaded", ", ".join(got), flush=True)
    return 0


if __name__ == "__main__":
    try:
        sys.exit(main())
    except Exception as exc:  # run it again to retry; finished files are kept
        print(datetime.now().isoformat(timespec="seconds"), "error:", exc, file=sys.stderr, flush=True)
        sys.exit(1)
