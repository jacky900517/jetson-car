#!/usr/bin/env python3
"""Render a lane model over a recorded video with the same steps as 8084's YOLO mode.

ONNX (NMS-free) → yolo-preview prepare/decode → cv-drive CvLane line fitting and target.
Left: camera + predicted mask + steering arrow. Right: mask with fitted lines.
Writes an H.264 MP4 and a per-frame summary JSON; runs on the Mac, no Orin needed.
"""
import argparse
from collections import Counter
import importlib.util
import json
from pathlib import Path
import subprocess
import time

import cv2
import numpy as np
import onnxruntime as ort

ROOT = Path(__file__).resolve().parents[1]


def load(name, path):
    spec = importlib.util.spec_from_file_location(name, path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


inference = load("yolo_inference", ROOT / "yolo-preview" / "inference.py")
lane_cv = load("cv_drive_lane", ROOT / "cv-drive" / "lane_cv.py")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("video", type=Path)
    parser.add_argument("--model", type=Path, required=True, help="NMS-free best.onnx")
    parser.add_argument("--output", type=Path, required=True, help="output .mp4")
    parser.add_argument("--confidence", type=float, default=.25)
    parser.add_argument("--roi-top", type=int, default=20)
    parser.add_argument("--lookahead", type=int, default=45)
    parser.add_argument("--camera-center", type=int, default=50)
    args = parser.parse_args()
    if args.output.exists():
        parser.error(f"Output exists: {args.output}")
    settings = dict(lane_cv.DEFAULTS, roi_top=args.roi_top, lookahead=args.lookahead,
                    camera_center=args.camera_center)
    session = ort.InferenceSession(str(args.model), providers=["CPUExecutionProvider"])
    names = [o.name for o in session.get_outputs()]
    cap = cv2.VideoCapture(str(args.video))
    fps = cap.get(cv2.CAP_PROP_FPS) or 30
    w, h = int(cap.get(cv2.CAP_PROP_FRAME_WIDTH)), int(cap.get(cv2.CAP_PROP_FRAME_HEIGHT))
    args.output.parent.mkdir(parents=True, exist_ok=True)
    encoder = subprocess.Popen(
        ["ffmpeg", "-hide_banner", "-loglevel", "error", "-y", "-f", "rawvideo", "-pix_fmt", "bgr24",
         "-s", f"{w*2}x{h}", "-r", f"{fps:.6f}", "-i", "-", "-c:v", "libx264", "-preset", "veryfast",
         "-crf", "20", "-pix_fmt", "yuv420p", "-movflags", "+faststart", str(args.output)],
        stdin=subprocess.PIPE)
    lane, frames, states, counts, infer_ms = lane_cv.CvLane(), [], Counter(), Counter(), []
    index = 0
    started = time.perf_counter()
    while True:
        ok, frame = cap.read()
        if not ok:
            break
        t = index / fps
        tensor, transform = inference.prepare(frame)
        begin = time.perf_counter()
        pred, proto = session.run(names, {session.get_inputs()[0].name: tensor})
        infer_ms.append((time.perf_counter()-begin)*1000)
        mask, detections = inference.decode(pred, proto, frame.shape, transform, args.confidence)
        raw, binary, metrics = lane.process(frame, settings, now=t, line_mask=mask)
        raw[mask] = (raw[mask]*.45 + np.array([80, 225, 100])*.55).astype(np.uint8)
        label = (f'{t:6.1f}s  lanes {len(detections)}  {metrics["state"]}  '
                 f'corr {metrics["correction"] if metrics["correction"] is not None else "-"}')
        for canvas in (raw, binary):
            cv2.rectangle(canvas, (0, 0), (w, 26), (20, 25, 30), -1)
            cv2.putText(canvas, label, (8, 18), cv2.FONT_HERSHEY_SIMPLEX, .5, (230, 240, 240), 1, cv2.LINE_AA)
        encoder.stdin.write(np.hstack((raw, binary)).tobytes())
        states[metrics["state"]] += 1
        counts[len(detections)] += 1
        frames.append(dict(t=round(t, 3), lanes=len(detections), state=metrics["state"],
                           correction=metrics["correction"],
                           scores=[d["score"] for d in detections]))
        index += 1
    cap.release()
    encoder.stdin.close()
    if encoder.wait():
        raise RuntimeError("ffmpeg failed")
    summary = dict(video=str(args.video), model=str(args.model), frames=index, fps=fps,
                   settings=settings, confidence=args.confidence,
                   state_share={k: round(v/index, 3) for k, v in states.items()},
                   lanes_per_frame={k: v for k, v in sorted(counts.items())},
                   onnx_cpu_ms_median=round(float(np.median(infer_ms)), 1),
                   wall_seconds=round(time.perf_counter()-started, 1), per_frame=frames)
    args.output.with_suffix(".json").write_text(json.dumps(summary, ensure_ascii=False, indent=1) + "\n")
    print(json.dumps({k: v for k, v in summary.items() if k != "per_frame"}, ensure_ascii=False))


if __name__ == "__main__":
    main()
