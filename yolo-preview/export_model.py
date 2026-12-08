#!/usr/bin/env python3
"""Run on Mac; prompt official weights once and export fixed-shape ONNX."""
import hashlib
import json
import os
from pathlib import Path
import shutil

ROOT = Path(__file__).resolve().parents[1]
MODEL_DIR = ROOT / ".runtime/yolo-models"


def main():
    import ultralytics
    from ultralytics import YOLOE
    MODEL_DIR.mkdir(parents=True, exist_ok=True)
    os.chdir(MODEL_DIR)
    source = MODEL_DIR / "yoloe-26s-seg.pt"
    model = YOLOE(str(source))
    model.set_classes(["lane marking"])
    model.save(str(MODEL_DIR / "lane-marking.pt"))
    exported = model.export(format="onnx", imgsz=640, batch=1, dynamic=False,
                            simplify=True, opset=17, device="cpu", half=False,
                            nms=False)
    destination = MODEL_DIR / "lane-marking.onnx"
    if Path(exported).resolve() != destination.resolve():
        shutil.copy2(exported, destination)
    info = {
        "model": "YOLOE-26s", "source": "https://github.com/ultralytics/assets/releases/download/v8.4.0/yoloe-26s-seg.pt",
        "classes": ["lane marking"], "imgsz": 640, "ultralytics": ultralytics.__version__,
        "checkpoint_sha256": hashlib.sha256(source.read_bytes()).hexdigest(),
        "onnx_sha256": hashlib.sha256(destination.read_bytes()).hexdigest(),
        "trained_on_project_data": False,
    }
    (MODEL_DIR / "manifest.json").write_text(json.dumps(info, indent=2) + "\n")
    print(json.dumps(info, indent=2))


if __name__ == "__main__":
    main()
