#!/usr/bin/env python3
"""Compare a trained checkpoint with Labelme polygons on the validation video."""
import argparse
import json
from pathlib import Path

import cv2
import numpy as np
from PIL import Image, ImageDraw, ImageFont
import yaml
from ultralytics import YOLO


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--model", type=Path, required=True)
    parser.add_argument("--data", type=Path, required=True)
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--device", default="mps")
    parser.add_argument("--conf", type=float, default=0.25)
    parser.add_argument("--nms-free", action="store_true", help="Use the one-to-one head, matching the nms=False ONNX export")
    args = parser.parse_args()
    if args.output.exists():
        parser.error("Output already exists; choose a new directory")
    if not 0 < args.conf < 1:
        parser.error("Confidence must be between zero and one")
    data = yaml.safe_load(args.data.read_text())
    root = Path(data["path"])
    if not root.is_absolute():
        root = args.data.resolve().parent / root
    images = sorted((root / data["val"]).rglob("*.png"))
    if not images or not all(p.with_suffix(".json").is_file() for p in images):
        parser.error("Expected validation PNGs and their source Labelme JSONs")
    model = YOLO(str(args.model))
    if model.task != "segment" or model.names != {0: "lane"}:
        parser.error("Expected a segmentation checkpoint with the single class 'lane'")
    records, panels = [], []
    font = ImageFont.load_default(size=17)
    for result in model.predict(source=[str(p) for p in images], stream=True, batch=1,
                                device=args.device, imgsz=640, conf=args.conf,
                                rect=False, nms=False if args.nms_free else None,
                                retina_masks=True, verbose=False):
        path = Path(result.path)
        annotation = json.loads(path.with_suffix(".json").read_text())
        height, width = result.orig_shape
        truth = np.zeros((height, width), dtype=np.uint8)
        for shape in annotation["shapes"]:
            polygon = np.rint(shape["points"]).astype(np.int32)
            cv2.fillPoly(truth, [polygon], 1)
        predicted = np.zeros_like(truth, dtype=bool)
        if result.masks is not None:
            predicted = result.masks.data.cpu().numpy().astype(bool).any(axis=0)
        intersection = np.logical_and(truth, predicted).sum()
        union = np.logical_or(truth, predicted).sum()
        iou = float(intersection / union) if union else 1.0
        records.append(dict(image=str(path), truth_instances=len(annotation["shapes"]),
                            predicted_instances=len(result.boxes), union_mask_iou=iou,
                            confidence=result.boxes.conf.cpu().tolist()))
        original = cv2.cvtColor(result.orig_img, cv2.COLOR_BGR2RGB)
        overlay = original.copy()
        overlay[truth.astype(bool)] = (0, 230, 130)
        ground_truth = cv2.addWeighted(original, 0.5, overlay, 0.5, 0)
        prediction = cv2.cvtColor(result.plot(boxes=False, labels=False, color_mode="instance"),
                                  cv2.COLOR_BGR2RGB)
        panel = Image.new("RGB", (960, 302), "#15212d")
        panel.paste(Image.fromarray(ground_truth).resize((480, 270)), (0, 32))
        panel.paste(Image.fromarray(prediction).resize((480, 270)), (480, 32))
        draw = ImageDraw.Draw(panel)
        draw.text((8, 7), f"{path.stem} | Labelme", fill="white", font=font)
        draw.text((488, 7), f"Prediction | mask IoU {iou:.3f}", fill="white", font=font)
        panels.append(panel)
    args.output.mkdir(parents=True)
    representative = np.linspace(0, len(records) - 1, min(6, len(records)), dtype=int).tolist()
    worst = sorted(range(len(records)), key=lambda i: records[i]["union_mask_iou"])[:6]
    for name, indices in (("representative", representative), ("lowest_iou", worst)):
        sheet = Image.new("RGB", (960, 302 * len(indices)))
        for row, index in enumerate(indices):
            sheet.paste(panels[index], (0, row * 302))
        sheet.save(args.output / f"{name}.jpg", quality=93)
    report = dict(model=str(args.model.resolve()), confidence_threshold=args.conf, input_shape=[1, 3, 640, 640],
                  nms_free=args.nms_free,
                  image_count=len(records), mean_union_mask_iou=float(np.mean([r["union_mask_iou"] for r in records])),
                  metric_note="Union foreground IoU at fixed confidence; ignores instance identity and is not mAP.",
                  representative_indices=representative, lowest_iou_indices=worst, images=records)
    (args.output / "inspection.json").write_text(json.dumps(report, indent=2) + "\n")
    print(json.dumps({k: v for k, v in report.items() if k != "images"}, indent=2))


if __name__ == "__main__":
    main()
