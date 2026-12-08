#!/usr/bin/env python3
"""Write Labelme draft polygons from the 8084 HSV + contrast mask, for human review.

Drafts carry a top-level "draft" record and flags {"已檢查": false}. prepare_dataset.py
skips them until the reviewer ticks 已檢查 in Labelme. Existing JSON files are never
overwritten, so reviewed work is safe if this is run again.
"""
import argparse
import importlib.util
import json
from pathlib import Path

import cv2
import numpy as np

from prepare_dataset import polygon_row

_source = Path(__file__).resolve().parents[1] / "cv-drive" / "lane_cv.py"
_spec = importlib.util.spec_from_file_location("cv_drive_lane", _source)
_lane = importlib.util.module_from_spec(_spec)
_spec.loader.exec_module(_lane)

REVIEW_FLAG = "已檢查"


def polygons(mask, min_area):
    found, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_NONE)
    h, w = mask.shape
    result = []
    for contour in sorted(found, key=cv2.contourArea, reverse=True):
        if cv2.contourArea(contour) < min_area:
            continue
        # Simplify until Labelme/YOLO accept it (no self-crossing edges).
        for factor in (.003, .006, .012, .02):
            points = cv2.approxPolyDP(contour, max(1.5, factor*cv2.arcLength(contour, True)), True)
            points = [[float(min(max(x, 0), w)), float(min(max(y, 0), h))] for x, y in points[:, 0]]
            try:
                polygon_row(dict(label="lane", shape_type="polygon", points=points), w, h)
            except ValueError:
                continue
            result.append(points)
            break
    return result


def draft(folder, settings, min_area):
    written = skipped = shapes_total = 0
    for image in sorted(Path(folder).glob("*.png")):
        target = image.with_suffix(".json")
        if target.exists():
            skipped += 1
            continue
        frame = cv2.imread(str(image))
        h, w = frame.shape[:2]
        shapes = [dict(label="lane", points=p, group_id=None, description="", shape_type="polygon",
                       flags={}, mask=None)
                  for p in polygons(_lane.white_mask(frame, settings), min_area)]
        data = dict(version="7.9.0", flags={REVIEW_FLAG: False}, shapes=shapes, imagePath=image.name,
                    imageData=None, imageHeight=h, imageWidth=w,
                    draft=dict(source="cv-drive HSV + contrast", settings=settings, min_area=min_area))
        with target.open("x") as output:
            json.dump(data, output, ensure_ascii=False, indent=2)
            output.write("\n")
        written += 1
        shapes_total += len(shapes)
    print(f"{folder}: {written} drafts, {shapes_total} polygons, {skipped} existing JSON kept")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("folders", nargs="+", type=Path, help="images/<video ID> folders")
    parser.add_argument("--white-min", type=int, default=140)
    parser.add_argument("--saturation-max", type=int, default=60)
    parser.add_argument("--min-area", type=int, default=150, help="ignore blobs smaller than this (pixels)")
    args = parser.parse_args()
    for folder in args.folders:
        draft(folder, dict(white_min=args.white_min, saturation_max=args.saturation_max), args.min_area)
