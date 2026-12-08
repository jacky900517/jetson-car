#!/usr/bin/env python3
"""Copy reviewed Labelme polygons into an immutable YOLO segmentation dataset."""
import argparse
import hashlib
import json
import math
from pathlib import Path
import shutil
import tempfile

from PIL import Image


REVIEW_FLAG = "已檢查"


def unreviewed_draft(data):
    """Machine drafts (draft_labels.py) count only after the reviewer ticks 已檢查."""
    return "draft" in data and (data.get("flags") or {}).get(REVIEW_FLAG) is not True


def sha256(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def polygon_row(shape, width, height):
    if shape.get("label") != "lane" or shape.get("shape_type") != "polygon":
        raise ValueError("Only 'lane' polygon annotations are supported")
    if shape.get("group_id") is not None:
        raise ValueError("Grouped shapes require review before instance export")
    points = []
    for point in shape.get("points", []):
        if len(point) != 2:
            raise ValueError("Each point must contain x and y")
        x, y = map(float, point)
        if not (math.isfinite(x) and math.isfinite(y) and 0 <= x <= width and 0 <= y <= height):
            raise ValueError("Polygon coordinates must be finite and inside the image")
        if not points or (x, y) != points[-1]:
            points.append((x, y))
    if len(points) > 1 and points[0] == points[-1]:
        points.pop()
    if len(set(points)) < 3:
        raise ValueError("Polygon must have at least three different points")
    area = abs(sum(a[0] * b[1] - b[0] * a[1] for a, b in zip(points, points[1:] + points[:1]))) / 2
    if area < 1:
        raise ValueError("Polygon area is less than one source pixel")

    def cross(a, b, c):
        return (b[0] - a[0]) * (c[1] - a[1]) - (b[1] - a[1]) * (c[0] - a[0])

    for i, a in enumerate(points):
        b = points[(i + 1) % len(points)]
        for j in range(i + 2, len(points)):
            if i == 0 and j == len(points) - 1:
                continue
            c, d = points[j], points[(j + 1) % len(points)]
            if cross(a, b, c) * cross(a, b, d) < -1e-8 and cross(c, d, a) * cross(c, d, b) < -1e-8:
                raise ValueError("Polygon has crossing edges")
    coords = (value for x, y in points for value in (x / width, y / height))
    return "0 " + " ".join(f"{value:.8f}" for value in coords)


def prepare(source, output, train_videos, val_videos):
    source, output = Path(source).resolve(), Path(output).resolve()
    if output.exists():
        raise ValueError(f"Output already exists; use a new version directory: {output}")
    if not train_videos or not val_videos or set(train_videos) & set(val_videos):
        raise ValueError("Train and validation must contain different, nonempty video groups")
    if len(set(train_videos + val_videos)) != len(train_videos + val_videos):
        raise ValueError("A video group was listed more than once")
    records, image_owners, skipped = [], {}, {}
    for split, videos in (("train", train_videos), ("val", val_videos)):
        for video in videos:
            if Path(video).name != video or video in (".", ".."):
                raise ValueError("Video groups must be direct folder names")
            folder = source / video
            images = sorted(folder.glob("*.png"))
            if not images:
                raise ValueError(f"No PNG images in {folder}")
            if {p.stem for p in images} != {p.stem for p in folder.glob("*.json")}:
                raise ValueError(f"Every image needs a matching JSON, including reviewed empty images: {folder}")
            for image in images:
                annotation = image.with_suffix(".json")
                image_hash, annotation_hash = sha256(image), sha256(annotation)
                data = json.loads(annotation.read_text())
                if unreviewed_draft(data):
                    skipped[video] = skipped.get(video, 0) + 1
                    continue
                with Image.open(image) as opened:
                    width, height = opened.size
                    opened.verify()
                if (data.get("imageWidth"), data.get("imageHeight")) != (width, height):
                    raise ValueError(f"Annotation dimensions differ from image: {annotation}")
                if (annotation.parent / data.get("imagePath", "")).resolve() != image.resolve():
                    raise ValueError(f"Annotation references a different image: {annotation}")
                if not isinstance(data.get("shapes"), list):
                    raise ValueError(f"Missing shapes list: {annotation}")
                if image_hash in image_owners and image_owners[image_hash] != split:
                    raise ValueError(f"Duplicate image across train and validation: {image}")
                image_owners[image_hash] = split
                rows = [polygon_row(shape, width, height) for shape in data["shapes"]]
                records.append(dict(split=split, video=video, filename=image.name,
                                    source_image=str(image), source_annotation=str(annotation),
                                    image_sha256=image_hash, annotation_sha256=annotation_hash,
                                    width=width, height=height, instances=len(rows), rows=rows))
    for video in train_videos + val_videos:
        if not any(record["video"] == video for record in records):
            raise ValueError(f"No reviewed images in {video}; tick {REVIEW_FLAG} in Labelme after checking drafts")
    for video, count in skipped.items():
        print(f"{video}: skipped {count} unreviewed drafts")
    output.parent.mkdir(parents=True, exist_ok=True)
    temporary = Path(tempfile.mkdtemp(prefix=".lane-dataset-", dir=output.parent))
    try:
        for record in records:
            subdir = Path(record["split"]) / record["video"]
            image_dir, label_dir = temporary / "images" / subdir, temporary / "labels" / subdir
            image_dir.mkdir(parents=True, exist_ok=True)
            label_dir.mkdir(parents=True, exist_ok=True)
            image_target = image_dir / record["filename"]
            annotation_target = image_target.with_suffix(".json")
            shutil.copy2(record["source_image"], image_target)
            shutil.copy2(record["source_annotation"], annotation_target)
            if sha256(image_target) != record["image_sha256"] or sha256(annotation_target) != record["annotation_sha256"]:
                raise ValueError("Source changed during export; retry after annotation is finished")
            label_target = label_dir / (Path(record["filename"]).stem + ".txt")
            label_target.write_text("\n".join(record.pop("rows")) + ("\n" if record["instances"] else ""))
            record["yolo_label_sha256"] = sha256(label_target)
        (temporary / "data.yaml").write_text(
            f"path: {json.dumps(str(output))}\ntrain: images/train\nval: images/val\nnames:\n  0: lane\n")
        manifest = dict(source=str(source), class_names=["lane"], train_videos=train_videos,
                        val_videos=val_videos, skipped_unreviewed_drafts=skipped, records=records)
        (temporary / "manifest.json").write_text(json.dumps(manifest, ensure_ascii=False, indent=2) + "\n")
        temporary.rename(output)
    except BaseException:
        shutil.rmtree(temporary)
        raise
    for split in ("train", "val"):
        selected = [record for record in records if record["split"] == split]
        print(f"{split}: {len(selected)} images, {sum(r['instances'] for r in selected)} instances")
    print(output / "data.yaml")
    return manifest


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--source", type=Path, required=True, help="Labelme images directory, grouped by video")
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--train-video", nargs="+", required=True)
    parser.add_argument("--val-video", nargs="+", required=True)
    args = parser.parse_args()
    prepare(args.source, args.output, args.train_video, args.val_video)
