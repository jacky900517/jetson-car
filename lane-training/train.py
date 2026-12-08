#!/usr/bin/env python3
"""Fine-tune YOLO26n-seg locally; never deploy or control the vehicle."""
import argparse
import hashlib
import json
import math
from pathlib import Path
import platform


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--data", type=Path, required=True)
    parser.add_argument("--model", type=Path, required=True, help="Local yolo26n-seg.pt; downloaded by Ultralytics if absent")
    parser.add_argument("--project", type=Path, required=True)
    parser.add_argument("--name", required=True)
    parser.add_argument("--epochs", type=int, default=100)
    parser.add_argument("--batch", type=int, default=4)
    parser.add_argument("--device", default="mps", help="mps, cpu, or a CUDA index such as 0")
    parser.add_argument("--patience", type=int, default=20)
    parser.add_argument("--workers", type=int, default=0, help="dataloader workers (0 on macOS)")
    # Augmentation defaults reproduce v1; v2 passes its own values (see README).
    parser.add_argument("--hsv-v", type=float, default=.3)
    parser.add_argument("--translate", type=float, default=.05)
    parser.add_argument("--scale", type=float, default=.15)
    parser.add_argument("--perspective", type=float, default=0.)
    args = parser.parse_args()
    if args.epochs < 1 or args.batch < 1 or Path(args.name).name != args.name or args.name in (".", ".."):
        parser.error("Use positive epochs/batch and a single run-directory name")
    if not args.data.is_file():
        parser.error("Dataset YAML does not exist")
    run_dir = args.project.resolve() / args.name
    if run_dir.exists():
        parser.error(f"Run already exists; choose a new name: {run_dir}")

    import torch
    import ultralytics
    from ultralytics import YOLO

    if args.device == "mps" and not torch.backends.mps.is_available():
        raise RuntimeError("MPS is unavailable; select another device explicitly")
    cuda = args.device not in ("mps", "cpu")
    if cuda and not torch.cuda.is_available():
        raise RuntimeError("CUDA is unavailable; check the NVIDIA driver and the PyTorch CUDA build")
    args.model.parent.mkdir(parents=True, exist_ok=True)
    model = YOLO(str(args.model.resolve()))
    if model.task != "segment":
        raise ValueError("A segmentation checkpoint is required")

    def require_finite_loss(trainer):
        if trainer.tloss is not None and not all(
            torch.isfinite(value).all().item() for value in trainer.tloss.values()
        ):
            raise RuntimeError("Non-finite training loss; stopping without reporting success")

    model.add_callback("on_train_epoch_end", require_finite_loss)
    environment = dict(python=platform.python_version(), torch=torch.__version__,
                       ultralytics=ultralytics.__version__, device=args.device,
                       gpu=torch.cuda.get_device_name(int(args.device.split(",")[0])) if cuda else None,
                       augmentation=dict(hsv_v=args.hsv_v, translate=args.translate,
                                         scale=args.scale, perspective=args.perspective),
                       model=str(args.model.resolve()),
                       model_sha256=hashlib.sha256(args.model.read_bytes()).hexdigest())
    print(json.dumps(environment, indent=2), flush=True)
    try:
        results = model.train(
            data=str(args.data.resolve()), project=str(args.project.resolve()), name=args.name,
            epochs=args.epochs, patience=args.patience, imgsz=640, batch=args.batch, device=args.device,
            # AMP only on CUDA; MPS stays FP32 as in v1.
            workers=args.workers, cache=False, amp=cuda, seed=42, deterministic=True,
            optimizer="AdamW", lr0=0.001, lrf=0.01, cos_lr=True, warmup_epochs=3,
            weight_decay=0.0005, mosaic=0.0, close_mosaic=0, mixup=0.0, copy_paste=0.0,
            degrees=3.0, translate=args.translate, scale=args.scale, shear=0.0,
            perspective=args.perspective, flipud=0.0, fliplr=0.5, hsv_h=0.0, hsv_s=0.1, hsv_v=args.hsv_v,
            mask_ratio=2, overlap_mask=True, plots=True, save=True, exist_ok=False,
        )
        metrics = {key: float(value) for key, value in results.results_dict.items()}
        if not all(math.isfinite(value) for value in metrics.values()):
            raise RuntimeError("Validation returned non-finite metrics")
        (run_dir / "metrics.json").write_text(json.dumps(metrics, indent=2) + "\n")
        print("Best checkpoint:", run_dir / "weights" / "best.pt", flush=True)
    finally:
        if run_dir.exists():
            (run_dir / "environment.json").write_text(json.dumps(environment, indent=2) + "\n")


if __name__ == "__main__":
    main()
