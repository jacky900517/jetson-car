"""Identical one-to-one YOLO26 inputs/outputs for Mac and Orin runs."""
import hashlib
import importlib.util
import json
from pathlib import Path
import time

import numpy as np

_spec = importlib.util.spec_from_file_location(
    "lane_preview_inference", Path(__file__).resolve().parents[1] / "yolo-preview/inference.py")
shared = importlib.util.module_from_spec(_spec)
_spec.loader.exec_module(shared)
prepare, decode = shared.prepare, shared.decode


class TorchBackend:
    def __init__(self, path, device):
        import torch
        from ultralytics import YOLO
        self.torch, self.device = torch, device
        if device == "mps" and not torch.backends.mps.is_available():
            raise ValueError("這台電腦無法使用 MPS。")
        torch.set_num_threads(2)
        loaded = YOLO(str(path))
        if loaded.task != "segment" or loaded.names != {0: "lane"}:
            raise ValueError("請使用類別為 lane 的分割模型。")
        self.model = loaded.model.float().eval()
        self.model.end2end = True
        self.model.fuse(verbose=False)
        self.model.to(device)
        head = self.model.model[-1]
        head.export, head.format, head.dynamic = True, "onnx", False
        self.name = f"PyTorch {device.upper()} · FP32"

    def synchronize(self):
        if self.device == "mps":
            self.torch.mps.synchronize()

    def predict(self, tensor):
        with self.torch.inference_mode():
            self.synchronize()
            start = time.perf_counter()
            outputs = self.model(self.torch.from_numpy(tensor).to(self.device))
            pred, proto = (v.detach().cpu().numpy() for v in outputs)
            self.synchronize()
            return pred, proto, (time.perf_counter() - start) * 1000

    def close(self):
        del self.model
        if self.device == "mps":
            self.torch.mps.empty_cache()


class OnnxBackend:
    def __init__(self, path):
        import ast
        import onnxruntime as ort
        options = ort.SessionOptions()
        options.intra_op_num_threads, options.inter_op_num_threads = 2, 1
        self.session = ort.InferenceSession(str(path), sess_options=options,
                                           providers=["CPUExecutionProvider"])
        metadata = self.session.get_modelmeta().custom_metadata_map
        if ast.literal_eval(metadata.get("names", "{}")) != {0: "lane"} or metadata.get("end2end") != "True":
            raise ValueError("ONNX 必須是 lane 類別的 NMS-free 匯出。")
        if self.session.get_inputs()[0].shape != [1, 3, 640, 640]:
            raise ValueError("ONNX 必須使用固定 640×640、batch 1。")
        if self.session.get_inputs()[0].type != "tensor(float)":
            raise ValueError("目前 ONNX 測試使用 FP32 輸入。")
        self.input = self.session.get_inputs()[0].name
        self.name = "ONNX Runtime CPU · FP32"

    def predict(self, tensor):
        start = time.perf_counter()
        outputs = self.session.run(None, {self.input: tensor})
        result = {v.ndim: v for v in outputs}
        return result[3], result[4], (time.perf_counter() - start) * 1000

    def close(self):
        del self.session


class TensorRTBackend:
    def __init__(self, path):
        path = Path(path)
        manifest = path.with_suffix(".build.json")
        self.build_info = json.loads(manifest.read_text()) if manifest.exists() else None
        if self.build_info is not None:
            if self.build_info.get("engine_sha256") != hashlib.sha256(path.read_bytes()).hexdigest():
                raise ValueError("TensorRT 建置紀錄與 engine SHA-256 不符，請重新確認模型。")
        self.precision = (self.build_info or {}).get("precision", "engine build dependent")
        self.engine = shared.Engine(path)
        self.name = f"TensorRT · {self.precision}"

    def predict(self, tensor):
        start = time.perf_counter()
        pred, proto = self.engine.predict(tensor)
        return pred, proto, (time.perf_counter() - start) * 1000

    def close(self):
        self.engine.close()


def create_backend(name, paths):
    if name in ("mps", "cpu"):
        return TorchBackend(paths["pt"], name)
    if name == "onnx":
        return OnnxBackend(paths["onnx"])
    if name == "tensorrt":
        return TensorRTBackend(paths["engine"])
    raise ValueError("不支援的推論後端。")
