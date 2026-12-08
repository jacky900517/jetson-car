"""YOLO26/YOLOE26 end-to-end segmentation, fixed one-class TensorRT export."""
import ctypes as C
import ctypes.util
import time
from pathlib import Path

import cv2
import numpy as np


def prepare(frame, size=640):
    h, w = frame.shape[:2]
    ratio = min(size / h, size / w)
    nw, nh = round(w * ratio), round(h * ratio)
    left, top = round((size - nw) / 2 - .1), round((size - nh) / 2 - .1)
    resized = cv2.resize(frame, (nw, nh))
    canvas = np.full((size, size, 3), 114, dtype=np.uint8)
    canvas[top:top + nh, left:left + nw] = resized
    tensor = np.ascontiguousarray(canvas[:, :, ::-1].transpose(2, 0, 1)[None], dtype=np.float32) / 255
    return tensor, (ratio, left, top, nw, nh)


def decode(predictions, prototypes, shape, transform, confidence=.25, size=640):
    """Decode [1,N,6+nm] xyxy/score/class/coeff and [1,nm,H,W] logits."""
    pred = np.asarray(predictions)[0]
    proto = np.asarray(prototypes)[0].astype(np.float32)
    if pred.ndim != 2 or proto.ndim != 3 or pred.shape[1] != 6 + proto.shape[0]:
        raise ValueError("模型輸出不是預期的 YOLO26 end-to-end 分割格式。")
    pred = pred[np.isfinite(pred).all(axis=1) & (pred[:, 4] >= confidence) & (pred[:, 5] == 0)]
    pred = pred[np.argsort(-pred[:, 4])][:30]
    h, w = shape[:2]
    union = np.zeros((h, w), dtype=bool)
    detections = []
    ratio, left, top, nw, nh = transform
    mh, mw = proto.shape[1:]
    for row in pred:
        box = np.clip(row[:4], 0, size)
        if box[2] <= box[0] or box[3] <= box[1]:
            continue
        logits = row[6:].astype(np.float32) @ proto.reshape(proto.shape[0], -1)
        logits = logits.reshape(mh, mw)
        # Upsample logits before cropping, avoiding mask bleed beyond the box.
        padded = cv2.resize(logits, (size, size), interpolation=cv2.INTER_LINEAR)
        mask = cv2.resize(padded[top:top + nh, left:left + nw], (w, h),
                          interpolation=cv2.INTER_LINEAR) > 0
        scaled = (box - np.array([left, top, left, top])) / ratio
        scaled[[0, 2]] = np.clip(scaled[[0, 2]], 0, w)
        scaled[[1, 3]] = np.clip(scaled[[1, 3]], 0, h)
        xs, ys = np.arange(w)[None, :], np.arange(h)[:, None]
        mask &= ((xs >= scaled[0]) & (xs < scaled[2]) &
                 (ys >= scaled[1]) & (ys < scaled[3]))
        if not mask.any():
            continue
        union |= mask
        detections.append({"score": round(float(row[4]), 4), "box": scaled.tolist()})
    return union, detections


class Engine:
    """Static TensorRT 10 engine. CUDA runtime only; no PyTorch on Jetson."""
    def __init__(self, path):
        import tensorrt as trt
        self.trt = trt
        self.logger = trt.Logger(trt.Logger.WARNING)
        self.runtime = trt.Runtime(self.logger)
        self.engine = self.runtime.deserialize_cuda_engine(Path(path).read_bytes())
        if self.engine is None:
            raise RuntimeError("無法載入 TensorRT engine，請在這台 Orin 重新編譯。")
        self.context = self.engine.create_execution_context()
        self.cuda = C.CDLL(ctypes.util.find_library("cudart") or "libcudart.so.12")
        signatures = {
            "cudaMalloc": [C.POINTER(C.c_void_p), C.c_size_t],
            "cudaFree": [C.c_void_p],
            "cudaMemcpy": [C.c_void_p, C.c_void_p, C.c_size_t, C.c_int],
            "cudaStreamCreate": [C.POINTER(C.c_void_p)],
            "cudaStreamSynchronize": [C.c_void_p],
            "cudaStreamDestroy": [C.c_void_p],
        }
        for name, args in signatures.items():
            fn = getattr(self.cuda, name)
            fn.argtypes, fn.restype = args, C.c_int
        self.stream = C.c_void_p()
        self.buffers, self.inputs, self.outputs = {}, [], []
        self.check(self.cuda.cudaStreamCreate(C.byref(self.stream)))
        try:
            for i in range(self.engine.num_io_tensors):
                name = self.engine.get_tensor_name(i)
                shape = tuple(self.engine.get_tensor_shape(name))
                if any(n < 1 for n in shape):
                    raise ValueError("預覽只接受固定尺寸模型。")
                arr = np.empty(shape, dtype=trt.nptype(self.engine.get_tensor_dtype(name)))
                pointer = C.c_void_p()
                self.check(self.cuda.cudaMalloc(C.byref(pointer), arr.nbytes))
                self.buffers[name] = (arr, pointer)
                self.context.set_tensor_address(name, pointer.value)
                target = self.inputs if self.engine.get_tensor_mode(name) == trt.TensorIOMode.INPUT else self.outputs
                target.append(name)
            if len(self.inputs) != 1 or len(self.outputs) != 2:
                raise ValueError("模型必須具有一個影像輸入與兩個分割輸出。")
            shape = self.buffers[self.inputs[0]][0].shape
            if shape != (1, 3, 640, 640):
                raise ValueError(f"模型輸入尺寸不符合 640×640：{shape}")
        except Exception:
            self.close()
            raise

    @staticmethod
    def check(code):
        if code:
            raise RuntimeError(f"CUDA runtime error {code}")

    def predict(self, tensor):
        arr, pointer = self.buffers[self.inputs[0]]
        np.copyto(arr, tensor)
        self.check(self.cuda.cudaMemcpy(pointer, arr.ctypes.data, arr.nbytes, 1))
        if not self.context.execute_async_v3(self.stream.value):
            raise RuntimeError("TensorRT 推論失敗。")
        self.check(self.cuda.cudaStreamSynchronize(self.stream))
        result = {}
        for name in self.outputs:
            arr, pointer = self.buffers[name]
            self.check(self.cuda.cudaMemcpy(arr.ctypes.data, pointer, arr.nbytes, 2))
            result[arr.ndim] = arr
        if set(result) != {3, 4}:
            raise ValueError("無法辨識模型的預測與遮罩輸出。")
        return result[3], result[4]

    def close(self):
        for _, pointer in self.buffers.values():
            self.cuda.cudaFree(pointer)
        self.buffers.clear()
        if self.stream.value:
            self.cuda.cudaStreamDestroy(self.stream)
            self.stream = C.c_void_p()


def process(engine, frame, confidence, guidance=None, captured_at=None):
    begin = time.perf_counter()
    tensor, transform = prepare(frame)
    infer_begin = time.perf_counter()
    pred, proto = engine.predict(tensor)
    inference_ms = (time.perf_counter() - infer_begin) * 1000
    mask, detections = decode(pred, proto, frame.shape, transform, confidence)
    guidance_begin = time.perf_counter()
    lane = guidance.process(mask, now=captured_at) if guidance is not None else None
    guidance_ms = (time.perf_counter() - guidance_begin) * 1000
    overlay = frame.copy()
    overlay[mask] = (overlay[mask] * .5 + np.array([80, 225, 100]) * .5).astype(np.uint8)
    for item in detections:
        x, y, _, _ = item["box"]
        cv2.putText(overlay, f'lane {item["score"]:.2f}', (int(x), max(20, int(y))),
                    cv2.FONT_HERSHEY_SIMPLEX, .5, (80, 255, 100), 1, cv2.LINE_AA)
    metrics = {
        "detections": detections, "count": len(detections),
        "mask_percent": round(float(mask.mean() * 100), 2),
        "inference_ms": round(inference_ms, 2),
        "processing_ms": round((time.perf_counter() - begin) * 1000, 2),
    }
    if lane is not None:
        metrics.update(guidance=lane, guidance_ms=round(guidance_ms, 2))
    return np.hstack([frame, overlay]), metrics
