#!/usr/bin/env python3
"""Cross-repo parity check between C++ solar_edge_bench and Python ONNX Runtime."""

import argparse
import json
import sys
import time


def make_probe_frame(width: int = 640, height: int = 480):
    import numpy as np

    y_idx = np.arange(height, dtype=np.int32)[:, None]
    x_idx = np.arange(width, dtype=np.int32)[None, :]
    r = (20 + (x_idx * 20) // width).astype(np.uint8)
    g = (40 + (y_idx * 30) // height).astype(np.uint8)
    b = (90 + ((x_idx + y_idx) * 30) // (width + height)).astype(np.uint8)
    img = np.stack([np.broadcast_to(r, (height, width)).copy(),
                    np.broadcast_to(g, (height, width)).copy(),
                    np.broadcast_to(b, (height, width)).copy()], axis=-1)
    img[height // 4 + 1:(3 * height) // 4, width // 4 + 1:(3 * width) // 4] = [210, 195, 140]
    return img


def preprocess_classifier(img, target_w: int = 224, target_h: int = 224):
    import numpy as np

    h, w, _ = img.shape
    scale_x = target_w / float(w)
    scale_y = target_h / float(h)
    ys = np.minimum((np.arange(target_h) / scale_y).astype(np.int32), h - 1)
    xs = np.minimum((np.arange(target_w) / scale_x).astype(np.int32), w - 1)
    resized = img[np.ix_(ys, xs)].astype(np.float32) / 255.0
    mean = np.array([0.485, 0.456, 0.406], dtype=np.float32)
    std = np.array([0.229, 0.224, 0.225], dtype=np.float32)
    norm = (resized - mean) / std
    return np.transpose(norm, (2, 0, 1))[None, ...].astype(np.float32)


def preprocess_detector(img, target_w: int = 640, target_h: int = 640, resize_mode: str = "stretch"):
    import numpy as np

    h, w, _ = img.shape
    if resize_mode == "stretch":
        scale_x = target_w / float(w)
        scale_y = target_h / float(h)
        pad_x = 0.0
        pad_y = 0.0
        scaled_w = target_w
        scaled_h = target_h
    else:
        scale = min(target_w / float(w), target_h / float(h))
        scale_x = scale
        scale_y = scale
        scaled_w = int(w * scale)
        scaled_h = int(h * scale)
        pad_x = (target_w - scaled_w) * 0.5
        pad_y = (target_h - scaled_h) * 0.5

    canvas = np.full((target_h, target_w, 3), 114.0 / 255.0, dtype=np.float32)
    pad_x_i = max(0, int(pad_x))
    pad_y_i = max(0, int(pad_y))
    sw_i = min(scaled_w, target_w - pad_x_i)
    sh_i = min(scaled_h, target_h - pad_y_i)
    ys = np.minimum((np.arange(sh_i) / scale_y).astype(np.int32), h - 1)
    xs = np.minimum((np.arange(sw_i) / scale_x).astype(np.int32), w - 1)
    canvas[pad_y_i:pad_y_i + sh_i, pad_x_i:pad_x_i + sw_i] = img[np.ix_(ys, xs)].astype(np.float32) / 255.0
    tensor = np.transpose(canvas, (2, 0, 1))[None, ...].astype(np.float32)
    return tensor, (scale_x, scale_y, pad_x, pad_y)


def softmax2(logits):
    import numpy as np

    m = np.max(logits)
    e = np.exp(logits - m)
    return e / np.sum(e)


def compute_iou(a, b) -> float:
    x1 = max(a[0], b[0])
    y1 = max(a[1], b[1])
    x2 = min(a[2], b[2])
    y2 = min(a[3], b[3])
    inter = max(0.0, x2 - x1) * max(0.0, y2 - y1)
    area_a = max(0.0, a[2] - a[0]) * max(0.0, a[3] - a[1])
    area_b = max(0.0, b[2] - b[0]) * max(0.0, b[3] - b[1])
    union = area_a + area_b - inter
    return inter / union if union > 0.0 else 0.0


def decode_yolov8(raw_out, prep, img_w: int, img_h: int, conf_thresh: float = 0.20, iou_thresh: float = 0.45):
    import numpy as np

    # raw_out shape [1, 6, 8400] -> [6, 8400]
    arr = raw_out[0]
    if arr.shape[0] < arr.shape[1]:
        arr = arr.T  # [8400, 6]
    scores = arr[:, 4:]
    class_ids = np.argmax(scores, axis=1)
    confs = scores[np.arange(len(arr)), class_ids]
    mask = (confs >= conf_thresh) & (arr[:, 2] > 0) & (arr[:, 3] > 0)
    arr = arr[mask]
    class_ids = class_ids[mask]
    confs = confs[mask]

    if len(arr) == 0:
        return []

    scale_x, scale_y, pad_x, pad_y = prep
    cands = []
    for (xc, yc, w, h), cid, conf in zip(arr[:, :4], class_ids, confs):
        x1 = max(0.0, min(float(img_w), ((xc - w * 0.5) - pad_x) / scale_x))
        y1 = max(0.0, min(float(img_h), ((yc - h * 0.5) - pad_y) / scale_y))
        x2 = max(0.0, min(float(img_w), ((xc + w * 0.5) - pad_x) / scale_x))
        y2 = max(0.0, min(float(img_h), ((yc + h * 0.5) - pad_y) / scale_y))
        cands.append({"class_id": int(cid), "confidence": float(conf), "box": [x1, y1, x2, y2]})

    cands.sort(key=lambda d: d["confidence"], reverse=True)
    kept = []
    suppressed = [False] * len(cands)
    for i in range(len(cands)):
        if suppressed[i]:
            continue
        kept.append(cands[i])
        for j in range(i + 1, len(cands)):
            if not suppressed[j] and cands[i]["class_id"] == cands[j]["class_id"]:
                if compute_iou(cands[i]["box"], cands[j]["box"]) >= iou_thresh:
                    suppressed[j] = True
    return kept


def load_ort_session(ort, model_path: str):
    try:
        return ort.InferenceSession(model_path, providers=["CPUExecutionProvider"])
    except Exception as exc:
        if "ConvInteger" not in str(exc):
            raise
        import numpy as np
        import onnx

        m = onnx.load(model_path)
        for init in m.graph.initializer:
            if init.data_type == onnx.TensorProto.INT8:
                arr = onnx.numpy_helper.to_array(init)
                u8 = (arr.astype(np.int16) + 128).astype(np.uint8)
                init.CopyFrom(onnx.numpy_helper.from_array(u8, name=init.name))
        return ort.InferenceSession(m.SerializeToString(), providers=["CPUExecutionProvider"])


def main() -> int:
    parser = argparse.ArgumentParser(description="Verify C++ vs Python ONNX cascade parity")
    parser.add_argument("--cpp-json", required=True, help="JSON output from solar_edge_bench")
    parser.add_argument("--gatekeeper", default="models/mobilenet_binary_int8.onnx")
    parser.add_argument("--model", default="models/best_nano_int8.onnx")
    args = parser.parse_args()

    with open(args.cpp_json, "r", encoding="utf-8") as f:
        cpp = json.load(f)

    try:
        import numpy as np  # noqa: F401
        import onnxruntime as ort
    except ImportError as exc:
        print(f"[parity] Skipping Python ORT comparison (missing dependency: {exc})")
        return 0

    img = make_probe_frame(640, 480)
    gk_sess = load_ort_session(ort, args.gatekeeper)
    gk_in = preprocess_classifier(img)

    t0 = time.perf_counter()
    gk_out = gk_sess.run(None, {gk_sess.get_inputs()[0].name: gk_in})[0][0]
    py_s1_ms = (time.perf_counter() - t0) * 1000.0
    probs = softmax2(gk_out)
    py_prob_contam = float(probs[1])
    cpp_prob_contam = float(cpp["probe_parity"]["prob_contam"])
    delta = abs(py_prob_contam - cpp_prob_contam)

    print(f"[parity] Stage-1 prob_contam: py={py_prob_contam:.6f}, cpp={cpp_prob_contam:.6f}, delta={delta:.2e}")
    assert delta < 1e-4, f"Stage-1 prob_contam delta {delta} >= 1e-4"

    cpp_s1_mean = cpp["stage1_latency"]["mean_ms"]
    if cpp_s1_mean > 0:
        print(f"[parity] Stage-1 latency: py={py_s1_ms:.2f}ms, cpp={cpp_s1_mean:.2f}ms (ratio={py_s1_ms/cpp_s1_mean:.2f}x)")

    resize_mode = cpp.get("resize_mode", "stretch")
    det_sess = load_ort_session(ort, args.model)
    det_in, prep = preprocess_detector(img, 640, 640, resize_mode)
    t1 = time.perf_counter()
    det_out = det_sess.run(None, {det_sess.get_inputs()[0].name: det_in})[0]
    py_s2_ms = (time.perf_counter() - t1) * 1000.0

    py_dets = decode_yolov8(det_out, prep, 640, 480)
    cpp_dets = cpp["probe_parity"]["detections"]
    print(f"[parity] Stage-2 detections: py={len(py_dets)}, cpp={len(cpp_dets)}, py_s2_ms={py_s2_ms:.2f}ms")
    assert len(py_dets) == len(cpp_dets), f"Detection count mismatch: py={len(py_dets)} vs cpp={len(cpp_dets)}"
    for pd, cd in zip(py_dets, cpp_dets):
        assert pd["class_id"] == cd["class_id"], f"Class ID mismatch: {pd['class_id']} vs {cd['class_id']}"
        iou = compute_iou(pd["box"], cd["box"])
        assert iou >= 0.99, f"Box IoU {iou:.4f} < 0.99"

    print("[parity] PASS")
    return 0


if __name__ == "__main__":
    sys.exit(main())
