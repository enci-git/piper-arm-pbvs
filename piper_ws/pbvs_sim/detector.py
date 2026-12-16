"""Run the exported one-class YOLOv8 pose head at a fixed input size."""
from dataclasses import dataclass
import os

import cv2
import numpy as np


@dataclass
class Detection:
    box: np.ndarray
    corners: np.ndarray
    confidence: float


class Detector:
    def __init__(self, weights, threshold):
        self.threshold = threshold
        self.infer = None
        backend = os.environ.get("PBVS_BACKEND", "cpu")
        if backend == "cuda" and not weights.endswith(".onnx"):
            raise ValueError("CUDA requires the exported ONNX pose model")
        if backend == "opencl":
            if not weights.endswith(".onnx"):
                raise ValueError("OpenCL requires the exported ONNX pose model")
            cv2.ocl.setUseOpenCL(True)
            device = cv2.ocl.Device_getDefault()
            if not cv2.ocl.useOpenCL() or not device.type() & cv2.ocl.Device_TYPE_GPU:
                raise RuntimeError("OpenCL GPU unavailable. Check the driver and sim_env.sh")
            net = cv2.dnn.readNetFromONNX(weights)
            net.setPreferableBackend(cv2.dnn.DNN_BACKEND_OPENCV)
            net.setPreferableTarget(cv2.dnn.DNN_TARGET_OPENCL)
            # Same fixed input as the project's export_model.py.
            self.height = self.width = 192

            def forward(image):
                net.setInput(image)
                return net.forward()

            self.infer = forward
        elif weights.endswith(".onnx") and backend == "openvino":
            import openvino as ov
            compiled = ov.Core().compile_model(weights, "CPU", {
                "INFERENCE_NUM_THREADS": 2, "PERFORMANCE_HINT": "LATENCY",
                "INFERENCE_PRECISION_HINT": "f32",
            })
            self.height, self.width = list(compiled.input(0).shape)[-2:]
            self.infer = lambda image: compiled(image)[compiled.output(0)]
        elif weights.endswith(".onnx"):
            import onnxruntime as ort
            options = ort.SessionOptions()
            options.intra_op_num_threads = 2
            options.inter_op_num_threads = 1
            options.add_session_config_entry("session.intra_op.allow_spinning", "0")
            provider = "CUDAExecutionProvider" if backend == "cuda" else "CPUExecutionProvider"
            if provider not in ort.get_available_providers():
                raise RuntimeError(f"{provider} unavailable. Check PBVS_BACKEND and source sim_env.sh")
            session = ort.InferenceSession(weights, sess_options=options, providers=[provider])
            if session.get_providers()[0] != provider:
                raise RuntimeError(f"Failed to initialize {provider}. Check runtime libraries")
            session.disable_fallback()
            print("ONNX Runtime:", session.get_providers(), flush=True)
            input_data = session.get_inputs()[0]
            self.height, self.width = input_data.shape[-2:]
            self.infer = lambda image: session.run(None, {input_data.name: image})[0]
        else:
            from ultralytics import YOLO
            self.model = YOLO(weights, task="pose")
        if self.infer is not None:
            self.infer(np.zeros((1, 3, self.height, self.width), np.float32))

        if backend == "opencl":
            if "OCL" not in net.dump():
                raise RuntimeError("OpenCV DNN fell back to CPU")
            print("OpenCV DNN OpenCL:", device.name(), flush=True)

    def predict(self, image):
        if self.infer is None:
            result = self.model.predict(image, imgsz=192, device="cpu", conf=self.threshold,
                                        max_det=1, verbose=False)[0]
            if result.keypoints is None or len(result.boxes) == 0:
                return None
            return Detection(result.boxes.xyxy[0].cpu().numpy(), result.keypoints.xy[0].cpu().numpy(),
                             float(result.boxes.conf[0]))

        h, w = image.shape[:2]
        scale = min(self.height / h, self.width / w)
        nw, nh = round(w * scale), round(h * scale)
        pad_x, pad_y = (self.width - nw) // 2, (self.height - nh) // 2
        resized = cv2.resize(image, (nw, nh), interpolation=cv2.INTER_LINEAR)
        canvas = np.full((self.height, self.width, 3), 114, dtype=np.uint8)
        canvas[pad_y:pad_y + nh, pad_x:pad_x + nw] = resized
        rgb = np.ascontiguousarray(canvas[:, :, ::-1].transpose(2, 0, 1)[None], dtype=np.float32) / 255.
        output = self.infer(rgb)[0]
        if output.shape[0] != 17:
            raise ValueError(f"Expected one class and four landmarks. Model output is {output.shape}.")
        best = output[:, np.argmax(output[4])]
        confidence = float(best[4])
        if confidence < self.threshold:
            return None
        box = np.r_[best[:2] - best[2:4] / 2, best[:2] + best[2:4] / 2]
        box = (box - [pad_x, pad_y, pad_x, pad_y]) / scale
        corners = (best[5:].reshape(4, 3)[:, :2] - [pad_x, pad_y]) / scale
        return Detection(box, corners, confidence)
