import argparse
from pathlib import Path

import torch
from ultralytics import YOLO

parser = argparse.ArgumentParser()
parser.add_argument("weights", type=Path)
parser.add_argument("--size", type=int, default=192)
args = parser.parse_args()
torch.set_num_threads(2)
torch.set_num_interop_threads(1)
YOLO(str(args.weights)).export(format="onnx", imgsz=args.size, opset=17,
                               simplify=False, device="cpu", dynamic=False)
