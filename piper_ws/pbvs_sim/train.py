from pathlib import Path

import torch
from ultralytics import YOLO

torch.set_num_threads(3)
torch.set_num_interop_threads(1)
pretrained = Path("yolov8n-pose.pt")
model = YOLO(str(pretrained) if pretrained.is_file() else "yolov8n-pose.yaml")
model.train(data="dataset/data.yaml", project="runs", name="target_pretrained",
            imgsz=192, epochs=12, batch=16, device="cpu", workers=0, plots=False,
            freeze=7, optimizer="AdamW", lr0=.003, warmup_epochs=.5,
            fliplr=0, flipud=0, mosaic=0, mixup=0, translate=.04, scale=.12,
            hsv_h=0, hsv_s=.14, hsv_v=.14, patience=0, seed=42)
