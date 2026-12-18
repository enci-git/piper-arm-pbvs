"""Non-ROS check of exported weights, same inference and blank image handling."""
import importlib.util
import json
import sys
from pathlib import Path
import numpy as np

ws = Path(__file__).resolve().parents[2]/'piper_ws'
sys.path[:0] = [str(ws/'runtime/vision'), str(ws/'camera_vision')]
from vision_core import TargetEstimator
from detector import Detector

calib = json.loads((ws/'camera_vision/config/rgb-1280x720.json').read_text())
model = ws/'runtime/vision/best.onnx'
original = ws/'pbvs_sim'
assert model.read_bytes() == (original/'runs/target_pretrained/weights/best.onnx').read_bytes()
assert (model.parent/'detector.py').read_bytes() == (original/'detector.py').read_bytes()
assert (model.parent/'board_pose.py').read_bytes() == (original/'board_pose.py').read_bytes()
spec = importlib.util.spec_from_file_location('old_detector',original/'detector.py')
old = importlib.util.module_from_spec(spec)
spec.loader.exec_module(old)
import os
os.environ['PIPER_VISION_ROOT'] = str(model.parent)
os.environ['PBVS_BACKEND'] = 'cpu'
est = TargetEstimator(calib,None,None,(114,80))
other = old.Detector(str(original/'runs/target_pretrained/weights/best.onnx'),.25)
im = np.zeros((720,1280,3),np.uint8)
status = est.measure(im)[0]['status']
assert status != 'valid'
import cv2
preview = cv2.imread(str(Path(__file__).resolve().parents[1]/'fixtures/board.png'))
if preview is None:
    raise RuntimeError('Missing tests/fixtures/board.png')
for frame in [im,preview]:
    a,b = est.detector.predict(frame),other.predict(frame)
    assert (a is None)==(b is None)
    if a is not None:
        np.testing.assert_array_equal(a.corners,b.corners)
        assert a.confidence == b.confidence
print('blank:',status,'exported CPU outputs equal; preview detected:',a is not None)
