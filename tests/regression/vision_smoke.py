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

# ArUco corner order must match the alignment controller's optical axes.
import cv2
dictionary = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_ARUCO_ORIGINAL)
marker = cv2.aruco.generateImageMarker(dictionary, 582, 100)
ar = TargetEstimator(dict(width=640, height=480, k=[800,0,320,0,800,240,0,0,1],
                          d=[0.]*5), None, None, (50,50), aruco_id=582)
canvas = np.full((480,640,3),255,np.uint8)
canvas[190:290,270:370] = marker[:,:,None]
depth = np.full((480,640),400,np.uint16)
result,_ = ar.measure(canvas, depth, '16UC1', 0.)
assert result['status']=='valid' and abs(result['depth_minus_pnp_mm']) < 6
assert abs(result['qw']) > .99 and abs(result['z_m']-.4) < .006
canvas[190:290,70:170] = marker[:,:,None]
assert ar.measure(canvas)[0]['status']=='no_detection'
canvas[190:290,70:170] = 255
canvas[190:290,270:370] = cv2.aruco.generateImageMarker(dictionary, 581, 100)[:,:,None]
assert ar.measure(canvas)[0]['status']=='no_detection'
print('ArUco 582 geometry, duplicate and wrong ID checks passed')
