"""Calibrate the full-resolution photos of a scan that films a 10x7 checkerboard
(9x6 inner corners, e.g. shown full-screen on a monitor):

    python tools/calibrate_board.py board_scan.s25raw

Prints the fitted fx fy cx cy next to what ARCore recorded."""
import sys, io, numpy as np, cv2
from PIL import Image
sys.path.insert(0, __import__("os").path.dirname(__import__("os").path.abspath(__file__)))
import s25raw
scan = s25raw.load(sys.argv[1])
print("full photos", len(scan.full))
P = (9, 6)
obj = np.zeros((P[0] * P[1], 3), np.float32); obj[:, :2] = np.mgrid[0:P[0], 0:P[1]].T.reshape(-1, 2)
O, I, rec, size = [], [], [], None
for k, p in enumerate(scan.full):
    g = np.asarray(Image.open(io.BytesIO(p.jpeg)).convert("L")); size = g.shape[::-1]
    small = cv2.resize(g, (g.shape[1] // 2, g.shape[0] // 2))
    ok, c = cv2.findChessboardCornersSB(small, P, flags=cv2.CALIB_CB_NORMALIZE_IMAGE | cv2.CALIB_CB_EXHAUSTIVE)
    if not ok:
        continue
    c = cv2.cornerSubPix(g, (c * 2).astype(np.float32), (7, 7), (-1, -1), (cv2.TERM_CRITERIA_EPS + cv2.TERM_CRITERIA_MAX_ITER, 50, 0.01))
    O.append(obj); I.append(c); rec.append(p)
print("board found in", len(I), "photos, size", size)
if len(I) < 8:
    sys.exit("too few views")
_, K, D, *_ = cv2.calibrateCamera(O, I, size, None, None)
rms = cv2.calibrateCamera(O, I, size, None, None)[0]
print(f"board:  fx {K[0, 0]:.1f} fy {K[1, 1]:.1f} cx {K[1 - 1, 2]:.1f} cy {K[1, 2]:.1f}  rms {rms:.2f} px  dist {np.round(D.ravel()[:5], 3)}")
print("recorded (after s25raw's correction): fx {:.1f} fy {:.1f} cx {:.1f} cy {:.1f}".format(
    *np.median([[p.fx, p.fy, p.cx, p.cy] for p in rec], 0)))
