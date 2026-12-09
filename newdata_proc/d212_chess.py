import sys, json
from pathlib import Path
import numpy as np, cv2
VID = sys.argv[1]; PAT = tuple(int(x) for x in (sys.argv[2] if len(sys.argv) > 2 else '9x6').split('x'))
cap = cv2.VideoCapture(VID); n = int(cap.get(7)); W, H = int(cap.get(3)), int(cap.get(4))
objp = np.zeros((PAT[0] * PAT[1], 3), np.float32); objp[:, :2] = np.mgrid[0:PAT[0], 0:PAT[1]].T.reshape(-1, 2)
I, S, C = [], [], []
for i in range(n):
    ok, f = cap.read()
    if not ok: break
    if i % 3: continue
    g = cv2.cvtColor(f, cv2.COLOR_BGR2GRAY); sm = cv2.resize(g, None, fx=0.5, fy=0.5)
    ok, c = cv2.findChessboardCorners(sm, PAT, cv2.CALIB_CB_ADAPTIVE_THRESH | cv2.CALIB_CB_NORMALIZE_IMAGE | cv2.CALIB_CB_FAST_CHECK)
    if not ok: continue
    c = cv2.cornerSubPix(g, c * 2, (7, 7), (-1, -1), (cv2.TERM_CRITERIA_EPS + cv2.TERM_CRITERIA_MAX_ITER, 40, 1e-3))
    x, y, w, h = cv2.boundingRect(c.astype(np.float32)); I.append(c); S.append(cv2.Laplacian(g[y:y + h, x:x + w], cv2.CV_64F).var()); C.append(c.reshape(-1, 2).mean(0))
print('khung thay ban co:', len(I), '/', n)
S = np.array(S); keep = np.where(S > np.percentile(S, 30))[0]

C = np.array(C)[keep]; cell = (C[:, 0] // (W / 4)).astype(int) * 10 + (C[:, 1] // (H / 3)).astype(int); sel = []
for u in np.unique(cell):
    k = keep[cell == u]; sel += list(k[np.linspace(0, len(k) - 1, min(len(k), 8)).astype(int)])
print('khung dung:', len(sel), 'so o luoi 4x3 co ban co:', len(np.unique(cell)), '/ 12')
O = [objp] * len(sel); P = [I[k] for k in sel]; res = {}
for name, flags in (('k1k2k3', 0), ('k1k2', cv2.CALIB_FIX_K3), ('khong_meo', cv2.CALIB_FIX_K1 | cv2.CALIB_FIX_K2 | cv2.CALIB_FIX_K3 | cv2.CALIB_ZERO_TANGENT_DIST)):
    rms, K, D, rv, tv, sdI, _, _ = cv2.calibrateCameraExtended(O, P, (W, H), None, None, flags=flags)
    res[name] = dict(rms=rms, K=K.tolist(), D=D.ravel().tolist(), std=sdI.ravel()[:4].tolist())
    print('%-10s rms %.3f px  fx %.1f fy %.1f cx %.1f cy %.1f  D %s  (std fx %.1f)' % (name, rms, K[0, 0], K[1, 1], K[0, 2], K[1, 2], np.round(D.ravel()[:5], 4), sdI[0, 0]))
out = Path(__file__).resolve().parent / 'd212' / ('calib_%s.json' % Path(VID).stem)
json.dump(dict(video=VID, pattern=PAT, size=[W, H], frames=len(sel), results=res), open(out, 'w'), indent=1); print('luu', out)
