import sys, json
import numpy as np, cv2
import d412_cfg as C
from d212_track import REFS
from d212_prep import VIDS as V2, D as D2
sift = cv2.SIFT_create(4000); bf = cv2.BFMatcher(cv2.NORM_L2)


def frame(path, idx):
    c = cv2.VideoCapture(str(path))
    for _ in range(idx + 1): ok, f = c.read()
    c.release(); return f


def kd(g): return sift.detectAndCompute(cv2.resize(g, None, fx=0.5, fy=0.5), None)


def match(a, b):
    (ka, da), (kb, db) = a, b
    m = [x for x, y in (p for p in bf.knnMatch(da, db, k=2) if len(p) == 2) if x.distance < 0.75 * y.distance]
    if len(m) < 20: return None, 0
    A = np.float32([ka[x.queryIdx].pt for x in m]) * 2; B = np.float32([kb[x.trainIdx].pt for x in m]) * 2
    H, inl = cv2.findHomography(A, B, cv2.USAC_MAGSAC, 3.0, maxIters=5000, confidence=0.999)
    return (H, int(inl.sum())) if H is not None else (None, 0)


if __name__ == '__main__':
    KEEP = json.load(open(C.OUT / 'refs.json')) if (C.OUT / 'refs.json').exists() else {}
    out = {}
    for k in (sys.argv[1:] or C.VIDS):
        ri, PL = REFS[k]; old = frame(D2 / V2[k][0], ri); fo = kd(cv2.cvtColor(old, cv2.COLOR_BGR2GRAY))
        cap = cv2.VideoCapture(str(C.D / C.VIDS[k][0])); best = (0, None, None, None); i = 0
        while True:
            ok, f = cap.read()
            if not ok: break
            if (i == KEEP[k]['ref']) if k in KEEP else (i % 10 == 0):
                H, n = match(fo, kd(cv2.cvtColor(f, cv2.COLOR_BGR2GRAY)))
                if n > best[0]: best = (n, i, H, f)
            i += 1
        n, ni, H, f = best; P = np.float64([v[:2] for v in PL.values()])
        Q = cv2.perspectiveTransform(P.reshape(-1, 1, 2), H).reshape(-1, 2)
        s = np.sqrt(abs(np.linalg.det(H[:2, :2] / H[2, 2])))
        out[k] = dict(ref=int(ni), inliers=n, scale=float(s), pts={q: [float(Q[j, 0]), float(Q[j, 1]), float(PL[q][2] * s)] for j, q in enumerate(PL)})
        vis = f.copy()
        for q, (x, y, r) in out[k]['pts'].items():
            cv2.circle(vis, (int(x), int(y)), int(r / 2), (0, 0, 255), 2); cv2.putText(vis, q, (int(x) + 8, int(y) - 8), 0, 1.0, (0, 0, 255), 2)
        cv2.imwrite(str(C.OUT / k / 'ref_check.jpg'), cv2.resize(vis, (960, 540)))
        print(k, 'khung tham chieu moi', ni, 'inlier', n, 'ti le %.3f' % s, {q: [round(v[0]), round(v[1])] for q, v in out[k]['pts'].items()}, flush=True)
    json.dump(out, open(C.OUT / 'refs.json', 'w'), indent=1)
