import sys, json
from pathlib import Path
import numpy as np, cv2
from scipy.optimize import least_squares
HERE = Path(__file__).resolve().parent; D = HERE.parent / 'Data2_12'; OUT = HERE / 'd212'
sys.path.insert(0, str(HERE))
from d212_prep import VIDS
name = sys.argv[1]; NP = int(sys.argv[2]) if len(sys.argv) > 2 else 40
J = json.load(open(OUT / name / 'homog.json')); Hr = J['H_ref_to_i']
ok = [i for i, h in enumerate(Hr) if h is not None and J['inliers'][i] > 150]
rng = np.random.default_rng(1); sift = cv2.SIFT_create(3000); bf = cv2.BFMatcher(cv2.NORM_L2)
def ang(i, j, f=1610):
    K = np.array([[f, 0, 960], [0, f, 540], [0, 0, 1.0]]); M = np.linalg.inv(K) @ np.array(Hr[j]) @ np.linalg.inv(np.array(Hr[i])) @ K; M /= np.cbrt(np.linalg.det(M))
    return np.degrees(np.arccos(np.clip((np.trace(M) - 1) / 2, -1, 1)))
pairs = []
while len(pairs) < NP:
    i, j = sorted(rng.choice(ok, 2, replace=False))
    if 6 < ang(i, j) < 18: pairs.append((i, j))
need = sorted({x for p in pairs for x in p}); cap = cv2.VideoCapture(str(D / VIDS[name][0])); F = {}; k = 0
while True:
    r, fr = cap.read()
    if not r: break
    if k in need: F[k] = sift.detectAndCompute(cv2.cvtColor(fr, cv2.COLOR_BGR2GRAY), None)
    k += 1
M = []
for i, j in pairs:
    (ka, da), (kb, db) = F[i], F[j]; m = bf.knnMatch(da, db, k=2); g = [a for a, b in m if a.distance < 0.7 * b.distance]
    A = np.float64([ka[x.queryIdx].pt for x in g]); B = np.float64([kb[x.trainIdx].pt for x in g])
    Hm, inl = cv2.findHomography(A, B, cv2.USAC_MAGSAC, 2.0); s = inl.ravel() > 0
    A, B = A[s], B[s]
    if len(A) > 300: q = rng.choice(len(A), 300, replace=False); A, B = A[q], B[q]
    M.append((A, B))
print(name, 'cap', len(M), 'diem/cap', int(np.mean([len(a) for a, _ in M])))
def rays(P, f, k1, k2):
    x = (P - [960, 540]) / f
    for _ in range(5):
        r2 = (x ** 2).sum(1, keepdims=True); x = ((P - [960, 540]) / f) / (1 + k1 * r2 + k2 * r2 ** 2)
    v = np.column_stack([x, np.ones(len(x))]); return v / np.linalg.norm(v, axis=1, keepdims=True)
def res(p, nd):
    f, k1 = p[0], p[1]; k2 = p[2] if nd == 2 else 0.0; out = []
    for n, (A, B) in enumerate(M):
        R = cv2.Rodrigues(p[nd + 1 + 3 * n: nd + 4 + 3 * n])[0]
        out.append(np.cross(rays(A, f, k1, k2) @ R.T, rays(B, f, k1, k2)).ravel() * f)
    return np.concatenate(out)
def init(f):
    r = []
    for A, B in M:
        a, b = rays(A, f, 0, 0), rays(B, f, 0, 0); U, _, Vt = np.linalg.svd(b.T @ a); R = U @ np.diag([1, 1, np.linalg.det(U @ Vt)]) @ Vt
        r.append(cv2.Rodrigues(R)[0].ravel())
    return np.concatenate(r)
out = {}
for nd in (0, 1, 2):
    p0 = np.r_[1650, [0.0] * nd, init(1650)] if nd else np.r_[1650, init(1650)]
    if nd == 0:
        fun = lambda p: res(np.r_[p[0], 0.0, p[1:]], 1)
        r = least_squares(fun, p0, loss='soft_l1', f_scale=1.0); f, k1, k2 = r.x[0], 0, 0
    else:
        r = least_squares(lambda p: res(p, nd), p0, loss='soft_l1', f_scale=1.0); f, k1 = r.x[0], r.x[1]; k2 = r.x[2] if nd == 2 else 0
    rms = float(np.sqrt(np.median(r.fun ** 2)))
    out['k%d' % nd] = dict(f=float(f), k1=float(k1), k2=float(k2), rms_med_px=rms)
    print('  so he so meo %d: f %.1f k1 %.4f k2 %.4f  sai so trung vi %.3f px' % (nd, f, k1, k2, rms), flush=True)
J2 = json.load(open(OUT / 'fk1.json')) if (OUT / 'fk1.json').exists() else {}; J2[name] = out; json.dump(J2, open(OUT / 'fk1.json', 'w'), indent=1)
