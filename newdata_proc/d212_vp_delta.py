import sys, json
sys.argv = sys.argv[:1]
from pathlib import Path
import numpy as np, cv2
import d212_solve as S
from d212_snellius import K, D, F, cal, DAY, OUT, FIN

VID = Path(__file__).resolve().parent.parent / 'Data2_12'
FILE = {'c2': 'c2/c2.mp4', 'd8': 'd8/d8.mp4', 'd8xd': 'd8xd/d8xd.mp4', 't3d6': 't3d6/t3d6.mp4', 't4d6': 't4d6/t4d6.mp4', 't4d6xd': 't4d6xd/t4d6xd.mp4'}
STEP, LMIN, GATE0, GATE1, NMIN = 10, 60, 4.0, 1.0, 6
lsd = cv2.createLineSegmentDetector(cv2.LSD_REFINE_STD)


def vertical_dir(gray, u):
    seg = lsd.detect(gray)[0]
    if seg is None: return None
    seg = seg.reshape(-1, 4); L = np.hypot(seg[:, 2] - seg[:, 0], seg[:, 3] - seg[:, 1]); seg, L = seg[L > LMIN], L[L > LMIN]
    if len(seg) < NMIN: return None
    p = cv2.undistortPoints(seg.reshape(-1, 1, 2), K, D).reshape(-1, 2, 2)
    a = np.c_[p[:, 0], np.ones(len(p))]; b = np.c_[p[:, 1], np.ones(len(p))]
    n = np.cross(a, b); n /= np.linalg.norm(n, axis=1, keepdims=True)
    keep = np.abs(n @ u) < np.sin(np.radians(GATE0)); n, w = n[keep], L[keep]
    if len(n) < NMIN: return None
    v = u.copy()
    for _ in range(10):
        r = np.abs(n @ v); ww = w * (r < np.sin(np.radians(GATE1)))
        if (ww > 0).sum() < NMIN: return None
        A = (n * ww[:, None]).T @ n; v = np.linalg.eigh(A)[1][:, 0]
        if v @ u < 0: v = -v
    inl = np.abs(n @ v) < np.sin(np.radians(GATE1))
    return v, int(inl.sum()), float(np.degrees(np.median(np.arcsin(np.abs(n[inl] @ v)))))


def frames(key, want):
    cap = cv2.VideoCapture(str(VID / FILE[key])); i = 0; want = set(want); out = {}
    while want:
        ok, im = cap.read()
        if not ok: break
        if i in want: out[i] = cv2.cvtColor(im, cv2.COLOR_BGR2GRAY); want.discard(i)
        i += 1
    cap.release(); return out


def fit_delta(U, V):
    return float(np.degrees(np.arctan2(np.sum(U[:, 1] * V[:, 2] - U[:, 2] * V[:, 1]), np.sum(U[:, 1] * V[:, 1] + U[:, 2] * V[:, 2]))))


if __name__ == '__main__':
    S.KD = (K, D); res = {}; allU, allV = [], []
    for nm in DAY:
        fr, uv, up, t = S.load(nm, F, cal[nm]['OFF'], np.eye(3)); sel = fr[::STEP]; G = frames(nm, sel); U, V, q = [], [], []
        for i in sel:
            if i not in G: continue
            r = vertical_dir(G[i], up[i])
            if r is None: continue
            U.append(up[i]); V.append(r[0]); q.append(r[1:])
        U, V = np.array(U), np.array(V)
        if len(U) < 5: print(nm, 'qua it khung', len(U)); res[nm] = dict(n=len(U)); continue
        d_all = fit_delta(U, V); per = np.array([fit_delta(U[j:j + 1], V[j:j + 1]) for j in range(len(U))])

        roll = np.degrees(np.arctan2(U[:, 0] * V[:, 1] - U[:, 1] * V[:, 0], U[:, 0] * V[:, 0] + U[:, 1] * V[:, 1]))
        rng = np.random.default_rng(0); bs = [np.median(per[rng.integers(0, len(per), len(per))]) for _ in range(2000)]
        res[nm] = dict(n=len(U), n_sel=len(sel), delta_ls=d_all, delta_med=float(np.median(per)), delta_iqr=[float(np.percentile(per, 25)), float(np.percentile(per, 75))],
                       ci95_med=[float(np.percentile(bs, 2.5)), float(np.percentile(bs, 97.5))], roll_med=float(np.median(roll)),
                       inliers_med=float(np.median([a for a, _ in q])), resid_deg_med=float(np.median([b for _, b in q])))
        allU.append(U); allV.append(V)
        print('%-7s khung %d/%d | delta LS %+.2f, trung vi %+.2f [IQR %+.2f; %+.2f], KTC %+.2f..%+.2f | roll %+.2f | doan %d, du %.2f do'
              % (nm, len(U), len(sel), d_all, res[nm]['delta_med'], *res[nm]['delta_iqr'], *res[nm]['ci95_med'], res[nm]['roll_med'],
                 res[nm]['inliers_med'], res[nm]['resid_deg_med']), flush=True)
    meds = [res[k]['delta_med'] for k in res if 'delta_med' in res[k]]
    out = dict(delta_H=FIN['DELTA'], per_seq=res, delta_vp_median_of_seq=float(np.median(meds)),
               delta_vp_pooled=fit_delta(np.vstack(allU), np.vstack(allV)))
    print('delta tu do cao (bai bao): %+.2f | delta tu anh: trung vi cac chuoi %+.2f, gop %+.2f' % (FIN['DELTA'], out['delta_vp_median_of_seq'], out['delta_vp_pooled']))
    json.dump(out, open(OUT / 'vp_delta.json', 'w', encoding='utf-8'), indent=1, ensure_ascii=False)
