import sys, json, subprocess, itertools
from pathlib import Path
import numpy as np, cv2
import importlib.util
import common as C

FOLD, VID = sys.argv[1], sys.argv[2]
PRIOR_R = float(sys.argv[3]) if len(sys.argv) > 3 else 1e9
RUN = C.HERE / 'yolo' / ('run_' + FOLD); DATA = C.HERE / 'yolo' / FOLD
NCC = C.ROOT / 'k210_kpu_landmark_upgrade/tools/nncase_0.2.0_beta4/ncc.exe'
spec = importlib.util.spec_from_file_location('s3', C.HERE / '03_solve.py'); s3 = importlib.util.module_from_spec(spec); spec.loader.exec_module(s3)
fin = json.load(open(C.HERE / 'final_results.json', encoding='utf-8')); S_ZOOM, DELTA = fin['S_ZOOM'], fin['DELTA']
cfg = json.load(open(RUN / 'model_config.json', encoding='utf-8')); LAND_K = json.load(open(C.HERE / 'yolo' / 'index.json'))['LAND_K']
ns = {}; exec((C.ROOT / 'k210_tree_replay' / 'kpu_yolo_cpu_fast.py').read_text(encoding='utf-8'), ns)
dec = ns['YoloDecoder'](tuple(cfg['anchors']), cfg['threshold'], 0.3, 32)


ein = RUN / ('emu_in_' + VID); eout = RUN / ('emu_out_' + VID); ein.mkdir(exist_ok=True); eout.mkdir(exist_ok=True)
imgs = sorted((DATA / 'images' / 'test').glob('*.jpg'))
for p in imgs:
    q = ein / (p.stem + '.png')
    if not q.exists(): cv2.imwrite(str(q), cv2.imread(str(p)))
if len(list(eout.glob('*.bin'))) < len(imgs):
    r = subprocess.run([str(NCC), 'infer', str(RUN / 'planter.kmodel'), str(eout), '--dataset', str(ein)], capture_output=True, text=True, cwd=RUN)
    if r.returncode: raise RuntimeError(r.stderr[-500:])
dets = {}
for p in imgs:
    raw = np.fromfile(list(eout.glob(p.stem + '*.bin'))[0], '<f4'); dets[int(p.stem.split('_f')[1])] = dec.decode(raw.tolist())


def iou(a, b):
    lo = np.maximum(a[:2], b[:2]); hi = np.minimum(a[2:], b[2:]); it = np.prod(np.maximum(hi - lo, 0))
    return it / (np.prod(a[2:] - a[:2]) + np.prod(b[2:] - b[:2]) - it + 1e-9)
tp = fp = fn = 0; cerr = []
for p in imgs:
    i = int(p.stem.split('_f')[1])
    gt = [np.array([(x - w / 2) * 224, (y - h / 2) * 224, (x + w / 2) * 224, (y + h / 2) * 224]) for _, x, y, w, h in
          (map(float, l.split()) for l in (DATA / 'labels' / 'test' / (p.stem + '.txt')).read_text().split('\n') if l.strip())]
    used = set()
    for d in dets[i]:
        b = np.array(d[2:]); best = max([(iou(b, g), j) for j, g in enumerate(gt) if j not in used], default=(0, -1))
        if best[0] >= 0.3:
            tp += 1; used.add(best[1]); g = gt[best[1]]
            cerr.append(np.hypot(((b[0] + b[2]) - (g[0] + g[2])) / 2 * 1920 / 224, ((b[1] + b[3]) - (g[1] + g[3])) / 2 * 1080 / 224))
        else: fp += 1
    fn += len(gt) - len(used)
det = dict(images=len(imgs), tp=tp, fp=fp, fn=fn, precision=tp / max(tp + fp, 1), recall=tp / max(tp + fn, 1),
           center_err_px1920_median=float(np.median(cerr)), center_err_px1920_p95=float(np.percentile(cerr, 95)))
print('NHAN DIEN', VID, json.dumps(det), flush=True)


ta, acc, gyr = C.load_imu(VID); U = C.run_filter(ta, acc, gyr, np.median(gyr, axis=0)); tv = np.load(C.HERE / VID / 'motion.npz')['t']
OFF = s3.OFF[VID]; PW = C.world(VID); Kn = s3.kmat(S_ZOOM); F = Kn[0, 0]
def rotx(v, deg):
    t = np.radians(deg); c, s = np.cos(t), np.sin(t); return np.array([v[0], v[1] * c - v[2] * s, v[1] * s + v[2] * c])
def pts(ds):
    out = []
    for d in ds:
        cx = 0.5 * (d[2] + d[4]); cy = 0.5 * (d[3] + d[5]); h = d[5] - d[3]
        out.append((cx * 1920 / 224, (cy - LAND_K * h) * 1080 / 224))
    return sorted(out)
def project(p, upc):
    R = C.Rz(p[2]) @ C.level_rot(upc); d = (PW - np.array([p[0], p[1], p[3]])) @ R
    if np.any(d[:, 2] <= 0): return None
    uvn = d[:, :2] / d[:, 2:3]; return np.column_stack([uvn[:, 0] * F + Kn[0, 2], uvn[:, 1] * F + Kn[1, 2]])
def solve_pts(trip, upc, prev):
    uvn = cv2.undistortPoints(np.array(trip, float).reshape(-1, 1, 2), Kn, C.D).reshape(-1, 2)
    return s3.solve_frame(PW, uvn, upc, F, prev)
rows = []; pose = None
for i in sorted(dets):
    upc = rotx(C.up_cam(U, ta, tv[i] + OFF), DELTA); P = pts(dets[i]); st = 'FEW'
    if len(P) >= 3:
        if pose is not None:
            pr = project(pose, upc); trip = []; used = []
            if pr is not None:
                for q in pr:
                    dd = [(np.hypot(P[m][0] - q[0], P[m][1] - q[1]), m) for m in range(len(P)) if m not in used]
                    dmin, m = min(dd)
                    if dmin < 90: trip.append(P[m]); used.append(m)
            if len(trip) == 3:
                p, r = solve_pts(trip, upc, pose)
                if r < 25 and 3 < p[3] < 60: pose = p; st = 'TRACK'
                else: pose = None
            else: pose = None
        if pose is None or st == 'FEW':
            best = None
            for c in itertools.combinations(range(len(P)), 3):
                p, r = solve_pts([P[k] for k in c], upc, None)
                if 3 < p[3] < 60 and np.hypot(p[0], p[1]) < PRIOR_R and (best is None or r < best[1]): best = (p, r)
            if best is not None and best[1] < 25: pose = best[0]; st = 'INIT'
            else: pose = None; st = 'LOST'
    else: pose = None
    rows.append([i, st] + (list(pose[[0, 1, 3]]) if pose is not None and st != 'FEW' else [np.nan] * 3))
ok = [r for r in rows if r[1] in ('TRACK', 'INIT')]
E = np.array([[r[2], r[3], r[4]] for r in ok]); e = np.hypot(E[:, 0], E[:, 1])
trk = np.loadtxt(C.HERE / ('final_%s.csv' % VID), delimiter=',', skiprows=1)
tset = {int(r[0]): r for r in trk}; same = [r for r in ok if r[0] in tset]
et = np.array([np.hypot(tset[r[0]][1], tset[r[0]][2]) for r in same]); ed = np.array([np.hypot(r[2], r[3]) for r in same])
loc = dict(frames=len(rows), solved=len(ok), status={s: sum(1 for r in rows if r[1] == s) for s in ('TRACK', 'INIT', 'LOST', 'FEW')},
           median=float(np.median(e)), rmse=float(np.sqrt(np.mean(e ** 2))), p90=float(np.percentile(e, 90)), H_mean=float(E[:, 2].mean()), H_std=float(E[:, 2].std()),
           same_frames=len(same), yolo_median_same=float(np.median(ed)), tracked_median_same=float(np.median(et)))
print('DINH VI', VID, json.dumps(loc), flush=True)
json.dump(dict(fold=FOLD, video=VID, prior_radius_m=None if PRIOR_R > 1e6 else PRIOR_R, detection=det, localization=loc), open(RUN / ('eval_%s_prior%s.json' % (VID, 'none' if PRIOR_R > 1e6 else int(PRIOR_R))), 'w'), indent=1)
