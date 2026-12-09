import sys, json, itertools
import numpy as np, cv2
import d212_solve as S
from d212_track import REFS
from d212_prep import VIDS, D as DATA

STEP = int(sys.argv[1]) if len(sys.argv) > 1 else 3
PRIOR_R = float(sys.argv[2]) if len(sys.argv) > 2 else 30.0
OUT = S.OUT; cal = json.load(open(OUT / 'cal_cache.json'))
CB = json.load(open(OUT / 'calib_ban_co.json'))['k1k2']; K = np.array(CB['K']); Dd = np.array(CB['D']); F = K[0, 0]
DELTA = json.load(open(OUT / 'final_d212_banco.json'))['DELTA']
RUN = S.HERE / 'yolo' / 'run_all'; cfg = json.load(open(RUN / 'model_config.json'))
LAND_K = json.load(open(S.HERE / 'yolo' / 'index.json'))['LAND_K']
ns = {}; exec((S.HERE.parent / 'k210_tree_replay' / 'kpu_yolo_cpu_fast.py').read_text(encoding='utf-8'), ns)
dec = ns['YoloDecoder'](tuple(cfg['anchors']), cfg['threshold'], 0.3, 32)
net = cv2.dnn.readNetFromONNX(str(RUN / 'planter.onnx'))
POTS = ['t3d6', 't4d6', 'd8', 't3d6toi', 't4d6toi']
OTHER = ['c2', 'd8xd', 't4d6xd', 't4d6xdtoi']
GAM = np.array([((i / 255) ** 0.45) * 255 for i in range(256)], np.uint8); CL = cv2.createCLAHE(2.0, (8, 8))


def Rx(d):
    t = np.radians(d); c, s = np.cos(t), np.sin(t); return np.array([[1, 0, 0], [0, c, -s], [0, s, c]])


def enhance(f):
    lab = cv2.cvtColor(cv2.LUT(f, GAM), cv2.COLOR_BGR2LAB); lab[:, :, 0] = CL.apply(lab[:, :, 0]); return cv2.cvtColor(lab, cv2.COLOR_LAB2BGR)


def detect(f):
    s = cv2.resize(f, (320, 240), interpolation=cv2.INTER_AREA)
    x = cv2.resize(cv2.cvtColor(s, cv2.COLOR_BGR2RGB), (224, 224), interpolation=cv2.INTER_LINEAR).astype(np.float32) / 255
    net.setInput(x.transpose(2, 0, 1)[None]); raw = net.forward().ravel()
    out = []
    for d in dec.decode(raw.tolist()):
        cx = 0.5 * (d[2] + d[4]); cy = 0.5 * (d[3] + d[5]); h = d[5] - d[3]
        out.append((cx * 1920 / 224, (cy - LAND_K * h) * 1080 / 224, float(d[1])))
    return out


def frames(key, want, enh):
    cap = cv2.VideoCapture(str(DATA / VIDS[key][0])); i = 0; res = {}; last = max(want)
    while i <= last:
        ok, f = cap.read()
        if not ok: break
        if i in want: res[i] = detect(enhance(f) if enh else f)
        i += 1
    return res


def solve_pts(PW, pts, upc, prev):
    uvn = cv2.undistortPoints(np.array(pts, float).reshape(-1, 1, 2), K, Dd).reshape(-1, 2)
    return S.s3.solve_frame(PW, uvn, upc, F, prev)


def project(PW, p, upc):
    R = S.Rz(p[2]) @ S.level_rot(upc); d = (PW - np.array([p[0], p[1], p[3]])) @ R
    if np.any(d[:, 2] <= 0): return None
    return cv2.projectPoints(d, np.zeros(3), np.zeros(3), K, Dd)[0].reshape(-1, 2)


def run(nm, enh=False):
    key = nm; S.KD = (K, Dd)
    fr, uv, up, t = S.load(nm, F, cal[key]['OFF'], Rx(DELTA)); fr = fr[::STEP]
    J = json.load(open(OUT / key / 'homog.json'))['tracks']; ref = REFS[key][1]; main = S.MAIN[key]
    PW = np.array([S.world(nm)[k] for k in main])
    dets = frames(key, set(fr), enh)

    tp = fp = fn = 0; perr = []; ndet = []
    for i in fr:
        gt = {k: np.array(J[str(i)][k]) for k in ref if J[str(i)] and k in J[str(i)]}
        gt = {k: g for k, g in gt.items() if 0 < g[0] < 1920 and 0 < g[1] < 1080}
        used = set(); ndet.append(len(dets[i]))
        for u, v, sc in sorted(dets[i], key=lambda d: -d[2]):
            c = [(np.hypot(u - g[0], v - g[1]), k) for k, g in gt.items() if k not in used]
            dm, k = min(c, default=(1e9, None))
            if k is not None and dm < 0.5 * ref[k][2]: tp += 1; used.add(k); perr.append(dm)
            else: fp += 1
        fn += len(gt) - len(used)
    det = dict(frames=len(fr), tp=tp, fp=fp, fn=fn, precision=tp / max(tp + fp, 1), recall=tp / max(tp + fn, 1),
               det_per_frame=float(np.mean(ndet)), point_err_px_median=float(np.median(perr)) if perr else None,
               point_err_px_p95=float(np.percentile(perr, 95)) if perr else None)
    if nm == 'c2': return dict(detection=det)

    rows = []; pose = None; good = bad = 0
    for i in fr:
        P = sorted([(u, v) for u, v, _ in dets[i]]); upc = up[i]; st = 'FEW'; trip = None
        if len(P) >= 3:
            if pose is not None:
                pr = project(PW, pose, upc); trip = []; usd = []
                if pr is not None:
                    for q in pr:
                        dd = [(np.hypot(P[m][0] - q[0], P[m][1] - q[1]), m) for m in range(len(P)) if m not in usd]
                        dmin, m = min(dd)
                        if dmin < 90: trip.append(P[m]); usd.append(m)
                if len(trip) == 3:
                    p, r = solve_pts(PW, trip, upc, pose)
                    if r < 25 and 3 < p[3] < 60: pose = p; st = 'TRACK'
                    else: pose = None
                else: pose = None
            if pose is None or st == 'FEW':
                best = None
                for c in itertools.combinations(range(len(P)), 3):
                    p, r = solve_pts(PW, [P[k] for k in c], upc, None)
                    if 3 < p[3] < 60 and np.hypot(p[0], p[1]) < PRIOR_R and (best is None or r < best[1]): best = (p, r, [P[k] for k in c])
                if best is not None and best[1] < 25: pose, trip, st = best[0], best[2], 'INIT'
                else: pose = None; st = 'LOST'
        else: pose = None
        if st in ('TRACK', 'INIT'):
            ok_ = all(np.hypot(*(np.array(q) - J[str(i)][k])) < 0.5 * ref[k][2] for q, k in zip(trip, main))
            good += ok_; bad += not ok_
            rows.append([i, st, *pose[[0, 1, 3]], ok_])
        else: rows.append([i, st, np.nan, np.nan, np.nan, False])
    ok = [r for r in rows if r[1] in ('TRACK', 'INIT')]
    hand = S.run(PW, F, fr, uv, up); hset = {int(r[0]): r for r in hand}
    E = np.array([r[2:5] for r in ok]) if ok else np.zeros((0, 3)); e = np.hypot(E[:, 0], E[:, 1])
    eh = np.array([np.hypot(hset[r[0]][1], hset[r[0]][2]) for r in ok])
    eall = np.hypot(hand[:, 1], hand[:, 2])
    pc = lambda a, q: float(np.percentile(a, q)) if len(a) else float('nan')
    loc = dict(frames=len(rows), solved=len(ok), coverage=len(ok) / len(rows),
               status={s: sum(1 for r in rows if r[1] == s) for s in ('TRACK', 'INIT', 'LOST', 'FEW')},
               assoc_correct=good / max(good + bad, 1), assoc_wrong=bad,
               yolo_median=pc(e, 50), yolo_p90=pc(e, 90), yolo_H_mean=float(E[:, 2].mean()) if len(E) else float('nan'),
               hand_same_median=pc(eh, 50), hand_all_median=pc(eall, 50), hand_all_p90=pc(eall, 90),
               yolo_err_correct_assoc_median=pc(e[[bool(r[5]) for r in ok]], 50) if ok else float('nan'))
    import pandas as pd
    pd.DataFrame(rows, columns=['i', 'st', 'E', 'N', 'H', 'assoc_ok']).to_csv(OUT / ('yolo_%s%s.csv' % (nm, '_enh' if enh else '')), index=False)
    return dict(detection=det, localization=loc)


if __name__ == '__main__':
    res = {}
    names = sys.argv[3:] or POTS + OTHER
    for nm in names:
        for enh in ([False, True] if 'toi' in nm else [False]):
            tag = nm + ('+tang_sang' if enh else ''); r = run(nm, enh); res[tag] = r
            d = r['detection']; l = r.get('localization')
            print('%-20s P %.2f R %.2f det/khung %.1f loi diem %s px' % (tag, d['precision'], d['recall'], d['det_per_frame'], d['point_err_px_median'] and round(d['point_err_px_median'], 1)),
                  ('| giai %d/%d (%.0f%%) ghep dung %.1f%% | YOLO median %.2f m p90 %.2f H %.1f | tay cung khung %.2f, tat ca %.2f m' %
                   (l['solved'], l['frames'], 100 * l['coverage'], 100 * l['assoc_correct'], l['yolo_median'], l['yolo_p90'], l['yolo_H_mean'], l['hand_same_median'], l['hand_all_median'])) if l else '', flush=True)
    fn = OUT / 'yolo_eval_d212.json'; old = json.load(open(fn, encoding='utf-8'))['sets'] if fn.exists() and sys.argv[3:] else {}
    old.update(res); json.dump(dict(STEP=STEP, PRIOR_R=PRIOR_R, DELTA=DELTA, model='yolo/run_all/planter.onnx', sets=old), open(fn, 'w', encoding='utf-8'), indent=1, ensure_ascii=False)
