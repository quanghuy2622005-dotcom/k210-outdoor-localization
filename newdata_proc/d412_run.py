import sys, json
from pathlib import Path
import numpy as np, pandas as pd, cv2

HERE = Path(__file__).resolve().parent; DATA = HERE.parent / 'Data4_12'; OUT = HERE / 'd412'; OUT.mkdir(exist_ok=True)
sys.path.insert(0, str(HERE))
from common import enu, Z_PT
L = json.load(open(HERE / 'd212' / 'landmarks.json'))
FD = json.load(open(HERE / 'd412' / 'final_d412.json')); K = np.array(FD['K']); Dd = np.array(FD['D'])
KEY = {'d6t3': 't3d6', 'd6t4': 't4d6', 'd6t4xd': 't4d6xd', 'd8t4': 'd8'}
RUN = HERE / 'yolo' / 'run_all'; cfg = json.load(open(RUN / 'model_config.json')); LAND_K = json.load(open(HERE / 'yolo' / 'index.json'))['LAND_K']
ns = {}; exec((HERE.parent / 'k210_tree_replay' / 'kpu_yolo_cpu_fast.py').read_text(encoding='utf-8'), ns)
dec = ns['YoloDecoder'](tuple(cfg['anchors']), cfg['threshold'], 0.3, 32)
net = cv2.dnn.readNetFromONNX(str(RUN / 'planter.onnx'))
STEP = 5
O = L['ST']['t46']

VIDS = {'d6t3': dict(st=L['ST']['t46'], H=13.0, lm='planter'), 'd6t4': dict(st=L['ST']['t46'], H=17.5, lm='planter'),
        'd8t4': dict(st=L['ST']['d8'], H=14.75, lm='planter'), 'd6t4xd': dict(st=L['ST']['t46'], H=17.5, lm='tree')}
GM = {'C%d' % (i + 1): enu(*t, *O) for i, t in enumerate(L['NEWT'])}
A = np.array([[0, -1, 0], [-1, 0, 0], [0, 0, -1.0]])


def Rq(q):
    w, a, b, c = q
    return np.array([[1 - 2 * (b * b + c * c), 2 * (a * b - c * w), 2 * (a * c + b * w)], [2 * (a * b + c * w), 1 - 2 * (a * a + c * c), 2 * (b * c - a * w)],
                     [2 * (a * c - b * w), 2 * (b * c + a * w), 1 - 2 * (a * a + b * b)]])


def detect(f):
    s = cv2.resize(f, (320, 240), interpolation=cv2.INTER_AREA)
    x = cv2.resize(cv2.cvtColor(s, cv2.COLOR_BGR2RGB), (224, 224), interpolation=cv2.INTER_LINEAR).astype(np.float32) / 255
    net.setInput(x.transpose(2, 0, 1)[None]); raw = net.forward().ravel(); out = []
    for d in dec.decode(raw.tolist()):
        cx = 0.5 * (d[2] + d[4]); cy = 0.5 * (d[3] + d[5]); h = d[5] - d[3]; w = d[4] - d[2]
        out.append([cx * 1920 / 224, (cy - LAND_K * h) * 1080 / 224, float(d[1]), w * 1920 / 224])
    return out


def video_pass(name):
    o = OUT / name; o.mkdir(exist_ok=True); fn = o / 'video.npz'
    if fn.exists(): return dict(np.load(fn, allow_pickle=True))
    cap = cv2.VideoCapture(str(DATA / name / (name + '.mp4'))); ts, dx, dy, det = [], [], [], {}; prev = None; i = 0
    while True:
        ok, f = cap.read()
        if not ok: break
        ts.append(cap.get(cv2.CAP_PROP_POS_MSEC) / 1000)
        g = cv2.cvtColor(cv2.resize(f, (480, 270)), cv2.COLOR_BGR2GRAY).astype(np.float32)
        if prev is None: dx.append(0); dy.append(0)
        else: (sx, sy), _ = cv2.phaseCorrelate(prev, g); dx.append(sx * 4); dy.append(sy * 4)
        prev = g
        if i % STEP == 0: det[i] = detect(f)
        if i % 120 == 0: cv2.imwrite(str(o / ('f%04d.jpg' % i)), f, [cv2.IMWRITE_JPEG_QUALITY, 80])
        i += 1
    r = dict(t=np.array(ts), dx=np.array(dx), dy=np.array(dy), det=np.array([json.dumps({k: v for k, v in det.items()})]))
    np.savez(fn, **r); return r


def imu(name):
    x = pd.ExcelFile(DATA / name / (name + '.xlsx'))
    o = pd.read_excel(x, 'Orientation').values; o = o[~np.isnan(o[:, 1:5]).any(1)]
    g = pd.read_excel(x, 'Gyroscope').values; g = g[~np.isnan(g).any(1)]
    return o, g


def sync(V, g):
    ts, dx, dy = V['t'], V['dx'], V['dy']; dt = np.r_[np.diff(ts).mean(), np.diff(ts)]
    vr = np.hypot(dx, dy) / K[0, 0] / np.maximum(dt, 1e-3); ok = np.hypot(dx, dy) < 120
    gin = np.hypot(g[:, 1], g[:, 2])
    offs = np.arange(-6, 6, 0.004)
    c = np.array([np.corrcoef(vr[ok], np.interp(ts[ok] + q, g[:, 0], gin))[0, 1] for q in offs])
    return float(offs[c.argmax()]), float(c.max())


def quat_at(o, t):
    q = np.array([np.interp(t, o[:, 0], o[:, k]) for k in (1, 2, 3, 4)]); return q / np.linalg.norm(q)


def ground_points(name, V, o, off, H, Z=Z_PT):
    C = np.r_[enu(*VIDS[name]['st'], *O), H]; det = json.loads(str(V['det'][0])); pts = []

    for k, ds in det.items():
        i = int(k); t = V['t'][i] + off
        if t < o[0, 0] or t > o[-1, 0] or not ds: continue
        gm = np.linalg.norm([np.interp(t, V['gyro'][:, 0], V['gyro'][:, c]) for c in (1, 2, 3)])
        if gm > 0.6: continue
        Rw = Rq(quat_at(o, t)) @ A
        uv = cv2.undistortPoints(np.array([[d[0], d[1]] for d in ds]).reshape(-1, 1, 2), K, Dd).reshape(-1, 2)
        for (u, v), d in zip(uv, ds):
            r = Rw @ np.array([u, v, 1.0])
            if r[2] >= -1e-3: continue
            s = (Z - H) / r[2]; P = C[:2] + s * r[:2]
            pts.append([i, P[0], P[1], d[2], d[3]])
    return C, np.array(pts)


def clusters(P, rad=5.0, min_frac=0.08, nfr=1):
    xy = P[:, 1:3]; left = np.ones(len(xy), bool); out = []
    while left.sum():
        dens = np.array([np.sum(np.hypot(*(xy[left] - p).T) < rad) if l else -1 for p, l in zip(xy, left)])
        c = xy[dens.argmax()]
        for _ in range(30):
            m = left & (np.hypot(*(xy - c).T) < rad); c2 = np.median(xy[m], axis=0)
            if np.hypot(*(c2 - c)) < 1e-3: break
            c = c2
        m = left & (np.hypot(*(xy - c).T) < rad); nf = len(set(P[m, 0].astype(int)))
        if nf < max(3, min_frac * nfr): break
        out.append(dict(c=c, n=int(m.sum()), frames=nf, sd=np.std(xy[m], axis=0))); left &= ~m
    return out


def evaluate(C, cl):
    res = {}
    for k, G in GM.items():
        if not cl: break
        j = int(np.argmin([np.hypot(*(c['c'] - G)) for c in cl])); P = cl[j]['c']
        a, b = P - C[:2], G - C[:2]
        dpsi = np.degrees(np.arctan2(a[0] * b[1] - a[1] * b[0], a @ b)) * -1
        res[k] = dict(err=round(float(np.hypot(*(P - G))), 2), dE=round(float(P[0] - G[0]), 2), dN=round(float(P[1] - G[1]), 2),
                      d_phuongvi_deg=round(float(dpsi), 2), d_tamxa=round(float(np.hypot(*a) - np.hypot(*b)), 2), tam_xa_gmap=round(float(np.hypot(*b)), 1),
                      frames=cl[j]['frames'], sd=np.round(cl[j]['sd'], 2).tolist())
    return res


if __name__ == '__main__':
    names = sys.argv[1:] or ['d6t3', 'd6t4', 'd8t4']; R = {}
    for nm in names:
        V = video_pass(nm); o, g = imu(nm); off_pc, cc_pc = sync(V, g)
        off, cc = FD['calib'][KEY[nm]]['OFF'], FD['calib'][KEY[nm]]['sync_corr']
        print('   OFF phase-corr %.3f (corr %.2f) | OFF dung (homography) %.3f (corr %.2f)' % (off_pc, cc_pc, off, cc))
        V['gyro'] = g
        C, P = ground_points(nm, V, o, off, VIDS[nm]['H'])
        nfr = len(set(P[:, 0].astype(int))) if len(P) else 0
        cl = clusters(P, nfr=nfr) if len(P) else []
        ev = evaluate(C, cl)
        R[nm] = dict(OFF=off, sync_corr=cc, frames_det=nfr, n_pts=len(P), clusters=[dict(E=round(float(c['c'][0]), 2), N=round(float(c['c'][1]), 2), frames=c['frames'],
                     sd=np.round(c['sd'], 2).tolist()) for c in cl], eval_vs_gmap=ev)
        np.save(OUT / nm / 'ground_pts.npy', P)
        print('%s OFF %.3f (corr %.2f) | khung co phat hien %d | %d cum' % (nm, off, cc, nfr, len(cl)))
        for c in cl: print('   cum E %.1f N %.1f  %d khung  sd %s' % (c['c'][0], c['c'][1], c['frames'], np.round(c['sd'], 2)))
        for k, v in ev.items(): print('   %s vs gmap: %.2f m (dE %+.2f dN %+.2f) | lech phuong vi %+.2f° | lech tam xa %+.2f m (tam xa %.1f) | %d khung' % (k, v['err'], v['dE'], v['dN'], v['d_phuongvi_deg'], v['d_tamxa'], v['tam_xa_gmap'], v['frames']))
    old = json.load(open(OUT / 'd412_results.json')) if (OUT / 'd412_results.json').exists() else {}
    old.update(R); json.dump(old, open(OUT / 'd412_results.json', 'w', encoding='utf-8'), indent=1, ensure_ascii=False)
