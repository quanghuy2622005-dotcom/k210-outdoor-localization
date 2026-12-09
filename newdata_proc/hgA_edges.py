import json, sys
from pathlib import Path
import numpy as np, cv2
HERE = Path(__file__).resolve().parent; OUT = HERE / 'd412' / 'hgA'; sys.path.insert(0, str(HERE))
from d412_run import Rq, A, imu, K, Dd, FD
VID = {'t3d6': 'd6t3', 't4d6': 'd6t4', 'd8': 'd8t4', 't4d6xd': 'd6t4xd'}
REFS = json.load(open(HERE / 'd412' / 'refs.json'))


def Rw_at(folder, key, i):
    o, g = imu(folder); t = np.load(HERE / 'd412' / key / 'motion.npz')['t'][i] + FD['calib'][key]['OFF']
    q = np.array([np.interp(t, o[:, 0], o[:, c]) for c in (1, 2, 3, 4)])
    return Rq(q / np.linalg.norm(q)) @ A


def ray(p):
    uv = cv2.undistortPoints(np.asarray(p, float).reshape(-1, 1, 2), K, Dd).reshape(-1, 2)
    r = np.c_[uv, np.ones(len(uv))]; return r / np.linalg.norm(r, axis=1, keepdims=True)


def plane_az(Rw, pts):
    r = (Rw @ ray(pts).T).T; _, s, Vt = np.linalg.svd(r); n = Vt[-1]
    d = np.cross(n, [0, 0, 1.0]); d /= np.linalg.norm(d)
    if d @ r.mean(0) < 0: d = -d
    return np.degrees(np.arctan2(d[0], d[1])) % 360, np.degrees(np.arcsin(abs(n[2]))), s[-1]


if __name__ == '__main__':
    res = {}
    for key, folder in VID.items():
        ref = REFS[key]['ref']; f = cv2.imread(str(OUT / ('ref_%s.jpg' % key))); Rw = Rw_at(folder, key, ref)
        vz = Rw.T @ np.array([0, 0, 1.0]); vp = K @ vz; vp = vp[:2] / vp[2]
        g = cv2.GaussianBlur(cv2.cvtColor(f, cv2.COLOR_BGR2GRAY), (3, 3), 0); e = cv2.Canny(g, 40, 120)
        L = cv2.HoughLinesP(e, 1, np.pi / 720, 60, minLineLength=110, maxLineGap=6)
        segs = []
        for x1, y1, x2, y2 in L.reshape(-1, 4):
            m = np.array([(x1 + x2) / 2, (y1 + y2) / 2]); dvec = np.array([x2 - x1, y2 - y1], float); dvec /= np.linalg.norm(dvec)
            tv = vp - m; tv /= np.linalg.norm(tv); ang = np.degrees(np.arccos(min(1, abs(dvec @ tv))))
            if ang > 1.5: continue
            az, tilt, _ = plane_az(Rw, [[x1, y1], [x2, y2], m])
            segs.append(dict(p=[int(x1), int(y1), int(x2), int(y2)], len=float(np.hypot(x2 - x1, y2 - y1)), az_rv=round(float(az), 2), ang_vp=round(float(ang), 2)))
        segs.sort(key=lambda s: s['p'][0])
        res[key] = dict(ref=ref, vp=vp.round(1).tolist(), segs=segs)
        im = f.copy()
        for j, s in enumerate(segs):
            x1, y1, x2, y2 = s['p']; cv2.line(im, (x1, y1), (x2, y2), (0, 0, 255), 3)
            cv2.putText(im, str(j), (x1 + 4, min(y1, y2) + 30 * (j % 4)), cv2.FONT_HERSHEY_SIMPLEX, 1.0, (0, 255, 255), 3)
        cv2.imwrite(str(OUT / ('segs_%s.jpg' % key)), im)
        print(key, 'ref', ref, 'vp', vp.round(0), 'so doan dung', len(segs))
        for j, s in enumerate(segs): print('  %2d x %4d-%4d y %4d-%4d len %4.0f az_rv %7.2f' % (j, s['p'][0], s['p'][2], s['p'][1], s['p'][3], s['len'], s['az_rv']))
    json.dump(res, open(OUT / 'segs.json', 'w'), indent=1)


def track_segments(key, folder, segs, step=5, gmax=0.6, W=1920, Hh=1080):
    J = json.load(open(HERE / 'd412' / key / 'homog.json')); t = np.load(HERE / 'd412' / key / 'motion.npz')['t']
    o, g = imu(folder); off = FD['calib'][key]['OFF']; out = [[] for _ in segs]
    for i in range(0, len(t), step):
        Hm = J['H_ref_to_i'][i]
        if Hm is None or J['inliers'][i] < 40: continue
        ti = t[i] + off
        if ti < max(o[0, 0], g[0, 0]) or ti > min(o[-1, 0], g[-1, 0]): continue
        if np.linalg.norm([np.interp(ti, g[:, 0], g[:, c]) for c in (1, 2, 3)]) > gmax: continue
        q = np.array([np.interp(ti, o[:, 0], o[:, c]) for c in (1, 2, 3, 4)]); Rw = Rq(q / np.linalg.norm(q)) @ A
        Hm = np.array(Hm)
        for j, s in enumerate(segs):
            x1, y1, x2, y2 = s['p']; P = np.array([[x1, y1], [x2, y2], [(x1 + x2) / 2, (y1 + y2) / 2]], float)
            Q = cv2.perspectiveTransform(P.reshape(-1, 1, 2), Hm).reshape(-1, 2)
            if np.any(Q[:, 0] < 10) or np.any(Q[:, 0] > W - 10) or np.any(Q[:, 1] < 0) or np.any(Q[:, 1] > Hh): continue
            az, tilt, _ = plane_az(Rw, Q); out[j].append((i, az, tilt))
    return [np.array(x) for x in out]


def merge(segs, tracks, tol=0.35):
    items = []
    for s, tr in zip(segs, tracks):
        if len(tr) < 10: continue
        a = np.degrees(np.angle(np.mean(np.exp(1j * np.radians(tr[:, 1]))))) % 360
        items.append(dict(x=(s['p'][0] + s['p'][2]) / 2, len=s['len'], az=a, sd=float(np.std(tr[:, 1])), tilt=float(np.median(tr[:, 2])), n=len(tr)))
    items.sort(key=lambda d: d['az']); groups = []
    for it in items:
        if groups and abs(it['az'] - groups[-1][-1]['az']) < tol: groups[-1].append(it)
        else: groups.append([it])
    E = []
    for gr in groups:
        w = np.array([d['len'] for d in gr]); az = float(np.sum(w * [d['az'] for d in gr]) / w.sum())
        E.append(dict(az_rv=round(az, 3), x_ref=round(float(np.mean([d['x'] for d in gr])), 0), sd_frames=round(float(np.mean([d['sd'] for d in gr])), 3),
                      tilt_med=round(float(np.mean([d['tilt'] for d in gr])), 3), n_frames=int(max(d['n'] for d in gr)), n_segs=len(gr)))
    return E


if __name__ == '__main__':
    S = json.load(open(OUT / 'segs.json')); EDGES = {}
    for key, folder in VID.items():
        tr = track_segments(key, folder, S[key]['segs']); EDGES[key] = merge(S[key]['segs'], tr)
        print('\n%s: %d canh dung sau khi gop' % (key, len(EDGES[key])))
        for e in EDGES[key]: print('   x_ref %5.0f  az_RV %7.3f  sd khung %.3f°  lech dung %.3f°  %d khung, %d doan' % (e['x_ref'], e['az_rv'], e['sd_frames'], e['tilt_med'], e['n_frames'], e['n_segs']))
    json.dump(EDGES, open(OUT / 'edges.json', 'w'), indent=1)
