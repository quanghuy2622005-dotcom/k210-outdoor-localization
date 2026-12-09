import sys, json
import numpy as np, cv2
from common import SETS, HERE, load_imu, F0

for name in (sys.argv[1:] or SETS):
    s = SETS[name]; out = HERE / name
    cap = cv2.VideoCapture(s['video']); ts, dx, dy = [], [], []; prev = None; i = 0
    while True:
        ok, f = cap.read()
        if not ok: break
        ts.append(cap.get(cv2.CAP_PROP_POS_MSEC) / 1000)
        g = cv2.cvtColor(cv2.resize(f, (480, 270)), cv2.COLOR_BGR2GRAY).astype(np.float32)
        if prev is None: dx.append(0); dy.append(0)
        else:
            (sx, sy), _ = cv2.phaseCorrelate(prev, g); dx.append(sx); dy.append(sy)
        prev = g
        if i % 60 == 0: cv2.imwrite(str(out / ('f%04d.jpg' % i)), f, [cv2.IMWRITE_JPEG_QUALITY, 85])
        i += 1
    ts, dx, dy = np.array(ts), np.array(dx) * 4, np.array(dy) * 4
    np.savez(out / 'motion.npz', t=ts, dx=dx, dy=dy)
    dt = np.r_[np.diff(ts).mean(), np.diff(ts)]
    vrate = np.hypot(dx, dy) / F0 / np.maximum(dt, 1e-3)
    ta, acc, gyr = load_imu(name)
    gmag = np.linalg.norm(gyr, axis=1)

    def score(off, sel):
        gm = np.interp(ts[sel] + off, ta, gmag); v = vrate[sel]
        return np.corrcoef(v, gm)[0, 1]
    offs = np.arange(-6, 6, 0.005)
    allsel = np.ones(len(ts), bool)
    c = np.array([score(o, allsel) for o in offs]); OFF = offs[c.argmax()]
    half = len(ts) // 2
    o1 = offs[np.argmax([score(o, np.arange(len(ts)) < half) for o in offs])]
    o2 = offs[np.argmax([score(o, np.arange(len(ts)) >= half) for o in offs])]

    gm = np.interp(ts + OFF, ta, gmag); m = (gm > 0.15) & (gm < 2.0)
    slope = float(np.sum(np.hypot(dx, dy)[m] / dt[m] * gm[m]) / np.sum(gm[m] ** 2))
    vfr = float(np.std(np.diff(ts)) / np.mean(np.diff(ts)))
    res = dict(frames=len(ts), duration=float(ts[-1]), fps=float(1 / np.median(np.diff(ts))), vfr_cv=vfr,
               OFF=float(OFF), corr=float(c.max()), OFF_first_half=float(o1), OFF_second_half=float(o2), px_per_rad_from_gyro=slope)
    json.dump(res, open(out / 'sync.json', 'w'), indent=1)
    print(name, json.dumps(res))
