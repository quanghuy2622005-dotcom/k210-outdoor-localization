import sys, json, os
from pathlib import Path
import numpy as np, pandas as pd, cv2

HERE = Path(__file__).resolve().parent; D = HERE.parent / 'Data2_12'; OUT = HERE / 'd212'
VIDS = {'c2': ('c2/c2.mp4', 'c2/c2.xlsx'), 'd8': ('d8/d8.mp4', 'd8/dtd8.xlsx'), 'd8xd': ('d8xd/d8xd.mp4', 'd8xd/dtd8xd.xlsx'),
        't3d6': ('t3d6/t3d6.mp4', 't3d6/tang3d6.xlsx'), 't3d6toi': ('t3d6/d6t3toi.mp4', 't3d6/t3d6toi.xlsx'),
        't4d6': ('t4d6/t4d6.mp4', 't4d6/tang4d6.xlsx'), 't4d6toi': ('t4d6/t4d6toi.mp4', 't4d6/t4d6toi.xlsx'),
        't4d6xd': ('t4d6xd/t4d6xd.mp4', 't4d6xd/t4d6xd.xlsx'), 't4d6xdtoi': ('t4d6xd/t4d6xdtoi.mp4', 't4d6xd/t4d6xdtoi.xlsx')}
F_GUESS = 1500.0


def run(name):
    v, x = VIDS[name]; o = OUT / name; o.mkdir(parents=True, exist_ok=True)
    xl = pd.ExcelFile(D / x)
    for s in ('Accelerometer', 'Gyroscope'):
        pd.read_excel(xl, sheet_name=s).to_csv(o / (s + '.csv'), index=False)
    meta = pd.read_excel(xl, sheet_name='Metadata Time') if 'Metadata Time' in xl.sheet_names else None
    cap = cv2.VideoCapture(str(D / v)); ts, dx, dy = [], [], []; prev = None; i = 0
    while True:
        ok, f = cap.read()
        if not ok: break
        ts.append(cap.get(cv2.CAP_PROP_POS_MSEC) / 1000)
        g = cv2.cvtColor(cv2.resize(f, (480, 270)), cv2.COLOR_BGR2GRAY).astype(np.float32)
        if prev is None: dx.append(0); dy.append(0)
        else:
            (sx, sy), _ = cv2.phaseCorrelate(prev, g); dx.append(sx); dy.append(sy)
        prev = g
        if i % 60 == 0: cv2.imwrite(str(o / ('f%04d.jpg' % i)), f, [cv2.IMWRITE_JPEG_QUALITY, 85])
        i += 1
    ts, dx, dy = np.array(ts), np.array(dx) * 4, np.array(dy) * 4
    np.savez(o / 'motion.npz', t=ts, dx=dx, dy=dy)
    acc = pd.read_csv(o / 'Accelerometer.csv').values; gyr = pd.read_csv(o / 'Gyroscope.csv').values
    ta = acc[:, 0]; g = np.column_stack([np.interp(ta, gyr[:, 0], gyr[:, c]) for c in (1, 2, 3)])
    dt = np.r_[np.diff(ts).mean(), np.diff(ts)]; vr = np.hypot(dx, dy) / F_GUESS / np.maximum(dt, 1e-3)
    ok_ = np.hypot(dx, dy) < 120
    gin = np.hypot(g[:, 0], g[:, 1])
    offs = np.arange(-6, 6, 0.004); n = len(ts)
    def best(sel):
        c = np.array([np.corrcoef(vr[sel], np.interp(ts[sel] + q, ta, gin))[0, 1] for q in offs]); return float(offs[c.argmax()]), float(c.max())
    O, c = best(ok_); O1, _ = best(ok_ & (np.arange(n) < n // 2)); O2, _ = best(ok_ & (np.arange(n) >= n // 2))
    gm = np.interp(ts + O, ta, gin); sel = ok_ & (gm > 0.05) & (gm < 0.6)
    ratio = float(np.median(vr[sel] / gm[sel]) * F_GUESS)
    res = dict(frames=n, duration=float(ts[-1]), fps=float(1 / np.median(np.diff(ts))), OFF=O, corr=c, OFF_half1=O1, OFF_half2=O2,
               px_per_rad_gyroflow=ratio, acc_mean_start=acc[(ta > 0.3) & (ta < 2.0), 1:].mean(0).round(2).tolist(),
               imu_rate=float(1 / np.median(np.diff(ta))), imu_duration=float(ta[-1]),
               start_time=str(meta.iloc[0].tolist()) if meta is not None else None)
    json.dump(res, open(o / 'sync.json', 'w'), indent=1)
    print(name, json.dumps({k: (round(v, 3) if isinstance(v, float) else v) for k, v in res.items()}), flush=True)


if __name__ == '__main__':
    for n in (sys.argv[1:] or VIDS): run(n)
