import json, sys
from pathlib import Path
import numpy as np
sys.path.insert(0, str(Path(__file__).resolve().parent))
from common import enu

D = Path(__file__).resolve().parent.parent / 'Data2_12'
OUT = Path(__file__).resolve().parent / 'd212'; OUT.mkdir(exist_ok=True)


def load(f):
    rows = []
    for l in open(f, encoding='utf-8', errors='ignore'):
        if l.startswith('Fix,'):
            p = l.split(',')
            rows.append((int(p[8]) / 1000.0, float(p[2]), float(p[3]), float(p[6]) if p[6] else np.nan))
    return np.array(rows)


def hm(h, m, day='2026-12-02'):
    import datetime as dt
    return dt.datetime(2026, 12, 2, h, m, tzinfo=dt.timezone(dt.timedelta(hours=7))).timestamp()


WIN = {
    'c2': ('c2/gnss_log_2026_12_02_17_46_31.txt', {
        'cot1': [((17, 46), (17, 53))], 'cot2': [((17, 54), (18, 1))], 'cot3': [((18, 2), (18, 9))], 'cot4': [((18, 10), (18, 17))]}),
    'xd': ('d8xd/gnss_log_2026_12_02_18_33_18.txt', {
        'cay1_phai': [((18, 33), (18, 38))], 'cay1_trai': [((18, 39), (18, 44))],
        'cay2_phai': [((18, 46), (18, 51))], 'cay2_trai': [((18, 52), (18, 57))], 'cay3': [((18, 58), (19, 5))]}),
}
res = {}
for key, (f, wins) in WIN.items():
    a = load(D / f); lat0, lon0 = a[:, 1].mean(), a[:, 2].mean()
    print(key, 'so ban ghi Fix', len(a), 'tu', a[0, 0], 'den', a[-1, 0])
    res[key] = {}
    for name, ws in wins.items():
        (h1, m1), (h2, m2) = ws[0]
        t1 = hm(h1, m1) + 60; t2 = hm(h2, m2)
        s = a[(a[:, 0] >= t1) & (a[:, 0] <= t2)]
        xy = np.array([enu(la, lo, lat0, lon0) for la, lo in s[:, 1:3]])
        med = np.median(xy, axis=0); mean = xy.mean(0)
        lat = float(np.median(s[:, 1])); lon = float(np.median(s[:, 2]))
        res[key][name] = dict(n=len(s), lat=lat, lon=lon, std_E=float(xy[:, 0].std()), std_N=float(xy[:, 1].std()),
                              acc_med=float(np.nanmedian(s[:, 3])), drift=float(np.hypot(*(xy[: len(xy) // 2].mean(0) - xy[len(xy) // 2:].mean(0)))))
        r = res[key][name]
        print('  %-10s n=%3d  lat %.7f lon %.7f  std E/N %.2f/%.2f m  accuracy %.1f m  lech nua dau/nua sau %.2f m' % (name, r['n'], lat, lon, r['std_E'], r['std_N'], r['acc_med'], r['drift']))
json.dump(res, open(OUT / 'gnss_points.json', 'w'), indent=1)
