import pandas as pd, numpy as np, glob, os
def Rq(q):
    w, a, b, c = q
    return np.array([[1-2*(b*b+c*c), 2*(a*b-c*w), 2*(a*c+b*w)], [2*(a*b+c*w), 1-2*(a*a+c*c), 2*(b*c-a*w)], [2*(a*c-b*w), 2*(b*c+a*w), 1-2*(a*a+b*b)]])
for f in sorted(glob.glob('../Data4_12/*/*.xlsx')):
    x = pd.ExcelFile(f); o = pd.read_excel(x, 'Orientation').values; g = pd.read_excel(x, 'Gravity').values
    o = o[~np.isnan(o[:, 1:5]).any(1)]; q = o[:, 1:5] / np.linalg.norm(o[:, 1:5], axis=1)[:, None]
    gi = np.column_stack([np.interp(o[:, 0], g[:, 0], g[:, k]) for k in (1, 2, 3)]); gi /= np.linalg.norm(gi, axis=1)[:, None]
    ang = np.array([np.degrees(np.arccos(np.clip(Rq(qq).T @ [0, 0, 1] @ gg, -1, 1))) for qq, gg in zip(q, gi)])
    zc = np.array([Rq(qq) @ [0, 0, -1] for qq in q]); az = np.degrees(np.arctan2(zc[:, 0], zc[:, 1])) % 360
    t = pd.read_excel(x, 'Metadata Time').values
    print(os.path.basename(f), 'n', len(o), 'RTz vs gravity median %.2f max %.2f' % (np.median(ang), ang.max()),
          '| az truc quang p5 %.0f p50 %.0f p95 %.0f' % tuple(np.percentile(az, [5, 50, 95])), '| Direct p50 %.1f Yaw p50 %.1f' % (np.nanmedian(o[:, 5]), np.nanmedian(o[:, 6])), '|', t[0][3])
