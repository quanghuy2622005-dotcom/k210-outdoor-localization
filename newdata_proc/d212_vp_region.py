import sys, os
sys.path.insert(0, os.getcwd()); sys.argv = sys.argv[:1]
import numpy as np, cv2
import d212_vp_delta as V
import d212_solve as S
from d212_snellius import K, D, F, cal
S.KD = (K, D)
REG = {'tren (y<540)': lambda m: m[:, 1] < 540, 'duoi (y>=540)': lambda m: m[:, 1] >= 540,
       'trung tam (75%)': lambda m: (np.abs(m[:, 0] - 960) < 720) & (np.abs(m[:, 1] - 540) < 405),
       'ria': lambda m: ~((np.abs(m[:, 0] - 960) < 720) & (np.abs(m[:, 1] - 540) < 405))}
real = V.lsd
class Fake:
    def __init__(s, seg): s.seg = seg
    def detect(s, g): return (s.seg.reshape(-1, 1, 4),)
for nm in ['t3d6', 't4d6', 'd8']:
    fr, uv, up, t = S.load(nm, F, cal[nm]['OFF'], np.eye(3)); sel = fr[::20]; G = V.frames(nm, sel); out = []
    for rn, f in REG.items():
        U, W = [], []
        for i in sel:
            seg = real.detect(G[i])[0]
            if seg is None: continue
            s = seg.reshape(-1, 4); m = np.c_[(s[:, 0] + s[:, 2]) / 2, (s[:, 1] + s[:, 3]) / 2]; s = s[f(m)]
            V.lsd = Fake(s)
            r = V.vertical_dir(G[i], up[i]); V.lsd = real
            if r is not None: U.append(up[i]); W.append(r[0])
        out.append('%s %+.2f (n %d)' % (rn, V.fit_delta(np.array(U), np.array(W)) if len(U) > 3 else np.nan, len(U)))
    print(nm, ' | '.join(out), flush=True)
