import json, sys
from pathlib import Path
import numpy as np
HERE = Path(__file__).resolve().parent; OUT = HERE / 'd412' / 'hgA'; sys.path.insert(0, str(HERE))
from common import enu
wrap = lambda a: (a + 180) % 360 - 180
STAND = {'t3d6': 't46', 't4d6': 't46', 'd8': 'd8', 't4d6xd': 't46'}


def seg_cross(p, q, a, b):
    d = lambda u, v, w: (v[0] - u[0]) * (w[1] - u[1]) - (v[1] - u[1]) * (w[0] - u[0])
    return d(p, q, a) * d(p, q, b) < 0 and d(a, b, p) * d(a, b, q) < 0


def inside(pt, poly):
    x, y = pt; c = False
    for (x1, y1), (x2, y2) in zip(poly, np.roll(poly, -1, 0)):
        if (y1 > y) != (y2 > y) and x < x1 + (y - y1) * (x2 - x1) / (y2 - y1): c = not c
    return c


def visible_vertices(C, polys):
    out = []
    for name, P in polys.items():
        for v_i, v in enumerate(P):
            u = (v - C) / np.linalg.norm(v - C); probe = v - 0.05 * u; hid = False
            for P2 in polys.values():
                if inside(probe, P2): hid = True; break
                for a, b in zip(P2, np.roll(P2, -1, 0)):
                    if np.allclose(a, v) or np.allclose(b, v): continue
                    if seg_cross(C, v - 0.01 * u, a, b): hid = True; break
                if hid: break
            if not hid: out.append(dict(b=name, i=v_i, az=float(np.degrees(np.arctan2(*(v - C))) % 360), D=float(np.linalg.norm(v - C))))
    return out


def register(dk, verts, prior=None, win=40.0, tau=1.5):
    beta = np.array([v['az'] for v in verts]); grid = np.arange(0, 360, 0.02)
    if prior is not None: grid = grid[np.abs(wrap(grid - prior)) <= win]
    E = np.abs(wrap((grid[:, None, None] - dk[None, :, None]) - beta[None, None, :])).min(2)
    cost = np.minimum(E, tau) ** 2; cost = cost.sum(1); b = cost.argmin(); th = grid[b]
    far = np.abs(wrap(grid - th)) > 2 * tau; second = cost[far].min() if far.any() else np.inf
    res = wrap((th - dk)[:, None] - beta[None, :]); m = np.abs(res).argmin(1); r = res[np.arange(len(dk)), m]; inl = np.abs(r) < tau
    th_ref = th - np.mean(r[inl]) if inl.any() else th
    return dict(theta=float(th_ref % 360), cost=float(cost[b]), cost2=float(second), inliers=int(inl.sum()), n=len(dk),
                match=[dict(edge=j, vert='%s#%d' % (verts[m[j]]['b'], verts[m[j]]['i']), res=round(float(wrap(th_ref - dk[j] - beta[m[j]])), 3), inl=bool(inl[j]))
                       for j in range(len(dk))])


def locate(key, rel, th, O, L):
    C = np.array(enu(*L['ST'][STAND[key]], *O)); ks = rel['ks']; k0 = ks[0]; P = {}
    for kk, k in enumerate(ks):
        d = [rel['rel']['%d|%s' % (j, k)]['med'] - rel['rel']['%d|%s' % (j, k0)]['med'] for j in range(len(rel['seg_x'])) if '%d|%s' % (j, k) in rel['rel'] and '%d|%s' % (j, k0) in rel['rel']]
        az = np.radians(th + np.median(d)); P[k] = C + rel['rng_med'][kk] * np.array([np.sin(az), np.cos(az)])
    return C, P


def selftest():
    rng = np.random.default_rng(0); C = np.zeros(2)
    polys = {'A': np.array([[60, 10], [90, 10], [90, 40], [60, 40.0]]), 'B': np.array([[70, -40], [100, -40], [100, -25], [70, -25.0]])}
    V = visible_vertices(C, polys); th_true = 57.3; aT1 = th_true
    dk = np.array([aT1 - v['az'] for v in V]) + rng.normal(0, 0.15, len(V)); dk = np.r_[dk, aT1 - 33.0]
    R = register(dk, V, prior=th_true + 15)
    print('selftest: goc nhin thay', [(v['b'], v['i'], round(v['az'], 1)) for v in V], '| θ thuc %.2f uoc luong %.3f | inliers %d/%d | cost %.2f vs %.2f' % (th_true, R['theta'], R['inliers'], R['n'], R['cost'], R['cost2']))


if __name__ == '__main__':
    if '--test' in sys.argv: selftest(); sys.exit()
    L = json.load(open(HERE / 'd212' / 'landmarks.json')); O = L['ST']['t46']
    MAP = json.load(open(HERE.parent / 'nghien_cuu_dinh_vi_moc' / 'goc_nha.json', encoding='utf-8'))
    polys = {n: np.array([enu(*p, *O) for p in pts]) for n, pts in MAP.items() if not n.startswith('_')}
    REL = json.load(open(OUT / 'relative.json')); CMP = json.load(open(HERE / 'd412' / 'compass_inverse.json'))
    from d412_compass import GM, GN, LMK
    RES = {}
    for key, rel in REL.items():
        k0 = rel['ks'][0]; J = [j for j in range(len(rel['seg_x'])) if '%d|%s' % (j, k0) in rel['rel']]
        dk = np.array([rel['rel']['%d|%s' % (j, k0)]['med'] for j in J])
        C = np.array(enu(*L['ST'][STAND[key]], *O)); V = visible_vertices(C, polys)
        prior = float(np.degrees(np.arctan2(*(np.array([CMP[key]['landmarks'][LMK[k0]][c] for c in 'EN']) - C))) % 360)
        R = register(dk, V, prior=prior); Cc, P = locate(key, rel, R['theta'], O, L)
        ev = {LMK[k]: round(float(np.hypot(*(P[k] - GM[k]))), 2) for k in P}
        evn = {LMK[k]: round(float(np.hypot(*(P[k] - GN[k]))), 2) for k in P if k in GN}
        RES[key] = dict(reg=R, P={LMK[k]: np.round(v, 2).tolist() for k, v in P.items()}, err_gmap=ev, err_gnss=evn)
        print('\n%s: θ(T1) %.3f° (la ban %.1f°) | %d/%d canh khop | cost %.2f vs nghiem khac %.2f' % (key, R['theta'], prior, R['inliers'], R['n'], R['cost'], R['cost2']))
        for m in R['match']: print('   canh %d -> %s  du %+.3f°%s' % (J[m['edge']], m['vert'], m['res'], '' if m['inl'] else '  (ngoai lai)'))
        print('   sai so vs gmap', ev, ('| vs GNSS %s' % evn) if evn else '')
    json.dump(RES, open(OUT / 'register.json', 'w', encoding='utf-8'), indent=1, ensure_ascii=False)
