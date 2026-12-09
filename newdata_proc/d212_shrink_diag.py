import numpy as np, json
import d212_landmarks as M
import d212_inverse_study as S
V = {v: M.load(v) for v in ('t3d6', 't4d6', 'd8')}
rows = []
for Z in (0.0, 0.25, 0.5, 0.75, 1.0):
    for d in np.arange(-1.5, 1.51, 0.1):
        sh = {v: S.shape(V[v], d, Z) for v in V}
        c1 = np.sqrt(np.mean([(sh['t3d6'][1][k][0] - sh['t4d6'][1][k][0]) ** 2 for k in sh['t3d6'][1]]))
        pk = list(sh['t3d6'][0]); c2 = np.sqrt(np.mean([np.var([sh[v][0][p][0] for v in V]) for p in pk]))
        gm = S.pairs(S.GM, ['T1', 'T2', 'T3']); sc = np.mean([np.mean([sh[v][0][p][0] for v in V]) / gm[p] for p in pk])
        rows.append((Z, round(d, 2), c1, c2, sc))
rows = np.array(rows)
for Z in (0.0, 0.25, 0.5, 0.75, 1.0):
    r = rows[rows[:, 0] == Z]; i = r[:, 2].argmin(); j = r[:, 3].argmin()
    print('Z %.2f: min c1 (tam xa T3=T4) %.2f m tai δ %+.1f (ti le vs gmap %.3f) | min c2 (cap nhat quan 3 diem dung) %.2f m tai δ %+.1f (ti le %.3f)' % (Z, r[i, 2], r[i, 1], r[i, 4], r[j, 3], r[j, 1], r[j, 4]))
r = rows[(rows[:, 1] == 0.0)]; print('δ=0: ti le cap/gmap theo Z:', {float(z): round(float(s), 3) for z, s in zip(r[:, 0], r[:, 4])})
