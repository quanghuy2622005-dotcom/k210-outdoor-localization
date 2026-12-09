import sys, json, time
import numpy as np, pandas as pd, cv2
from scipy.optimize import least_squares
from common import SETS, HERE, K, D, world, load_imu, run_filter, up_cam, Rz, level_rot

MAIN = {'data1': ['T1', 'T2', 'T3'], 'data2': ['T1', 'T2', 'T3'], 'data3': ['L', 'M', 'R']}
OFF = {'data1': -0.064, 'data2': -1.284, 'data3': -1.374}


def kmat(s):
    Kn = K.copy(); Kn[0, 0] *= s; Kn[1, 1] *= s
    Kn[0, 2] = 960 + (K[0, 2] - 960) * s; Kn[1, 2] = 540 + (K[1, 2] - 540) * s
    return Kn


def solve_frame(PW, uvn, upc, F, prev, H_fix=None):
    R0 = level_rot(upc)
    def res(p, H):
        Rwc = Rz(p[2]) @ R0; d = (PW - np.array([p[0], p[1], H])) @ Rwc
        return (F * d[:, :2] / d[:, 2:3] - F * uvn).ravel()
    best = None
    H0 = H_fix if H_fix is not None else (prev[3] if prev is not None else 15.0)

    def attempt(s0):
        r = least_squares(lambda p: res(p, H0), s0, method='lm')
        d = (PW - np.array([r.x[0], r.x[1], H0])) @ (Rz(r.x[2]) @ R0)
        return r if np.all(d[:, 2] > 0) else None
    if prev is not None:
        best = attempt(prev[:3])
        if best is not None and np.sqrt(np.mean(best.fun ** 2)) > 30: best = None
    if best is None:
        for y in np.linspace(-np.pi, np.pi, 12, endpoint=False):
            r = attempt(np.array([0, 0, y]))
            if r is not None and (best is None or r.cost < best.cost): best = r
    if H_fix is not None:
        return np.array([*best.x, H_fix]), np.sqrt(np.mean(best.fun ** 2))
    r = least_squares(lambda p: res(p[:3], p[3]), [*best.x, H0], method='lm')
    return r.x, np.sqrt(np.mean(r.fun ** 2))


def p3p_imu(PW, uvn, upc):
    n, rv, tv = cv2.solveP3P(PW.astype(np.float64), uvn.reshape(-1, 1, 2).astype(np.float64), np.eye(3), None, flags=cv2.SOLVEPNP_AP3P)
    best = None
    for rr, tt in zip(rv, tv):
        Rm, _ = cv2.Rodrigues(rr); C = (-Rm.T @ tt).ravel()
        up_pred = Rm @ np.array([0, 0, 1.0])
        ang = np.degrees(np.arccos(np.clip(up_pred @ upc, -1, 1)))
        if best is None or ang < best[0]: best = (ang, C)
    return best[1] if best else None


def prepare(name):
    tr = json.load(open(HERE / name / 'tracks.json')); t = np.load(HERE / name / 'motion.npz')['t']
    ta, acc, gyr = load_imu(name)
    bias = np.median(gyr, axis=0)
    U = run_filter(ta, acc, gyr, bias)
    frames = [i for i in sorted(int(k) for k in tr) if all(tr[str(i)][k][0] == 'OK' for k in MAIN[name])]
    uv = {i: np.array([[tr[str(i)][k][1], tr[str(i)][k][2]] for k in MAIN[name]]) for i in frames}
    up = {i: up_cam(U, ta, t[i] + OFF[name]) for i in frames}
    return frames, uv, up, bias, t


def run_all(name, s, frames, uv, up, H_fix=None):
    PW = world(name); Kn = kmat(s); F = Kn[0, 0]; prev = None; out = []
    for i in frames:
        uvn = cv2.undistortPoints(uv[i].reshape(-1, 1, 2), Kn, D).reshape(-1, 2)
        p, rms = solve_frame(PW, uvn, up[i], F, prev, H_fix); prev = p
        out.append([i, *p, rms])
    return np.array(out)


def main(name):
    t0 = time.time(); frames, uv, up, bias, tv = prepare(name); S = SETS[name]

    s_best = round(json.load(open(HERE / 'zoom_from_data3.json'))['s_best'], 2); spread = np.zeros((0, 4))
    res = {}
    for lab, s, Hf in (('de_xuat', s_best, None), ('khong_hieu_chinh_zoom', 1.0, None), ('IMU_co_dinh_H', s_best, S['H'])):
        o = run_all(name, s, frames, uv, up, Hf)
        e = np.hypot(o[:, 1], o[:, 2])
        res[lab] = dict(s=s, n=len(o), median=float(np.median(e)), rmse=float(np.sqrt(np.mean(e ** 2))), p90=float(np.percentile(e, 90)),
                        mean_pos_err=float(np.hypot(o[:, 1].mean(), o[:, 2].mean())), spread=float(np.sqrt(np.var(o[:, 1]) + np.var(o[:, 2]))),
                        H_mean=float(o[:, 4].mean()), H_std=float(o[:, 4].std()), reproj_px=float(np.median(o[:, 5])))
        if lab == 'de_xuat':
            pd.DataFrame(o, columns=['i', 'E', 'N', 'yaw', 'H', 'rms_px']).assign(t=[tv[int(i)] for i in o[:, 0]],
                pitch=[float(np.degrees(np.arcsin(-up[int(i)][2]))) for i in o[:, 0]]).to_csv(HERE / name / 'per_frame.csv', index=False)

    PW = world(name); Kn = kmat(s_best); Cs = []
    for i in frames:
        uvn = cv2.undistortPoints(uv[i].reshape(-1, 1, 2), Kn, D).reshape(-1, 2)
        C = p3p_imu(PW, uvn, up[i])
        if C is not None: Cs.append(C)
    Cs = np.array(Cs); e = np.hypot(Cs[:, 0], Cs[:, 1])
    res['P3P_IMU_chon_nghiem'] = dict(s=s_best, n=len(Cs), median=float(np.median(e)), rmse=float(np.sqrt(np.mean(e ** 2))), p90=float(np.percentile(e, 90)),
                                      H_mean=float(Cs[:, 2].mean()), H_std=float(Cs[:, 2].std()))
    out = dict(name=name, frames_total=len(tv), frames_3_moc=len(frames), H_true=S['H'], H_note=S['H_note'], OFF=OFF[name],
               gyro_bias=bias.tolist(), s_best=s_best, fx_best=float(K[0, 0] * s_best),
               s_grid=spread.round(4).tolist(), results=res, seconds=round(time.time() - t0, 1))
    json.dump(out, open(HERE / name / 'results.json', 'w'), indent=1)
    print(name, 's_best', s_best, 'fx', round(K[0, 0] * s_best), json.dumps({k: {q: round(v, 2) for q, v in r.items()} for k, r in res.items()}, ensure_ascii=False))


if __name__ == '__main__':
    for n in (sys.argv[1:] or ['data1', 'data2', 'data3']): main(n)
