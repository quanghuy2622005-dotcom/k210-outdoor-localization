import json, time
import numpy as np, pandas as pd, cv2, importlib.util
from scipy.optimize import brentq
import common as C

spec = importlib.util.spec_from_file_location('s3', C.HERE / '03_solve.py'); s3 = importlib.util.module_from_spec(spec); spec.loader.exec_module(s3)
S_ZOOM = round(json.load(open(C.HERE / 'zoom_from_data3.json'))['s_best'], 2)


def rotx(v, deg):
    t = np.radians(deg); c, s = np.cos(t), np.sin(t); return np.array([v[0], v[1] * c - v[2] * s, v[1] * s + v[2] * c])


def solve(PW, s, frames, uv, up, delta=0.0, H_fix=None, sub=1):
    Kn = s3.kmat(s); F = Kn[0, 0]; prev = None; out = []
    for i in frames[::sub]:
        uvn = cv2.undistortPoints(uv[i].reshape(-1, 1, 2), Kn, C.D).reshape(-1, 2)
        p, r = s3.solve_frame(PW, uvn, rotx(up[i], delta), F, prev, H_fix); prev = p; out.append([i, *p, r])
    return np.array(out)


def p3p(PW, s, frames, uv, up):
    Kn = s3.kmat(s); out = []
    for i in frames:
        uvn = cv2.undistortPoints(uv[i].reshape(-1, 1, 2), Kn, C.D).reshape(-1, 2)
        c = s3.p3p_imu(PW, uvn, up[i])
        if c is not None: out.append([i, c[0], c[1], np.nan, c[2], np.nan])
    return np.array(out)


def stats(o, H_true):
    e = np.hypot(o[:, 1], o[:, 2]); H = o[:, 4]
    return dict(n=len(o), median=float(np.median(e)), rmse=float(np.sqrt(np.mean(e ** 2))), p90=float(np.percentile(e, 90)),
                bias=float(np.hypot(o[:, 1].mean(), o[:, 2].mean())), spread=float(np.sqrt(o[:, 1].var() + o[:, 2].var())),
                H_mean=float(H.mean()), H_std=float(H.std()), dH=float(H.mean() - H_true) if H_true else None)


tr = json.load(open(C.ROOT / 'cam_imu/tracks.json')); vt = np.load(C.ROOT / 'cam_imu/video_motion.npz')['t']
a = pd.read_csv(C.ROOT / 'cam_imu/Accelerometer.csv').values; g = pd.read_csv(C.ROOT / 'cam_imu/Gyroscope.csv').values
n = min(len(a), len(g)); a, g = a[:n], g[:n]; ta = a[:, 0]
U = C.run_filter(ta, a[:, 1:], g[:, 1:], g[(ta > 0.3) & (ta < 3.5), 1:].mean(0))
fo = [int(k) for k in sorted(tr, key=int) if all(tr[k][q] is not None for q in 'LMR')]
SETS = {'cu': dict(PW=np.array([[*C.enu(*t, *C.OLD_STAND), C.Z_PT] for t in C.OLD_TREES]), s=1.0, frames=fo,
                   uv={i: np.array([[tr[str(i)][q][0], tr[str(i)][q][1]] for q in 'LMR']) for i in fo},
                   up={i: C.up_cam(U, ta, vt[i] + 1.87) for i in fo}, H=13.0, desc='Bộ cũ: 3 cây cũ, H 13 m, fx 1416')}
for nm in ('data1', 'data2', 'data3'):
    f, u, up, b, tv = s3.prepare(nm)
    SETS[nm] = dict(PW=C.world(nm), s=S_ZOOM, frames=f, uv=u, up=up, H=C.SETS[nm]['H'], desc=C.SETS[nm]['H_note'])


d2 = SETS['data2']
fH = lambda d: solve(d2['PW'], d2['s'], d2['frames'], d2['uv'], d2['up'], d, sub=4)[:, 4].mean() - 13.0
DELTA = round(brentq(fH, -3.0, 1.0, xtol=0.02), 2)
print('lech pitch camera-IMU hieu chuan tren data2:', DELTA, 'do', flush=True)

res = {}
for nm, S in SETS.items():
    t0 = time.time(); r = {}
    o = solve(S['PW'], S['s'], S['frames'], S['uv'], S['up'], DELTA); r['de_xuat'] = stats(o, S['H'])
    pd.DataFrame(o, columns=['i', 'E', 'N', 'yaw', 'H', 'rms_px']).to_csv(C.HERE / ('final_%s.csv' % nm), index=False)
    r['chua_hieu_chinh_lech_truc'] = stats(solve(S['PW'], S['s'], S['frames'], S['uv'], S['up'], 0.0, sub=2), S['H'])
    if S['s'] != 1.0: r['chua_hieu_chinh_zoom'] = stats(solve(S['PW'], 1.0, S['frames'], S['uv'], S['up'], DELTA, sub=2), S['H'])
    r['IMU_co_dinh_H'] = stats(solve(S['PW'], S['s'], S['frames'], S['uv'], S['up'], DELTA, H_fix=S['H'], sub=2), S['H'])
    r['P3P_IMU_chon_nghiem'] = stats(p3p(S['PW'], S['s'], S['frames'], S['uv'], S['up']), S['H'])
    pitch = [float(np.degrees(np.arcsin(-S['up'][i][2]))) for i in S['frames']]
    res[nm] = dict(desc=S['desc'], H_true=S['H'], s=S['s'], frames=len(S['frames']), pitch_min=min(pitch), pitch_max=max(pitch), results=r)
    print(nm, '(%.0fs)' % (time.time() - t0), {k: (round(v['median'], 2), round(v['rmse'], 2), round(v['H_mean'], 2), round(v['H_std'], 2)) for k, v in r.items()}, flush=True)
json.dump(dict(S_ZOOM=S_ZOOM, DELTA=DELTA, sets=res), open(C.HERE / 'final_results.json', 'w', encoding='utf-8'), indent=1, ensure_ascii=False)
