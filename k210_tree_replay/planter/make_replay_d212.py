import argparse, json, struct, sys
from pathlib import Path
import numpy as np, pandas as pd, cv2

HERE = Path(__file__).resolve().parent; TR = HERE.parent; NP = TR.parent / 'newdata_proc'
sys.path.insert(0, str(NP)); sys.argv_saved = sys.argv; ap = argparse.ArgumentParser(); ap.add_argument('names', nargs='+'); ap.add_argument('--n', type=int, default=60)
A = ap.parse_args(); sys.argv = [sys.argv[0], '3', '30']
import d212_yolo_eval as Y
from common import run_filter
S = Y.S; OUTR = HERE / 'out_d212'
ns = {}
for f in ('tree_solver_mp.py', 'kpu_yolo_cpu_fast.py', 'assoc_mp.py'):
    exec((TR / f).read_text(encoding='utf-8'), ns)
exec((HERE / 'board_detect_d212.py').read_text(encoding='utf-8').split(chr(10) + '# ---- BOARD ----' + chr(10))[0], ns)


def build(nm, n):
    o = OUTR / nm; o.mkdir(parents=True, exist_ok=True)
    off = Y.cal[nm]['OFF']; S.KD = (Y.K, Y.Dd)
    fr, uv, up, t = S.load(nm, Y.F, off, Y.Rx(Y.DELTA))
    sel = sorted(set(fr[int(j)] for j in np.linspace(0, len(fr) - 1, n)))
    acc = pd.read_csv(S.OUT / nm / 'Accelerometer.csv').values; gyr = pd.read_csv(S.OUT / nm / 'Gyroscope.csv').values
    ta = acc[:, 0]; g = np.column_stack([np.interp(ta, gyr[:, 0], gyr[:, c]) for c in (1, 2, 3)]); bias = np.median(g, axis=0)
    U = run_filter(ta, acc[:, 1:], g, bias)
    j0 = int(np.searchsorted(ta, t[sel[0]] + off)) - 1
    main = S.MAIN[nm]; PW = np.array([S.world(nm)[k] for k in main])
    K = Y.K; X = Y.Rx(Y.DELTA)
    consts = dict(PW=PW.tolist(), K=[K[0, 0], K[0, 2], K[1, 1], K[1, 2]], D=[float(v) for v in Y.Dd.ravel()[:5]], F0=float(K[0, 0]),
                  bias=bias.tolist(), u0=U[j0].tolist(), H0=13.0, X=X.tolist(), PRIOR=30.0, LAND_K=float(Y.LAND_K),
                  frames=sel, n=len(sel), H_true=S.H_TRUE[nm], OFF=off, landmarks=main,
                  note='Data2_12 %s: moc Google Maps, K/D ban co, delta %.2f do, IMU phyphox tho.' % (nm, Y.DELTA))
    J = json.load(open(S.OUT / nm / 'homog.json'))['tracks']
    buf = bytearray(); j = j0; nimu = 0
    for i in sel:
        samples = []
        while j < len(ta) and ta[j] <= t[i] + off:
            samples.append((ta[j], *acc[j, 1:], *g[j])); j += 1
        buf += struct.pack('<if6fH', i, float(t[i]), *[float(c) for k in main for c in J[str(i)][k][:2]], len(samples))
        for s_ in samples: buf += struct.pack('<7f', *s_)
        nimu += len(samples)
    (o / 'replay.bin').write_bytes(bytes(buf)); json.dump(consts, open(o / 'consts.json', 'w'), indent=1)

    want = set(sel); cap = cv2.VideoCapture(str(Y.DATA / Y.VIDS[nm][0])); k = 0; raw = {}
    while k <= sel[-1]:
        ok, f = cap.read()
        if not ok: break
        if k in want:
            s_ = cv2.resize(f, (320, 240), interpolation=cv2.INTER_AREA)
            x = cv2.resize(cv2.cvtColor(s_, cv2.COLOR_BGR2RGB), (224, 224), interpolation=cv2.INTER_LINEAR).astype(np.float32) / 255
            Y.net.setInput(x.transpose(2, 0, 1)[None]); raw[k] = Y.dec.decode(Y.net.forward().ravel().tolist())
        k += 1
    ns['LAND_K'] = consts['LAND_K']
    filt = ns['TreeImuFilter'](consts['u0'], consts['bias'])
    asc = ns['AssocPrior'](consts['PW'], consts['K'], consts['D'], consts['F0'], 90.0, consts['PRIOR'])
    rd = bytes(buf); p = 0; rows = []; HS = struct.calcsize('<if6fH')
    for i in sel:
        h = struct.unpack_from('<if6fH', rd, p); p += HS
        for _ in range(h[8]):
            filt.step(*struct.unpack_from('<7f', rd, p)); p += 28
        st, E, N, H, rms, nd = asc.step(raw[i], ns['apply_X'](consts['X'], filt.up_cam()))
        rows.append(dict(i=i, st=st, E=E, N=N, H=H, rms=rms, ndet=nd))
    df = pd.DataFrame(rows); df.to_csv(o / 'ref_laptop.csv', index=False)
    ok = df[df.st.isin(['TRACK', 'INIT'])]; e = np.hypot(ok.E.astype(float), ok.N.astype(float))
    print('%s: %d khung (%d..%d), %d mau IMU, replay %.0f KB | laptop thuan Python: giai %d/%d, sai so trung vi %.2f m, H %.2f'
          % (nm, len(sel), sel[0], sel[-1], nimu, len(rd) / 1024, len(ok), len(df), np.median(e) if len(e) else np.nan, ok.H.astype(float).mean()), flush=True)


for nm in A.names: build(nm, A.n)
