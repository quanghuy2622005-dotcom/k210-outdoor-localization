import glob, json
from pathlib import Path
import struct
import numpy as np, pandas as pd
import sys
sys.path.insert(0, str(Path(__file__).resolve().parent.parent.parent / 'newdata_proc'))
from d212_world import stand_shift

HERE = Path(__file__).resolve().parent; NP = HERE.parent.parent / 'newdata_proc'
COLS = ['tag', 'i', 'pre', 'pix_to_ai', 'kpu', 'decode', 'imu', 'assoc_solve', 'total', 'ndet', 'st', 'E', 'N', 'H', 'rms']
res = {}
for nm in ('t4d6', 't3d6', 'd8'):
    fs = [f for f in sorted(glob.glob(str(HERE / 'logs' / ('d212_%s_*.log' % nm)))) if sum(1 for l in open(f, encoding='utf-8') if l.startswith('REPD,')) >= 50]
    if not fs: continue
    b = pd.DataFrame([l.strip().split(',') for l in open(fs[-1], encoding='utf-8') if l.startswith('REPD,')], columns=COLS)
    for c in COLS[1:]:
        if c != 'st': b[c] = pd.to_numeric(b[c], errors='coerce')
    r = pd.read_csv(HERE / 'out_d212' / nm / 'ref_laptop.csv'); m = b.merge(r, on='i', suffixes=('', '_lap'))
    sE, sN = stand_shift(nm); m['E'] -= sE; m['N'] -= sN; m['E_lap'] -= sE; m['N_lap'] -= sN
    ok = m[m.st.isin(['TRACK', 'INIT'])]; okl = m[m.st_lap.isin(['TRACK', 'INIT'])]
    both = m[m.st.isin(['TRACK', 'INIT']) & m.st_lap.isin(['TRACK', 'INIT'])]
    e = np.hypot(ok.E, ok.N); el = np.hypot(okl.E_lap, okl.N_lap); d = np.hypot(both.E - both.E_lap, both.N - both.N_lap)
    rb = (HERE / 'out_d212' / nm / 'replay.bin').read_bytes(); p = 0; ns = {}
    while p < len(rb):
        h = struct.unpack_from('<if6fH', rb, p); p += struct.calcsize('<if6fH') + 28 * h[8]; ns[h[0]] = h[8]
    b['nimu'] = b.i.map(ns); per = (b.imu / b.nimu)[b.nimu > 20]
    trk = b[b.st == 'TRACK']; ini = b[b.st == 'INIT']
    res[nm] = dict(log=Path(fs[-1]).name, frames=len(b), solved=int(len(ok)), status=b.st.value_counts().to_dict(),
                   k210_median=float(np.median(e)), k210_p90=float(np.percentile(e, 90)), k210_H_mean=float(ok.H.mean()),
                   laptop_median=float(np.median(el)), laptop_H_mean=float(okl.H.mean()),
                   board_vs_laptop_pos_median=float(np.median(d)), board_vs_laptop_pos_max=float(d.max()),
                   board_vs_laptop_H_max=float(np.abs(both.H - both.H_lap).max()),
                   same_status=float(np.mean(m.st == m.st_lap)), ndet_mean=float(b.ndet.mean()),
                   ms_track={c: float(trk[c].median()) for c in ('pix_to_ai', 'kpu', 'decode', 'imu', 'assoc_solve', 'total')},
                   ms_init_median=float(ini.total.median()) if len(ini) else None, n_init=int(len(ini)),
                   imu_ms_per_sample=float(per.median()), imu_cpu_share_400Hz=float(per.median() * 400 / 1000))
    print(nm, json.dumps({k: (round(v, 3) if isinstance(v, float) else v) for k, v in res[nm].items()}, ensure_ascii=False))
json.dump(res, open(NP / 'd212' / 'k210_d212.json', 'w', encoding='utf-8'), indent=1, ensure_ascii=False)
