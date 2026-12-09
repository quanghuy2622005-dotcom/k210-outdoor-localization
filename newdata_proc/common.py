import json, glob
from pathlib import Path
import numpy as np, pandas as pd, cv2

HERE = Path(__file__).resolve().parent
ROOT = HERE.parent
CAL = json.load(open(ROOT / 'cam_imu' / 'calib.json'))
K = np.array(CAL['K']); D = np.array(CAL['D']); F0 = K[0, 0]

NEW_TREES = [(21.004427565689287, 105.84341888491521), (21.00426595125824, 105.84367704752742), (21.004056685080652, 105.84366231372304)]
OLD_TREES = [(21.003925306833494, 105.84307643985021), (21.0042831310856, 105.84309679282168), (21.004420850247925, 105.84315714252276)]
OLD_STAND = (21.00389242763747, 105.84375799409736)
SETS = {
    'data1': dict(video=next(iter(glob.glob(str(ROOT / 'New data/data1/*.mp4'))), None), stand=(21.003985851613272, 105.84299823500594), trees=NEW_TREES, H=17.0, H_note='16–18 m (ước lượng)'),
    'data2': dict(video=next(iter(glob.glob(str(ROOT / 'New data/data2/*.mp4'))), None), stand=(21.00422618482314, 105.84298394097563), trees=NEW_TREES, H=13.0, H_note='13 m (thả dây)'),
    'data3': dict(video=next(iter(glob.glob(str(ROOT / 'New data/data3/*.mp4'))), None), stand=OLD_STAND, trees=OLD_TREES, H=16.85, H_note='16.85 m'),
}
VIDEO_CU = str(ROOT / '3moc.mp4')
Z_PT = 0.5
a_, e2_ = 6378137.0, 6.69437999014e-3


def enu(lat, lon, lat0, lon0):
    phi = np.radians(lat0)
    M = a_ * (1 - e2_) / (1 - e2_ * np.sin(phi) ** 2) ** 1.5; N = a_ / np.sqrt(1 - e2_ * np.sin(phi) ** 2)
    return np.array([np.radians(lon - lon0) * N * np.cos(phi), np.radians(lat - lat0) * M])


def world(name):
    s = SETS[name]; return np.array([[*enu(*t, *s['stand']), Z_PT] for t in s['trees']])


def load_imu(name):
    d = HERE / name
    acc = pd.read_csv(d / 'Accelerometer.csv').values; gyr = pd.read_csv(d / 'Gyroscope.csv').values
    ta = acc[:, 0]
    g = np.column_stack([np.interp(ta, gyr[:, 0], gyr[:, c]) for c in (1, 2, 3)])
    return ta, acc[:, 1:], g


def run_filter(ta, acc, gyr, bias, alpha=0.004):
    n = len(ta); u = acc[0] / np.linalg.norm(acc[0]); U = np.zeros((n, 3))
    for i in range(n):
        if i:
            dt = ta[i] - ta[i - 1]; w = gyr[i] - bias
            u = u - dt * np.cross(w, u)
            nm = np.linalg.norm(acc[i]); k = alpha if abs(nm - 9.81) < 0.6 else 0.0
            u = (1 - k) * u + k * acc[i] / nm; u /= np.linalg.norm(u)
        U[i] = u
    return U


def up_cam(U, ta, t):
    u = np.array([np.interp(t, ta, U[:, c]) for c in range(3)])
    u = np.array([-u[1], -u[0], -u[2]])
    return u / np.linalg.norm(u)


def Rz(y):
    c, s = np.cos(y), np.sin(y); return np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]])


def level_rot(z):
    fwd = np.array([0, 0, 1.0]) - z * z[2]; fwd /= np.linalg.norm(fwd)
    return np.vstack([fwd, np.cross(z, fwd), z])
