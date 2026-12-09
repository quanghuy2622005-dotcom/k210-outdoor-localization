def apply_X(X, u):
    v = [X[r][0] * u[0] + X[r][1] * u[1] + X[r][2] * u[2] for r in range(3)]
    n = math.sqrt(v[0] * v[0] + v[1] * v[1] + v[2] * v[2])
    return [v[0] / n, v[1] / n, v[2] / n]


class AssocPrior(Associator):
    def __init__(self, PW, K, D, F0, gate_px, prior_m):
        Associator.__init__(self, PW, K, D, F0, gate_px)
        self.prior2 = prior_m * prior_m

    def _search(self, pts, up_c):
        best = None; n = len(pts)
        for i in range(n):
            for j in range(i + 1, n):
                for k in range(j + 1, n):
                    trip = [(pts[i][0], pts[i][1]), (pts[j][0], pts[j][1]), (pts[k][0], pts[k][1])]
                    E, N, H, yaw, rms, p = solve_tree_frame(trip, up_c, self.PW, self.K, self.D, self.F0, 13.0, None)
                    if self.hr[0] < H < self.hr[1] and E * E + N * N < self.prior2 and (best is None or rms < best[0]):
                        best = (rms, trip, (E, N, H, yaw, rms, p))
        return best


import image, time, sys, os
import KPU as kpu
class MemR:
    def __init__(self, n):
        self.n = n; self.p = 0

    def read(self, k):
        r = IB[self.p:self.p + k]; self.p += k
        return r


def feed(off, b):
    IB[off:off + len(b)] = b


def use_fed(n):
    global fdat
    fdat = MemR(n)
try:
    import ustruct as struct
except ImportError:
    import struct


def setup(model_path, data_path, consts, anchors, threshold, gate):
    global task, decoder, filt, asc, fdat, C, HDR, LAND_K
    C = consts
    LAND_K = C['LAND_K']
    task = kpu.load(model_path)
    kpu.set_outputs(task, 0, 14, 14, 24)
    decoder = YoloDecoder(anchors, threshold, 0.3, 32)
    filt = TreeImuFilter(C['u0'], C['bias'])
    asc = AssocPrior(C['PW'], C['K'], C['D'], C['F0'], gate, C['PRIOR'])
    fdat = open(data_path, 'rb') if data_path else None
    HDR = struct.calcsize('<if6fH')
    gc.collect()
    print('SETUP_OK,%d' % gc.mem_free())


def _advance(frame):
    while True:
        h = struct.unpack('<if6fH', fdat.read(HDR))
        for s in range(h[8]):
            v = struct.unpack('<7f', fdat.read(28))
            filt.step(v[0], v[1], v[2], v[3], v[4], v[5], v[6])
        if h[0] >= frame:
            return h


def process(frame):
    tl = time.ticks_us()
    t0 = time.ticks_us()
    net.pix_to_ai()
    t1 = time.ticks_us()
    fmap = kpu.forward(task, net)
    t2 = time.ticks_us()
    dets = decoder.decode(fmap)
    fmap = None
    t3 = time.ticks_us()
    h = _advance(frame)
    upc = apply_X(C['X'], filt.up_cam())
    t4 = time.ticks_us()
    st, E, N, H, rms, nd = asc.step(dets, upc)
    t5 = time.ticks_us()
    d = time.ticks_diff
    pts = det_points(dets)
    print('DET,%d,%s' % (h[0], ';'.join('%.1f:%.1f:%.2f' % p for p in pts)))
    print('REPD,%d,%.1f,%.1f,%.1f,%.1f,%.1f,%.1f,%.1f,%d,%s,%s,%s,%s,%s' % (
        h[0], d(t0, tl) / 1000, d(t1, t0) / 1000, d(t2, t1) / 1000, d(t3, t2) / 1000, d(t4, t3) / 1000, d(t5, t4) / 1000, d(t5, t0) / 1000,
        nd, st, 'nan' if E is None else '%.3f' % E, 'nan' if N is None else '%.3f' % N,
        'nan' if H is None else '%.3f' % H, 'nan' if rms is None else '%.2f' % rms))
    gc.collect()


def teardown():
    global task, fdat
    task = globals().get('task')
    try:
        if fdat: fdat.close()
    except Exception:
        pass
    if task is not None:
        kpu.deinit(task)
    task = fdat = None
    gc.collect()
    print('TEARDOWN_OK,%d' % gc.mem_free())
