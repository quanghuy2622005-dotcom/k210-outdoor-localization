import math

LAND_K = 0.38
SX, SY = 1920.0 / 224.0, 1080.0 / 224.0


def det_points(dets):
    pts = []
    for d in dets:
        cx = 0.5 * (d[2] + d[4]); cy = 0.5 * (d[3] + d[5]); h = d[5] - d[3]
        pts.append((cx * SX, (cy - LAND_K * h) * SY, d[1]))
    pts.sort(key=lambda p: p[0])
    return pts


def project(pose, up_c, PW, K, D, F0):
    x, y, yaw, H = pose
    R = _rot(_level_rot(up_c), yaw)
    fx, cx, fy, cy = K
    out = []
    for P in PW:
        q = (P[0] - x, P[1] - y, P[2] - H)
        d = [q[0] * R[0][j] + q[1] * R[1][j] + q[2] * R[2][j] for j in range(3)]
        if d[2] <= 0:
            return None
        out.append((fx * d[0] / d[2] + cx, fy * d[1] / d[2] + cy))
    return out


class Associator:
    def __init__(self, PW, K, D, F0, gate_px=60.0, h_range=(3.0, 60.0), rms_max=25.0):
        self.PW = PW; self.K = K; self.D = D; self.F0 = F0
        self.gate = gate_px; self.hr = h_range; self.rms_max = rms_max
        self.pose = None
        self.mode = 'INIT'

    def _search(self, pts, up_c):
        best = None; n = len(pts)
        for i in range(n):
            for j in range(i + 1, n):
                for k in range(j + 1, n):
                    trip = [(pts[i][0], pts[i][1]), (pts[j][0], pts[j][1]), (pts[k][0], pts[k][1])]
                    E, N, H, yaw, rms, p = solve_tree_frame(trip, up_c, self.PW, self.K, self.D, self.F0, 13.0, None)
                    if self.hr[0] < H < self.hr[1] and (best is None or rms < best[0]):
                        best = (rms, trip, (E, N, H, yaw, rms, p))
        return best

    def step(self, dets, up_c):
        pts = det_points(dets)
        if len(pts) < 3:
            self.pose = None; self.mode = 'INIT'
            return ('FEW', None, None, None, None, len(pts))
        if self.pose is not None:
            pr = project(self.pose, up_c, self.PW, self.K, self.D, self.F0)
            trip = []; used = []
            if pr is not None:
                for (pu, pv) in pr:
                    bi = -1; bd = self.gate
                    for m in range(len(pts)):
                        if m in used: continue
                        dd = math.sqrt((pts[m][0] - pu) ** 2 + (pts[m][1] - pv) ** 2)
                        if dd < bd: bd = dd; bi = m
                    if bi < 0: break
                    used.append(bi); trip.append((pts[bi][0], pts[bi][1]))
            if len(trip) == 3:
                E, N, H, yaw, rms, p = solve_tree_frame(trip, up_c, self.PW, self.K, self.D, self.F0, 13.0, self.pose)
                if rms < self.rms_max and self.hr[0] < H < self.hr[1]:
                    self.pose = p
                    return ('TRACK', E, N, H, rms, len(pts))
        best = self._search(pts, up_c)
        if best is None or best[0] > self.rms_max:
            self.pose = None
            return ('LOST', None, None, None, None, len(pts))
        E, N, H, yaw, rms, p = best[2]
        self.pose = p
        return ('INIT', E, N, H, rms, len(pts))
