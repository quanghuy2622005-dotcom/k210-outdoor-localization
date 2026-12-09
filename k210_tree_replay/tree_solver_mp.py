import math


def tree_undistort(u, v, K, D, iters=5):
    fx, cx, fy, cy = K
    k1, k2, p1, p2, k3 = D
    x = x0 = (u - cx) / fx
    y = y0 = (v - cy) / fy
    for _ in range(iters):
        r2 = x * x + y * y
        icd = 1.0 / (1.0 + ((k3 * r2 + k2) * r2 + k1) * r2)
        dx = 2 * p1 * x * y + p2 * (r2 + 2 * x * x)
        dy = p1 * (r2 + 2 * y * y) + 2 * p2 * x * y
        x = (x0 - dx) * icd
        y = (y0 - dy) * icd
    return x, y


class TreeImuFilter:

    def __init__(self, u0, bias, alpha=0.004):
        self.u = list(u0)
        self.b = bias
        self.a = alpha
        self.t = None

    def step(self, t, ax, ay, az, gx, gy, gz):
        u = self.u
        if self.t is not None:
            dt = t - self.t
            wx, wy, wz = gx - self.b[0], gy - self.b[1], gz - self.b[2]

            cx_ = wy * u[2] - wz * u[1]
            cy_ = wz * u[0] - wx * u[2]
            cz_ = wx * u[1] - wy * u[0]
            u = [u[0] - dt * cx_, u[1] - dt * cy_, u[2] - dt * cz_]
            nm = math.sqrt(ax * ax + ay * ay + az * az)
            k = self.a if abs(nm - 9.81) < 0.6 else 0.0
            u = [(1 - k) * u[0] + k * ax / nm, (1 - k) * u[1] + k * ay / nm, (1 - k) * u[2] + k * az / nm]
            n = math.sqrt(u[0] * u[0] + u[1] * u[1] + u[2] * u[2])
            u = [u[0] / n, u[1] / n, u[2] / n]
        self.u = u
        self.t = t

    def up_cam(self):
        u = self.u
        return [-u[1], -u[0], -u[2]]


def _level_rot(z):
    f = [-z[0] * z[2], -z[1] * z[2], 1.0 - z[2] * z[2]]
    n = math.sqrt(f[0] * f[0] + f[1] * f[1] + f[2] * f[2])
    f = [f[0] / n, f[1] / n, f[2] / n]
    l = [z[1] * f[2] - z[2] * f[1], z[2] * f[0] - z[0] * f[2], z[0] * f[1] - z[1] * f[0]]
    return [f, l, list(z)]


def _rot(R0, yaw):
    c, s = math.cos(yaw), math.sin(yaw)
    return [[c * R0[0][j] - s * R0[1][j] for j in range(3)],
            [s * R0[0][j] + c * R0[1][j] for j in range(3)],
            [R0[2][j] for j in range(3)]]


def _resid(p, R0, uvn, PW, F0):
    x, y, yaw, H = p
    R = _rot(R0, yaw)
    out = []
    ok = True
    for i in range(3):
        q = (PW[i][0] - x, PW[i][1] - y, PW[i][2] - H)
        d0 = q[0] * R[0][0] + q[1] * R[1][0] + q[2] * R[2][0]
        d1 = q[0] * R[0][1] + q[1] * R[1][1] + q[2] * R[2][1]
        d2 = q[0] * R[0][2] + q[1] * R[1][2] + q[2] * R[2][2]
        if d2 <= 0:
            ok = False
            d2 = 1e-3
        out.append(F0 * (d0 / d2 - uvn[i][0]))
        out.append(F0 * (d1 / d2 - uvn[i][1]))
    return out, ok


def _solve_lin(A, b):
    n = len(b)
    M = [A[i][:] + [b[i]] for i in range(n)]
    for c in range(n):
        piv = max(range(c, n), key=lambda r: abs(M[r][c]))
        if abs(M[piv][c]) < 1e-12:
            return None
        M[c], M[piv] = M[piv], M[c]
        for r in range(c + 1, n):
            f = M[r][c] / M[c][c]
            for k in range(c, n + 1):
                M[r][k] -= f * M[c][k]
    x = [0.0] * n
    for r in range(n - 1, -1, -1):
        s = M[r][n] - sum(M[r][k] * x[k] for k in range(r + 1, n))
        x[r] = s / M[r][r]
    return x


STEPS = (0.01, 0.01, 1e-4, 0.01)


def lm(p, R0, uvn, PW, F0, free, iters=30):
    p = list(p)
    r, _ = _resid(p, R0, uvn, PW, F0)
    cost = sum(e * e for e in r)
    lam = 1e-3
    for _ in range(iters):
        J = []
        for j in free:
            q = list(p)
            q[j] += STEPS[j]
            rq, _ = _resid(q, R0, uvn, PW, F0)
            J.append([(rq[k] - r[k]) / STEPS[j] for k in range(6)])
        m = len(free)
        A = [[sum(J[a][k] * J[b][k] for k in range(6)) for b in range(m)] for a in range(m)]
        g = [-sum(J[a][k] * r[k] for k in range(6)) for a in range(m)]
        improved = False
        for _t in range(8):
            Al = [[A[a][b] + (lam * A[a][a] if a == b else 0.0) for b in range(m)] for a in range(m)]
            dp = _solve_lin(Al, g)
            if dp is None:
                lam *= 10
                continue
            q = list(p)
            for a in range(m):
                q[free[a]] += dp[a]
            rq, _ = _resid(q, R0, uvn, PW, F0)
            cq = sum(e * e for e in rq)
            if cq < cost:
                p, r, cost = q, rq, cq
                lam = max(lam / 10, 1e-7)
                improved = True
                break
            lam *= 10
        if not improved or max(abs(d) for d in dp) < 1e-5:
            break
    _, ok = _resid(p, R0, uvn, PW, F0)
    return p, cost, ok


def _rj(p, a, b, z, uvn, PW, F0, jac):
    x, y, yaw, H = p
    c = math.cos(yaw); s = math.sin(yaw)
    a0, a1, a2 = a; b0, b1, b2 = b; z0, z1, z2 = z

    gx0 = s * b0 - c * a0; gx1 = s * b1 - c * a1; gx2 = s * b2 - c * a2
    gy0 = -s * a0 - c * b0; gy1 = -s * a1 - c * b1; gy2 = -s * a2 - c * b2
    r = []; J = []; ok = True
    for i in range(3):
        P = PW[i]
        q0 = P[0] - x; q1 = P[1] - y; q2 = P[2] - H
        al = c * q0 + s * q1; be = c * q1 - s * q0
        d0 = al * a0 + be * b0 + q2 * z0
        d1 = al * a1 + be * b1 + q2 * z1
        d2 = al * a2 + be * b2 + q2 * z2
        if d2 <= 0:
            ok = False; d2 = 1e-3
        iv = 1.0 / d2
        u = d0 * iv; v = d1 * iv
        un = uvn[i]
        r.append(F0 * (u - un[0])); r.append(F0 * (v - un[1]))
        if jac:
            k = F0 * iv
            gw0 = be * a0 - al * b0; gw1 = be * a1 - al * b1; gw2 = be * a2 - al * b2
            J.append((k * (gx0 - u * gx2), k * (gy0 - u * gy2), k * (gw0 - u * gw2), k * (-z0 + u * z2)))
            J.append((k * (gx1 - v * gx2), k * (gy1 - v * gy2), k * (gw1 - v * gw2), k * (-z1 + v * z2)))
    return r, J, ok


def lm_fast(p, R0, uvn, PW, F0, free, iters=15, tol=1e-4):
    a, b, z = R0
    p = list(p)
    r, J, ok = _rj(p, a, b, z, uvn, PW, F0, True)
    cost = 0.0
    for e in r: cost += e * e
    lam = 1e-4
    m = len(free)
    for _ in range(iters):
        A = [[0.0] * m for _a in range(m)]; g = [0.0] * m
        for k in range(6):
            Jk = J[k]; rk = r[k]
            for ia in range(m):
                ja = Jk[free[ia]]
                g[ia] -= ja * rk
                Ai = A[ia]
                for ib in range(ia, m):
                    Ai[ib] += ja * Jk[free[ib]]
        for ia in range(m):
            for ib in range(ia):
                A[ia][ib] = A[ib][ia]
        done = False
        for _t in range(6):
            Al = [row[:] for row in A]
            for ia in range(m): Al[ia][ia] *= (1.0 + lam)
            dp = _solve_lin(Al, g)
            if dp is None:
                lam *= 10; continue
            q = list(p)
            for ia in range(m): q[free[ia]] += dp[ia]
            rq, _j, okq = _rj(q, a, b, z, uvn, PW, F0, False)
            cq = 0.0
            for e in rq: cq += e * e
            if cq <= cost:
                p = q; cost = cq; lam = max(lam * 0.1, 1e-7)
                step = 0.0
                for d in dp:
                    if abs(d) > step: step = abs(d)
                done = step < tol
                r, J, ok = _rj(p, a, b, z, uvn, PW, F0, True)
                break
            lam *= 10
        else:
            break
        if done:
            break
    return p, cost, ok


def solve_tree_frame(pix, up_c, PW, K, D, F0, H0=13.0, prev=None):
    uvn = [tree_undistort(u, v, K, D) for (u, v) in pix]
    R0 = _level_rot(up_c)
    if prev is None:
        best = None
        for k in range(12):
            y0 = -math.pi + k * 2 * math.pi / 12
            p, c, ok = lm_fast([0.0, 0.0, y0, H0], R0, uvn, PW, F0, (0, 1, 2))
            if ok and (best is None or c < best[1]):
                best = (p, c)
        start = best[0]
    else:
        start = prev
    p, c, ok = lm_fast(start, R0, uvn, PW, F0, (0, 1, 2, 3))
    return p[0], p[1], p[3], p[2], math.sqrt(c / 6), p
