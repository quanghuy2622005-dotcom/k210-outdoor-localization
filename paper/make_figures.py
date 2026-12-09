import sys, json, glob
from pathlib import Path
import numpy as np, cv2
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.patches import FancyBboxPatch

HERE = Path(__file__).resolve().parent; ROOT = HERE.parent; NP = ROOT / 'newdata_proc'; FIG = HERE / 'figures'; FIG.mkdir(exist_ok=True)
sys.path.insert(0, str(NP))
D = NP / 'd212'

C1, C2, C3, C4, C5 = '#257de0', '#f47230', '#00b894', '#f2a600', '#ee7fac'
INK, INK2, GRID = '#1a1a1a', '#5c5c5c', '#e6e6e6'
W1 = 3.35
plt.rcParams.update({'font.family': 'Times New Roman', 'mathtext.fontset': 'stix', 'font.size': 7.5, 'axes.edgecolor': INK2, 'axes.labelcolor': INK, 'xtick.color': INK2,
                     'ytick.color': INK2, 'axes.spines.top': False, 'axes.spines.right': False, 'axes.grid': True, 'grid.color': GRID,
                     'grid.linewidth': 0.6, 'axes.axisbelow': True, 'legend.frameon': False, 'savefig.dpi': 300,
                     'axes.formatter.use_locale': False})
DAY = ['c2', 't3d6', 't4d6', 't4d6xd', 'd8', 'd8xd']

NAME = {'c2': 'C2T2-Đ', 't3d6': 'D6T3-C', 't4d6': 'D6T4-C', 't4d6xd': 'D6T4-B', 'd8': 'D8T4-C', 'd8xd': 'D8T4-B'}
LMK = {'T1': 'C1', 'T2': 'C2', 'T3': 'C3', 'cay1': 'B1', 'cay2': 'B2', 'cay3': 'B3', 'X': 'X'}
FIN = json.load(open(D / 'final_d212_banco.json', encoding='utf-8'))
MC = json.load(open(D / 'montecarlo_d212.json', encoding='utf-8'))
vn = lambda v, n=2: ('%.*f' % (n, v)).replace('.', ',')


def comma_axis(ax, axis='y', n=0):
    from matplotlib.ticker import FuncFormatter
    f = FuncFormatter(lambda v, _: vn(v, n))
    (ax.yaxis if axis == 'y' else ax.xaxis).set_major_formatter(f)


def k210_logs():
    out = {}
    for nm in ('t3d6', 't4d6', 'd8'):
        fs = sorted(glob.glob(str(ROOT / ('k210_tree_replay/planter/logs/d212_%s_*.log' % nm))))
        for f in reversed(fs):
            rows = [l.strip().split(',') for l in open(f, encoding='utf-8') if l.startswith('REPD,')]
            if len(rows) >= 50: out[nm] = rows; break
    return out


def save(fig, name):
    fig.savefig(FIG / name, bbox_inches='tight', facecolor='white', pad_inches=0.02); plt.close(fig); print('ok', name)


def fig1():

    Hh = 9.9; fig, ax = plt.subplots(figsize=(W1, W1 * Hh / 10)); ax.set_axis_off(); ax.set_xlim(0, 10); ax.set_ylim(0, Hh); ax.set_aspect('equal')
    fig.subplots_adjust(0, 0, 1, 1)
    def box(x, y, w, h, t, fc='white', lw=0.8, fs=7.2):
        ax.add_patch(FancyBboxPatch((x, y), w, h, boxstyle='round,pad=0,rounding_size=0.16', fc=fc, ec=INK, lw=lw))
        ax.text(x + w / 2, y + h / 2, t, ha='center', va='center', fontsize=fs, color=INK, linespacing=1.3)
    def arr(x0, y0, x1, y1):
        ax.annotate('', (x1, y1), (x0, y0), arrowprops=dict(arrowstyle='-|>', lw=0.8, color=INK, shrinkA=0, shrinkB=0, mutation_scale=7))
    xl, xr, w, h = 0.15, 5.25, 4.6, 1.45; cl, cr = xl + w / 2, xr + w / 2; y1, y2, y3 = 8.3, 6.25, 4.2
    box(xl, y1, w, h, 'Ảnh 320 × 240 (QVGA)'); box(xr, y1, w, h, 'IMU ≈ 400 Hz\ngia tốc kế + con quay')
    box(xl, y2, w, h, 'Tiny-YOLO INT8 trên KPU\n(lớp chậu cây)'); box(xr, y2, w, h, 'Bộ lọc bù: hướng trọng lực û,\nhiệu chỉnh lệch trục δ')
    box(xl, y3, w, h, 'Giải mã hộp → điểm mốc\nv = c$_y$ − 0,227·h'); box(xr, y3, w, h, 'Liên kết mốc: khởi tạo (R = 30 m),\nbám vết (cổng 90 px)', fs=6.8)
    box(xl, 1.85, xr + w - xl, 1.75, 'Bộ giải Levenberg–Marquardt bốn ẩn (x, y, ψ, H)\ncực tiểu sai số chiếu lại của ba mốc bản đồ', fc='#ebebeb', lw=1.1)
    box(2.6, 0.15, 4.8, 1.1, 'Vị trí (E, N), độ cao H, góc hướng ψ')
    for c in (cl, cr): arr(c, y1, c, y2 + h); arr(c, y2, c, y3 + h)
    arr(xl + w, y3 + h / 2, xr, y3 + h / 2); arr(cr, y3, cr, 3.6); arr(5.0, 1.85, 5.0, 1.25)
    save(fig, 'hinh1_he_thong.png')


def fig2():
    from d212_world import L
    from common import enu
    import d212_yolo_eval as Y
    o = L['ST']['t46']; fig = plt.figure(figsize=(W1, 4.55))
    a = fig.add_axes([0.13, 0.53, 0.85, 0.42]); b = fig.add_axes([0.0, 0.0, 1.0, 0.44])
    E = lambda p: enu(*p, *o)
    T = np.array([E(t) for t in L['NEWT']]); X = np.array([E(v) for v in L['XD_GMAP'].values()])
    for p in T: a.plot([0, p[0]], [0, p[1]], color=C1, lw=0.5, alpha=0.6, zorder=1)
    a.plot(*T.T, 'o', color=C1, ms=5.5, mec='white', mew=1, label='chậu cây C1–C3', zorder=3)
    a.plot(*X.T, 's', color=C2, ms=5.5, mec='white', mew=1, label='cây trong bồn B1–B3', zorder=3)
    for k, p in zip(('C1', 'C2', 'C3'), T): a.annotate(k, p, xytext=(5, 2), textcoords='offset points', fontsize=6, color=INK)
    for k, p in zip(L['XD_GMAP'], X): a.annotate(LMK[k], p, xytext=(0, -9), textcoords='offset points', fontsize=5.5, color=INK, ha='center')
    for nm, lab, dx, dy in (('t46', 'Tòa D6 (tầng 3, 4)', -5, 5), ('d8', 'Tòa D8 (tầng 4)', -5, -9)):
        p = E(L['ST'][nm]); a.plot(*p, marker='^', ms=6.5, color=INK, mec='white', mew=0.8, ls='none', zorder=4)
        a.annotate(lab, p, xytext=(dx, dy), textcoords='offset points', fontsize=5.8, color=INK, ha='right')
    c2 = E(L['ST']['c2'])
    a.text(0.99, 0.97, 'Tòa C2 (tầng 2) và cột đèn Đ1–Đ3: cách ≈ %d m về phía bắc' % round(np.hypot(*c2), -1), transform=a.transAxes, fontsize=5.6, color=INK2, va='top', ha='right')
    a.set_aspect('equal'); a.set_xlabel('Đông (m)'); a.set_ylabel('Bắc (m)'); a.set_xlim(-62, 95); a.set_ylim(-72, 42)
    a.legend(fontsize=5.8, loc='lower left', handletextpad=0.2, borderaxespad=0.1); a.set_title('(a)', fontsize=7, loc='left')
    cap = cv2.VideoCapture(str(Y.DATA / Y.VIDS['t4d6'][0])); i = 0; want = 600
    while i <= want:
        ok, f = cap.read(); i += 1
    J = json.load(open(D / 't4d6' / 'homog.json'))['tracks'][str(want)]
    s = cv2.resize(f, (320, 240), interpolation=cv2.INTER_AREA)
    x = cv2.resize(cv2.cvtColor(s, cv2.COLOR_BGR2RGB), (224, 224)).astype(np.float32) / 255; Y.net.setInput(x.transpose(2, 0, 1)[None])
    dets = Y.dec.decode(Y.net.forward().ravel().tolist())
    b.imshow(cv2.cvtColor(f, cv2.COLOR_BGR2RGB)); b.set_axis_off(); b.grid(False)
    for d in dets:
        x1, y1, x2, y2 = d[2] * 1920 / 224, d[3] * 1080 / 224, d[4] * 1920 / 224, d[5] * 1080 / 224
        b.add_patch(plt.Rectangle((x1, y1), x2 - x1, y2 - y1, fill=False, ec='#ffffff', lw=1.6)); b.add_patch(plt.Rectangle((x1, y1), x2 - x1, y2 - y1, fill=False, ec=C2, lw=0.9))
        cx = 0.5 * (x1 + x2); cy = 0.5 * (y1 + y2) - Y.LAND_K * (y2 - y1); b.plot(cx, cy, '+', color=C2, ms=5, mew=1.1)
    for k, p in J.items():
        b.annotate(LMK[k], p, xytext=(0, 13), textcoords='offset points', ha='center', fontsize=6, color='white', weight='bold',
                   bbox=dict(boxstyle='round,pad=0.12', fc='#000000aa', ec='none'))
    b.text(0.01, 0.97, '(b)', transform=b.transAxes, fontsize=7, color='white', va='top', weight='bold', bbox=dict(boxstyle='round,pad=0.15', fc='#000000aa', ec='none'))
    save(fig, 'hinh2_hien_truong.png')


def fig3(k2):
    SN = json.load(open(D / 'snellius_d212.json', encoding='utf-8'))['field']
    FF = json.load(open(D / 'full_frames_d212.json', encoding='utf-8'))
    get = lambda k, nm: SN[nm]['median'] if k == 'snellius' else FF[nm]['H_biet']['median'] if k == 'IMU_co_dinh_H' else FIN['sets'][nm]['results'][k]['median']
    meth = [('de_xuat', 'Đề xuất (IMU + H tự do)', C1), ('IMU_co_dinh_H', 'IMU + H đã biết', C2),
            ('snellius', 'Snellius–Pothenot (góc ngang)', C4), ('P3P_IMU_chon_nghiem', 'P3P (IMU chọn nghiệm)', C3)]
    fig, ax = plt.subplots(figsize=(W1, 2.3)); x = np.arange(len(DAY)); w = 0.2
    for j, (k, name, c) in enumerate(meth):
        v = [get(k, nm) for nm in DAY]
        ax.bar(x + (j - 1.5) * w, v, w * 0.9, color=c, label=name, edgecolor='white', linewidth=0.5)
        if k == 'de_xuat':
            for xi, vi in zip(x, v): ax.text(xi - 1.5 * w, vi + 0.2, vn(vi, 1), ha='center', fontsize=5.2, color=INK)
    ax.set_xticks(x); ax.set_xticklabels(['%s\n%s m' % (NAME[n], vn(FIN['sets'][n]['H_true'], 2 if n.startswith('d8') else 1)) for n in DAY], fontsize=5.3)
    ax.set_ylabel('Sai số ngang trung vị (m)'); ax.grid(axis='x', visible=False); ax.set_ylim(0, 17.5); ax.set_yticks([0, 4, 8, 12, 16])
    ax.legend(ncol=1, fontsize=5.8, loc='upper left', handlelength=1.2)
    save(fig, 'hinh3_so_sanh_phuong_phap.png')


def fig4():
    ms = [0, 0.5, 1, 1.5, 2, 3, 4]; fig, axs = plt.subplots(2, 3, figsize=(W1, 2.9), sharey=True, sharex=True)
    for ax, nm in zip(axs.ravel(), DAY):
        md = [MC['mc']['thuc_te_map_%g' % m][nm]['de_xuat']['median'] for m in ms]
        lo = [MC['mc']['thuc_te_map_%g' % m][nm]['de_xuat']['p10'] for m in ms]; hi = [MC['mc']['thuc_te_map_%g' % m][nm]['de_xuat']['p90'] for m in ms]
        ax.fill_between(ms, lo, hi, color=C1, alpha=0.18, lw=0); ax.plot(ms, md, color=C1, lw=1.4)
        fv = MC['field'][nm]; se = float(np.interp(fv, md, ms))
        ax.axhline(fv, color=C2, lw=0.9, ls='--'); ax.plot(se, fv, 'o', color=C2, ms=4, mec='white', mew=0.7)
        ax.text(0.05, 0.95, '%s\n%s m → σ≈%s' % (NAME[nm], vn(fv), vn(se, 1)), transform=ax.transAxes, va='top', fontsize=5.6, color=INK)
        ax.set_xticks([0, 1, 2, 3, 4]); ax.set_ylim(0, 20)
    for ax in axs[1]: ax.set_xlabel('σ bản đồ (m)', fontsize=6.3)
    for ax in axs[:, 0]: ax.set_ylabel('Sai số trung vị (m)', fontsize=6.3)
    fig.tight_layout(w_pad=0.3, h_pad=0.4); save(fig, 'hinh4_monte_carlo.png')


def fig5(k2):
    import d212_solve as S, pandas as pd
    K = np.array(FIN['K']); Dd = np.array(FIN['D']); cal = json.load(open(D / 'cal_cache.json')); S.KD = (K, Dd)
    t_ = np.radians(FIN['DELTA']); X = np.array([[1, 0, 0], [0, np.cos(t_), -np.sin(t_)], [0, np.sin(t_), np.cos(t_)]])
    fig, axs = plt.subplots(3, 1, figsize=(W1, 3.6), sharey=True)
    for ax, nm in zip(axs, ('t3d6', 't4d6', 'd8')):
        fr, uv, up, t = S.load(nm, K[0, 0], cal[nm]['OFF'], X); PW = np.array([S.world(nm)[k] for k in S.MAIN[nm]])
        o = S.run(PW, K[0, 0], fr, uv, up); tt = t[o[:, 0].astype(int)]; ee = np.hypot(o[:, 1], o[:, 2])
        gap = np.where(np.diff(tt) > 1.0)[0] + 1; tt = np.insert(tt.astype(float), gap, np.nan); ee = np.insert(ee, gap, np.nan)
        ax.plot(tt, ee, color=C1, lw=0.9, label='điểm mốc gán thủ công')
        y = pd.read_csv(D / ('yolo_%s.csv' % nm)); y = y[y.st.isin(['TRACK', 'INIT'])]
        ax.plot(t[y.i.astype(int)], np.hypot(y.E, y.N), '.', color=C2, ms=2.0, label='YOLO trên máy tính (FP32)')
        if nm in k2:
            r = [q for q in k2[nm] if q[10] in ('TRACK', 'INIT')]
            sh = S.world.__globals__['stand_shift'](nm)
            ax.plot([t[int(q[1])] for q in r], [np.hypot(float(q[11]) - sh[0], float(q[12]) - sh[1]) for q in r], 'o', color=C3, ms=3.0, mec='white', mew=0.5, label='K210 (KPU INT8)')
        ax.text(0.01, 0.92, NAME[nm], transform=ax.transAxes, fontsize=6.5, color=INK, va='top', weight='bold'); ax.set_ylim(0, 7.5)
        ax.set_ylabel('Sai số (m)', fontsize=6.3)
    axs[-1].set_xlabel('Thời gian trong video (s)'); axs[1].legend(fontsize=5.6, loc='upper right', markerscale=2, ncol=1)
    fig.tight_layout(h_pad=0.3); save(fig, 'hinh5_chuoi_thoi_gian.png')


def fig6(k2):
    if not k2: return
    parts = [('chuẩn bị ảnh', 3, C4), ('KPU', 4, C1), ('giải mã', 5, C2), ('lọc IMU', 6, C5), ('liên kết + giải', 7, C3)]
    rows = []
    for nm, rr in k2.items():
        r = [q for q in rr if q[10] == 'TRACK']
        if r: rows.append(('%s (n=%d)' % (NAME[nm], len(r)), [np.median([float(q[k]) for q in r]) for _, k, _ in parts]))
    fig, ax = plt.subplots(figsize=(W1, 1.45)); y = np.arange(len(rows))
    for j, (name, k, c) in enumerate(parts):
        left = [sum(v[1][:j]) for v in rows]; ax.barh(y, [v[1][j] for v in rows], left=left, color=c, edgecolor='white', linewidth=0.6, height=0.6, label=name)
    for yi, v in zip(y, rows): ax.text(sum(v[1]) + 2, yi, '%s ms' % vn(sum(v[1]), 0), va='center', fontsize=6, color=INK)
    ax.set_yticks(y); ax.set_yticklabels([v[0] for v in rows], fontsize=6); ax.invert_yaxis(); ax.set_xlabel('Thời gian trung vị mỗi khung ở trạng thái bám (ms)', fontsize=6.3)
    ax.set_xlim(0, max(sum(v[1]) for v in rows) * 1.18)
    ax.grid(axis='y', visible=False); ax.legend(ncol=5, fontsize=5.4, loc='lower left', bbox_to_anchor=(0.0, 1.0), handlelength=1, columnspacing=0.8)
    save(fig, 'hinh6_k210_thoi_gian.png')


if __name__ == '__main__':
    k2 = k210_logs(); which = sys.argv[1:] or ['1', '2', '3', '4', '5', '6']
    for w in which: {'1': fig1, '2': fig2, '3': lambda: fig3(k2), '4': fig4, '5': lambda: fig5(k2), '6': lambda: fig6(k2)}[w]()
