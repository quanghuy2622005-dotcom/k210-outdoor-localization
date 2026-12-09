from pathlib import Path
import argparse, base64, hashlib, importlib.util, json, struct, time
import numpy as np, cv2, serial

HERE = Path(__file__).resolve().parent; TR = HERE.parent; NP = TR.parent / 'newdata_proc'
spec = importlib.util.spec_from_file_location('rtr', TR / 'run_tree_replay_k210.py')
rtr = importlib.util.module_from_spec(spec); spec.loader.exec_module(rtr)
up = rtr.up
RUN = NP / 'yolo' / 'run_all'
VIDS = {'t4d6': 't4d6/t4d6.mp4', 't3d6': 't3d6/t3d6.mp4', 'd8': 'd8/d8.mp4'}
BUF_SRC = """import image
net = image.Image(size=(224, 224))
net.pix_to_ai()
def fill(off, b):
    sp = net.set_pixel
    p = off >> 1
    for k in range(0, len(b), 2):
        sp(p % 224, p // 224, b[k] | (b[k + 1] << 8))
        p += 1
gc.collect()
print('BUF_OK', gc.mem_free())
"""


def rgb565(f):
    s = cv2.resize(f, (320, 240), interpolation=cv2.INTER_AREA)
    im = cv2.cvtColor(cv2.resize(s, (224, 224), interpolation=cv2.INTER_LINEAR), cv2.COLOR_BGR2RGB).astype(np.uint16)
    v = ((im[..., 0] >> 3) << 11) | ((im[..., 1] >> 2) << 5) | (im[..., 2] >> 3)
    v = ((v & 0xFF) << 8) | (v >> 8)
    return v.astype('<u2').tobytes(), im


def imu_chunks(replay, frames):
    HD = struct.calcsize('<if6fH'); p = 0; out = []
    for fr in frames:
        a = p
        while True:
            h = struct.unpack_from('<if6fH', replay, p); p += HD + 28 * h[8]
            if h[0] >= fr: break
        out.append(replay[a:p])
    return out


def main():
    ap = argparse.ArgumentParser(); ap.add_argument('name'); ap.add_argument('--port', default='COM6')
    ap.add_argument('--gate', type=float, default=90.0); ap.add_argument('--max-frames', type=int, default=0)
    ap.add_argument('--stream-imu', action='store_true', help='gui mau IMU qua USB theo tung khung, khong ghi replay.bin vao /flash')
    ap.add_argument('--check', action='store_true', help='chi ket noi, liet ke /flash va dung luong trong, khong nap gi')
    a = ap.parse_args()
    o = HERE / 'out_d212' / a.name
    cfg = json.loads((RUN / 'model_config.json').read_text(encoding='utf-8'))
    consts = json.loads((o / 'consts.json').read_text()); replay = (o / 'replay.bin').read_bytes()
    model = (RUN / 'planter.kmodel').read_bytes(); dg = hashlib.sha256(model).hexdigest()
    if model[:8] != b'LDMK\x04\x00\x00\x00': raise RuntimeError('kmodel header sai')
    rh = hashlib.sha256(replay + json.dumps(consts, sort_keys=True).encode()).hexdigest()[:8]
    mpath = '/flash/planter_' + dg[:12] + '.kmodel'; dpath = '/flash/d212_%s_%s_replay.bin' % (a.name, rh)
    frames = consts['frames'][:a.max_frames] if a.max_frames else consts['frames']
    log_path = HERE / 'logs'; log_path.mkdir(exist_ok=True)
    log_path = log_path / ('d212_%s_%s.log' % (a.name, time.strftime('%Y%m%d_%H%M%S')))
    with serial.Serial(a.port, 115200, timeout=.1, write_timeout=10) as port, log_path.open('w', encoding='utf-8') as log:
        def out(s):
            log.write(s + '\n'); log.flush(); print(s, flush=True)
        repl = up.RawRepl(port); repl.enter()
        repl.execute('import os, ubinascii, gc\n' + up.CHECKSUM_SOURCE)
        files = repl.execute('print(os.listdir("/flash"))'); free = int(repl.execute('s=os.statvfs("/flash"); print(s[0]*s[3])'))
        out('#FLASH free %.0f KB | %s' % (free / 1024, files))
        out('#HEAP %s' % repl.execute('gc.collect(); print(gc.mem_free())'))
        if a.check:
            port.write(b'\x02'); return
        if a.stream_imu: dpath = None
        need = (0 if mpath.split('/')[-1] in files else len(model)) + (0 if not dpath or dpath.split('/')[-1] in files else len(replay))
        if free < need + 32768: raise RuntimeError('Khong du flash (%d KB trong, can %d KB). Khong xoa gi.' % (free // 1024, need // 1024))
        t0 = time.time()
        out('#MODEL %s %s sha256=%s' % (mpath, 'da nap' if rtr.upload_bytes(repl, model, mpath) else 'da co san', dg))
        if dpath: out('#DATA %s %s (%.0f s)' % (dpath, 'da nap' if rtr.upload_bytes(repl, replay, dpath) else 'da co san', time.time() - t0))
        else: out('#DATA IMU gui qua USB theo tung khung (khong ghi flash)'); chunks = imu_chunks(replay, frames)
        repl.execute("import gc\nfor _n in list(globals()):\n    if not _n.startswith('__') and _n not in ('gc',):\n        del globals()[_n]\nimport gc\ngc.collect()\nprint(gc.mem_free())")
        repl.execute('import os, ubinascii')
        ib_src = "IB = bytearray(%d)\ngc.collect()\nprint('IB_OK', len(IB), gc.mem_free())\n" % max(len(c) for c in chunks) if not dpath else ''
        out(repl.execute(BUF_SRC + ib_src))
        src = ''.join((TR / f).read_text(encoding='utf-8') + '\n' for f in ('tree_solver_mp.py', 'kpu_yolo_cpu_fast.py', 'assoc_mp.py'))
        src += (HERE / 'board_detect_d212.py').read_text(encoding='utf-8'); src.encode('ascii')
        repl.execute(src, 60)
        bc = {k: consts[k] for k in ('PW', 'K', 'D', 'F0', 'bias', 'u0', 'H0', 'X', 'PRIOR', 'LAND_K')}
        cap = cv2.VideoCapture(str(NP.parent / 'Data2_12' / VIDS[a.name])); k = 0
        try:
            out(repl.execute('setup(%r,%r,%r,%r,%r,%r)' % (mpath, dpath, bc, tuple(cfg['anchors']), cfg['threshold'], a.gate), 60))
            t_start = time.time()
            for n, i in enumerate(frames):
                while k <= i:
                    ok, f = cap.read(); k += 1
                    if not ok: raise RuntimeError('het video')
                data, im = rgb565(f); t0 = time.time()
                for off in range(0, len(data), 3072):
                    repl.execute('fill(%d, ubinascii.a2b_base64(%r))' % (off, base64.b64encode(data[off:off + 3072]).decode()), 30)
                if n == 0:
                    px = repl.execute('print(net.get_pixel(0, 0), net.get_pixel(223, 223))')
                    out('#PIXCHECK board %s | laptop %s %s' % (px, tuple(int(c) for c in im[0, 0] & [0xF8, 0xFC, 0xF8]), tuple(int(c) for c in im[223, 223] & [0xF8, 0xFC, 0xF8])))
                if not dpath:
                    for off in range(0, len(chunks[n]), 3072):
                        repl.execute('feed(%d, ubinascii.a2b_base64(%r))' % (off, base64.b64encode(chunks[n][off:off + 3072]).decode()), 30)
                    repl.execute('use_fed(%d)' % len(chunks[n]), 30)
                res = repl.execute('process(%d)' % i, 180)
                for line in res.splitlines(): out(line)
                out('#frame %d (%d/%d) %.1f s, tong %.0f s' % (i, n + 1, len(frames), time.time() - t0, time.time() - t_start))
                if 'LOWMEM' in res or 'Error' in res: out('#DUNG'); break
        finally:
            try: out(repl.execute('teardown()', 30))
            except Exception as e: out('#teardown loi: %s' % e)
            port.write(b'\x02')
    print('Log:', log_path)


if __name__ == '__main__':
    main()
