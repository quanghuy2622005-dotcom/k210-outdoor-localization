from pathlib import Path
import argparse, base64, hashlib, importlib.util, json, sys, time, zlib

HERE = Path(__file__).resolve().parent
KPU_DIR = HERE.parent / 'k210_kpu_landmark_upgrade'
OUT = HERE / 'out'
sys.path.insert(0, str(KPU_DIR))
spec = importlib.util.spec_from_file_location('kpu_uploader', KPU_DIR / '10_upload_and_run_kpu.py')
up = importlib.util.module_from_spec(spec); spec.loader.exec_module(up)
import serial


def upload_bytes(repl, data, path):
    expected = '%d %d' % (len(data), zlib.adler32(data) & 0xffffffff)
    folder, name = path.rsplit('/', 1)
    if 'True' in repl.execute('print(%r in os.listdir(%r))' % (name, folder)):
        if repl.execute('print(*file_info(%r))' % path, 30) == expected:
            return False
        raise RuntimeError('File khac noi dung da ton tai, khong ghi de: ' + path)
    part = path + '.part'
    repl.execute('f=open(%r,"wb")' % part)
    try:
        for off in range(0, len(data), 768):
            blk = data[off:off + 768]
            r = repl.execute('print(f.write(ubinascii.a2b_base64(%r)))' % base64.b64encode(blk).decode('ascii'))
            if r != str(len(blk)): raise RuntimeError('Ghi thieu byte: ' + path)
    finally:
        repl.execute('f.close()')
    if repl.execute('print(*file_info(%r))' % part, 30) != expected:
        raise RuntimeError('Sai checksum, giu file .part de kiem tra: ' + part)
    repl.execute('os.rename(%r,%r)' % (part, path))
    return True


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--port'); ap.add_argument('--no-lcd', action='store_true')
    ap.add_argument('--frames', type=int, default=0, help='chi chay N khung dau (0 = tat ca)')
    a = ap.parse_args()
    consts = json.loads((OUT / 'consts.json').read_text(encoding='utf-8'))
    files = {'replay.bin': (OUT / 'replay.bin').read_bytes()}
    for k in range(consts['n_jpeg']):
        files['f%03d.jpg' % k] = (OUT / ('f%03d.jpg' % k)).read_bytes()
    h = hashlib.sha256()
    for n in sorted(files): h.update(n.encode()); h.update(files[n])
    h.update(json.dumps(consts, sort_keys=True).encode())
    ddir = '/flash/trp_' + h.hexdigest()[:8]
    total = sum(len(v) for v in files.values())
    if a.frames: consts['n'] = min(a.frames, consts['n'])

    config, mdata, digest = up.validate_bundle(KPU_DIR / 'model_ready')
    print('DONG MaixPy IDE (Disconnect) truoc. Giu cap USB. Khong reset board, khong sua boot.py.')
    port_name = up.capture.choose_port(a.port)
    with serial.Serial(port_name, 115200, timeout=.1, write_timeout=5) as port:
        repl = up.RawRepl(port); repl.enter()
        model_path = up.upload(repl, mdata, digest)
        repl.execute('import os, ubinascii\n' + up.CHECKSUM_SOURCE)
        if ddir.split('/')[-1] + '_replay.bin' not in repl.execute('print(os.listdir("/flash"))'):
            free = int(repl.execute('s=os.statvfs("/flash"); print(s[0]*s[3])'))
            print('Flash con trong %.0f KB, can %.0f KB' % (free / 1024, total / 1024))
            if free < total + 32768: raise RuntimeError('Khong du cho trong /flash. Giam --jpeg khi chay make_replay_data.py. Khong xoa gi.')
        t0 = time.time()
        for k, n in enumerate(sorted(files)):
            wrote = upload_bytes(repl, files[n], ddir + '_' + n)
            print('[%d/%d] %s %s (%.0f s)' % (k + 1, len(files), n, 'da nap' if wrote else 'da co san', time.time() - t0), flush=True)

        src = (HERE / 'board_tree_replay.py').read_text(encoding='utf-8')
        src = src.replace('# __CPU_DECODER_SOURCE__', (HERE / 'kpu_yolo_cpu_fast.py').read_text(encoding='utf-8'))
        src = src.replace('# __TREE_SOLVER_SOURCE__', (HERE / 'tree_solver_mp.py').read_text(encoding='utf-8'))
        bc = {k: consts[k] for k in ('PW', 'K', 'D', 'F0', 'bias', 'u0', 'H0', 'n', 'n_jpeg')}
        src = src.replace('__MODEL_PATH__', model_path).replace('__DATA_DIR__', ddir)
        src = src.replace('__CONSTS__', repr(bc)).replace('__ANCHORS__', repr(tuple(config['anchors'])))
        if a.no_lcd: src = src.replace('SHOW_LCD = True', 'SHOW_LCD = False')
        src.encode('ascii')

        logdir = HERE / 'logs'; logdir.mkdir(exist_ok=True)
        log_path = logdir / ('replay_%s.log' % time.strftime('%Y%m%d_%H%M%S'))
        print('Bat dau phat lai %d khung tren K210...' % consts['n'])
        repl.send(src)
        with log_path.open('wb') as log:
            log.write(('#HOST port=%s data=%s model=%s\n' % (port_name, ddir, model_path)).encode())
            try:
                if repl.buffer: log.write(repl.buffer); repl.buffer.clear()
                while True:
                    line = port.readline()
                    if not line: continue
                    log.write(line); log.flush()
                    s = line.decode('utf-8', 'replace').rstrip()
                    if not s.startswith('REP,') or s.split(',')[1] in ('i',) or int(s.split(',')[1]) % 20 == 0: print(s)
                    if b'\x04' in line or b'REP_STAGE' in line and b'STOPPED' in line: break
            except KeyboardInterrupt:
                port.write(b'\x03\x03'); time.sleep(1); log.write(port.read(port.in_waiting or 1))
                log.write(b'\n#HOST user interrupted\n')
            finally:
                port.write(b'\x02')
        print('Da luu log:', log_path)
        print('Phan tich:  ..\\.venv\\Scripts\\python.exe analyze_replay_log.py', log_path.name)


if __name__ == '__main__':
    try: main()
    except Exception as e:
        print('LOI:', e); sys.exit(1)
