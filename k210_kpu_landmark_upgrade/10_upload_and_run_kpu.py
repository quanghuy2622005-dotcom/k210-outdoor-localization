from pathlib import Path
import argparse, base64, hashlib, importlib.util, json, sys, time, zlib
import serial

ROOT = Path(__file__).resolve().parent
spec = importlib.util.spec_from_file_location('usb_capture', ROOT/'04_capture_usb_on_pc.py')
capture = importlib.util.module_from_spec(spec); spec.loader.exec_module(capture)

class RawRepl:
    def __init__(self, port):
        self.port = port; self.buffer = bytearray()
    def until(self, marker, timeout=15):
        deadline = time.monotonic()+timeout
        while time.monotonic()<deadline:
            index = self.buffer.find(marker)
            if index>=0:
                end=index+len(marker);result=bytes(self.buffer[:end]);del self.buffer[:end];return result
            self.buffer.extend(self.port.read(self.port.in_waiting or 1))
            if len(self.buffer)>200000: raise RuntimeError('Oversized board response')
        raise TimeoutError('Board timeout: '+repr(bytes(self.buffer[-400:])))
    def enter(self):
        self.port.write(b'\r\x03\x03');time.sleep(.3)
        self.port.write(b'\r\x02');time.sleep(.2);self.port.reset_input_buffer();self.buffer.clear()
        self.port.write(b'\r\x01');self.until(b'raw REPL; CTRL-B to exit\r\n>')
    def send(self, source):
        payload=source.encode('ascii')
        for offset in range(0,len(payload),128):
            self.port.write(payload[offset:offset+128]);time.sleep(.005)
        self.port.write(b'\x04')
        if self.until(b'OK',5)!=b'OK':raise RuntimeError('Invalid raw REPL acknowledgement')
    def execute(self, source, timeout=15):
        self.send(source)
        stdout=self.until(b'\x04',timeout)[:-1];stderr=self.until(b'\x04',timeout)[:-1];self.until(b'>',timeout)
        if stderr.strip():raise RuntimeError(stderr.decode('utf-8','replace'))
        return stdout.decode('utf-8','replace').strip()

CHECKSUM_SOURCE = '''
def file_info(path):
    a,b,n=1,0,0
    f=open(path,'rb')
    try:
        while True:
            block=f.read(512)
            if not block:break
            n+=len(block)
            for v in block:
                a=(a+v)%65521
                b=(b+a)%65521
    finally:
        f.close()
    return n,(b<<16)|a
'''

def validate_bundle(folder):
    config=json.loads((folder/'model_config.json').read_text(encoding='utf-8'))
    data=(folder/'markers.kmodel').read_bytes()
    digest=hashlib.sha256(data).hexdigest()
    if data[:8]!=b'LDMK\x04\x00\x00\x00':raise ValueError('Expected nncase v4 kmodel header')
    if len(data)!=config['kmodel_bytes']:raise ValueError('Model size does not match config')
    if config.get('kmodel_sha256')!=digest:raise ValueError('Model SHA256 does not match config')
    if config['input_size']!=[224,224] or config['output_shape']!=[24,14,14]:raise ValueError('Unsupported model shape')
    if len(config['anchors'])!=6 or config['classes']!=['red_marker','blue_marker','yellow_marker']:raise ValueError('Unsupported classes/anchors')
    return config,data,digest

def validate_probe(folder):
    config=json.loads((folder/'probe_config.json').read_text(encoding='utf-8'))
    data=(folder/'probe.kmodel').read_bytes();digest=hashlib.sha256(data).hexdigest()
    if config.get('purpose')!='hardware_smoke_probe_untrained' or not config.get('not_a_detector'):
        raise ValueError('Not a diagnostic probe bundle')
    if config['input_size']!=[32,32] or config['output_shape']!=[8,32,32]:raise ValueError('Unexpected probe shape')
    if data[:8]!=b'LDMK\x04\x00\x00\x00' or len(data)!=config['kmodel_bytes'] or digest!=config['kmodel_sha256']:
        raise ValueError('Probe integrity check failed')
    return data,digest

def upload(repl,data,digest):
    path='/flash/kpu_markers_'+digest[:12]+'.kmodel';part=path+'.part'
    repl.execute('import os, ubinascii\n'+CHECKSUM_SOURCE)
    existing=repl.execute('print("EXISTS",%r in os.listdir("/flash"))' % path.split('/')[-1])
    expected='%d %d'%(len(data),zlib.adler32(data)&0xffffffff)
    if 'EXISTS True' in existing:
        result=repl.execute('print(*file_info(%r))'%path)
        if result!=expected:raise RuntimeError('Existing model file differs; refusing overwrite: '+path)
        print('Matching model already on board; no file written.');return path
    free=repl.execute('s=os.statvfs("/flash"); print(s[0]*s[3])')
    if int(free)<len(data)+16384:raise RuntimeError('Not enough flash filesystem space. Nothing deleted.')
    if 'True' in repl.execute('print(%r in os.listdir("/flash"))'%part.split('/')[-1]):
        raise RuntimeError('Partial file already exists. Inspect it manually before retry: '+part)
    repl.execute('f=open(%r,"wb")'%part)
    try:
        for offset in range(0,len(data),384):
            block=data[offset:offset+384];encoded=base64.b64encode(block).decode('ascii')
            reply=repl.execute('print(f.write(ubinascii.a2b_base64(%r)))'%encoded)
            if reply!=str(len(block)):raise RuntimeError('Short board file write')
            if offset%12288==0:print('Upload %d/%d bytes'%(offset+len(block),len(data)),flush=True)
    finally:
        repl.execute('f.close()')
    result=repl.execute('print(*file_info(%r))'%part,30)
    if result!=expected:raise RuntimeError('Checksum mismatch. Partial file kept for inspection.')

    repl.execute('os.rename(%r,%r)'%(part,path))
    print('Verified size + Adler32:',result,'path:',path)
    return path

def prepare_board_source(script_name,path,config,probe_path=''):
    source=(ROOT/script_name).read_text(encoding='utf-8')
    source=source.replace('__MODEL_PATH__',path).replace('__THRESHOLD__',repr(config['threshold'])).replace('__ANCHORS__',repr(tuple(config['anchors'])))
    source=source.replace('__PROBE_MODEL_PATH__',probe_path)
    if '# __CPU_DECODER_SOURCE__' in source:
        source=source.replace('# __CPU_DECODER_SOURCE__',(ROOT/'kpu_yolo_cpu.py').read_text(encoding='utf-8'))
    source.encode('ascii')
    return source

def main():
    ap=argparse.ArgumentParser(description=__doc__);ap.add_argument('--port');ap.add_argument('--upload-only',action='store_true')
    ap.add_argument('--diagnostic',action='store_true',help='Show raw camera first and trace initial frame stages')
    ap.add_argument('--probe-forward',action='store_true',help='Test tiny KPU network, full forward, YOLO, then camera separately')
    ap.add_argument('--forward-cpu',action='store_true',help='Live KPU forward + CPU decoder (default; bypasses native run_yolo2)')
    ap.add_argument('--bundle',type=Path,default=ROOT/'model_ready');args=ap.parse_args()
    config,data,digest=validate_bundle(args.bundle)
    if args.diagnostic and args.probe_forward:ap.error('Choose diagnostic OR probe-forward')
    if args.forward_cpu and (args.diagnostic or args.probe_forward):ap.error('forward-cpu cannot be combined with other diagnostic modes')
    probe_data,probe_digest=validate_probe(ROOT/'hardware_probe') if args.probe_forward else (None,None)
    print('STOP and DISCONNECT MaixPy IDE first. Keep USB plugged in.')
    print('Writes one NEW model file in /flash. No firmware or boot.py changes.')
    print('This is a staged KPU execution test; no XYZ or MPU6500.' if args.probe_forward else 'This test runs detection only. MPU6500 is not needed in this stage.')
    port_name=capture.choose_port(args.port)
    with serial.Serial(port_name,115200,timeout=.1,write_timeout=5) as port:
        repl=RawRepl(port);repl.enter();path=upload(repl,data,digest)
        if args.upload_only:
            port.write(b'\x02');print('Upload finished.');return
        probe_path=upload(repl,probe_data,probe_digest) if args.probe_forward else ''
        script_name='09c_probe_forward_kpu.py' if args.probe_forward else ('09b_diagnose_markers_kpu.py' if args.diagnostic else '09d_run_forward_cpu_decode.py')
        source=prepare_board_source(script_name,path,config,probe_path)
        stamp=time.strftime('%Y%m%d_%H%M%S');logdir=ROOT/'board_test_logs';logdir.mkdir(exist_ok=True)
        print('Starting staged test. Camera/LCD remain off during A/B/C; D enables camera. Ctrl+C stops logging.' if args.probe_forward else 'Starting actual KPU inference. Point camera at markers. Ctrl+C stops.')
        repl.send(source)
        log_path=logdir/(('kpu_probe_' if args.probe_forward else ('kpu_diag_' if args.diagnostic else 'kpu_fwd_'))+stamp+'.log')
        with log_path.open('wb') as log:
            log.write(('#HOST script=%s model_sha256=%s port=%s\n'%(script_name,digest,port_name)).encode('ascii'))
            try:
                if repl.buffer:
                    log.write(repl.buffer);sys.stdout.write(repl.buffer.decode('utf-8','replace'));repl.buffer.clear()
                while True:
                    line=port.readline()
                    if not line:continue
                    log.write(line);log.flush();print(line.decode('utf-8','replace').rstrip())
                    if b'\x04' in line:break
            except KeyboardInterrupt:
                port.write(b'\x03\x03')

                deadline=time.monotonic()+2
                while time.monotonic()<deadline:
                    tail=port.read(port.in_waiting or 1)
                    if tail:
                        log.write(tail);log.flush();sys.stdout.write(tail.decode('utf-8','replace'));sys.stdout.flush()
                        if b'\x04' in tail:break
                log.write(b'\n#HOST user interrupted logging; native calls may still need board reset.\n')
            finally:
                port.write(b'\x02')
        print('Log saved:',log_path)

if __name__=='__main__':
    try:main()
    except Exception as error:
        print('ERROR:',error);sys.exit(1)
