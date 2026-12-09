from pathlib import Path
from datetime import datetime
import argparse
import base64
import csv
import io
import json
import time
import zlib
import sys

import serial
from serial.tools import list_ports
from PIL import Image

ROOT = Path(__file__).resolve().parent


class FrameParser:
    def __init__(self):
        self.frame = None
        self.data = bytearray()

    def feed(self, line):
        text = line.decode('ascii', errors='replace').strip('\r\n\x04>')
        if text.startswith('@IMG,'):
            self.frame = None
            self.data.clear()
            values = text.split(',')
            if len(values) != 7:
                raise ValueError('Invalid frame header')
        return self._feed_text(text)

    def _feed_text(self, text):
        if text.startswith('@IMG,'):
            values = text.split(',')
            _, seq, w, h, length, checksum, capture_ms = values
            f = dict(seq=int(seq), width=int(w), height=int(h), length=int(length),
                     checksum=int(checksum), capture_start_ms=int(capture_ms))
            if f['width'] != 320 or f['height'] != 240 or not 1 <= f['length'] <= 500000:
                raise ValueError('Unexpected dimensions or image length')
            self.frame = f
            return None
        if text.startswith('@DATA,'):
            if self.frame is None:
                return None
            _, seq, payload = text.split(',', 2)
            if int(seq) != self.frame['seq']:
                raise ValueError('Frame sequence mismatch')
            self.data.extend(base64.b64decode(payload, validate=True))
            if len(self.data) > self.frame['length']:
                raise ValueError('Image exceeds declared size')
        if text.startswith('@END,'):
            if self.frame is None:
                raise ValueError('End without image header')
            f, data = self.frame, bytes(self.data)
            self.frame = None
            self.data.clear()
            if int(text.split(',')[1]) != f['seq']:
                raise ValueError('Wrong end sequence')
            if len(data) != f['length'] or zlib.adler32(data) & 0xffffffff != f['checksum']:
                raise ValueError('Truncated or corrupt image')
            with Image.open(io.BytesIO(data)) as im:
                if im.format != 'JPEG' or im.size != (f['width'], f['height']):
                    raise ValueError('Invalid JPEG dimensions')
                im.verify()
            return f, data
        return None


def read_until(port, marker, timeout=8):
    deadline = time.monotonic() + timeout
    result = bytearray()
    while time.monotonic() < deadline:
        result.extend(port.read(port.in_waiting or 1))
        if marker in result:
            return bytes(result)
        if len(result) > 100000:
            raise RuntimeError('Unexpectedly large REPL response')
    raise RuntimeError('No expected REPL reply. Stop/disconnect MaixPy IDE, '
                       'check COM port, then retry. Received: ' + repr(bytes(result[-500:])))


def execute_in_ram(port, source):

    port.write(b'\r\x03\x03')
    time.sleep(.3)
    port.write(b'\r\x02')
    time.sleep(.2)
    port.reset_input_buffer()
    port.write(b'\r\x01')
    read_until(port, b'raw REPL; CTRL-B to exit\r\n>')
    encoded = source.encode('ascii')
    for offset in range(0, len(encoded), 64):
        port.write(encoded[offset:offset + 64])
        time.sleep(.01)
    port.write(b'\x04')
    ack = bytearray()
    deadline = time.monotonic() + 5
    while len(ack) < 2 and time.monotonic() < deadline:
        ack.extend(port.read(2 - len(ack)))
    if ack != b'OK':
        raise RuntimeError('Raw REPL did not accept script: ' + repr(ack))


def choose_port(value=None):
    if value:
        return value
    ports = list(list_ports.comports())
    if not ports:
        raise RuntimeError('No COM ports. Plug in K210 with a data USB cable.')
    print('\nAvailable ports:')
    for i, p in enumerate(ports, 1):
        print('  %d. %s - %s' % (i, p.device, p.description))
    answer = input('Select number or type COM name (e.g. COM6): ').strip()
    if answer.isdigit() and 1 <= int(answer) <= len(ports):
        return ports[int(answer) - 1].device
    if not answer:
        raise ValueError('No port selected')
    return answer


class Preview:
    def __init__(self, enabled=True):
        self.root = None
        self.stopped = False
        if enabled:
            try:
                import tkinter as tk
                from PIL import ImageTk
                self.ImageTk = ImageTk
                self.root = tk.Tk()
                self.root.title('K210 USB capture - no SD')
                self.root.protocol('WM_DELETE_WINDOW', self.stop)
                self.label = tk.Label(self.root, text='Waiting for the first photo...', width=70, height=25)
                self.label.pack()
                self.status = tk.Label(self.root, text='Camera -> USB Serial -> laptop. Not a FPS test.')
                self.status.pack()
                tk.Button(self.root, text='STOP AND KEEP SAVED PHOTOS', command=self.stop).pack(pady=8)
                self.pump()
            except Exception as error:
                print('Preview unavailable; saving continues:', error)
                self.close()

    def stop(self):
        self.stopped = True

    def pump(self):
        if self.root:
            self.root.update_idletasks()
            self.root.update()

    def show(self, data, count):
        if self.root:
            with Image.open(io.BytesIO(data)) as im:
                self.photo = self.ImageTk.PhotoImage(im.convert('RGB').resize((640, 480)))
            self.label.configure(image=self.photo, text='', width=640, height=480)
            self.status.configure(text='Saved %d photo(s). Preview shows the LAST saved frame.' % count)
            self.pump()

    def close(self):
        if self.root:
            try:
                self.root.destroy()
            except Exception:
                pass
            self.root = None


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--port')
    ap.add_argument('--count', type=int)
    ap.add_argument('--quality', type=int, default=90)
    ap.add_argument('--interval-ms', type=int, default=1500)
    ap.add_argument('--no-preview', action='store_true')
    args = ap.parse_args()
    print('K210 PHOTO CAPTURE WITHOUT SD')
    print('STOP and DISCONNECT MaixPy IDE first. Keep USB plugged in.')
    print('This interrupts the running board script and executes capture in RAM.')
    print('No boot.py/Flash writes. No KPU or localization in this capture tool.')
    port_name = choose_port(args.port)
    count = args.count if args.count is not None else int(input('Photo count [30]: ').strip() or '30')
    if not 1 <= count <= 10000 or not 1 <= args.quality <= 100 or args.interval_ms < 0:
        raise ValueError('Invalid count, JPEG quality or capture interval')
    note = input('Session description (lighting/background/tilt; can leave blank): ').strip()
    folder = ROOT / 'dataset_usb' / datetime.now().strftime('session_%Y%m%d_%H%M%S_%f')
    folder.mkdir(parents=True, exist_ok=False)
    source = (ROOT / '03_board_capture_usb.py').read_text(encoding='utf-8')
    source = source.replace('COUNT = 30', 'COUNT = %d' % count)
    source = source.replace('QUALITY = 90', 'QUALITY = %d' % args.quality)
    source = source.replace('INTERVAL_MS = 1500', 'INTERVAL_MS = %d' % args.interval_ms)
    (folder / 'board_script_used.py').write_text(source, encoding='utf-8')
    metadata = dict(port=port_name, baud=115200, count_requested=count, jpeg_quality=args.quality,
                    minimum_interval_ms=args.interval_ms, note=note, saved=0, rejected=0,
                    images='Unannotated RGB565 camera frames encoded once as JPEG on board; not lossless BMP.',
                    timing='Capture timestamps are board ticks, not synchronized wall time; no pose or IMU labels.',
                    status='starting')
    ser = None
    preview = Preview(not args.no_preview)
    parser = FrameParser()
    pending = bytearray()
    try:
        ser = serial.Serial(port=None, baudrate=115200, timeout=.1, write_timeout=5)
        ser.dtr = False
        ser.rts = False
        ser.port = port_name
        ser.open()
        execute_in_ram(ser, source)
        print('Saving to:', folder)
        print('Sensor starts, then waits 5 seconds. Move camera slowly between saved photos.')
        last_activity = time.monotonic()
        with (folder / 'serial_capture.log').open('wb') as log, (folder / 'index.csv').open('w', encoding='utf-8-sig', newline='') as stream:
            writer = csv.DictWriter(stream, fieldnames=['file','seq','width','height','length','checksum','capture_start_ms','received_local_iso'])
            writer.writeheader()
            while not preview.stopped:
                preview.pump()
                chunk = ser.read(min(ser.in_waiting or 1, 4096))
                if chunk:
                    last_activity = time.monotonic()
                    log.write(chunk)
                    pending.extend(chunk)
                elif time.monotonic() - last_activity > 60:
                    raise RuntimeError('No serial data for 60 seconds; inspect serial_capture.log')
                if len(pending) > 500000:
                    raise RuntimeError('Invalid serial stream: line too long')
                while b'\n' in pending:
                    line, _, rest = pending.partition(b'\n')
                    pending[:] = rest
                    clean = bytes(line).decode('ascii', errors='replace').strip('\r\x04>')
                    if clean.startswith('@ERROR,'):
                        raise RuntimeError('Board reported: ' + clean)
                    if clean.startswith('@DONE,'):
                        metadata['status'] = 'complete' if metadata['saved'] == count else 'complete_with_missing_frames'
                        return folder
                    if clean.startswith('@READY,'):
                        print(clean)
                    if not clean.startswith(('@IMG,','@DATA,','@END,')):
                        if 'Traceback' in clean or 'Error' in clean:
                            print('BOARD:', clean)
                        continue
                    try:
                        result = parser.feed(bytes(line) + b'\n')
                    except (ValueError, OSError) as error:
                        metadata['rejected'] += 1
                        parser.frame = None
                        parser.data.clear()
                        print('Rejected damaged frame:', error)
                        continue
                    if result:
                        info, data = result
                        filename = 'img_%04d.jpg' % info['seq']
                        destination = folder / filename
                        if destination.exists():
                            raise RuntimeError('Duplicate frame; refusing to overwrite ' + filename)
                        destination.write_bytes(data)
                        writer.writerow(dict(info, file=filename, received_local_iso=datetime.now().astimezone().isoformat()))
                        stream.flush()
                        metadata['saved'] += 1
                        print('Saved %d/%d: %s (%d bytes)' % (metadata['saved'], count, filename, len(data)))
                        preview.show(data, metadata['saved'])
            metadata['status'] = 'stopped_by_user'
        return folder
    except BaseException as error:
        metadata['status'] = 'interrupted' if isinstance(error, KeyboardInterrupt) else 'error'
        metadata['error'] = str(error)
        raise
    finally:
        if ser and ser.is_open:
            try:
                ser.write(b'\x03\x03')
                time.sleep(.1)
                ser.write(b'\x02')
            except Exception:
                pass
            ser.close()
        preview.close()
        (folder / 'session.json').write_text(json.dumps(metadata, ensure_ascii=False, indent=2), encoding='utf-8')
        print('Session:', folder)
        print('Saved:', metadata['saved'], '| Status:', metadata['status'])
        print('Reconnect MaixPy IDE and Run your localization file to resume it.')


if __name__ == '__main__':
    try:
        main()
    except KeyboardInterrupt:
        print('\nStopped; already saved photos are retained.')
    except Exception as error:
        print('\nERROR:', error)
        sys.exit(1)
