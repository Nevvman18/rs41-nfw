"""Soundings on the server.

A browser that receives a sonde keeps its frames here as well, so that a closed tab or a crashed computer
does not cost the flight. Whoever has the code of a sounding can open it, and read along while it is
still going on. Writing needs a second secret, which only the browser that began it knows. The files stay
until somebody deletes them from logs/soundings.
"""
import base64, binascii, hashlib, hmac, logging, math, os, re, secrets, shutil, threading, time
from datetime import datetime
from pathlib import Path

from flask import Blueprint, Response, jsonify, request

LETTERS     = 'ABCDEFGHJKLMNPQRSTUVWXYZ23456789'   # nothing that looks like something else
CODE_RE     = re.compile(rf'[{LETTERS}]{{12}}')
FRAME_BYTES = 111              # data of one frame, see soundingData() in the firmware
MAX_FRAMES  = 60_000           # of one sounding: more than 16 hours
MAX_BATCH   = 1_000            # frames in one request
MAX_PART    = 1024 ** 2        # bytes of the file in one answer to somebody who reads along
MAX_TOTAL   = 5 * 1024 ** 3    # all soundings together
MIN_FREE    = 2 * 1024 ** 3    # of the disk, which the builds need as well
HEADER = ('{"format":"nfw-sounding","version":1,"columns":["received (ms since 1970, UTC)","signal to noise (dB)",'
          '"corrected bytes","frequency error (Hz)","data"],"frames":[\n')

KEY_LINE = 65                  # length of the first line, which is nobody's business
LINE_RE  = re.compile(rb'\[\d+(,(null|-?[\d.]+)){3},"[\w+/]{148}"\]', re.ASCII)

_CRC = []
for _i in range(256):
    _c = _i << 8
    for _ in range(8):
        _c = (_c << 1 ^ 0x1021 if _c & 0x8000 else _c << 1) & 0xFFFF
    _CRC.append(_c)


def _crc16(data):
    crc = 0xFFFF
    for b in data:
        crc = crc << 8 & 0xFFFF ^ _CRC[crc >> 8 ^ b]
    return crc


def _number(v, low, high):
    return v if isinstance(v, (int, float)) and not isinstance(v, bool) and math.isfinite(v) and low <= v <= high else None


def clean_frame(row):
    """One line of the file from what a browser sent, or None. Nothing but numbers and a frame with
    the right checksum gets through, so the server cannot be used to pass on other content."""
    if not isinstance(row, list) or len(row) != 5 or not isinstance(row[4], str) or len(row[4]) != FRAME_BYTES // 3 * 4:
        return None
    try:
        data = base64.b64decode(row[4], validate=True)
    except (binascii.Error, ValueError):
        return None
    if len(data) != FRAME_BYTES or data[0] != 1 or _crc16(data[:-2]) != int.from_bytes(data[-2:], 'little'):
        return None
    received = _number(row[0], 1.6e12, 4.1e12)
    if received is None:
        return None
    snr, wrong, offset = _number(row[1], -100, 200), _number(row[2], 0, 175), _number(row[3], -1e6, 1e6)
    text = ['null' if v is None else f'{v:.{digits}f}' for v, digits in ((snr, 1), (wrong, 0), (offset, 0))]
    return f'[{received:.0f},{",".join(text)},"{base64.b64encode(data).decode()}"]'


def create_blueprint(folder: Path, verified):
    """folder: where the files go, verified(): did this visitor solve the captcha"""
    bp, lock, counts, paths = Blueprint('soundings', __name__), threading.Lock(), {}, {}
    total = {'bytes': 0, 'at': -1e9}

    def fail(text, status):
        return jsonify(ok=False, error=text), status

    def file_of(code):
        if not CODE_RE.fullmatch(code):
            return None
        if code not in paths or not paths[code].exists():
            paths.pop(code, None)
            path = next(folder.glob(f'*_{code}.txt'), None)
            if path:
                paths[code] = path
        return paths.get(code)

    def room():
        now = time.monotonic()
        if now - total['at'] > 60:
            total.update(bytes=sum(f.stat().st_size for f in folder.glob('*.txt')), at=now)
        return total['bytes'] < MAX_TOTAL and shutil.disk_usage(folder).free > MIN_FREE

    @bp.route('/api/sounding', methods=['POST'])
    def begin():
        if not verified():
            return fail('Human verification required', 401)
        with lock:
            if not room():
                return fail('There is no room for more soundings on this server', 507)
            code, key = ''.join(secrets.choice(LETTERS) for _ in range(12)), secrets.token_urlsafe(24)
            path = folder / f'{datetime.now():%Y-%m-%d_%H-%M-%S}_{code}.txt'
            try:
                path.write_text(hashlib.sha256(key.encode()).hexdigest() + '\n', encoding='ascii')     # not the key itself
            except OSError:
                logging.exception('could not begin a sounding')
                return fail('The sounding could not be saved', 500)
        return jsonify(ok=True, code=code, key=key)

    @bp.route('/api/sounding/<code>', methods=['POST'])
    def add(code):
        body = request.get_json(silent=True)
        rows = body.get('frames') if isinstance(body, dict) else None
        if not isinstance(rows, list) or len(rows) > MAX_BATCH:
            return fail('Bad request', 400)
        path = file_of(code)
        if not path:
            return fail('There is no sounding with this code', 404)
        lines = [line for line in map(clean_frame, rows) if line]
        with lock:
            try:
                with open(path, 'rb+') as f:
                    if not hmac.compare_digest(f.readline().strip(), hashlib.sha256(str(body.get('key')).encode()).hexdigest().encode()):
                        return fail('This sounding belongs to another browser', 403)
                    if code not in counts:                       # the server was restarted meanwhile
                        n, last = 0, b'\n'
                        for last in f:
                            n += 1
                        counts[code] = n
                        if not last.endswith(b'\n'):             # in the middle of a line, which is lost
                            f.write(b'\n')
                    if counts[code] + len(lines) > MAX_FRAMES or not room():
                        return fail('There is no room for more frames', 507)
                    f.seek(0, os.SEEK_END)
                    f.write(''.join(line + '\n' for line in lines).encode())
                counts[code] += len(lines)
            except OSError:
                logging.exception('could not save frames')
                counts.pop(code, None)
                return fail('The sounding could not be saved', 500)
        return jsonify(ok=True, frames=counts[code])

    @bp.route('/api/sounding/<code>')
    def read(code):
        path = file_of(code)
        if not path:
            return fail('There is no sounding with this code', 404)
        at = request.args.get('at', type=int)
        if at is not None:
            return follow(path, max(at, KEY_LINE))
        lines = [line.decode() for line in path.read_bytes().split(b'\n')[1:] if LINE_RE.fullmatch(line)]      # one may be cut off after a crash
        return Response(HEADER + ',\n'.join(lines) + '\n]}\n', mimetype='application/json', headers={
            'Content-Disposition': f'attachment; filename="sounding-{path.name[:10]}-{code}.nfw.json"', 'Cache-Control': 'no-store'})

    def follow(path, at):
        """What was added after the place at in the file, for a browser that reads along. It asks again with the
        place it was given, so a long flight does not have to be read from the beginning every time."""
        with open(path, 'rb') as f:
            size, written = os.fstat(f.fileno()).st_size, os.fstat(f.fileno()).st_mtime
            f.seek(at - 1)
            if at > size or f.read(1) != b'\n':
                return fail('Bad request', 400)
            part = f.read(MAX_PART)
        part = part[:part.rfind(b'\n') + 1]                      # the last line may be under way
        lines = [line.decode() for line in part.split(b'\n') if LINE_RE.fullmatch(line)]
        at += len(part)
        return Response(f'{{"ok":true,"next":{at},"more":{"true" if len(part) > MAX_PART // 2 else "false"},"idle":{max(0, time.time() - written):.1f},"frames":[{",".join(lines)}]}}',
                        mimetype='application/json', headers={'Cache-Control': 'no-store'})

    return bp
