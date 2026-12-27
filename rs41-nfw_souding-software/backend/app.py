import os, re, json, uuid, hashlib, functools, gzip, mimetypes, shutil, threading, queue, subprocess, zipfile, base64, secrets, time, random, sys, logging
import requests   # used directly in api_sonde_cal's except clause; also (re-)used by rs41_subframe
from datetime import datetime
from pathlib import Path
from io import BytesIO
from flask import Flask, abort, g, request, jsonify, send_file, send_from_directory
from soundings import create_blueprint

logging.basicConfig(
    format='%(asctime)s %(levelname)-8s %(message)s',
    datefmt='%H:%M:%S',
    level=logging.INFO,
    stream=sys.stdout,
    force=True,
)

app = Flask(__name__, static_folder='static', static_url_path='')

# Cap request bodies so nobody can fill the disk or memory with a giant POST. Only the zip
# upload needs more than a small JSON document.
MAX_UPLOAD_BYTES = 50 * 1024 * 1024   # 50 MB
MAX_JSON_BYTES   = 256 * 1024
app.config['MAX_CONTENT_LENGTH'] = MAX_JSON_BYTES

# Browsers, and any CDN in front of the site, cache every file on its own. After an update
# they could go on running modules of the previous release - the server looks updated, the
# page does not, and the mismatch is invisible from both ends. So the page itself is never
# cached, and everything it loads carries the version of the static files in its address:
# /assets/<version>/flasher.js, and the modules that one imports. Those copies may be kept
# for good, because an update changes their address.
app.config['SEND_FILE_MAX_AGE_DEFAULT'] = 0
mimetypes.add_type('text/javascript', '.js')   # not in the tables of every Python release
mimetypes.add_type('font/woff2', '.woff2')
mimetypes.add_type('image/webp', '.webp')


@app.errorhandler(413)
def _too_large(e):
    # Flask aborts the request before our route runs, so without this the client
    # gets an HTML page and the upload looks like it silently did nothing.
    if request.path != '/api/firmware/upload':
        return jsonify(ok=False, error='Request is too large'), 413
    return jsonify(ok=False, error='Zip is larger than the 50 MB upload limit. '
                                   'Zip only the firmware folder, without .git or build output.'), 413

MAX_QUEUE = 10   # refuse new builds past this, so the queue can't be flooded
MAX_QUEUE_PER_SESSION = 3   # and one visitor can't take the whole queue
MAX_CONFIG_KEYS = 500   # CONFIG.h has ~180; each key costs time in the build worker
MAX_JOBS  = 200  # finished builds kept in memory (status, download, rating); oldest go first

# Set ALLOW_ZIP_UPLOAD=0 in docker-compose before publishing to leave only GitHub fetch.
ALLOW_ZIP_UPLOAD = os.environ.get('ALLOW_ZIP_UPLOAD', '1').strip().lower() in ('1', 'true', 'yes', 'on')

# Optional analytics: set ANALYTICS_HEAD to a raw HTML snippet (e.g. an Umami
# <script> tag) and it is injected into the page <head>. Empty = nothing injected.
ANALYTICS_HEAD = os.environ.get('ANALYTICS_HEAD', '').strip()

# SondeHub downloads can take long, so only a few may hold server threads at a time.
_sondehub_slots = threading.BoundedSemaphore(3)

# ─── Content-Security-Policy ─────────────────────────────────────────────────────
# Scripts run only from this server or with the nonce of the current response. Cloudflare
# reads the nonce from the header and adds it to the scripts it injects. WebUSB and Web
# Serial are not subject to CSP. Styles stay 'unsafe-inline': the page and Leaflet need it.
_ORIGIN_RE = re.compile(r'https?://[A-Za-z0-9*.-]+(?::\d+)?')

# Hosts named in the analytics snippet are allowed automatically. If the tracker reports to
# yet another host, list it in CSP_CONNECT_EXTRA (space separated origins).
_ANALYTICS_ORIGINS = sorted(set(_ORIGIN_RE.findall(ANALYTICS_HEAD)))
_CONNECT_EXTRA     = [o for o in os.environ.get('CSP_CONNECT_EXTRA', '').split() if _ORIGIN_RE.fullmatch(o)]


def _build_csp(nonce=None):
    own = ["'self'"]
    return '; '.join(' '.join(d) for d in (
        ['default-src'] + own,
        ['script-src'] + own + ([f"'nonce-{nonce}'"] if nonce else [])
            + ['https://static.cloudflareinsights.com'] + _ANALYTICS_ORIGINS,
        ['script-src-attr', "'none'"],
        ['style-src'] + own + ["'unsafe-inline'"],
        ['font-src'] + own,
        ['img-src'] + own + ['data:', 'https://*.tile.openstreetmap.org'] + _ANALYTICS_ORIGINS,
        ['connect-src'] + own + ['https://cloudflareinsights.com', 'https://api.v2.sondehub.org'] + _ANALYTICS_ORIGINS + _CONNECT_EXTRA,
        ['object-src', "'none'"],
        ['base-uri', "'none'"],
        ['form-action'] + own,
        ['frame-ancestors', "'none'"],
    ))

# ─── lightweight anti-bot gate ───────────────────────────────────────────────────
# A retype-the-code challenge. The answer never leaves the server, only the image
# does. Solving it issues a short-lived token that the expensive endpoints require.
# This is a basic layer on top of the Cloudflare protection in front of the site.
CAPTCHA_CHARS = 'ABCDEFGHJKLMNPQRSTUVWXYZ23456789'   # no ambiguous 0/O/1/I/L
CAPTCHA_TTL   = 300            # seconds a challenge stays solvable
AUTH_TTL      = 6 * 60 * 60    # seconds an unlocked session stays valid (one solve = a 6-hour window)
MAX_CAPTCHAS  = 10000         # caps on what is held in memory. The oldest entry makes room
MAX_AUTH      = 10000         # for a new one, so a flood never locks new visitors out
_captchas     = {}            # token -> {'a': answer, 'e': expiry}
_auth_tokens  = {}            # token -> expiry
_captcha_lock = threading.Lock()


def _purge_tokens():
    now = time.time()
    with _captcha_lock:
        for k in [k for k, v in _captchas.items() if v['e'] < now]:
            _captchas.pop(k, None)
        for k in [k for k, e in _auth_tokens.items() if e < now]:
            _auth_tokens.pop(k, None)


def _put_bounded(store, limit, key, value):
    """Insert into a dict, dropping the oldest entries past the limit. Call with the lock held."""
    while len(store) >= limit:
        store.pop(next(iter(store)))
    store[key] = value


def _render_captcha(text):
    """Return a data: URL with the challenge as a raster PNG. There is deliberately no text
    based fallback (such as SVG): it would hand the answer to any script."""
    from PIL import Image, ImageDraw, ImageFont, ImageFilter
    W, H = 240, 70
    img = Image.new('RGB', (W, H), (15, 23, 42))
    d = ImageDraw.Draw(img)
    for _ in range(6):
        d.line([(random.randint(0, W), random.randint(0, H)),
                (random.randint(0, W), random.randint(0, H))],
               fill=(random.randint(40, 90),) * 3, width=1)
    try:
        font = ImageFont.load_default(size=40)
    except TypeError:
        font = ImageFont.load_default()
    for i, ch in enumerate(text):
        g = Image.new('RGBA', (42, 58), (0, 0, 0, 0))
        ImageDraw.Draw(g).text(
            (6, 4), ch, font=font,
            fill=(random.randint(120, 200), random.randint(160, 220), random.randint(200, 255)))
        g = g.rotate(random.uniform(-28, 28), expand=1, resample=Image.BICUBIC)
        img.paste(g, (30 + 36 * i - g.width // 2, (H - g.height) // 2 + random.randint(-3, 7)), g)
    for _ in range(200):
        img.putpixel((random.randint(0, W - 1), random.randint(0, H - 1)),
                     (random.randint(60, 120),) * 3)
    img = img.filter(ImageFilter.SMOOTH)
    buf = BytesIO(); img.save(buf, 'PNG')
    return 'data:image/png;base64,' + base64.b64encode(buf.getvalue()).decode()


def _is_verified():
    tok = request.headers.get('X-NFW-Auth', '')
    with _captcha_lock:
        exp = _auth_tokens.get(tok)
    return bool(exp and exp >= time.time())


@app.after_request
def _security_headers(resp):
    resp.headers['X-Content-Type-Options'] = 'nosniff'
    resp.headers['X-Frame-Options'] = 'DENY'
    resp.headers['Referrer-Policy'] = 'no-referrer'
    resp.headers['Content-Security-Policy'] = _build_csp(g.get('csp_nonce'))
    # Never cache the page, or a script under an address without a version. Said explicitly
    # (not just via SEND_FILE_MAX_AGE_DEFAULT) because this has to reach any CDN in front of
    # the site as well: a cached .js there survives a full container rebuild and serves the
    # old release to everyone. Compiled .bin downloads are unaffected, they are one-shot URLs.
    if g.get('asset_is_current') and resp.status_code in (200, 206, 304):
        resp.headers['Cache-Control'] = 'public, max-age=31536000, immutable'
    elif resp.mimetype in ('text/html', 'text/javascript', 'application/javascript'):
        resp.headers['Cache-Control'] = 'no-store, no-cache, must-revalidate, max-age=0'
        resp.headers['Pragma'] = 'no-cache'
    return _compress(resp)


_COMPRESSED_TYPES = {'text/html', 'text/css', 'text/plain', 'text/javascript', 'application/javascript',
                     'application/json', 'image/svg+xml'}


@functools.lru_cache(maxsize=64)
def _gzipped_file(path, mtime_ns):
    return gzip.compress(Path(path).read_bytes(), 9)


def _compress(resp):
    """Gzip text and the 3D models for clients that accept it: the page and its scripts get about four times smaller."""
    path = g.get('asset_path')
    model = path and resp.mimetype == 'application/octet-stream'
    if not (model or resp.mimetype in _COMPRESSED_TYPES) or resp.status_code != 200 or request.method != 'GET':
        return resp
    if resp.headers.get('Content-Encoding'):         # a .gz file is served as it is
        return resp
    resp.vary.add('Accept-Encoding')
    if request.accept_encodings['gzip'] <= 0 or (resp.content_length or 0) < 1500:
        return resp
    resp.direct_passthrough = False
    data = _gzipped_file(path, os.stat(path).st_mtime_ns) if path else gzip.compress(resp.get_data(), 5)
    resp.set_data(data)
    resp.headers['Content-Encoding'] = 'gzip'
    etag, _ = resp.get_etag()
    if etag:
        resp.set_etag(etag, weak=True)   # not the same bytes as the uncompressed file
    return resp


@functools.lru_cache(maxsize=1)
def _assets_version_at(second):
    root, h = Path(app.static_folder), hashlib.sha256()
    for p in sorted(root.rglob('*')):
        if p.is_file() and p.name != 'index.html':
            st = p.stat()
            h.update(f'{p.relative_to(root)}|{st.st_size}|{st.st_mtime_ns}\n'.encode())
    return h.hexdigest()[:12]


def _assets_version():
    """Changes with every change of a static file, also while the server runs. Checked at most once a second."""
    return _assets_version_at(int(time.monotonic()))


# Mounted volumes
WORKSPACE = Path(os.environ.get('WORKSPACE_DIR', '/workspace'))
LOGS_DIR  = Path(os.environ.get('LOGS_DIR', '/logs'))

SUBFRAMES_DIR = LOGS_DIR / 'subframes'   # raw factory-cal subframes fetched from SondeHub, kept for the record
SOUNDINGS_DIR = LOGS_DIR / 'soundings'   # soundings received by visitors, see soundings.py

REPOS_DIR  = WORKSPACE / 'repos'    # git clones and uploads
SKETCH_DIR = WORKSPACE / 'sketch'   # one sketch dir per board, kept around so builds are incremental
BUILD_DIR  = WORKSPACE / 'build'    # arduino-cli build path, this is where the compile cache lives
TMP_DIR    = WORKSPACE / 'tmp'      # scratch output, wiped after each build
SONDES_DIR = Path(os.environ.get('SONDES_DIR', str(WORKSPACE / 'sondes')))  # per-serial factory cal library


GITHUB_REPO = 'https://github.com/Nevvman18/rs41-nfw'

# Optimization (STM32 core "opt" menu):
#   RSM4x2 (F100, 64 KB flash) -> oslto = "Smallest (-Os) with LTO". The plain -Os
#     build overflows by ~4.4 KB and ozone is only ~2-3 KB, so LTO is what actually
#     makes it fit (it gives ~8 KB headroom). Safe here: the one LTO-surfaced bug
#     (a 1-byte overflow in the Horus V3 encoder) is fixed.
#   RSM4x4 (L412, 128 KB flash) -> osstd = plain "Smallest (-Os)", no LTO needed.
FQBN = {
    'RSM4x2': 'STMicroelectronics:stm32:GenF1:pnum=GENERIC_F100C8TX,opt=oslto',
    'RSM4x4': 'STMicroelectronics:stm32:GenL4:pnum=GENERIC_L412RBTXP,opt=osstd',
}

jobs = {}
build_dirs = {}   # build id -> its folder in LOGS_DIR, of all builds since the beginning
firmware_state = {'source': None, 'path': None, 'l412_installed': False}

# Persist which firmware is loaded (github vs uploaded zip) across server/container
# restarts. The fetched repo / extracted zip live on the workspace volume, so after
# a restart the files are still there - only this in-memory marker was being lost,
# which made the UI show "No firmware loaded" until you re-fetched. Keep it on disk.
STATE_FILE = WORKSPACE / 'firmware_state.json'

def _save_state():
    try:
        STATE_FILE.write_text(json.dumps({
            'source':         firmware_state.get('source'),
            'path':           firmware_state.get('path'),
            'l412_installed': firmware_state.get('l412_installed', False),
        }))
    except OSError:
        pass   # best-effort, never break a request over this

def _load_state():
    try:
        d = json.loads(STATE_FILE.read_text())
    except (OSError, ValueError):
        return
    # Only trust the marker if the firmware it points at is still on disk.
    p = d.get('path')
    if p and Path(p).exists():
        firmware_state.update(
            source=d.get('source'),
            path=p,
            l412_installed=bool(d.get('l412_installed', False)),
        )

# One worker pulls from this queue, so builds run one at a time. That keeps the
# CPU sane and lets us safely reuse a single build cache per board.
compile_queue = queue.Queue()
queue_lock    = threading.Lock()
queue_order   = []   # job ids still queued or running, oldest first

# Held while anything reads or replaces the firmware sources and the STM32 core files: the
# worker takes it for a whole build, a fetch or upload for its whole duration.
firmware_lock = threading.Lock()


def _exclusive_firmware(view):
    """Run a firmware-changing route only when no build or other fetch is in progress.
    It refuses instead of waiting, so requests cannot pile up and use all server threads."""
    @functools.wraps(view)
    def wrapper(*args, **kwargs):
        if not _is_verified():
            return jsonify(ok=False, error='Human verification required', need_captcha=True), 401
        if not firmware_lock.acquire(blocking=False):
            return jsonify(ok=False, error='A build or another firmware update is in progress, '
                                           'please try again in a moment'), 409
        try:
            return view(*args, **kwargs)
        finally:
            firmware_lock.release()
    return wrapper


# ─── helpers ───────────────────────────────────────────────────────────────────

def get_stm32_core_path():
    for base in [Path.home() / '.arduino15', Path('/root/.arduino15')]:
        try:
            hw = base / 'packages' / 'STMicroelectronics' / 'hardware' / 'stm32'
            if hw.exists():
                versions = sorted(hw.iterdir())
                if versions:
                    return versions[-1]
        except (PermissionError, OSError):
            continue
    # Fall back to asking arduino-cli (handles different config formats)
    try:
        r = subprocess.run(['arduino-cli', 'config', 'dump', '--format', 'json'],
                           capture_output=True, text=True, timeout=10)
        cfg = json.loads(r.stdout)
        # arduino-cli 0.x: cfg["data_dir"], 1.x: cfg["config"]["directories"]["data"]
        data_dir = (
            cfg.get('config', {}).get('directories', {}).get('data') or
            cfg.get('directories', {}).get('data') or
            cfg.get('data_dir') or
            '/root/.arduino15'
        )
        hw = Path(data_dir) / 'packages' / 'STMicroelectronics' / 'hardware' / 'stm32'
        if hw.exists():
            versions = sorted(hw.iterdir())
            if versions:
                return versions[-1]
    except Exception:
        pass
    return None


def install_l412_variant(repo_path: Path):
    core = get_stm32_core_path()
    if not core:
        return False, 'STM32 core not found'

    src = repo_path / 'fw' / 'arduino-ide_variant-files' / 'variants' / 'STM32L4xx' / 'L412RB(I-T)xP'
    dst = core / 'variants' / 'STM32L4xx' / 'L412RB(I-T)xP'
    if not src.exists():
        return False, f'Variant source not found: {src}'
    shutil.copytree(src, dst, dirs_exist_ok=True)

    boards_src = repo_path / 'fw' / 'arduino-ide_variant-files' / 'boards.txt'
    boards_dst = core / 'boards.txt'
    if boards_src.exists() and boards_dst.exists():
        entry = boards_src.read_text()
        existing = boards_dst.read_text()
        if 'GENERIC_L412RBTXP' not in existing:
            with open(boards_dst, 'a') as f:
                f.write('\n' + entry)

    firmware_state['l412_installed'] = True
    _save_state()
    return True, 'L412 variant installed'


def read_ino(fw_path: Path):
    p = fw_path / 'rs41-nfw_sonde-firmware.ino'
    return p.read_text(encoding='utf-8') if p.exists() else None


def read_config_source(fw_path: Path):
    """Which file holds the live settings depends on the firmware version.
    v66 and later keep them in CONFIG.h (the .ino copy is fenced off in #if 0),
    while v65 and older keep everything inline in the .ino. Prefer CONFIG.h when
    it exists so we always read the values that actually get compiled."""
    cfg_h = fw_path / 'CONFIG.h'
    if cfg_h.exists():
        return cfg_h.read_text(encoding='utf-8')
    return read_ino(fw_path)


def parse_config(ino: str) -> dict:
    cfg = {}

    # platform
    if re.search(r'^#define RSM4x4\b', ino, re.MULTILINE):
        cfg['_platform'] = 'RSM4x4'
    elif re.search(r'^#define RSM4x2\b', ino, re.MULTILINE):
        cfg['_platform'] = 'RSM4x2'
    else:
        cfg['_platform'] = 'none'

    # NFW version
    m = re.search(r'#define NFW_VERSION\s+"([^"]*)"', ino)
    if m:
        cfg['_nfw_version'] = m.group(1)

    # #define string macros
    for m in re.finditer(r'^#define\s+(CALLSIGN|HORUS_V3_CALLSIGN)\s+"([^"]*)"', ino, re.MULTILINE):
        cfg[m.group(1)] = m.group(2)

    # bool
    for m in re.finditer(r'^(?:constexpr\s+)?bool\s+(\w+)\s*=\s*(true|false)\s*;', ino, re.MULTILINE):
        cfg[m.group(1)] = (m.group(2) == 'true')

    # typed numeric (constexpr or plain)
    for m in re.finditer(
        r'^(?:constexpr\s+)?(?:uint8_t|uint16_t|uint32_t|int8_t|int16_t|float|double)\s+(\w+)\s*=\s*(-?[\d.]+(?:e[+-]?\d+)?)f?\s*;',
        ino, re.MULTILINE
    ):
        val = m.group(2)
        try:
            cfg[m.group(1)] = float(val) if ('.' in val or 'e' in val.lower()) else int(val)
        except Exception:
            pass

    # unsigned long
    for m in re.finditer(r'^(?:constexpr\s+)?unsigned long\s+(\w+)\s*=\s*(\d+)\s*;', ino, re.MULTILINE):
        try:
            cfg[m.group(1)] = int(m.group(2))
        except Exception:
            pass

    # unsigned int (e.g. dataRecorderInterval)
    for m in re.finditer(r'^(?:constexpr\s+)?unsigned int\s+(\w+)\s*=\s*(\d+)\s*;', ino, re.MULTILINE):
        try:
            cfg[m.group(1)] = int(m.group(2))
        except Exception:
            pass

    # char scalar holding a number (e.g. aprsSsid = 11); ignores char-literal 'O'
    for m in re.finditer(r'^(?:constexpr\s+)?char\s+(\w+)\s*=\s*(-?\d+)\s*;', ino, re.MULTILINE):
        try:
            cfg[m.group(1)] = int(m.group(2))
        except Exception:
            pass

    # plain float
    for m in re.finditer(r'^float\s+(\w+)\s*=\s*(-?[\d.]+)\s*;', ino, re.MULTILINE):
        try:
            cfg[m.group(1)] = float(m.group(2))
        except Exception:
            pass

    # plain uint8_t / int without constexpr
    for m in re.finditer(r'^uint8_t\s+(\w+)\s*=\s*(\d+)\s*;', ino, re.MULTILINE):
        try:
            cfg[m.group(1)] = int(m.group(2))
        except Exception:
            pass

    # char scalar holding a character literal (e.g. aprsSymbolOverlay = 'O')
    for m in re.finditer(r"^(?:constexpr\s+)?char\s+(\w+)\s*=\s*'(.)'\s*;", ino, re.MULTILINE):
        cfg[m.group(1)] = m.group(2)

    # char[] strings
    for m in re.finditer(r'^(?:constexpr\s+)?char\s+(\w+)\[\]\s*=\s*"([^"]*)"', ino, re.MULTILINE):
        cfg[m.group(1)] = m.group(2)

    # String variables
    for m in re.finditer(r'^String\s+(\w+)\s*=\s*"([^"]*)"', ino, re.MULTILINE):
        cfg[m.group(1)] = m.group(2)

    # frequency tables: read the full list so multi-frequency cycling is editable
    for m in re.finditer(
        r'^(?:constexpr\s+)?float\s+(\w+FreqTable)\[\]\s*=\s*\{([^}]+)\}', ino, re.MULTILINE
    ):
        vals = []
        for v in m.group(2).split(','):
            v = v.strip()
            if not v:
                continue
            try:
                vals.append(float(v))
            except Exception:
                pass
        cfg[m.group(1)] = vals if vals else [437.6]

    return cfg


_EXP_TYPE = (r'(?:unsigned\s+long|unsigned\s+int|unsigned\s+char|long\s+long|'
             r'uint8_t|uint16_t|uint32_t|uint64_t|int8_t|int16_t|int32_t|int64_t|'
             r'int|long|float|double|bool|char|String|byte|word|size_t)')
_EXP_DECL = re.compile(
    r'^(?:(?:constexpr|const|static|volatile)\s+)*' + _EXP_TYPE +
    r'\s+(\w+)\s*(\[\s*\d*\s*\])?\s*=\s*(.*)$', re.DOTALL)
_EXP_DECL_START = re.compile(r'^(?:(?:constexpr|const|static|volatile)\s+)*' + _EXP_TYPE + r'\s+\w+')
_EXP_DEFINE = re.compile(r'^#define\s+(\w+)(?:\s+(.+))?$')
_EXP_SECTION = re.compile(r'SECTION\s+([0-9]+[a-z]?)\s*-\s*(.+)')
_EXP_NUMSFX = re.compile(r'\b(\d*\.?\d+(?:[eE][+-]?\d+)?)[fFlLuU]+\b')
# Internal / non-config identifiers that should never appear in the export.
# nfwBuildId stays out of it too: whoever has the id can ask the server for the build.
_EXP_SKIP = {'nfwBuildId', 'NFW_VERSION', 'RSM4x4', 'RSM4x2', 'RSM4x1', 'NFW_CONFIG_H', 'FACTORY_CAL_ACTIVE'}


def _export_strip_comments(ino):
    """Yield (section, code_only_line) for each line, with C comments removed and the
    current 'SECTION N - NAME' header tracked (headers live inside /* ... */ blocks)."""
    section = '(general)'
    in_block = False
    for raw in ino.split('\n'):
        out = []
        i, n = 0, len(raw)
        while i < n:
            if in_block:
                end = raw.find('*/', i)
                seg = raw[i:] if end == -1 else raw[i:end]
                ms = _EXP_SECTION.search(seg)
                if ms:
                    section = 'SECTION ' + ms.group(1) + ' - ' + ms.group(2).strip().rstrip('*').strip()
                if end == -1:
                    break
                in_block = False
                i = end + 2
                continue
            two = raw[i:i + 2]
            if two == '//':
                break
            if two == '/*':
                in_block = True
                i += 2
                continue
            out.append(raw[i])
            i += 1
        yield section, ''.join(out)


def export_config_text(ino: str, version: str = '?') -> str:
    """Render a complete, human-readable config.txt from a build's CONFIG.h: every
    declared variable (#define string macros, constexpr/const/plain scalars, char[]
    and String values, arrays / calibration matrices), grouped under its section header
    and column-aligned. Independent of parse_config so nothing is dropped - parse_config
    stays as-is for the builder/round-trip and is not touched."""
    platform = 'unknown'
    if re.search(r'^#define\s+RSM4x4\b', ino, re.M):
        platform = 'RSM4x4'
    elif re.search(r'^#define\s+RSM4x2\b', ino, re.M):
        platform = 'RSM4x2'
    if mv := re.search(r'#define\s+NFW_VERSION\s+"([^"]*)"', ino):
        version = mv.group(1)

    order, bysec, seen = [], {}, set()
    buf = {'text': '', 'sec': None}

    def flush():
        stmt = buf['text'].strip().rstrip(';').strip()
        buf['text'] = ''
        if not stmt or buf['sec'] is None:
            return
        name = value = None
        md = _EXP_DEFINE.match(stmt)
        if md:
            name, value = md.group(1), (md.group(2) or '').strip() or '(enabled)'
        else:
            mm = _EXP_DECL.match(stmt)
            if mm:
                name, value = mm.group(1), ' '.join(mm.group(3).split()).strip()
        if not name or name in _EXP_SKIP or name in seen:
            return
        seen.add(name)
        value = _EXP_NUMSFX.sub(r'\1', value)   # drop 1.5f / 300000UL number suffixes
        if buf['sec'] not in bysec:
            bysec[buf['sec']] = []
            order.append(buf['sec'])
        bysec[buf['sec']].append((name, value))

    for section, code in _export_strip_comments(ino):
        s = code.strip()
        if not s:
            continue
        if buf['text'] == '':
            if not (s.startswith('#define') or _EXP_DECL_START.match(s)):
                continue
            buf['sec'] = section
        buf['text'] += ' ' + s
        if buf['text'].lstrip().startswith('#define') and '{' not in buf['text']:
            flush()
        elif ';' in buf['text'] and buf['text'].count('{') == buf['text'].count('}'):
            flush()

    lines = [
        '# ============================================================',
        '#  RS41-NFW Firmware Configuration',
        '#  Platform : ' + platform,
        '#  Firmware : ' + version,
        '#  Exported : ' + datetime.now().isoformat(timespec='seconds'),
        '#  A plain-text record of every option compiled into this build.',
        '# ============================================================',
    ]
    total = 0
    for sec in order:
        items = bysec[sec]
        if not items:
            continue
        width = max(len(nm) for nm, _ in items)
        lines.append('')
        lines.append('[' + sec + ']')
        for nm, v in items:
            lines.append('  ' + nm.ljust(width) + ' = ' + v)
            total += 1
    lines.append('')
    lines.append('# ' + str(total) + ' variables.')
    return '\n'.join(lines) + '\n'


def _fmt_num(v):
    if isinstance(v, float):
        # Whole-number floats print as plain integers (750.0 -> "750"), matching
        # the old behaviour. Everything else uses repr() so it round-trips at full
        # precision - factory calibration coefficients carry tiny terms like
        # 8.2e-06 that a fixed 6-decimal format would silently truncate.
        if v.is_integer() and abs(v) < 1e16:
            return str(int(v))
        return repr(v)
    return str(int(v))


def apply_config(ino: str, user_cfg: dict, platform: str) -> str:
    c = ino

    # platform defines
    c = re.sub(r'^(// )?#define RSM4x4\b[^\n]*', '// #define RSM4x4 // New PCB versions (STM32L412RBT6)', c, flags=re.MULTILINE)
    c = re.sub(r'^(// )?#define RSM4x2\b[^\n]*', '// #define RSM4x2  // Old PCB versions (STM32F100C8T6B)', c, flags=re.MULTILINE)
    if platform == 'RSM4x4':
        c = re.sub(r'^// #define RSM4x4\b', '#define RSM4x4', c, flags=re.MULTILINE, count=1)
    elif platform == 'RSM4x2':
        c = re.sub(r'^// #define RSM4x2\b', '#define RSM4x2', c, flags=re.MULTILINE, count=1)

    for key, value in user_cfg.items():
        if key.startswith('_'):
            continue

        if key in ('CALLSIGN', 'HORUS_V3_CALLSIGN'):
            c = re.sub(
                rf'^(#define\s+{re.escape(key)}\s+)"[^"]*"',
                rf'\g<1>"{value}"', c, flags=re.MULTILINE, count=1)
            continue

        if isinstance(value, bool):
            vs = 'true' if value else 'false'
            c = re.sub(
                rf'^((?:constexpr\s+)?bool\s+{re.escape(key)}\s*=\s*)(true|false)(\s*;)',
                rf'\g<1>{vs}\3', c, flags=re.MULTILINE, count=1)

        elif isinstance(value, (int, float)):
            vs = _fmt_num(value)
            # constexpr typed / plain typed
            c = re.sub(
                rf'^((?:constexpr\s+)?(?:uint8_t|uint16_t|uint32_t|int8_t|int16_t|float|double)\s+{re.escape(key)}\s*=\s*)-?[\d.]+(?:e[+-]?\d+)?f?(\s*;)',
                rf'\g<1>{vs}\2', c, flags=re.MULTILINE, count=1)
            # unsigned long
            c = re.sub(
                rf'^((?:constexpr\s+)?unsigned long\s+{re.escape(key)}\s*=\s*)\d+(\s*;)',
                rf'\g<1>{vs}\2', c, flags=re.MULTILINE, count=1)
            # unsigned int
            c = re.sub(
                rf'^((?:constexpr\s+)?unsigned int\s+{re.escape(key)}\s*=\s*)\d+(\s*;)',
                rf'\g<1>{vs}\2', c, flags=re.MULTILINE, count=1)
            # char scalar holding a number (e.g. aprsSsid)
            c = re.sub(
                rf'^((?:constexpr\s+)?char\s+{re.escape(key)}\s*=\s*)-?\d+(\s*;)',
                rf'\g<1>{vs}\2', c, flags=re.MULTILINE, count=1)
            # plain float
            c = re.sub(
                rf'^(float\s+{re.escape(key)}\s*=\s*)-?[\d.]+(\s*;)',
                rf'\g<1>{vs}\2', c, flags=re.MULTILINE, count=1)
            # plain uint8_t
            c = re.sub(
                rf'^(uint8_t\s+{re.escape(key)}\s*=\s*)\d+(\s*;)',
                rf'\g<1>{vs}\2', c, flags=re.MULTILINE, count=1)
            # frequency table written as a single value, e.g. {437.6}
            if 'FreqTable' in key:
                c = re.sub(
                    rf'^((?:constexpr\s+)?float\s+{re.escape(key)}\[\]\s*=\s*\{{)[^}}]+(\}})',
                    rf'\g<1>{vs}\2', c, flags=re.MULTILINE, count=1)

        elif isinstance(value, list):
            # factory calibration table, e.g. float factoryMatrixU[42] = { ... };
            if key in _CAL_TABLES and value:
                vs = ', '.join(_fmt_num(x) for x in value)
                c = re.sub(
                    rf'^((?:const\s+)?float\s+{re.escape(key)}\[\d*\]\s*=\s*\{{)[^}}]*(\}})',
                    rf'\g<1>{vs}\2', c, flags=re.MULTILINE, count=1)
                continue
            # frequency table with one or more entries, e.g. {437.6, 434.714, 433.8}
            if 'FreqTable' in key and value:
                vs = ', '.join(_fmt_num(x) for x in value)
                c = re.sub(
                    rf'^((?:constexpr\s+)?float\s+{re.escape(key)}\[\]\s*=\s*\{{)[^}}]*(\}})',
                    rf'\g<1>{vs}\2', c, flags=re.MULTILINE, count=1)

        elif isinstance(value, str):
            # char scalar literal (e.g. aprsSymbolOverlay = 'O'); one safe char only
            if len(value) == 1 and value not in ("'", '\\'):
                c = re.sub(
                    rf"^((?:constexpr\s+)?char\s+{re.escape(key)}\s*=\s*)'[^']'(\s*;)",
                    rf"\g<1>'{value}'\2", c, flags=re.MULTILINE, count=1)
            # char[]
            c = re.sub(
                rf'^((?:constexpr\s+)?char\s+{re.escape(key)}\[\]\s*=\s*)"[^"]*"',
                rf'\g<1>"{value}"', c, flags=re.MULTILINE, count=1)
            # String
            c = re.sub(
                rf'^(String\s+{re.escape(key)}\s*=\s*)"[^"]*"',
                rf'\g<1>"{value}"', c, flags=re.MULTILINE, count=1)

    return c


# Factory calibration tables with their exact lengths in the firmware
_CAL_TABLES = {'factoryMatrixU': 42, 'factoryCorHp': 3, 'factoryCorHt': 12}

_KEY_RE = re.compile(r'^[A-Za-z_]\w{0,63}$')
_RPM411_SERIAL_RE = re.compile(r'[A-Z][0-9]{7}')


def _is_number(v, lo=-1e38, hi=1e38):
    # Also rejects NaN, infinity and anything beyond the firmware's 32-bit floats.
    return (isinstance(v, (int, float)) and not isinstance(v, bool)
            and abs(v) < 1e38 and lo <= v <= hi)


def _is_cal_table(k, v):
    return isinstance(v, list) and len(v) == _CAL_TABLES[k] and all(_is_number(x) for x in v)


def sanitize_config(user_cfg) -> dict:
    """Clean everything coming from the browser before it ever touches the firmware
    source. Keys must look like C identifiers. Strings cannot contain quotes,
    backslashes, newlines or other control characters: those would let someone close
    the string literal early and inject arbitrary code into the build. Numbers must
    be real numbers, and frequency lists must be plausible MHz values. Anything that
    does not fit is simply dropped rather than trusted."""
    clean = {}
    if not isinstance(user_cfg, dict):
        return clean
    for k, v in user_cfg.items():
        if not isinstance(k, str) or not _KEY_RE.match(k):
            continue
        if isinstance(v, bool):
            clean[k] = v
        elif isinstance(v, int):
            clean[k] = v
        elif isinstance(v, float):
            if v != v or v in (float('inf'), float('-inf')):
                continue
            clean[k] = v
        elif isinstance(v, str):
            if len(v) > 200 or '"' in v or '\\' in v or any(ord(ch) < 32 for ch in v):
                continue
            if k == 'rpm411FactorModule' and v and not _RPM411_SERIAL_RE.fullmatch(v):
                continue
            clean[k] = v
        elif isinstance(v, list):
            # Factory calibration table: the exact number of finite floats, any magnitude.
            if k in _CAL_TABLES:
                if _is_cal_table(k, v):
                    clean[k] = [float(x) for x in v]
                continue
            nums = []
            for x in v[:16]:
                if isinstance(x, bool):
                    continue
                if isinstance(x, (int, float)) and 24.0 <= float(x) <= 1100.0:
                    nums.append(float(x))
            if nums:
                clean[k] = nums
    return clean


def extract_version(ino: str) -> str:
    m = re.search(r'NFW_VERSION.*?v(\d+)', ino) or re.search(r'Version\s+(\d+)', ino or '')
    return f'v{m.group(1)}' if m else 'v0'


def _save_subframe(serial: str, sub_bytes: bytes, result: dict):
    """Archive a factory-calibration subframe fetched from SondeHub. We keep the raw
    binary exactly as received plus the parsed coefficients, one timestamped pair per
    change, so the calibration a build was made against can always be traced back. Fetching
    the same data again adds nothing, so repeated requests cannot fill the disk. Purely
    best-effort - a failure here must never break the calibration response."""
    try:
        SUBFRAMES_DIR.mkdir(parents=True, exist_ok=True)
        if any(p.read_bytes() == sub_bytes for p in SUBFRAMES_DIR.glob(f'{serial}_*.bin')):
            return
        stamp = datetime.now().strftime('%Y-%m-%d_%H-%M-%S')
        base  = SUBFRAMES_DIR / f'{serial}_{stamp}'
        base.with_suffix('.bin').write_bytes(sub_bytes)
        base.with_suffix('.json').write_text(json.dumps(result, indent=2), encoding='utf-8')
    except Exception:
        logging.exception('could not archive subframe for %s', serial)


# ─── compile worker ─────────────────────────────────────────────────────────────

def _source_signature(fw_path: Path) -> str:
    """Fingerprint of a firmware tree (path, size and mtime of every file), so a fetch
    that changes any source is noticed, not only one that touches the .ino."""
    lines = [str(fw_path)]
    for f in sorted(p for p in fw_path.rglob('*') if p.is_file()):
        st = f.stat()
        lines.append(f'{f.relative_to(fw_path)}|{st.st_size}|{st.st_mtime_ns}')
    return hashlib.sha256('\n'.join(lines).encode()).hexdigest()


def _write_if_changed(path: Path, text: str):
    """Leave the file (and its mtime) alone when nothing changed, to keep the cache warm."""
    if not path.exists() or path.read_text(encoding='utf-8') != text:
        path.write_text(text, encoding='utf-8')


def _stage_sketch(fw_path: Path, platform: str, patched_ino: str, user_cfg: dict):
    """Put the sketch into a fixed folder per board and only rewrite the two files
    that carry config (the .ino and CONFIG.h). We copy the whole firmware tree only
    when the source actually changes, so arduino-cli can reuse its cache and skip
    rebuilding the STM32 core and the other untouched sources every time.

    Both config files are always generated from the pristine copies in fw_path, never
    from the staged ones: those still hold the previous user's settings, and any field
    missing from this request would inherit them.

    Returns (sketch_root, fresh) where fresh is True when we just re-copied."""
    plat_dir    = SKETCH_DIR / platform
    sketch_root = plat_dir / 'rs41-nfw_sonde-firmware'
    marker      = plat_dir / '.staged_from'

    sig = _source_signature(fw_path)
    fresh = (not marker.exists()) or marker.read_text() != sig or not sketch_root.exists()

    if fresh:
        marker.unlink(missing_ok=True)   # an interrupted copy must not look complete
        if sketch_root.exists():
            shutil.rmtree(sketch_root)
        shutil.copytree(fw_path, sketch_root)
        # new source means the old cache is stale, throw it away
        bp = BUILD_DIR / platform
        if bp.exists():
            shutil.rmtree(bp)
        marker.write_text(sig)

    # On v66+ the live config sits in CONFIG.h. We patch the .ino too because older
    # firmware kept everything inline there.
    _write_if_changed(sketch_root / 'rs41-nfw_sonde-firmware.ino', patched_ino)
    clean_cfg = fw_path / 'CONFIG.h'
    if clean_cfg.exists():
        _write_if_changed(sketch_root / 'CONFIG.h',
                          apply_config(clean_cfg.read_text(encoding='utf-8'), user_cfg, platform))

    return sketch_root, fresh


def do_compile(job):
    job_id   = job['id']
    platform = job['platform']
    fw_path  = Path(job['fw_path'])
    user_cfg = job['config']

    def log(msg):
        job['logs'].append(msg)
        print(msg, flush=True)

    ts = lambda: datetime.now().strftime('%H:%M:%S')
    out_tmp = TMP_DIR / uuid.uuid4().hex   # not the job id: this path ends up in the log

    try:
        job['status'] = 'running'
        log(f'[{ts()}] Compiling for {platform}...')

        ino = read_ino(fw_path)
        if not ino:
            raise RuntimeError('Cannot read .ino file')
        patched = apply_config(ino, user_cfg, platform)

        sketch_root, fresh = _stage_sketch(fw_path, platform, patched, user_cfg)
        if fresh:
            log(f'[{ts()}] Fresh source, this first build has to rebuild the core (slower).')
        else:
            log(f'[{ts()}] Reusing the build cache, only your config gets recompiled.')

        build_path = BUILD_DIR / platform
        build_path.mkdir(parents=True, exist_ok=True)
        out_tmp.mkdir(parents=True, exist_ok=True)

        cmd = [
            'arduino-cli', 'compile',
            '--fqbn', FQBN[platform],
            '--build-path', str(build_path),   # reused between builds, this is the cache
            '--output-dir', str(out_tmp),
            str(sketch_root),
        ]
        log(f'[{ts()}] {" ".join(cmd)}')

        proc = subprocess.run(cmd, capture_output=True, text=True, timeout=600)
        for line in (proc.stdout + proc.stderr).splitlines():
            log(line)
        if proc.returncode != 0:
            raise RuntimeError(f'arduino-cli exited {proc.returncode}')

        bins = list(out_tmp.glob('*.bin'))
        if not bins:
            raise RuntimeError('No .bin in output directory')

        version = extract_version(ino)
        now = datetime.now()
        stamp_file = now.strftime('%y-%m-%d_%H-%M-%S')   # goes in front of the .bin name
        stamp_dir  = f"{now.strftime('%Y-%m-%d_%H-%M-%S')}_{job_id}"   # its folder in the logs, see find_build()
        serial     = job.get('serial') or ''
        serial_tag = f'_{serial}' if serial else ''
        out_name   = f'{stamp_file}_rs41-nfw_{version}_{platform}{serial_tag}.bin'

        # keep a copy of this build: the binary, the config it was built with, and the log
        log_dir = LOGS_DIR / stamp_dir
        log_dir.mkdir(parents=True, exist_ok=True)
        final_bin = log_dir / out_name
        shutil.copyfile(bins[0], final_bin)

        cfg_src = sketch_root / 'CONFIG.h'
        if cfg_src.exists():
            shutil.copyfile(cfg_src, log_dir / 'CONFIG.h')
        else:
            shutil.copyfile(sketch_root / 'rs41-nfw_sonde-firmware.ino', log_dir / 'config.ino')

        # Record the callsigns / IDs this build transmits under, in the compile log.
        try:
            built_cfg = parse_config((cfg_src if cfg_src.exists() else sketch_root / 'rs41-nfw_sonde-firmware.ino')
                                     .read_text(encoding='utf-8'))
            log('')
            log('=== RS41-NFW identifiers (this build) ===')
            log(f"Serial            : {serial or '(none)'}")
            log(f"Horus V3 callsign : {built_cfg.get('HORUS_V3_CALLSIGN', '(default)')}")
            log(f"Horus V2 payload  : {built_cfg.get('horusPayloadId', '(default)')}")
            log(f"APRS callsign     : {built_cfg.get('aprsCall', '(default)')}")
            log(f"RTTY/Morse call   : {built_cfg.get('CALLSIGN', '(default)')}")
        except Exception:
            logging.exception('could not summarise build identifiers')

        if job['message']:
            (log_dir / 'message.txt').write_text(job['message'], encoding='utf-8')

        job.update(status='done', bin_path=str(final_bin), bin_name=out_name,
                   log_dir=str(log_dir))
        build_dirs[job_id] = log_dir
        log(f'[{ts()}] Done, built {out_name}')
        (log_dir / 'compile.log').write_text('\n'.join(job['logs']), encoding='utf-8')

    except Exception as e:
        job.update(status='error', error=str(e))
        log(f'[{ts()}] ERROR: {e}')
        try:
            fail_dir = LOGS_DIR / (datetime.now().strftime('%Y-%m-%d_%H-%M-%S') + '_FAILED')
            fail_dir.mkdir(parents=True, exist_ok=True)
            (fail_dir / 'compile.log').write_text('\n'.join(job['logs']), encoding='utf-8')
        except Exception:
            pass

    finally:
        # only the scratch output goes away, the cache/sketch/logs stay put
        shutil.rmtree(out_tmp, ignore_errors=True)
        with queue_lock:
            if job_id in queue_order:
                queue_order.remove(job_id)


def compile_worker():
    while True:
        job = compile_queue.get()
        try:
            with firmware_lock:
                do_compile(job)
        except Exception as e:
            print('Worker error:', e, flush=True)
        finally:
            compile_queue.task_done()


_BUILD_DIR_RE = re.compile(r'(\d{4}-\d\d-\d\d_\d\d-\d\d-\d\d)_([A-Za-z0-9_-]{12})')
_BUILD_BIN_RE = re.compile(r'[\d_-]+_rs41-nfw_v\d+_(RSM4x\d)(?:_([A-Z0-9]+))?\.bin')


def find_build(job_id):
    """A build by its id: one of this run, or a finished one from the logs. The id is in the
    sonde as well, so that a phone held to it can ask for its build years later."""
    if job := jobs.get(job_id):
        return job
    log_dir = build_dirs.get(job_id)
    if not log_dir:
        return None
    try:
        name = next(f.name for f in log_dir.iterdir() if _BUILD_BIN_RE.fullmatch(f.name))
        note = log_dir / 'message.txt'
        message = note.read_text(encoding='utf-8') if note.exists() else ''
    except (OSError, StopIteration):
        return None
    platform, serial = _BUILD_BIN_RE.fullmatch(name).groups()
    created = datetime.strptime(log_dir.name[:19], '%Y-%m-%d_%H-%M-%S').astimezone().isoformat()
    return {'id': job_id, 'status': 'done', 'platform': platform, 'serial': serial or '', 'message': message,
            'bin_name': name, 'bin_path': str(log_dir / name), 'log_dir': str(log_dir), 'error': None,
            'created': created, 'logs': []}


# ─── routes ────────────────────────────────────────────────────────────────────

@app.route('/')
@app.route('/index.html')   # otherwise the static route would serve it without a nonce
def serve_index():
    # Fill in the address of the static files, the CSP nonce and the optional analytics
    # snippet, whose scripts need the nonce too.
    g.csp_nonce = secrets.token_urlsafe(16)
    html = (Path(app.static_folder) / 'index.html').read_text(encoding='utf-8')
    html = html.replace('__ASSETS__', f'assets/{_assets_version()}')
    if ANALYTICS_HEAD:
        snippet = re.sub(r'<script\b(?![^>]*\bnonce=)', '<script nonce="__CSP_NONCE__"',
                         ANALYTICS_HEAD, flags=re.IGNORECASE)
        html = html.replace('</head>', snippet + '\n</head>', 1)
    return app.response_class(html.replace('__CSP_NONCE__', g.csp_nonce), mimetype='text/html')


@app.route('/assets/<version>/<path:name>')
def serve_asset(version, name):
    # A page from before an update still gets its file, only without permission to keep it.
    if name == 'index.html':
        abort(404)
    resp = send_from_directory(app.static_folder, name)
    g.asset_path = os.path.join(app.static_folder, name)
    g.asset_is_current = version == _assets_version()
    return resp


@app.route('/api/captcha')
def api_captcha():
    _purge_tokens()
    text  = ''.join(secrets.choice(CAPTCHA_CHARS) for _ in range(6))
    try:
        image = _render_captcha(text)
    except Exception:
        logging.exception('captcha rendering failed (is Pillow installed?)')
        return jsonify(ok=False, error='Human verification is temporarily unavailable'), 503
    token = secrets.token_hex(16)
    with _captcha_lock:
        _put_bounded(_captchas, MAX_CAPTCHAS, token, {'a': text, 'e': time.time() + CAPTCHA_TTL})
    return jsonify(ok=True, token=token, image=image)


@app.route('/api/verify', methods=['POST'])
def api_verify():
    body   = request.get_json(silent=True) or {}
    if not isinstance(body, dict):
        body = {}
    token  = str(body.get('token') or '')
    answer = str(body.get('answer') or '').strip().upper()
    with _captcha_lock:
        rec = _captchas.pop(token, None)
    if not rec or rec['e'] < time.time() or rec['a'] != answer:
        return jsonify(ok=False, error='Incorrect code, please try again'), 400
    auth = secrets.token_hex(16)
    with _captcha_lock:
        _put_bounded(_auth_tokens, MAX_AUTH, auth, time.time() + AUTH_TTL)
    return jsonify(ok=True, auth=auth, expires_in=AUTH_TTL)


@app.route('/api/status')
def api_status():
    fw_path = firmware_state.get('path')
    version = None
    if fw_path:
        ino = read_ino(Path(fw_path))
        if ino:
            version = extract_version(ino)
    return jsonify(
        source=firmware_state.get('source'),
        version=version,
        l412_installed=firmware_state.get('l412_installed', False),
        ready=bool(fw_path and Path(fw_path).exists()),
        upload_enabled=ALLOW_ZIP_UPLOAD,
    )


@app.route('/api/firmware/fetch', methods=['POST'])
@_exclusive_firmware
def api_fetch():
    repo_dir = REPOS_DIR / 'rs41-nfw'
    try:
        if repo_dir.exists():
            r = subprocess.run(['git', 'pull'], cwd=repo_dir,
                               capture_output=True, text=True, timeout=120)
        else:
            r = subprocess.run(['git', 'clone', '--depth=1', GITHUB_REPO, str(repo_dir)],
                               capture_output=True, text=True, timeout=120)
        if r.returncode != 0:
            return jsonify(ok=False, error=(r.stderr or r.stdout).strip()), 500

        fw_path = repo_dir / 'rs41-nfw_sonde-firmware'
        if not fw_path.exists():
            return jsonify(ok=False, error='sonde-firmware folder not found'), 500

        firmware_state.update(source='github', path=str(fw_path))
        _save_state()

        ok, vmsg = install_l412_variant(repo_dir)
        if not ok:
            return jsonify(ok=False, error=f'Repo fetched but variant install failed: {vmsg}'), 500

        ino = read_ino(fw_path)
        version = extract_version(ino) if ino else 'unknown'
        return jsonify(ok=True, version=version, variant_msg=vmsg)

    except subprocess.TimeoutExpired:
        return jsonify(ok=False, error='Git timed out'), 500
    except Exception as e:
        return jsonify(ok=False, error=str(e)), 500


@app.route('/api/firmware/upload', methods=['POST'])
@_exclusive_firmware
def api_upload():
    if not ALLOW_ZIP_UPLOAD:
        return jsonify(ok=False, error='ZIP upload is disabled on this server'), 403
    request.max_content_length = MAX_UPLOAD_BYTES
    if 'file' not in request.files:
        return jsonify(ok=False, error='No file'), 400
    f = request.files['file']
    if not f.filename.endswith('.zip'):
        return jsonify(ok=False, error='Must be a .zip'), 400

    upload_dir = REPOS_DIR / 'upload'
    if upload_dir.exists():
        shutil.rmtree(upload_dir)
    upload_dir.mkdir(parents=True)

    zip_path = upload_dir / 'fw.zip'
    f.save(str(zip_path))
    try:
        with zipfile.ZipFile(zip_path) as zf:
            dest = upload_dir.resolve()
            total = 0
            for info in zf.infolist():
                # Zip-slip guard: every entry must resolve to inside upload_dir.
                target = (upload_dir / info.filename).resolve()
                if target != dest and dest not in target.parents:
                    return jsonify(ok=False, error='Unsafe path in zip'), 400
                total += info.file_size
                if total > 200 * 1024 * 1024:   # zip-bomb guard on uncompressed size
                    return jsonify(ok=False, error='Zip contents too large'), 400
            zf.extractall(upload_dir)
    except zipfile.BadZipFile:
        return jsonify(ok=False, error='Not a valid .zip file (it may be corrupted or incomplete)'), 400
    except Exception as e:
        return jsonify(ok=False, error='Could not extract the zip: ' + str(e)), 400

    inos = list(upload_dir.rglob('rs41-nfw_sonde-firmware.ino'))
    if not inos:
        return jsonify(ok=False, error='rs41-nfw_sonde-firmware.ino was not found inside the zip. '
                                       'Zip the rs41-nfw_sonde-firmware folder (or the whole repo), not just CONFIG.h.'), 400

    fw_path = inos[0].parent
    firmware_state.update(source='upload', path=str(fw_path))
    _save_state()
    ino = read_ino(fw_path)
    version = extract_version(ino) if ino else 'unknown'
    return jsonify(ok=True, version=version)


@app.route('/api/config')
def api_config():
    fw_path = firmware_state.get('path')
    if not fw_path:
        return jsonify(ok=False, error='No firmware loaded'), 400
    src = read_config_source(Path(fw_path))
    if not src:
        return jsonify(ok=False, error='Cannot read firmware config'), 500
    return jsonify(ok=True, config=parse_config(src))


_SERIAL_RE = re.compile(r'^[A-Za-z][A-Za-z0-9]{3,11}$')

# SondeHub accepts uploads from anyone, so nothing it returns is trusted. The same goes for
# cal.json files cached by older releases, which stored these fields unchecked.
_CAL_TEXT_RE = re.compile(r'[A-Za-z0-9][A-Za-z0-9 ._+/-]{0,23}')
_CAL_TIME_RE = re.compile(r'[0-9T:.+Z-]{10,40}')
_CAL_KEY_RE  = re.compile(r'factory[A-Za-z0-9]{1,40}|cpuTempSensorVoltageAt25degC')


def _cal_text(v, pattern=_CAL_TEXT_RE):
    """v if it is a short plain string, otherwise None."""
    v = v.strip() if isinstance(v, str) else ''
    return v if pattern.fullmatch(v) else None


def _clean_sonde_cal(rec, serial):
    """Rebuild a calibration record from known, checked fields only. Descriptive fields
    that look wrong are dropped. A wrong coefficient rejects the whole record (None),
    because a build must never silently mix factory and default calibration."""
    if not isinstance(rec, dict) or not isinstance(rec.get('cal'), dict) or not rec['cal']:
        return None
    for k, v in rec['cal'].items():
        if not _CAL_KEY_RE.fullmatch(k):
            return None
        if not (_is_cal_table(k, v) if k in _CAL_TABLES else _is_number(v)):
            return None

    rpm = rec.get('rpm411') if isinstance(rec.get('rpm411'), dict) else {}
    if not (_cal_text(rpm.get('module'), _RPM411_SERIAL_RE) and _is_number(rpm.get('factor'), 0.99, 1.01)):
        rpm = None

    telem = rec.get('telemetry') if isinstance(rec.get('telemetry'), dict) else {}
    snapshot = {
        'temp':           telem.get('temp') if _is_number(telem.get('temp'), -150, 150) else None,
        'humidity':       telem.get('humidity') if _is_number(telem.get('humidity'), -50, 200) else None,
        'datetime':       _cal_text(telem.get('datetime'), _CAL_TIME_RE),
        'subtype':        _cal_text(telem.get('subtype')),
        'rs41_mainboard': _cal_text(telem.get('rs41_mainboard')),
    }
    return {
        'serial':    _cal_text(rec.get('serial'), _SERIAL_RE) or serial,
        'cal':       rec['cal'],
        'rpm411':    rpm and {'module': rpm['module'].strip(), 'factor': rpm['factor']},
        'mainboard': _cal_text(rec.get('mainboard')),
        'variant':   _cal_text(rec.get('variant')),
        'telemetry': {k: v for k, v in snapshot.items() if v is not None},
        'fetched':   _cal_text(rec.get('fetched'), _CAL_TIME_RE),
    }


def _read_cal_cache(path, serial):
    """The cached calibration for a serial, or None if missing, damaged or invalid."""
    try:
        return _clean_sonde_cal(json.loads(path.read_text(encoding='utf-8')), serial)
    except (OSError, ValueError):
        return None


@app.route('/api/sonde_cal/<serial>')
def api_sonde_cal(serial):
    """Fetch a sonde's factory PTU calibration from SondeHub by serial number,
    map it to the firmware's factory* coefficients, cache it in the per-serial
    library, and return it for the Firmware Builder (sensor calibration mode 2)."""
    if not _is_verified():
        return jsonify(ok=False, error='Human verification required', need_captcha=True), 401

    serial = (serial or '').strip().upper()
    if not _SERIAL_RE.match(serial):
        return jsonify(ok=False, error='Invalid serial number format.'), 400

    # Import lazily so a missing optional dep never breaks the rest of the app.
    try:
        from rs41_subframe import (download_subframe_data, RS41Subframe,
                                    extract_firmware_cal, extract_rpm411, validate_cal)
    except Exception as e:
        logging.exception('rs41_subframe import failed')
        return jsonify(ok=False, error='Calibration module unavailable on the server.'), 500

    cache = SONDES_DIR / serial / 'cal.json'

    if not _sondehub_slots.acquire(blocking=False):
        return jsonify(ok=False, error='Other calibrations are being downloaded, '
                                       'please try again in a moment'), 503
    try:
        sub_bytes, telem = download_subframe_data(serial)
    except requests.exceptions.RequestException as e:
        # Network/SondeHub problem - fall back to a cached copy if we have one.
        cached = _read_cal_cache(cache, serial)
        if cached:
            return jsonify(ok=True, cached=True, **cached)
        return jsonify(ok=False, error=f'Could not reach SondeHub: {e}'), 502
    except Exception:
        logging.exception('subframe download failed')
        return jsonify(ok=False, error='Unexpected error contacting SondeHub.'), 502
    finally:
        _sondehub_slots.release()

    if not sub_bytes:
        cached = _read_cal_cache(cache, serial)
        if cached:
            return jsonify(ok=True, cached=True, **cached)
        return jsonify(ok=False, error='No calibration subframe found on SondeHub for '
                                       f'serial {serial}. The sonde may never have been '
                                       'received, or it is not an RS41.'), 404

    try:
        sub = RS41Subframe(raw_bytes=sub_bytes)
    except Exception as e:
        return jsonify(ok=False, error=f'Subframe could not be parsed: {e}'), 422

    ok, msg = validate_cal(sub.data)
    if not ok:
        return jsonify(ok=False, error=f'Calibration looks invalid: {msg}'), 422

    fw_cal = extract_firmware_cal(sub.data)

    result = _clean_sonde_cal({
        'serial': sub.data.get('serial'),
        'cal': fw_cal,
        'rpm411': extract_rpm411(sub.data),
        'mainboard': sub.data.get('mainboard_version'),
        'variant': sub.data.get('variant'),
        'telemetry': telem,   # a small sanity snapshot is kept from this frame
        'fetched': datetime.now().isoformat(timespec='seconds'),
    }, serial)
    if not result:
        return jsonify(ok=False, error='Calibration looks invalid: corrupt coefficients.'), 422

    # Persist into the per-serial library (best effort - never fail the request on IO).
    try:
        (SONDES_DIR / serial).mkdir(parents=True, exist_ok=True)
        cache.write_text(json.dumps(result, indent=2), encoding='utf-8')
    except Exception:
        logging.exception('could not write sonde cal cache')

    # Archive the raw subframe to the server logs so every fetched calibration is on record.
    _save_subframe(serial, sub_bytes, result)

    return jsonify(ok=True, cached=False, **result)


@app.route('/api/compile', methods=['POST'])
def api_compile():
    if not _is_verified():
        return jsonify(ok=False, error='Human verification required', need_captcha=True), 401
    fw_path = firmware_state.get('path')
    if not fw_path or not Path(fw_path).exists():
        return jsonify(ok=False, error='No firmware loaded'), 400

    body = request.get_json(silent=True)
    if not isinstance(body, dict):
        return jsonify(ok=False, error='Invalid request'), 400
    platform = body.get('platform', 'RSM4x4')
    if not isinstance(platform, str) or platform not in FQBN:
        return jsonify(ok=False, error='Unknown platform'), 400
    config = body.get('config', {})
    if isinstance(config, dict) and len(config) > MAX_CONFIG_KEYS:
        return jsonify(ok=False, error='Too many settings'), 400

    # Optional sonde serial, tagged onto the output filename so a build made for a
    # specific sonde is identifiable at a glance. Kept loose (may be blank) and always
    # filtered to plain filename-safe characters.
    serial = re.sub(r'[^A-Za-z0-9]', '', str(body.get('serial', '') or ''))[:12].upper()

    # For whoever finds the sonde. The page that a phone opens over NFC asks for it.
    message = ''.join(c if c.isprintable() else ' ' for c in str(body.get('message') or ''))[:200].strip()

    # Whoever knows the id can download the binary and its config, so it must be unguessable.
    job_id = secrets.token_urlsafe(9)
    job = {
        'id': job_id, 'status': 'queued', 'platform': platform,
        'fw_path': fw_path, 'config': {**sanitize_config(config), 'nfwBuildId': job_id},
        'serial': serial, 'message': message,
        'logs': [], 'bin_path': None, 'bin_name': None, 'error': None,
        'log_dir': None, 'created': datetime.now().astimezone().isoformat(timespec='seconds'),
        'session': request.headers.get('X-NFW-Auth'),
    }

    with queue_lock:
        if len(queue_order) >= MAX_QUEUE:
            return jsonify(ok=False, error='Build queue is full, please try again shortly'), 429
        if sum(jobs[j]['session'] == job['session'] for j in queue_order) >= MAX_QUEUE_PER_SESSION:
            return jsonify(ok=False, error='You already have several builds in the queue, '
                                           'please wait for them to finish'), 429
        # Make room by forgetting the oldest finished builds; queued and running ones stay.
        finished = [k for k, j in jobs.items() if j['status'] in ('done', 'error')]
        for k in finished[:max(0, len(jobs) + 1 - MAX_JOBS)]:
            del jobs[k]
        jobs[job_id] = job
        queue_order.append(job_id)
        position = len(queue_order) - 1   # 0 = will run next / now
    compile_queue.put(job)

    # The verification is a session, not a single use: one captcha solve unlocks a
    # 6-hour window (AUTH_TTL) during which the user can compile repeatedly, then it
    # expires on its own. So we do NOT revoke the token here.

    return jsonify(ok=True, job_id=job_id, queue_position=position)


def _queue_counts():
    with queue_lock:
        order = list(queue_order)
    running = sum(1 for j in order if jobs.get(j, {}).get('status') == 'running')
    waiting = sum(1 for j in order if jobs.get(j, {}).get('status') == 'queued')
    return order, running, waiting


@app.route('/api/queue')
def api_queue():
    order, running, waiting = _queue_counts()
    return jsonify(ok=True, running=running, waiting=waiting, total=len(order))


@app.route('/api/job/<job_id>')
def api_job(job_id):
    job = find_build(job_id)
    if not job:
        return jsonify(ok=False, error='Not found'), 404
    order, _, waiting = _queue_counts()
    # Explicit list, so server paths and other internals never leak by accident.
    out = {k: job[k] for k in ('id', 'status', 'platform', 'serial', 'message', 'bin_name', 'error', 'created')}
    # ?from=<number of lines the page already has> saves sending the whole log every second
    out['logs'] = job['logs'][max(0, request.args.get('from', 0, type=int)):]
    # the worker takes a finished build off the list a moment after it is done
    out['queue_position'] = order.index(job_id) if job_id in order and out['status'] in ('queued', 'running') else -1
    out['queue_waiting']  = waiting
    return jsonify(ok=True, **out)


@app.route('/api/job/<job_id>/download')
def api_download(job_id):
    job = find_build(job_id)
    if not job or job['status'] != 'done':
        return jsonify(ok=False, error='Not ready'), 400
    p = Path(job['bin_path'])
    if not p.exists():
        return jsonify(ok=False, error='File missing'), 500
    return send_file(str(p), as_attachment=True, download_name=job['bin_name'],
                     mimetype='application/octet-stream')


@app.route('/api/job/<job_id>/config')
def api_job_config(job_id):
    job = find_build(job_id)
    if not job or not job.get('log_dir'):
        return jsonify(ok=False, error='Config not available'), 404
    log_dir = Path(job['log_dir'])
    src = log_dir / 'CONFIG.h'
    if not src.exists():
        src = log_dir / 'config.ino'
    if not src.exists():
        return jsonify(ok=False, error='Config not available'), 404
    version = re.search(r'_(v\d+)_', job['bin_name'])[1]     # the builder refuses the settings of older firmware
    text = export_config_text(src.read_text(encoding='utf-8'), version)
    buf = BytesIO(text.encode('utf-8'))
    buf.seek(0)
    return send_file(buf, as_attachment=True, download_name='rs41-nfw-config.txt',
                     mimetype='text/plain')


@app.route('/api/job/<job_id>/rate', methods=['POST'])
def api_job_rate(job_id):
    """Append the user's 1-5 star rating of the firmware to this build's compile.log.
    One rating per build, so the log cannot be grown by repeated requests."""
    job = jobs.get(job_id)
    if not job or not job.get('log_dir'):
        return jsonify(ok=False, error='Build not found'), 404
    body = request.get_json(silent=True) or {}
    try:
        rating = int(body.get('rating'))
    except (TypeError, ValueError):
        return jsonify(ok=False, error='Rating must be a number 1-5'), 400
    if not (1 <= rating <= 5):
        return jsonify(ok=False, error='Rating must be between 1 and 5'), 400
    with queue_lock:
        if job.get('rated'):
            return jsonify(ok=False, error='This build has already been rated'), 409
        job['rated'] = True
    log_file = Path(job['log_dir']) / 'compile.log'
    # Lead with a newline: compile.log is written without a trailing newline, so appending
    # directly would glue the rating onto the last log line.
    line = f"\n[{datetime.now().strftime('%Y-%m-%d %H:%M:%S')}] User firmware rating: {rating}/5\n"
    try:
        with open(log_file, 'a', encoding='utf-8') as f:
            f.write(line)
    except OSError:
        logging.exception('could not save rating')
        job['rated'] = False   # nothing was written, let the user try again
        return jsonify(ok=False, error='Could not save the rating'), 500
    return jsonify(ok=True, rating=rating)


app.register_blueprint(create_blueprint(SOUNDINGS_DIR, _is_verified))


def _bootstrap():
    for d in (REPOS_DIR, SKETCH_DIR, BUILD_DIR, TMP_DIR, LOGS_DIR, SUBFRAMES_DIR, SOUNDINGS_DIR):
        d.mkdir(parents=True, exist_ok=True)
    _load_state()   # restore "which firmware is loaded" marker after a restart
    for d in LOGS_DIR.iterdir():
        if m := _BUILD_DIR_RE.fullmatch(d.name):
            build_dirs[m.group(2)] = d
    # Clear transient leftovers from a previous run (keep build cache, sketch, logs).
    if TMP_DIR.exists():
        for child in TMP_DIR.iterdir():
            if child.is_dir():
                shutil.rmtree(child, ignore_errors=True)
            else:
                try: child.unlink()
                except OSError: pass
    threading.Thread(target=compile_worker, daemon=True).start()


_bootstrap()

if __name__ == '__main__':
    # Serve with waitress (a real WSGI server) when available, so the app is safe to
    # put behind a reverse proxy and exposed to the internet. It stays single-process
    # and multi-threaded, which is exactly what the in-memory build queue needs (one
    # shared queue and one worker thread). Fall back to the dev server if waitress is
    # missing, e.g. when running locally without installing it.
    try:
        from waitress import serve
        # waitress spools the whole body to disk before Flask sees it (its own limit is 1 GB)
        serve(app, host='0.0.0.0', port=5000, threads=8,
              max_request_body_size=MAX_UPLOAD_BYTES if ALLOW_ZIP_UPLOAD else MAX_JSON_BYTES)
    except ImportError:
        app.run(host='0.0.0.0', port=5000, threaded=True)
