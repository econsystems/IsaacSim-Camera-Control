"""Camera config: what the RAW sensor simulation needs, kept outside the twin USD.

The twin USD describes the camera (sensors, poses, stereo groups). The RAW format, gain,
noise and colour values come from calibration and live in a JSON, written by the
calibration tool (`calibrate run export.camera_config`) and loaded per camera. Where it is
looked for, first match wins:

1. the config picked in the window (Load config…);
2. this extension's own camera folder, `cameras/<model>/<model>.camera.json`, by the
   unit's `econ:unit:model` -- the supported config, shipped with the extension (the twin
   asset itself is published without one);
3. `<twin>.camera.json` beside the USD the unit comes from (a fresh calibration export).

Without a config a camera still previews and publishes its renderer images; it just has no
RAW sensor simulation, and the window says so.

FORMAT (`econ-camera-config/1`)::

    {"format": "econ-camera-config/1", "model": "NetraVis6L_USB",
     "sensors": {
       "<sensor id>": {
         "sensor": {"exposure_range_us": [lo, hi], "gain_range": [lo, hi]},   # the device's
         "raw":   {"size": [w, h], "bitDepth": 10, "cfa": "MONO|RGGB|BGGR|GRBG|GBRG",
                   "packing": "direct|msb_aligned", "blackLevel": 36.6},
         "gain":  {"group": "ir", "min_code": 1, "max_code": 28, "ref_code": 1,
                   "default_code": 1, "realized": {"1": 1.0, "4": 4.046, ...}},
         "noise": {"thresholds": [800, 850, 1023],
                   "per_code": {"1": {"hdrComb": 0.0991, "darkSigma": 17.462}, ...}},
         "color": {"sensor_ccm": [9 values, row-major]},
         "isp":   {"ccm": [9 values, row-major], "whiteBalance": [r, g, b], "gamma": 2.2},
         "provenance": {...}}}}

Two colour matrices: `color.sensor_ccm` is the sensor response (scene RGB -> what the sensor
records), applied in the RAW pipeline. `isp.ccm` is the display side (sensor RGB -> picture),
used by the preview's simple pipeline; the export writes the inverse of the sensor matrix.

Sensors that share `gain.group` share ONE gain slider (a stereo pair is never run at two
gains). Between measured codes, realized gain, hdrComb and darkSigma are interpolated
linearly; a capture's sidecar says when a value was interpolated.
"""
import hashlib
import json
import os
import zlib

FORMAT = "econ-camera-config/1"
SUFFIX = ".camera.json"                 # NetraVis6L_USB.usd -> NetraVis6L_USB.camera.json
PACKED_SUFFIX = ".camera.bin"           # the packed form the extension ships
PACKED_MAGIC = b"ECONCAM1"
IDENTITY_CCM = (1, 0, 0, 0, 1, 0, 0, 0, 1)
CCM_KEYS = ("Rr", "Rg", "Rb", "Gr", "Gg", "Gb", "Br", "Bg", "Bb")

_cache = {}          # file path -> (mtime, data)
_chosen = {}         # unit path -> config file path picked in the window (wins over auto)
_gain = {}           # (unit path, gain group) -> code


# ── packed form ──────────────────────────────────────────────────────────────
def _keystream(model, n):
    out = bytearray()
    block = hashlib.sha256(b"econ.camera.control/" + model.encode("utf-8")).digest()
    while len(out) < n:
        block = hashlib.sha256(block + model.encode("utf-8")).digest()
        out += block
    return bytes(out[:n])


def pack(data, model):
    """A config as the extension ships it: compressed and scrambled with the camera model.
    Not encryption -- it keeps the numbers out of plain sight, nothing more."""
    raw = zlib.compress(json.dumps(data, separators=(",", ":")).encode("utf-8"), 9)
    return PACKED_MAGIC + bytes(a ^ b for a, b in zip(raw, _keystream(model, len(raw))))


def unpack(blob, model):
    if not blob.startswith(PACKED_MAGIC):
        raise ValueError("not a packed camera config")
    body = blob[len(PACKED_MAGIC):]
    return json.loads(zlib.decompress(bytes(a ^ b for a, b in zip(body, _keystream(model, len(body))))))


# ── loading ──────────────────────────────────────────────────────────────────
def read(path):
    """The parsed config, re-read only when the file changed. Raises ValueError on a file
    that is not a camera config, so a wrong pick is reported, not half-applied."""
    path = os.path.abspath(os.path.expanduser(path))
    mtime = os.path.getmtime(path)
    hit = _cache.get(path)
    if hit and hit[0] == mtime:
        return hit[1]
    if path.endswith(PACKED_SUFFIX):
        with open(path, "rb") as f:
            data = unpack(f.read(), os.path.basename(path)[:-len(PACKED_SUFFIX)])
    else:
        with open(path) as f:
            data = json.load(f)
    if data.get("format") != FORMAT:
        raise ValueError(f"{path} is not a camera config (format {data.get('format')!r}, "
                         f"expected {FORMAT!r})")
    if not isinstance(data.get("sensors"), dict) or not data["sensors"]:
        raise ValueError(f"{path} has no sensors")
    _cache[path] = (mtime, data)
    return data


def auto_path(prim):
    """`<twin>.camera.json` beside the USD layer the unit comes from, if it exists.

    The unit prim's composed definition is walked from the strongest layer to the weakest;
    the first layer with a matching config beside it wins, so a scene that references the
    twin finds the twin's own config."""
    try:
        stack = prim.GetPrimStack()
    except Exception:                                      # pragma: no cover
        return None
    seen = set()
    for spec in stack:
        real = getattr(spec.layer, "realPath", "") or ""
        if not real or real in seen:
            continue
        seen.add(real)
        base = os.path.splitext(real)[0]
        for cand in (base + SUFFIX, os.path.join(os.path.dirname(real), "calibration",
                                                 os.path.basename(base) + SUFFIX)):
            if os.path.isfile(cand):
                return cand
    return None


CAMERAS_DIR = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "..", "..", "cameras")


def camera_folder(model):
    """This extension's folder for a camera model (configs, test scripts), or None."""
    if not model:
        return None
    d = os.path.normpath(os.path.join(CAMERAS_DIR, model))
    return d if os.path.isdir(d) else None


def bundled_path(model):
    """The sensor model shipped with this extension for a camera model, if any:
    `cameras/<model>/<model>.camera.bin` (or a plain `.camera.json` there)."""
    d = camera_folder(model)
    if not d:
        return None
    for suffix in (PACKED_SUFFIX, SUFFIX):
        cand = os.path.join(d, model + suffix)
        if os.path.isfile(cand):
            return cand
    return None


def choose(unit_path, path):
    """Use this config for this unit (the window's Load config…). Validates first."""
    read(path)
    _chosen[unit_path] = os.path.abspath(os.path.expanduser(path))
    for key in [k for k in _gain if k[0] == unit_path]:
        _gain.pop(key)                                  # new config, new default gains


def path_for(unit_path, prim, model=""):
    return _chosen.get(unit_path) or bundled_path(model) or auto_path(prim)


def attach(unit_info, prim):
    """Fill each sensor's raw / noise / isp / gain / color / limits from the unit's config.
    A sensor without a config entry gets no RAW block; `unit_info.config_issue` says why.
    Returns the config path or None."""
    unit_info.config_path, unit_info.config_issue = None, ""
    for s in unit_info.sensors:
        s.raw, s.noise, s.isp, s.gain, s.color, s.limits = {}, {}, {}, {}, {}, {}
        s.unit_path = unit_info.path
    path = path_for(unit_info.path, prim, getattr(unit_info, "model", ""))
    if not path:
        unit_info.config_issue = "no sensor model for this camera model"
        return None
    try:
        data = read(path)
    except Exception as exc:
        unit_info.config_issue = f"sensor model not usable: {exc}"
        return None
    unit_info.config_path = path
    missing = []
    for s in unit_info.sensors:
        entry = data["sensors"].get(s.id)
        if not entry:
            missing.append(s.id)
            continue
        s.raw = dict(entry.get("raw") or {})
        s.noise = dict(entry.get("noise") or {})
        s.isp = dict(entry.get("isp") or {})
        s.color = dict(entry.get("color") or {})
        s.limits = dict(entry.get("sensor") or {})   # device control ranges (not the
                                                     # calibrated gain range: gain.min/max)
        s.gain = dict(entry.get("gain") or {})
    if missing:
        unit_info.config_issue = (f"{os.path.basename(path)} has no entry for "
                                  f"{', '.join(missing)} -- no RAW for "
                                  f"{'it' if len(missing) == 1 else 'them'}")
    return path


# ── gain ─────────────────────────────────────────────────────────────────────
def gain_group(sensor):
    return (getattr(sensor, "gain", None) or {}).get("group") or sensor.id


def gain_range(sensor):
    g = getattr(sensor, "gain", None) or {}
    codes = sorted(float(c) for c in (g.get("realized") or {"1": 1}))
    lo = float(g.get("min_code", codes[0]))
    hi = float(g.get("max_code", codes[-1]))
    return lo, hi, float(g.get("default_code", g.get("ref_code", lo)))


def gain_code(sensor):
    unit = getattr(sensor, "unit_path", "")
    code = _gain.get((unit, gain_group(sensor)))
    return gain_range(sensor)[2] if code is None else code


def set_gain(unit_path, group, code):
    _gain[(unit_path, group)] = float(code)


def _interp(table, x):
    """Linear inside the table; the nearest end outside (the slider never goes there)."""
    pts = sorted((float(k), float(v)) for k, v in table.items())
    if not pts:
        raise ValueError("empty table")
    if x <= pts[0][0]:
        return pts[0][1], x != pts[0][0]
    if x >= pts[-1][0]:
        return pts[-1][1], x != pts[-1][0]
    for (x0, y0), (x1, y1) in zip(pts, pts[1:]):
        if x0 <= x <= x1:
            if x == x0:
                return y0, False
            if x == x1:
                return y1, False
            return y0 + (y1 - y0) * (x - x0) / (x1 - x0), True
    return pts[-1][1], True                                  # pragma: no cover


def params_at(sensor, code=None):
    """The RAW pipeline's runtime parameters for this sensor at a gain code.

    signal: CCM x r with r = realized(code) / realized(ref) -- r x identity on a mono sensor,
    which the pipeline passes through as a pure gain; shot and dark noise: that code's
    hdrComb and darkSigma. Raises ValueError if the sensor has no config entry."""
    if not getattr(sensor, "raw", None):
        raise ValueError(f"sensor {sensor.id!r} has no camera config entry")
    code = gain_code(sensor) if code is None else float(code)
    g, n = sensor.gain or {}, sensor.noise or {}
    color = getattr(sensor, "color", None) or {}
    realized = g.get("realized") or {"1": 1.0}
    ref = float(g.get("ref_code", 1))
    gr, gr_i = _interp(realized, code)
    g0, _ = _interp(realized, ref)
    r = gr / g0
    per = n.get("per_code") or {}
    calibrated = bool(per)
    if per:
        h, h_i = _interp({k: v["hdrComb"] for k, v in per.items()}, code)
        d, d_i = _interp({k: v["darkSigma"] for k, v in per.items()}, code)
    else:
        # no noise tables yet (a camera before calibration): neutral noise, flagged in
        # gain.calibrated
        hc = n.get("hdrCombination") or [(1.0, 0)]
        h, h_i = float(hc[0][0]), False
        d, d_i = float(n.get("darkSigma", 0.0)), False
    bits = int(sensor.raw.get("bitDepth", 10))
    thresholds = n.get("thresholds") or [800, 850, (1 << bits) - 1]
    base_ccm = color.get("sensor_ccm") or IDENTITY_CCM     # the SENSOR side, never isp.ccm
    return {
        "ccm": {k: float(v) * r for k, v in zip(CCM_KEYS, base_ccm)},
        "dark_sigma": float(d), "dark_sigma_base": float(d),
        "hdrcomb": [(float(h), int(t)) for t in thresholds],
        "hdrcomb_base": [(float(h), int(t)) for t in thresholds],
        "sigma_pre": float(n.get("sigmaPre", 0.0)),
        "sigma_post": float(n.get("sigmaPost", 0.0)),
        "cfa_semantic": sensor.raw.get("cfa", "GRBG"),
        "cfa_maximal_value": (1 << bits) - 1,
        "r": float(r),
        "gain": {"code": code, "realized": float(gr), "ref_code": ref, "r": float(r),
                 "hdrComb": float(h), "darkSigma": float(d),
                 "interpolated": bool(gr_i or h_i or d_i), "calibrated": calibrated},
    }
