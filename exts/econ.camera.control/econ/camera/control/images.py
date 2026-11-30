"""Reading the pipeline's files, and the images derived from them.

  IR:   comp (uint16 mono RAW) -> rectify -> rectified IR   (no demosaic: it is mono)
  RGB:  isp  (uint16 RGBA)     -> 8-bit RGB                 (the pipeline's ISP stage)
        comp (Bayer RAW)       -> simple_isp                (where the ISP cannot run)

Rectification uses the twin's `econ:rectified:*` intrinsics, size and rotation, mapped
through the camera's OpenCV fisheye lens model (OpenCV's fisheye.initUndistortRectifyMap in
numpy).
"""
import numpy as np

RAW_BITS_IN_CONTAINER = 16


def read_raw(path, width, height):
    """The `comp` stage: uint16, one channel, MSB-aligned in a 16-bit container."""
    a = np.fromfile(path, dtype=np.uint16)
    if a.size != width * height:
        raise ValueError(f"{path}: {a.size} uint16, expected {width}x{height}={width*height}")
    return a.reshape(height, width)


def read_isp(path, width, height):
    """The `isp` stage: uint16 RGBA."""
    a = np.fromfile(path, dtype=np.uint16)
    if a.size != width * height * 4:
        raise ValueError(f"{path}: {a.size} uint16, expected {width}x{height}x4")
    return a.reshape(height, width, 4)


def to_code_values(raw, bit_depth=10):
    """Container value -> the sensor's own code values (DN), i.e. undo the MSB alignment."""
    shift = RAW_BITS_IN_CONTAINER - int(bit_depth)
    return (raw >> shift) if shift > 0 else raw


def dn_preview(dn, bit_depth=10, black_level=0.0, gamma=1.0 / 2.2):
    """8-bit display view of an image in code values (black level removed, gamma)."""
    dn = dn.astype(np.float32)
    top = float((1 << int(bit_depth)) - 1)
    x = np.clip((dn - float(black_level or 0.0)) / max(1.0, top - float(black_level or 0.0)), 0, 1)
    if gamma and gamma != 1.0:
        x = x ** gamma
    return (x * 255.0 + 0.5).astype(np.uint8)


def isp_preview(isp):
    """8-bit RGB from the pipeline's uint16 RGBA ISP output."""
    return (isp[:, :, :3] >> 8).astype(np.uint8)


# ── colour where the ISP program cannot run (it ships on x86_64 only) ─────────
# demosaic, white balance, colour matrix, gamma -- not the device ISP, and labelled so
_BAYER_PHASE = {          # (row, col) offsets of R and B inside the 2x2 cell
    "RGGB": ((0, 0), (1, 1)), "BGGR": ((1, 1), (0, 0)),
    "GRBG": ((0, 1), (1, 0)), "GBRG": ((1, 0), (0, 1)),
}


def simple_isp(mosaic, pattern, bit_depth=10, white_balance=(1.0, 1.0, 1.0),
               ccm=None, gamma=2.2):
    """Bayer mosaic (code values) -> 8-bit RGB at half resolution: one pixel per 2x2
    cell (R, mean of the two G, B), so no interpolation correlates neighbouring pixels."""
    key = str(pattern).strip().upper()
    if key not in _BAYER_PHASE:
        return None
    (r_r, r_c), (b_r, b_c) = _BAYER_PHASE[key]
    m = mosaic.astype(np.float32)
    top = float((1 << int(bit_depth)) - 1)
    r = m[r_r::2, r_c::2]
    b = m[b_r::2, b_c::2]
    g = 0.5 * (m[0::2, 1::2] + m[1::2, 0::2]) if key in ("RGGB", "BGGR") else \
        0.5 * (m[0::2, 0::2] + m[1::2, 1::2])
    h = min(r.shape[0], g.shape[0], b.shape[0])
    w = min(r.shape[1], g.shape[1], b.shape[1])
    rgb = np.stack([r[:h, :w], g[:h, :w], b[:h, :w]], axis=-1) / max(1.0, top)
    # highlight clip: a cell with a saturated channel has lost its colour (colour-correcting
    # it would tint it), so it renders white
    saturated = (rgb >= 1.0 - 0.5 / max(1.0, top)).any(axis=-1)
    wb = np.asarray(white_balance, dtype=np.float32).reshape(1, 1, 3)
    rgb = np.clip(rgb * wb, 0.0, 1.0)
    if ccm is not None and len(ccm) == 9:
        mat = np.asarray(ccm, dtype=np.float32).reshape(3, 3)
        if not np.allclose(mat, np.eye(3)):
            rgb = np.clip(rgb @ mat.T, 0.0, 1.0)
    rgb[saturated] = 1.0
    if gamma and gamma > 0:
        rgb = rgb ** (1.0 / float(gamma))
    return (rgb * 255.0 + 0.5).astype(np.uint8)


def thumb(img, max_width=260):
    """Stride an image down to at most `max_width` pixels wide, for display."""
    h, w = img.shape[:2]
    step = max(1, int(np.ceil(w / float(max_width))))
    return img[::step, ::step]


def to_rgba_bytes(img):
    """Anything 8-bit (H,W) or (H,W,3) -> packed RGBA bytes for a ui.ByteImageProvider."""
    if img.ndim == 2:
        img = np.repeat(img[:, :, None], 3, axis=2)
    h, w = img.shape[:2]
    out = np.empty((h, w, 4), dtype=np.uint8)
    out[:, :, :3] = img[:, :, :3]
    out[:, :, 3] = 255
    return out.tobytes(), w, h


# ── rectification ─────────────────────────────────────────────────────────────
class RectifyMap:
    """The rectified-pixel -> raw-pixel mapping for one camera, built once and reused."""

    def __init__(self, map_x, map_y, size):
        self.map_x = map_x
        self.map_y = map_y
        self.size = size                       # (width, height) of the rectified image

    def apply(self, img):
        """Bilinear sample; pixels outside the raw image come back 0."""
        h, w = img.shape[:2]
        x, y = self.map_x, self.map_y
        x0 = np.floor(x).astype(np.int32)
        y0 = np.floor(y).astype(np.int32)
        fx = (x - x0).astype(np.float32)
        fy = (y - y0).astype(np.float32)
        ok = (x0 >= 0) & (y0 >= 0) & (x0 < w - 1) & (y0 < h - 1)
        x0c = np.clip(x0, 0, w - 2)
        y0c = np.clip(y0, 0, h - 2)
        src = img.astype(np.float32)
        top = src[y0c, x0c] * (1 - fx) + src[y0c, x0c + 1] * fx
        bot = src[y0c + 1, x0c] * (1 - fx) + src[y0c + 1, x0c + 1] * fx
        out = (top * (1 - fy) + bot * fy) * ok
        return out.astype(img.dtype)


def rectify_map(sensor, cam_prim):
    """The rectify map for this sensor, or None without `econ:rectified` data or a lens model."""
    rect = getattr(sensor, "rectified", None)
    if not rect or "intrinsics" not in rect or "size" not in rect:
        return None
    lens = _lens_params(cam_prim)
    if lens is None:
        return None
    fx_r, fy_r, cx_r, cy_r = (float(v) for v in rect["intrinsics"])
    w_r, h_r = (int(v) for v in rect["size"])
    rot = rect.get("rotation")
    R = (np.array([[float(rot[i][j]) for j in range(3)] for i in range(3)])
         if rot is not None else np.eye(3))       # a Gf.Matrix3d indexes [row][col]

    u, v = np.meshgrid(np.arange(w_r, dtype=np.float64),
                       np.arange(h_r, dtype=np.float64))
    rays = np.stack([(u - cx_r) / fx_r, (v - cy_r) / fy_r, np.ones_like(u)], axis=-1)
    cam = rays @ R                                  # R^T applied on the right, as OpenCV does
    x, y, z = cam[..., 0], cam[..., 1], cam[..., 2]

    if lens["model"] == "opencvPinhole":
        map_x, map_y = _project_pinhole(lens, x, y, z)
    else:
        r = np.sqrt(x * x + y * y)
        theta = np.arctan2(r, z)
        k1, k2, k3, k4 = lens["k"]
        t2 = theta * theta
        theta_d = theta * (1.0 + k1 * t2 + k2 * t2 ** 2 + k3 * t2 ** 3 + k4 * t2 ** 4)
        scale = np.where(r > 1e-12, theta_d / np.maximum(r, 1e-12), 1.0)
        map_x = lens["fx"] * x * scale + lens["cx"]
        map_y = lens["fy"] * y * scale + lens["cy"]
    behind = z <= 0                                 # rays the lens cannot see at all
    map_x = np.where(behind, -1.0, map_x)
    map_y = np.where(behind, -1.0, map_y)
    return RectifyMap(map_x.astype(np.float32), map_y.astype(np.float32), (w_r, h_r))


def _project_pinhole(lens, x, y, z):
    """OpenCV pinhole projection with the rational, tangential and thin-prism terms
    (what cv2.projectPoints does with k1..k6, p1, p2, s1..s4)."""
    zs = np.where(z > 1e-12, z, 1e-12)
    xp, yp = x / zs, y / zs
    r2 = xp * xp + yp * yp
    r4, r6 = r2 * r2, r2 * r2 * r2
    k1, k2, k3, k4, k5, k6 = lens["k"]
    p1, p2 = lens["p"]
    s1, s2, s3, s4 = lens["s"]
    radial = (1.0 + k1 * r2 + k2 * r4 + k3 * r6) / (1.0 + k4 * r2 + k5 * r4 + k6 * r6)
    xd = xp * radial + 2 * p1 * xp * yp + p2 * (r2 + 2 * xp * xp) + s1 * r2 + s2 * r4
    yd = yp * radial + p1 * (r2 + 2 * yp * yp) + 2 * p2 * xp * yp + s3 * r2 + s4 * r4
    return lens["fx"] * xd + lens["cx"], lens["fy"] * yd + lens["cy"]


def _lens_params(prim):
    """The camera's lens from its lens schema: opencvFisheye (k1..k4), opencvPinhole
    (k1..k6, p1, p2, s1..s4), or an ideal ftheta (k1 = 1/fx, the same equidistant
    projection as a fisheye with k = 0). None for anything else."""
    if not prim or not prim.IsValid():
        return None
    m = prim.GetAttribute("omni:lensdistortion:model")
    model = str(m.Get()) if m and m.Get() else None

    def get(n):
        a = prim.GetAttribute(f"omni:lensdistortion:{model}:{n}")
        return a.Get() if a else None

    def ks(names):
        return [float(get(n) or 0.0) for n in names]

    if model in ("opencvFisheye", "opencvPinhole"):
        out = {"model": model, "fx": float(get("fx")), "fy": float(get("fy")),
               "cx": float(get("cx")), "cy": float(get("cy"))}
        if model == "opencvFisheye":
            out["k"] = ks(("k1", "k2", "k3", "k4"))
        else:
            out["k"] = ks(("k1", "k2", "k3", "k4", "k5", "k6"))
            out["p"] = ks(("p1", "p2"))
            out["s"] = ks(("s1", "s2", "s3", "s4"))
        return out
    if model == "ftheta":
        k1 = float(get("k1") or 0.0)
        if not k1:
            return None
        c = get("opticalCenter") or (0.0, 0.0)
        fx = 1.0 / k1
        return {"model": "opencvFisheye", "fx": fx, "fy": fx, "cx": float(c[0]),
                "cy": float(c[1]), "k": [0.0, 0.0, 0.0, 0.0]}
    return None
