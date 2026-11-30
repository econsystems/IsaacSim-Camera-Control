"""CFA pattern -> the sensor plugin's per-cell colour-filter vectors. Pure Python.

Bayer patterns (GRBG, RGGB, BGGR, GBRG) give a one-hot [r, g, b] vector per 2x2 cell. A
mono sensor (MONO) gets the same vector on all four cells, so its RAW has no 2x2 pattern.
"""

# Cell keys Cf00/Cf01/Cf10/Cf11 = (row, col) within the repeating 2x2 Bayer
# tile. Each maps to a one-hot [R, G, B] vector.
_CFA_LAYOUTS = {
    "GRBG": ("G", "R", "B", "G"),
    "RGGB": ("R", "G", "G", "B"),
    "BGGR": ("B", "G", "G", "R"),
    "GBRG": ("G", "B", "R", "G"),
}

# What each mono pixel takes from the rendered RGB. Equal weights keep a neutral scene's
# level; a measured spectral response can be given per camera as `mono_response`.
MONO_DEFAULT_RESPONSE = [1.0 / 3.0, 1.0 / 3.0, 1.0 / 3.0]

# The plugin accepts only Bayer tokens for colorFilterArrayCfaSemantic (MONO produces no
# RAW), so a mono sensor declares this token; its identical cell vectors make it mono.
MONO_SEMANTIC_TOKEN = "GRBG"


IDENTITY_CCM = {"Rr": 1.0, "Rg": 0.0, "Rb": 0.0,
                "Gr": 0.0, "Gg": 1.0, "Gb": 0.0,
                "Br": 0.0, "Bg": 0.0, "Bb": 1.0}


def is_mono(pattern):
    return str(pattern).strip().upper() in ("MONO", "NONE", "Y")


def semantic_token(pattern):
    """The value to write to colorFilterArrayCfaSemantic for a given pattern."""
    key = str(pattern).strip().upper()
    return MONO_SEMANTIC_TOKEN if key in ("MONO", "NONE", "Y") else key


_CHANNEL_VEC = {
    "R": [1.0, 0.0, 0.0],
    "G": [0.0, 1.0, 0.0],
    "B": [0.0, 0.0, 1.0],
}

_CFA_ATTR_KEYS = (
    "colorFilterArrayCfaCf00",
    "colorFilterArrayCfaCf01",
    "colorFilterArrayCfaCf10",
    "colorFilterArrayCfaCf11",
)


def cfa_vectors(pattern, mono_response=None):
    """CFA attribute vectors for a sensor.

    pattern : "GRBG" | "RGGB" | "BGGR" | "GBRG" -> one-hot per Bayer cell
              "MONO" -> the SAME vector on all four cells (no colour filter)
    mono_response : [r, g, b] weight for MONO; default MONO_DEFAULT_RESPONSE.
    Returns {"colorFilterArrayCfaCf00": [r,g,b], ..., "colorFilterArrayCfaCf11": [r,g,b]}
    """
    key = str(pattern).strip().upper()
    if key in ("MONO", "NONE", "Y"):
        v = list(mono_response or MONO_DEFAULT_RESPONSE)
        if len(v) != 3:
            raise ValueError(f"mono_response must be [r, g, b], got {mono_response!r}")
        return {k: list(v) for k in _CFA_ATTR_KEYS}
    if key not in _CFA_LAYOUTS:
        raise ValueError(
            f"unsupported CFA pattern '{pattern}' "
            f"(supported: {sorted(_CFA_LAYOUTS)} + MONO)"
        )
    return {k: list(_CHANNEL_VEC[c]) for k, c in zip(_CFA_ATTR_KEYS, _CFA_LAYOUTS[key])}
