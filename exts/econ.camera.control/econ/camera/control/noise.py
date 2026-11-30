"""A stdout filter for one known, harmless message.

While the twin's ROS graphs start and stop, Isaac Sim's ROS camera helpers print
"Currently unsupported type (unknown) for UsdAttribute.Get()" through Python's stdout (not
a log channel, so no log setting can hide it). Nothing is wrong when it appears. This
filter drops exactly that line while the extension is loaded and passes everything else
through unchanged.

(The ISP stage's per-frame errors on machines without its program are log channels and
are handled in capture.quieten_isp_log.)
"""
import sys

# the only lines filtered
KNOWN_NOISE = (
    "Currently unsupported type (unknown) for UsdAttribute.Get()",
)


class _Filtered:
    """`sys.stdout` minus the KNOWN_NOISE lines. Partial writes are held until their
    newline, so lines are filtered whole."""

    def __init__(self, wrapped):
        self._wrapped = wrapped
        self._pending = ""
        self.dropped = 0

    def write(self, text):
        if not text:
            return 0
        self._pending += text
        if "\n" not in self._pending:
            return len(text)
        *lines, self._pending = self._pending.split("\n")
        keep = []
        for line in lines:
            if any(n in line for n in KNOWN_NOISE):
                self.dropped += 1
                continue
            keep.append(line)
        if keep:
            self._wrapped.write("\n".join(keep) + "\n")
        return len(text)

    def flush(self):
        if self._pending and not any(n in self._pending for n in KNOWN_NOISE):
            self._wrapped.write(self._pending)
        self._pending = ""
        self._wrapped.flush()

    def __getattr__(self, name):        # isatty, fileno, encoding, buffer, ...
        return getattr(self._wrapped, name)


_installed = None


def quieten_stdout():
    """Install the filter. Returns True if it went on now, False if it was already there."""
    global _installed
    if _installed is not None:
        return False
    _installed = _Filtered(sys.stdout)
    sys.stdout = _installed
    return True


def restore_stdout():
    """Put stdout back exactly as it was, and say how many lines were dropped."""
    global _installed
    if _installed is None:
        return 0
    dropped = _installed.dropped
    try:
        _installed.flush()
        if sys.stdout is _installed:            # only if nobody wrapped us in turn
            sys.stdout = _installed._wrapped
    except Exception:                           # pragma: no cover - environment specific
        pass
    _installed = None
    return dropped
