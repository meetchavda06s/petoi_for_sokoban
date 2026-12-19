"""One text log per run: printed and written to logs/run_<time>.log."""
import os
import sys
import time

from . import config

_file = None
_t0 = time.monotonic()


def log(msg):
    global _file
    line = f"[{time.monotonic() - _t0:7.1f}] {msg}"
    print(line, file=sys.stderr, flush=True)   # stdout stays free for the JSON replies
    if _file is None:
        folder = config.path("logs")
        os.makedirs(folder, exist_ok=True)
        _file = open(os.path.join(folder, time.strftime("run_%Y%m%d_%H%M%S.log")), "a", encoding="utf-8")
    _file.write(line + "\n")
    _file.flush()
