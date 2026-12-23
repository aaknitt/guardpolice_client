#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0
"""
Cross-process cap on concurrent ``process_recording`` jobs.

Two ``guardpolice_client.py`` processes on one host share flock slots under
``/tmp/guardpolice_process_slots`` so a TX burst cannot OOM the box with
unbounded Popen workers.
"""

from __future__ import annotations

import atexit
import fcntl
import logging
import os
import subprocess
import threading
import time
from typing import Any

_log = logging.getLogger("guardpolice.process_queue")

_DEFAULT_SLOTS = 2
_SLOT_DIR = os.environ.get(
    "GUARDPOLICE_PROCESS_SLOT_DIR", "/tmp/guardpolice_process_slots"
)


def max_concurrent_from_cfg(cfg: dict[str, Any] | None) -> int:
    raw = (cfg or {}).get("process_max_concurrent", _DEFAULT_SLOTS)
    try:
        n = int(raw)
    except (TypeError, ValueError):
        n = _DEFAULT_SLOTS
    return max(1, min(n, 8))


class _Slot:
    __slots__ = ("fd", "path")

    def __init__(self, fd: int, path: str) -> None:
        self.fd = fd
        self.path = path

    def release(self) -> None:
        try:
            fcntl.flock(self.fd, fcntl.LOCK_UN)
        except OSError:
            pass
        try:
            os.close(self.fd)
        except OSError:
            pass


def _acquire_slot(n_slots: int, *, poll_s: float = 0.25) -> _Slot:
    os.makedirs(_SLOT_DIR, mode=0o755, exist_ok=True)
    while True:
        for i in range(int(n_slots)):
            path = os.path.join(_SLOT_DIR, f"slot_{i}.lock")
            fd = os.open(path, os.O_CREAT | os.O_RDWR, 0o644)
            try:
                fcntl.flock(fd, fcntl.LOCK_EX | fcntl.LOCK_NB)
            except BlockingIOError:
                os.close(fd)
                continue
            return _Slot(fd, path)
        time.sleep(poll_s)


def spawn_process_recording(
    cmd: list[str],
    *,
    cwd: str,
    env: dict[str, str],
    max_concurrent: int = _DEFAULT_SLOTS,
) -> None:
    """
    Run ``cmd`` in a daemon thread after acquiring a cross-process slot.

    Non-blocking for the caller (same as fire-and-forget Popen), but at most
    ``max_concurrent`` process_recording jobs run host-wide.
    """
    n = max(1, int(max_concurrent))

    def _worker() -> None:
        slot: _Slot | None = None
        try:
            slot = _acquire_slot(n)
            _log.info(
                "process slot acquired (%s); starting %s",
                os.path.basename(slot.path),
                " ".join(cmd[-4:]),
            )
            subprocess.run(cmd, cwd=cwd, env=env, check=False)
        except Exception:
            _log.exception("process_recording worker failed")
        finally:
            if slot is not None:
                slot.release()

    threading.Thread(target=_worker, name="gp-process-recording", daemon=True).start()
