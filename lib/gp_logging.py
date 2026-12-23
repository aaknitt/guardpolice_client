# SPDX-License-Identifier: GPL-3.0
"""Shared logging: console + rotating file under repo ``logfile/``."""

from __future__ import annotations

import logging
import os
import sys
from datetime import datetime, timezone
from logging.handlers import RotatingFileHandler

_REPO_DIR = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
DEFAULT_LOG_REL_DIR = "logfile"
DEFAULT_LOG_FILENAME = "guardpolice.log"
DEFAULT_MAX_BYTES = 10 * 1024 * 1024
DEFAULT_BACKUP_COUNT = 5


class _UtcIsoFormatter(logging.Formatter):
    """Log ``asctime`` as UTC ISO-8601 with microseconds."""

    def __init__(self, fmt: str) -> None:
        super().__init__(fmt)

    def formatTime(self, record: logging.LogRecord, datefmt: str | None = None) -> str:
        dt = datetime.fromtimestamp(record.created, tz=timezone.utc)
        return dt.strftime("%Y-%m-%dT%H:%M:%S") + f".{dt.microsecond:06d}Z"


def _env_level(name: str, default_name: str) -> int:
    raw = os.environ.get(name, default_name).strip().upper()
    level = getattr(logging, raw, None)
    return int(level if isinstance(level, int) else logging.INFO)


def _debug_env() -> bool:
    return os.environ.get("GUARDPOLICE_DEBUG", "").strip() in ("1", "true", "yes")


def configure_logging(
    *,
    console_level: int | None = None,
    file_level: int | None = None,
    log_dir: str | None = None,
    log_filename: str = DEFAULT_LOG_FILENAME,
    max_bytes: int = DEFAULT_MAX_BYTES,
    backup_count: int = DEFAULT_BACKUP_COUNT,
) -> logging.Logger:
    """
    Attach rotating file handler + stderr console to the root logger.
    Safe to call multiple times — only configures if root has no handlers.

    Env:
    - GUARDPOLICE_DEBUG=1 — force console and file to DEBUG.
    - GUARDPOLICE_CONSOLE_LEVEL — DEBUG|INFO|WARNING|ERROR (default INFO).
    - GUARDPOLICE_FILE_LEVEL — same tokens (default DEBUG).
    - GUARDPOLICE_LOG_REL_DIR — directory under repo root (default ``logfile``).
    """
    root = logging.getLogger()
    if root.handlers:
        return root

    if _debug_env():
        console_level = logging.DEBUG
        file_level = logging.DEBUG
    if console_level is None:
        console_level = _env_level("GUARDPOLICE_CONSOLE_LEVEL", "INFO")
    if file_level is None:
        file_level = _env_level("GUARDPOLICE_FILE_LEVEL", "DEBUG")

    root.setLevel(min(console_level, file_level))

    rel = os.environ.get("GUARDPOLICE_LOG_REL_DIR", DEFAULT_LOG_REL_DIR).strip() or DEFAULT_LOG_REL_DIR
    log_dir_abs = (
        os.path.abspath(os.path.join(_REPO_DIR, rel))
        if log_dir is None
        else os.path.abspath(log_dir)
    )
    os.makedirs(log_dir_abs, exist_ok=True)

    line_fmt = "%(asctime)s %(levelname)-8s [%(name)s] %(message)s"
    utc_fmt = _UtcIsoFormatter(line_fmt)

    fh_path = os.path.join(log_dir_abs, log_filename)
    fh = RotatingFileHandler(
        fh_path, maxBytes=max_bytes, backupCount=backup_count, encoding="utf-8"
    )
    fh.setLevel(file_level)
    fh.setFormatter(utc_fmt)

    ch = logging.StreamHandler(sys.stderr)
    ch.setLevel(console_level)
    ch.setFormatter(utc_fmt)

    root.addHandler(fh)
    root.addHandler(ch)

    logging.getLogger(__name__).info("Writing logs to %s", fh_path)
    return root


def repo_log_dir(default_rel: str | None = None) -> str:
    rel = (default_rel or os.environ.get("GUARDPOLICE_LOG_REL_DIR", DEFAULT_LOG_REL_DIR)).strip()
    rel = rel or DEFAULT_LOG_REL_DIR
    return os.path.abspath(os.path.join(_REPO_DIR, rel))
