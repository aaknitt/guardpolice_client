# SPDX-License-Identifier: GPL-3.0
"""Decode epochs embedded in rtl_wavetrap WAV rename: ``<open_unix>_<gnss_unix>.wav``."""

from __future__ import annotations


def stem_epochs_open_and_gnss(stem_without_extension: str) -> tuple[int | None, int | None]:
    """
    From basename without extension, e.g. ``1777516180_1777516184``.

    Returns ``(recording_file_open_unix_s, gnss_filename_anchor_unix_s)`` —
    integers as used in filenames. Either side may be None if the stem does not match.
    """
    stem = stem_without_extension.strip()
    if "_" not in stem:
        return None, None
    left, right = stem.rsplit("_", 1)
    try:
        open_s = int(float(left))
        gnss_s = int(float(right))
        return open_s, gnss_s
    except ValueError:
        return None, None
