#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0
"""
GuardPolice client: records aircraft radio transmissions and uploads them.

This is the program the service runs. It loads the config, sets up logging and
hands over to the receiver named by ``receiver`` in the config file (default
``pluto``, see ``receivers/``). ``--help`` lists that receiver's options too.

Example::

  python3 guardpolice_client.py
  python3 guardpolice_client.py -c ./config_pluto.json --freqs-mhz 126.875,125.35
"""

from __future__ import annotations

import argparse
import logging
import os
import signal
import sys
import time
from types import ModuleType
from typing import Any

# Everything else imports CLIENT_DIR from gp_config; this is only to make lib/ importable.
_ROOT_DIR = os.path.dirname(os.path.abspath(__file__))
for _sub in ("lib", "wip"):
    _p = os.path.join(_ROOT_DIR, _sub)
    if _p not in sys.path:
        sys.path.insert(0, _p)

from gp_config import add_config_argument, apply_config_arg, load_config
from gp_logging import configure_logging
from receivers import DEFAULT_RECEIVER, EXIT_RESTART, RECEIVERS, load_receiver


def _add_host_arguments(p: argparse.ArgumentParser) -> None:
    add_config_argument(p)
    p.add_argument(
        "--receiver",
        choices=sorted(RECEIVERS),
        default=None,
        help=f"receiver type (config receiver, default {DEFAULT_RECEIVER})",
    )


def select_receiver(argv: list[str] | None, cfg: dict[str, Any]) -> str:
    """Receiver name: ``--receiver`` > config ``receiver`` > default."""
    return _host_args(argv).receiver or cfg.get("receiver") or DEFAULT_RECEIVER


def _host_args(argv: list[str] | None) -> argparse.Namespace:
    """The options needed before the receiver, and so the full parser, is known."""
    pre = argparse.ArgumentParser(add_help=False, allow_abbrev=False)
    _add_host_arguments(pre)
    return pre.parse_known_args(argv)[0]


def build_arg_parser(receiver: ModuleType) -> argparse.ArgumentParser:
    p = argparse.ArgumentParser(description="GuardPolice receiver client")
    _add_host_arguments(p)
    p.add_argument("--log-level", default="INFO", choices=("DEBUG", "INFO", "WARNING", "ERROR"))
    receiver.add_arguments(p)
    return p


def _record_exit(tap: Any, code: int, reason: str | None = None) -> None:
    """Leave ``logfile/last_exit.json`` so the next run's Status tab can say why this one ended."""
    from rx_monitor import write_last_exit

    info: dict[str, Any] = {"time": time.time(), "code": int(code), "pid": os.getpid(), "reason": reason}
    if code == EXIT_RESTART:
        info["reason"] = "restarted from the web monitor"
    if tap is not None:
        ph = tap.board.failed_phase()
        info["phase"] = ph["title"] if ph else None
        info["events"] = tap.board.recent_events(25)
        if info["reason"] is None:
            errs = [e["msg"] for e in info["events"] if e["level"] in ("ERROR", "CRITICAL")]
            info["reason"] = errs[0] if errs else None
    write_last_exit(info)


def main(argv: list[str] | None = None) -> int:
    # A config error is reported after parsing, so --help works before the node is set up.
    cfg: dict[str, Any] = {}
    cfg_path = ""
    cfg_error: Exception | None = None
    try:
        cfg_path = apply_config_arg(_host_args(argv))
        cfg = load_config(cfg_path)
    except (OSError, ValueError) as e:
        cfg_error = e
    try:
        receiver = load_receiver(select_receiver(argv, cfg))
    except ValueError as e:
        print(f"guardpolice_client: {e}", file=sys.stderr)
        return 2
    args = build_arg_parser(receiver).parse_args(argv)
    if cfg_error is not None:
        print(
            f"guardpolice_client: cannot read config: {cfg_error}\n"
            "Copy config_example.json to config.json and edit it, or pass -c FILE.",
            file=sys.stderr,
        )
        return 2
    configure_logging(console_level=getattr(logging, args.log_level))
    ctx: dict[str, Any] = {"cfg": cfg, "config_path": cfg_path, "tap": None}

    def _interrupt(*_):
        raise KeyboardInterrupt

    # Until the receiver is running (which installs its own clean-stop handler), a
    # stop still has to record why this run ended.
    signal.signal(signal.SIGTERM, _interrupt)
    try:
        code = receiver.run(args, ctx)
    except KeyboardInterrupt:
        _record_exit(ctx["tap"], 130, "stopped before the stream started")
        return 130
    except BaseException as e:
        _record_exit(ctx["tap"], 1, f"{type(e).__name__}: {e}")
        raise
    _record_exit(ctx["tap"], code)
    return code


if __name__ == "__main__":
    rc = main()
    if rc == EXIT_RESTART:
        logging.shutdown()
        os.execv(sys.executable, [sys.executable] + sys.argv)
    raise SystemExit(rc)
