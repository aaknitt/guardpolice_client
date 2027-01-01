# SPDX-License-Identifier: GPL-3.0
"""Receiver backends for ``guardpolice_client.py``.

Each receiver type is one module in this package that provides:

- ``add_arguments(parser)``: add its command-line options.
- ``run(args, ctx) -> int``: receive until stopped and return an exit code.
  ``args`` holds the host's options (``config``, ``log_level``) plus its own.
  ``ctx["cfg"]`` is the loaded config and ``ctx["config_path"]`` its file.
  Set ``ctx["tap"]`` to the ``rx_monitor`` tap, if one is started, so the host
  can record why the run ended. Return ``EXIT_RESTART`` to be started again.

To add one, write the module and list it in ``RECEIVERS``. A receiver hands each
capture to ``process_recording.py`` as a stereo I/Q WAV plus ``_rx.json`` sidecar
(see ``pluto_ctl.write_rx_sidecar``); everything after that is shared.
"""

from __future__ import annotations

import importlib
from types import ModuleType

#: ``receiver`` value in the config file -> module in this package. Modules are
#: imported on demand so one radio's libraries are not needed to run another.
RECEIVERS = {
    "pluto": "receivers.pluto",
    "rtlsdr": "receivers.rtlsdr",
}
DEFAULT_RECEIVER = "pluto"

#: ``run`` returns this to ask the host to re-exec the client.
EXIT_RESTART = 75


def load_receiver(name: str) -> ModuleType:
    """Import a receiver module by its config name; ``ValueError`` if there is none."""
    try:
        module = RECEIVERS[name]
    except (KeyError, TypeError):
        raise ValueError(f"unknown receiver {name!r} (available: {', '.join(sorted(RECEIVERS))})") from None
    return importlib.import_module(module)
