# GuardPolice client

Receiver software for [GuardPolice](https://theguardpolice.com/), a network of GPS-timed radio receivers that works out which aircraft made a voice transmission on 121.5 MHz (or another airband frequency).

The client runs on a Raspberry Pi next to a software-defined radio. It watches one or more frequencies, records each transmission with a GPS-accurate start time, and can upload the recording to the server. The server compares recordings of the same transmission from several receivers to locate the transmitter.

## What you need

- **Raspberry Pi** with Raspberry Pi OS Bookworm or later (other Debian 12+ systems should also work)
- **PlutoSDR / LibreSDR** running our **custom GPS-timing firmware** — flash the [latest release](https://github.com/aaknitt/plutoplus-gps-timing/releases/latest) first. Stock firmware will not work, and the installer below does not touch the radio. See the [About page](https://theguardpolice.com/about) for details on the specific hardware unit this works with
- **GPS receiver** with a USB serial connection to the Pi (time and position) and a 1PPS output wired to the radio (sample timing)
- **Airband antenna**
- Optional: an ADS-B receiver on the same Pi (readsb or dump1090) to attach nearby aircraft to each recording

[docs/PLUTO_RECEIVER.md](docs/PLUTO_RECEIVER.md) covers the radio, PPS wiring checks and every setting.

An RTL-SDR dongle can also be used in place of the Pluto. It is experimental, needs some soldering, and has to be checked against a known receiver before it uploads. See [docs/RTLSDR_RECEIVER.md](docs/RTLSDR_RECEIVER.md).

## Install

On the Pi, as your normal user (not root):

```bash
curl -fsSL https://raw.githubusercontent.com/aaknitt/guardpolice_client/main/install.sh | bash
```

The script installs the system and Python packages, downloads this repository to `~/guardpolice_client`, asks a few questions to create `config.json` (or accepts `--config /path/to/config.json` to reuse an existing one), and installs a systemd user service that starts at boot. To read it before running it, open [install.sh](install.sh).

### Uploading

Uploads are optional; without them, recordings stay on the Pi. Each upload includes your receiver's GPS position.

Uploading needs an API key. Sign in at [theguardpolice.com/account](https://theguardpolice.com/account), create a key and paste it when the installer asks. The key's public name is shown on the site, so don't use an address or anything else private. **Create a separate key for each receiver:** the server treats everything sent with one key as one receiver, so two receivers sharing a key can't be used together to locate a transmission.

To set this up later, put the key in `upload.bearer_token` and set `upload.enabled` to `true`, in `config.json` or on the web page's Config tab. If the log shows `HTTP 401`, the key is missing, mistyped or revoked.

## Update

Run the same command again. It downloads the latest code, updates packages and restarts the service. Your `config.json` is kept.

## Check that it works

Open the node's web page for startup progress, GPS and PPS status, a live spectrum and a settings form. By default it only listens on the Pi itself, so from another computer open a tunnel first:

```bash
ssh -L 8780:localhost:8780 pi@raspberrypi    # your user and host name
```

then browse to <http://localhost:8780/>. The page has no password; think before setting `monitor.bind` to `all`.

| | |
|---|---|
| Service state | `systemctl --user status guardpolice-client` |
| Stop / start | `systemctl --user stop guardpolice-client` / `start` |
| Log | `tail -f ~/guardpolice_client/logfile/guardpolice.log` |
| Recordings | `~/guardpolice_client/recordings/` |

If the radio is missing or its clock has not locked to GPS, the client exits and the service tries again every 10 seconds. The Status tab and the log say which step failed.

## Settings

Edit `config.json` or use the web page's Config tab. [config_example.json](config_example.json) shows the common settings and [docs/PLUTO_RECEIVER.md](docs/PLUTO_RECEIVER.md#config-knobs-operator-facing) describes them all. The ones to get right first:

| Setting | Meaning |
|---|---|
| `freqs_mhz` | Frequencies to listen to. They must fit within one tuning of the radio, about 2.7 MHz at the default sample rate |
| `snr_threshold_db` | How far above the noise a signal must be to start a recording |
| `pluto.gain_db` | Receiver gain |
| `gps_serial_port` | USB GPS device |
| `upload.enabled`, `upload.bearer_token` | Turn uploads on, and the API key to use |
| `rx_delay.feedline_length_m` | Antenna coax length, so its delay can be subtracted |

## Uninstall

```bash
systemctl --user disable --now guardpolice-client
rm ~/.config/systemd/user/guardpolice-client.service
rm -rf ~/guardpolice_client    # also deletes your recordings and settings
```

## For developers

| Path | Contents |
|---|---|
| `guardpolice_client.py` | Main program: loads the config and runs the selected receiver |
| `receivers/` | One module per receiver type |
| `lib/` | Processing, upload, GPS, web monitor and calibration modules |
| `tests/` | Unit tests |
| `docs/` | Receiver reference |
| `wip/` | Unfinished work, AoA interferometer tools and plans |
| `archive/` | Superseded code, kept for reference |

**Adding a receiver type:** write a module in `receivers/` with `add_arguments()` and `run()`, list it in `RECEIVERS`, and select it with `"receiver": "<name>"` in the config. [receivers/\_\_init\_\_.py](receivers/__init__.py) describes the interface. `pluto` is the main one. Its SNR trigger and PPS timing code is still inside `receivers/pluto.py`, and `rtlsdr` borrows its capture writer.

**Tests:**

```bash
.venv/bin/python -m pip install pytest
.venv/bin/python -m pytest
```

## License

[GPL-3.0](LICENSE)
