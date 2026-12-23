#!/usr/bin/env bash
# SPDX-License-Identifier: GPL-3.0
#
# Install or update the GuardPolice client on a Raspberry Pi (or other Debian system).
#
#   curl -fsSL https://raw.githubusercontent.com/aaknitt/guardpolice_client/main/install.sh | bash
#
# Run it again to update: it pulls the latest code, refreshes dependencies and
# restarts the service. An existing config.json is never changed.
#
# Options (with curl, put them after "bash -s --"):
#   --yes          no questions; use defaults (upload stays off)
#   --no-service   do not install or start the systemd user service
# Environment:
#   GP_DIR         install folder (default ~/guardpolice_client)
#   GP_BRANCH      git branch (default main for a new install, else the current one)
#   GP_REPO        git URL to clone

set -euo pipefail

SERVICE=guardpolice-client.service
REPO=${GP_REPO:-https://github.com/aaknitt/guardpolice_client.git}
ASSUME_YES=0
WANT_SERVICE=1
NEED_REBOOT=0

say()  { printf '\n==> %s\n' "$*"; }
warn() { printf 'WARNING: %s\n' "$*" >&2; }
die()  { printf 'ERROR: %s\n' "$*" >&2; exit 1; }

# stdin is the script itself under "curl | bash", so questions use the terminal.
have_tty() { [ "$ASSUME_YES" = 0 ] && { : </dev/tty; } 2>/dev/null; }

# ask PROMPT DEFAULT -> answer on stdout
ask() {
  local reply=""
  if have_tty; then
    read -r -p "$1${2:+ [$2]}: " reply </dev/tty || true
  fi
  printf '%s' "${reply:-$2}"
}

check_system() {
  [ "$(id -u)" -ne 0 ] || die "run this as your normal user, not root; it uses sudo where needed"
  command -v apt-get >/dev/null || die "this installer needs a Debian-based system such as Raspberry Pi OS"
  command -v sudo >/dev/null || die "sudo is required"
}

install_packages() {
  say "Installing system packages (sudo)"
  sudo apt-get update
  sudo DEBIAN_FRONTEND=noninteractive apt-get install -y \
    ca-certificates curl git python3 python3-venv ffmpeg libsndfile1 iproute2 openssh-client sshpass
  python3 -c 'import sys; sys.exit(sys.version_info < (3, 11))' ||
    die "Python 3.11 or newer is required (Raspberry Pi OS Bookworm or later)"
  # Only for changing gain without a restart and for the standalone rx_monitor.
  sudo DEBIAN_FRONTEND=noninteractive apt-get install -y python3-libiio ||
    warn "python3-libiio is not available; changing the gain will need a receiver restart"
}

fetch_code() {
  if [ -d "$DIR/.git" ]; then
    say "Updating $DIR"
    [ -z "$(git -C "$DIR" status --porcelain --untracked-files=no)" ] ||
      die "$DIR has local changes to tracked files; commit, stash or revert them first"
    if [ -n "${GP_BRANCH:-}" ]; then
      git -C "$DIR" fetch origin
      git -C "$DIR" checkout "$GP_BRANCH"
    fi
    git -C "$DIR" pull --ff-only
  elif [ -e "$DIR" ] && [ -n "$(ls -A "$DIR")" ]; then
    die "$DIR exists but is not a git checkout; move it or set GP_DIR"
  else
    say "Downloading to $DIR"
    git clone --branch "${GP_BRANCH:-main}" "$REPO" "$DIR"
  fi
}

install_python() {
  say "Installing Python packages in $DIR/.venv"
  # System packages are visible so the libiio binding matches the installed library.
  [ -x "$DIR/.venv/bin/python" ] || python3 -m venv --system-site-packages "$DIR/.venv"
  "$DIR/.venv/bin/python" -m pip install --upgrade pip
  "$DIR/.venv/bin/python" -m pip install -r "$DIR/requirements.txt"
  # --no-deps: its pylibiio requirement would replace the system binding.
  "$DIR/.venv/bin/python" -m pip install --no-deps pyadi-iio ||
    warn "pyadi-iio did not install; the standalone rx_monitor will not work"
}

guess_gps_port() {
  local p
  for p in /dev/serial/by-id/*u-blox* /dev/serial/by-id/*GPS* /dev/serial/by-id/*GNSS* /dev/serial/by-id/*; do
    if [ -e "$p" ]; then printf '%s' "$p"; return; fi
  done
  printf '/dev/ttyACM0'
}

guess_adsb_json() {
  local p
  for p in /run/readsb/aircraft.json /run/dump1090-fa/aircraft.json /run/dump1090-mutability/aircraft.json; do
    if [ -e "$p" ]; then printf '%s' "$p"; return; fi
  done
}

# Writes config.json from the example and the GP_* answers; fails if they do not fit together.
write_config() {
  (cd "$DIR" && .venv/bin/python - <<'PY'
import json, os, sys

sys.path.insert(0, os.getcwd())
from config_editor import semantic_errors

env = os.environ
with open("config_example.json", encoding="utf-8") as f:
    cfg = json.load(f)
try:
    cfg["freqs_mhz"] = [float(x) for x in env["GP_FREQS"].replace(",", " ").split()]
except ValueError:
    sys.exit("frequencies must be numbers in MHz, separated by commas")
if not cfg["freqs_mhz"]:
    sys.exit("enter at least one frequency")
cfg["gps_serial_port"] = env["GP_GPS"]
cfg["dump1090_json_file"] = env["GP_ADSB"] or None
cfg["pluto"]["host"] = env["GP_RADIO"]
cfg["upload"]["node_id"] = env["GP_NODE"]
cfg["upload"]["enabled"] = env["GP_UPLOAD"] == "y"
cfg["upload"]["bearer_token"] = env["GP_KEY"] or None
errors = semantic_errors(cfg)
if errors:
    sys.exit("; ".join(f"{k}: {v}" for k, v in errors.items()))
fd = os.open("config.json", os.O_WRONLY | os.O_CREAT | os.O_EXCL, 0o600)
with os.fdopen(fd, "w", encoding="utf-8") as f:
    json.dump(cfg, f, indent=2)
    f.write("\n")
PY
  )
}

configure() {
  if [ -e "$DIR/config.json" ]; then
    say "Keeping the existing config.json"
    return
  fi
  say "Creating config.json"
  local suffix
  suffix=$(cut -c1-4 /etc/machine-id 2>/dev/null || echo 0000)
  GP_NODE=$(ask "Name for this node" "$(hostname)-$suffix")
  GP_RADIO=$(ask "Radio IP address" "192.168.2.1")
  GP_GPS=$(ask "USB GPS serial device" "$(guess_gps_port)")
  GP_ADSB=$(guess_adsb_json)
  GP_UPLOAD=n
  GP_KEY=""
  if have_tty; then
    echo "Uploads send each recording and this receiver's GPS position to theguardpolice.com."
    case "$(ask "Upload recordings? (y/n)" "y")" in
      [Yy]*)
        echo "Uploading needs an API key, one per receiver: https://theguardpolice.com/account"
        GP_KEY=$(ask "API key (leave empty to set up uploads later)" "")
        if [ -n "$GP_KEY" ]; then
          GP_UPLOAD=y
        else
          echo "Uploads are off. To start them, set upload.bearer_token and upload.enabled in config.json."
        fi
        ;;
    esac
  fi
  export GP_NODE GP_RADIO GP_GPS GP_ADSB GP_UPLOAD GP_KEY GP_FREQS
  while :; do
    GP_FREQS=$(ask "Frequencies to listen to in MHz, comma-separated" "121.5")
    if write_config; then break; fi
    have_tty || die "could not create config.json"
  done
  echo "Wrote $DIR/config.json"
}

check_serial_access() {
  case " $(id -nG) " in
    *" dialout "*) ;;
    *)
      say "Allowing $USER_NAME to read the GPS serial port (dialout group)"
      sudo usermod -aG dialout "$USER_NAME"
      NEED_REBOOT=1
      ;;
  esac
}

install_service() {
  say "Installing the systemd user service"
  local unit_dir="$HOME/.config/systemd/user" i
  mkdir -p "$unit_dir"
  cat >"$unit_dir/$SERVICE" <<EOF
# Written by install.sh; use "systemctl --user edit $SERVICE" for local changes.
[Unit]
Description=GuardPolice receiver client
StartLimitIntervalSec=0

[Service]
WorkingDirectory=$DIR
ExecStart="$DIR/.venv/bin/python" "$DIR/guardpolice_client.py"
Restart=always
RestartSec=10
SuccessExitStatus=130
# A stop finishes writing the open recording first.
TimeoutStopSec=150

[Install]
WantedBy=default.target
EOF
  # Lingering starts the user's services at boot, without a login.
  sudo loginctl enable-linger "$USER_NAME"
  export XDG_RUNTIME_DIR="${XDG_RUNTIME_DIR:-/run/user/$(id -u)}"
  for i in 1 2 3 4 5 6 7 8 9 10; do
    if systemctl --user show-environment >/dev/null 2>&1; then break; fi
    [ "$i" -lt 10 ] || die "cannot reach the systemd user manager; log in directly (not through su) and run this again"
    sleep 1
  done
  systemctl --user daemon-reload
  systemctl --user enable "$SERVICE"
  if [ "$NEED_REBOOT" = 1 ]; then
    echo "The service starts after the reboot."
  else
    systemctl --user restart "$SERVICE"
  fi
}

finish() {
  say "Done"
  echo "Settings:  $DIR/config.json"
  echo "Log:       tail -f $DIR/logfile/guardpolice.log"
  if [ "$WANT_SERVICE" = 1 ]; then
    echo "Service:   systemctl --user status $SERVICE"
  else
    echo "Run:       cd $DIR && .venv/bin/python guardpolice_client.py"
  fi
  echo "Web page:  http://localhost:8780/ on this machine; from another computer, first run"
  echo "           ssh -L 8780:localhost:8780 $USER_NAME@$(hostname)"
  if [ "$NEED_REBOOT" = 1 ]; then
    echo
    echo "Reboot now so the GPS serial port is readable: sudo reboot"
  fi
}

main() {
  local arg here before
  for arg in "$@"; do
    case "$arg" in
      --yes) ASSUME_YES=1 ;;
      --no-service) WANT_SERVICE=0 ;;
      *) die "unknown option: $arg (options: --yes, --no-service)" ;;
    esac
  done
  check_system
  USER_NAME=$(id -un)

  # Run from a checkout: install that one. Through curl: GP_DIR or the default.
  DIR=${GP_DIR:-$HOME/guardpolice_client}
  here=""
  if [ -z "${GP_DIR:-}" ] && [ -f "${BASH_SOURCE[0]:-}" ]; then
    here=$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)
    if [ -d "$here/.git" ]; then DIR=$here; else here=""; fi
  fi

  install_packages
  if [ -z "${GP_UPDATED:-}" ]; then
    before=$(git -C "$DIR" rev-parse HEAD 2>/dev/null || true)
    fetch_code
    # The update may have changed this script; continue with the new one.
    if [ -n "$here" ] && [ "$before" != "$(git -C "$DIR" rev-parse HEAD)" ]; then
      GP_UPDATED=1 exec bash "$DIR/install.sh" "$@"
    fi
  fi
  install_python
  configure
  check_serial_access
  if [ "$WANT_SERVICE" = 1 ]; then install_service; fi
  finish
}

# On one line so a partly downloaded script does nothing.
main "$@"; exit
