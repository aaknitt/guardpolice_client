# Pluto / LibreSDR GuardPolice receiver

Host-centric absolute timing path for the GPS-timing LibreSDR image:

1. Host USB GPS (`$GNRMC`) binds calendar seconds to PPS edges
2. `pluto_ctld` `stream_start` pushes continuous iqwire IQ (PPS-latched epochs)
3. `guardpolice_client.py` (`receivers/pluto.py`) SNR-traps → stereo PCM16 WAV + `_rx.json`
4. `process_recording.py` uses `iq_start_unix_exact` (skips PIN-diode PPS detector) → optional upload

Installation is covered in the [README](../README.md). Commands below run from the client folder; with an installer-made setup use `.venv/bin/python` in place of `python3`, and stop the service first (`systemctl --user stop guardpolice-client`) because the radio serves one stream.

## Prerequisites

- LibreSDR running [plutoplus-gps-timing](https://github.com/aaknitt/plutoplus-gps-timing/releases/latest) v2.3.1 or later (OTG `192.168.2.1`, `pluto_ctld` on `:5562`)
- Live GPS **1PPS** into the FPGA (front MMCX/`K18`, the default after boot, or CN1/`G15`)
- Host u-blox on `gps_serial_port` (optional but preferred for calendar seconds)
- After SDR reboot: set `pluto.sync_sdr_clock: true` (or pass `--sync-sdr-clock`) so `coarse_skew_s` stays sane

Check PPS on the SDR:

```bash
sshpass -p analog ssh root@192.168.2.1 \
  'a1=$(cat /sys/class/pps/pps0/assert); sleep 1.1; a2=$(cat /sys/class/pps/pps0/assert); echo "$a1"; echo "$a2"'
```

The assert count must increment (~1 Hz).

## Commands

### Continuous AM trap (GPS-timed stream)

The radio's `pluto_ctld` must report the `stream` and `xo_status` capabilities. The v2.3.1 firmware
package includes both; the client logs what it found (`pluto_ctld caps=...`) and stops if one is missing.

Run the continuous iqwire SNR trap (host PULL ← radio PUSH):

```bash
python3 guardpolice_client.py --preset enroute --sync-sdr-clock
python3 guardpolice_client.py --freq-mhz 125.35 --sample-rate 1536000 --snr-threshold 12
# Multi-freq (one LO; all must fit in ±0.45*fs). Or set config freqs_mhz.
python3 guardpolice_client.py --freqs-mhz 126.875,125.35,123.7 --sync-sdr-clock
# Alternate config file (also passed through to process_recording):
python3 guardpolice_client.py -c ./config_pluto.json --sync-sdr-clock
```

Presets: `noaa` 162.400, `enroute` 126.875, `approach` 125.35, `tower` 123.7, `elt` 121.5.

Upload is controlled by config → `upload.enabled`. See `config_example.json` for the slim schema.

### Received-level calibration (single site)

Each node calibrates its own channel level against ADS-B-identified aircraft. Stop any running trap first; the radio serves one stream.

```bash
python3 lib/level_cal_app.py -c ./config_pluto.json
# open http://127.0.0.1:8765/
```

Auto gain is off by default, so capture holds the gain entered in the GUI. Pass `--auto-gain` to let the routine raise or lower gain. `--no-auto-gain` is the default.

Enter the frequency list, gain, and dump1090/readsb `aircraft.json` path. If that local file is missing or empty, each snapshot uses the same OpenSky web capture as the server, around the receiver. The GUI parks on each frequency until it has enough transmissions with a spread of received levels, snapshots ADS-B when each capture closes, then lets you play every clip and select the matching aircraft. The fit writes `recordings_level_cal/<node>_<stamp>/calibration.json`.

Channel I/Q WAVs stay peak-normalized for correlation. Absolute level is measured from the channelizer output before that write, in dB relative to the Pluto 12-bit ADC full scale. Each processed JSON stores `channel_iq_peak`, `channel_iq_scale`, gain, and those levels. Upload metadata carries the same fields. Calibration and auto-gain use those absolute levels. Older captures that only have the normalized WAV cannot be converted back.

After a level fit marked `level_ref: adc_dbfs`, the regular client inverts that curve into a per-transmission slant-range guess and uploads it on the node. The solution engine ignores it. The map detail lists the guess beside each node. Set `upload.level_calibration` to a `calibration.json` path, or leave it unset to use the newest usable fit for that `node_id` under `recordings_level_cal/`. Fits from before the absolute-level fix are not used.

### FM broadcast level calibration (automatic)

Gives a coarse range guess without matching voice to aircraft. It measures nearby FM stations with known power, corrects each path for terrain (Longley-Rice over USGS elevation data), and writes `level_calibration` to the config. It takes about two minutes, needs internet access and works only in the US.

```bash
systemctl --user stop guardpolice-client
.venv/bin/python lib/fm_level_calibrate.py capture --write-config
systemctl --user start guardpolice-client
```

`solve <manifest.json>` refits a saved capture without the radio; `discover` lists the stations. Give the antenna's height above ground with `--antenna-height-m` if it is not about 6 m. When `level_calibration` is present it is used instead of an ADS-B level fit. The low and high range limits are one standard deviation: about one transmission in three falls outside them, so do not treat them as hard limits. The high limit stops at 200 NM, and no range is sent when the estimate itself is beyond that: such a weak signal is probably blocked or low power, not far away. The fit assumes a 10 W aircraft and that the antenna responds alike at FM and airband frequencies, and it cannot see buildings or trees.

### Config knobs (operator-facing)

| Key | Notes |
|-----|--------|
| `receiver` | Receiver type: `pluto` (default), or `rtlsdr` for a [dongle](RTLSDR_RECEIVER.md) |
| `gps_serial_port` | Host USB NMEA (legacy alias: `serial_port`) |
| `freqs_mhz` | Listen list (MHz); LO from primary − `tune_offset_hz` or `rx_lo_mhz` |
| `tune_offset_hz` / `rx_lo_mhz` | LO placement |
| `channel_lpf_hz` / `channel_out_rate_hz` | Channelize bandwidth and artifact rate |
| `channelizer` | `"fir"` (default): linear-phase FIR at the full sample rate, then resample. `"polyphase"`: zero-delay multistage chain (short anti-alias FIR + decimation, the channel FIR at ~500 kS/s, short final resample) with the same passband and alias rejection, about 4× less CPU and ⅓ the memory. Each reports its own `software_delay_s` (FIR ≈ 0.5 ms, polyphase 0), so nodes on either chain stay consistent |
| `snr_threshold_db` | Trap open/close threshold |
| `max_record_s` | Force-close a recording after this long (default 20 s; hard cap 30 s, also applied to `--max-record-s`) |
| `pluto.host` / `bind` / `ctl_port` / `pull_port` | Control (5562) and IQ PUSH/PULL (5563+). `bind` is this host's address the radio streams to; null picks it from the route to `pluto.host` |
| `monitor.bind` / `port` | Where the web page listens: `localhost` (default), `tailnet`, `all` or IP addresses; port 8780, 0 turns it off |
| `pluto.sample_rate_hz` / `gain_db` / `sync_sdr_clock` | Radio settings (gain lives under `pluto`) |
| `pluto.iq_silence_s` | Exit if no iqwire for this long (default 5; unplug/stall) |
| `upload.*` | Ingest URL, node id, and `bearer_token`: this receiver's API key from <https://theguardpolice.com/account>. Use one key per receiver; the server counts captures sharing a key as one station. Lat/lon come from the live GNRMC fix and altitude from GGA. `upload.dev_position.enabled` replaces that fix with the configured lat/lon/alt_m for testing |
| `cleanup.delete_full_rate_iq_wav` | Disk policy after process |
| `rx_delay.*` | Node-local receive-chain delays reported with every upload (`nodes[0].rx_delay`); the server subtracts their sum before cross-correlation. `feedline_length_m` + `feedline_velocity_factor` (0.66 solid PE, ~0.85 foam) → cable delay; `extra_installation_delay_s` for preselector/LNA group delay; `hardware_delay_s` (+ `hardware_profile`, `calibration_source`, `calibrated_at`) for measured SDR latency vs the reference receiver; `other_delays_s` `{name: s}` for future terms. All default 0. The channel-filter delay is computed automatically (`software_delay_s`, e.g. 432 µs at 3.072 MS/s) |
| `pluto.rx_channels` | `1` (default) or `2` for a dual-antenna interferometer (experimental; radio must be in 2R2T mode — falls back to 1 with a warning if refused) |
| `pluto.rx_port` | Which input a single-channel receiver records: `1` (default) or `2` (`--rx-port` overrides). `2` needs a radio in 2R2T mode. Firmware with the `rx_port` cap streams RX2 only; older firmware streams both inputs (twice the network rate) and the client keeps RX2. Ignored when `rx_channels=2`. `rx_delay` was measured through RX1's path, so recalibrate if RX2's cable differs |
| `interferometer.*` | Only used when `rx_channels=2`: `spacing_m` (0.6–1.0 m recommended at VHF airband), `baseline_azimuth_deg` (true bearing from the RX1 antenna to the RX2 antenna), optional `baseline_tilt_deg`, `phase_offset_rad_hint`. Phase calibration keys (`phase_sign`, `phase_offset_rad`, `phase_slope_rad_per_hz`, `phase_ref_freq_hz`, `phase_cal_sigma_rad`, `calibration_source`, `calibrated_at`) are written by `aoa_calibrate.py` — see below |
| `upload.send_rx2` | Default false. True also uploads the RX2 channel I/Q (`iq_rx2` part) for offline analysis; bearings never need it |
| `upload.min_duration_s` | Optional. Channel captures shorter than this many seconds stay local and are not uploaded. Unset, null, or 0 uploads every capture |

Legacy aliases still accepted: `serial_port`, `pluto.port` → `ctl_port`, top-level `gain` → `pluto.gain_db`, single `freq`. DSP internals (`snr_fft_size`, full `demod.*`) remain optional overrides with sensible code defaults (channel IQ subtype defaults `PCM_16`).

Sample 0 of each stream epoch is PPS-latched (`epoch_t0_ns`). SNR starts/stops
recordings; Ctrl-C flushes. Prefer ≤ ~2 MS/s on USB gadget if you see epoch gaps.

Historical gated-block / RTL receivers live under `../archive/` (`pluto_wavetrap*`, `rtl_wavetrap_snr.py`).

## Artifacts

Full-rate capture (shared; not owned by any listen frequency):

| Path | Role |
|------|------|
| `recordings/captures/<open>_<t0>.wav` | Wideband stereo I/Q (one LO; may contain several listen channels) |
| `recordings/captures/<open>_<t0>_rx.json` | LO / `channel_freqs_hz` / `iq_start_unix_exact` / pluto timing |

Per listen frequency under `recordings/<freq_hz>/` (integer Hz, e.g. `126875000/`):

| File | Role |
|------|------|
| `<stem>_channel.wav` | Channelized I/Q at `channel_out_rate_hz` — **this is what xcorr uploads** (`PCM_16` standard) |
| `<stem>_audio.wav` | AM demod (aviation); NOAA FM will sound wrong — timing still valid |
| `<stem>.json` | Processing/upload timing; points at `full_rate_wav` / `rx_sidecar` |
| `<stem>_channel_rx2.wav` | Dual-antenna only: RX2 channelized with the identical filter chain, scaled by RX1's peak so relative amplitude is preserved (FLOAT if RX2 would clip) |

Dual-antenna captures also write `captures/<open>_<t0>_rx2.wav`; `_rx.json` then has `iq_channels: 2`, `iq_rx2_wav` and the `interferometer` block. Detection/SNR and MLAT use RX1 only. Field check before trusting bearings: `python3 wip/aoa_offline_check.py recordings/<freq>/*_channel_rx2.wav --target LAT,LON,ALT_M`.

### Dual-antenna phase calibration (ground transmitters)

The node estimates direction itself (`aoa_direction.py`): it measures the RX2-vs-RX1 phase, removes its own hardware phase (cable length mismatch, front end) and uploads the result as `metadata.direction`, a list of cones about the RX1→RX2 baseline (half-angle and σ, one cone per phase ambiguity when the spacing exceeds half a wavelength). The server only displays and fuses those; it never sees the phase or the array layout. An uncalibrated array, or a capture that fails the quality gates (coherence, phase scatter, RX1/RX2 power imbalance), uploads no direction (the reason is logged). `aoa_calibrate.py` measures the hardware phase on the node against transmitters at known locations — NOAA weather radio, broadcast FM, any fixed VHF/UHF site — and stores the result in the `interferometer` block.

```bash
# 1. Find FM broadcast (FCC) and ASOS/AWOS (FAA) transmitters around the node's GPS fix
python3 wip/aoa_calibrate.py discover            # writes recordings/aoa_cal/transmitters_<stamp>.json
# 2. Which of them work for this spacing (no radio needed)
python3 wip/aoa_calibrate.py plan --tx-file recordings/aoa_cal/transmitters_<stamp>.json
# 3. Stop guardpolice_client.py (the radio serves one stream), then record + fit + save
python3 wip/aoa_calibrate.py capture --tx-file recordings/aoa_cal/transmitters_<stamp>.json --fit-azimuth --write-config
# 4. Optional: refit a saved capture with other options
python3 wip/aoa_calibrate.py solve recordings/aoa_cal/<stamp>/manifest.json --fit-azimuth --write-config
```

Calibration is run by hand. Its result lives in `config.json` and every capture's raw measurements stay in `recordings/aoa_cal/<stamp>/manifest.json`, so a later `solve` can refit without the radio. `plan` and `capture` also take `--discover` to skip the separate step.

**Transmitter lookup (`discover`).** The node position comes from `--node`, the live GPS (NMEA) fix, the NMEA fix stamped into the newest capture `_rx.json` (when the trap holds the GPS port), or `upload.dev_position`. Sources (one request each per run; the last answers are kept under `recordings/aoa_cal/tx_cache/` as the outage fallback):

- **FM broadcast** — FCC FM Query (licensed full-service stations, NAD 83 tower coordinates, radiation-centre height). Skipped: stations closer than `--min-km` (10) or farther than `--radius-km` (100), horizontally-polarized-only stations (weak on vertical antennas; `--allow-horizontal` to keep them), and any frequency with another licensed signal (translator, booster, distant co-channel) predicted within 15 dB. `--max-fm` (10) picks are spread around the compass so the fit sees many bearings and frequencies. `--verbose` lists every rejection. Positions are each station's main site; auxiliary (backup) licenses are ignored, and a station caught transmitting from its auxiliary site during calibration is left out by the fit (below).
- **ASOS/AWOS** — FAA 28-day NASR `FRQ.csv`. These are in the airband, so no frequency extrapolation, but often out of range and the listed position is the weather sensor, which is not necessarily the transmitter antenna. They carry `pos_sigma_m` (default 300 m, `--awos-pos-sigma-m`), which the fit turns into extra phase σ (largest near broadside and close in), so a misplaced site cannot drag the calibration. A silent AWOS simply measures as weak and is dropped.
- If the FCC is unreachable, the last lookup for this ~10 km cell is used; the FAA file is kept per 28-day cycle. Third-party station sites (radio-locator.com, radiolookup.com, …) are not used: their terms restrict or prohibit automated access.

**FM caveats.** FM is 10–30 MHz below the airband and the stations span 20 MHz, so the cable delay is measured, not assumed. But an FM-reject or airband band-pass filter in front of the Pluto makes FM calibration wrong: the two filters' phase differs most on their skirts. Calibrate through FM only if RX1 and RX2 have no such filter or genuinely matched ones, and check the result against an in-band source (AWOS, ADS-B-identified aircraft). Strong nearby stations can overload the front end — lower `--gain` if coherence is poor on the strongest ones only.

Hand-made transmitter files are a list of `{"name", "freq_mhz", "lat", "lon", "alt_m"[, "pos_sigma_m"]}` (`alt_m` = antenna height MSL; defaults to the node's). One-off sites can be given as `--tx NAME,FREQ_MHZ,LAT,LON[,ALT_M]`.

- **Frequency range.** Any frequency measures the hardware phase (the `c/(2·spacing)` limit only matters for operating bearings, which `plan` also checks). The limit is carrying the phase from the calibration frequency to the airband while the RX1/RX2 cable delay difference is unknown: 10 cm of mismatch at velocity factor 0.66 costs about 1.8° per 10 MHz. With a single site, `plan` prints the frequency window that keeps the whole band within `--max-extrapolation-deg` (default 5°). It also prints how closely the cables must match for NOAA (162.4–162.55 MHz) to qualify, about 6 cm. With ≥3 sites spanning ≥5 MHz the cable delay is fitted instead of assumed.
- **Geometry.** Two sites at different bearings verify the antenna order (`phase_sign`). With a single site the order is assumed and a warning is printed. With ≥3 sites spread out in bearing (≥4 when the slope is fitted), `--fit-azimuth` measures `baseline_azimuth_deg` itself, so a compass reading only has to be rough. A fitted azimuth also fixes the antenna order: reversed RX1/RX2 cables at azimuth A look exactly like the normal order at A+180°, so the fit keeps `phase_sign` +1 and reports the electrical RX1→RX2 direction (with a warning when it is opposite the configured one). Sites near the baseline axis (endfire) are least sensitive to azimuth error.
- **Bad stations.** Each station is weighted by its measured phase scatter, but multipath is usually steady (a reflection off the house gives a clean, coherent, wrong phase), so it is not noisy and weighting cannot catch it. The fit therefore removes stations one at a time while the rest disagree with them (up to a third, keeping ≥2 spare), and lists them as "left out" with their bearing. Several left out in one direction means that direction is obstructed, and aircraft low on the horizon there will suffer too. With enough stations up to half may go, as long as the rest fit tightly with ≥3 spare. Losing more than a third flags the result: `--write-config` refuses it, because most stations disagreeing points at the site. If no subset fits cleanly the site itself is the problem and nothing is removed. A fitted cable delay much larger than `--cable-mismatch-m` allows is also flagged: the delay term is soaking up errors it cannot model.
- **Signal checks.** Coherence alone does not prove the station is there: one broadband noise source near both antennas (a computer, USB/Ethernet, a switching supply, an LED driver) is coherent too. `capture` therefore measures empty channels 300–700 kHz either side, at odd 100 kHz offsets to stay clear of FM stations and HD Radio sidebands. A station must be `--min-snr-db` (15) above the quieter of them, or it is rejected as noise. An AWOS must also show an AM carrier, so a silent frequency over a noisy background is not taken as a station. Outside the FM band, a coherent floor is reported as a common background, with a warning when it shows up on most stations. Each line also shows the peak level in dBFS and a CLIPPED count. Within 1 dB of full scale the solve warns; lower `--gain`.
- **Picking stations.** `--only NAME,...` and `--exclude NAME,...` work on `capture`, `plan` and `solve`. A bare call sign also matches its suffixed name, so `WTKM` matches `WTKM-FM`. `solve --only` refits an existing manifest on the stations you trust and turns off automatic outlier removal.
- **Repeatability.** `--repeat 2` (the default) retunes through the list twice. If the RX1/RX2 phase moves between retunes the solve warns, because the calibration would not hold.
- `phase_cal_sigma_rad` combines the fit residual, the measurement scatter, the geometry uncertainty (when there are no spare sites) and the band-extrapolation error. It is combined with each capture's measurement σ before converting to the cone σ (configs without it assume 10°). `--write-config` keeps a `config.json.bak-<stamp>`. Restart the trap afterwards.

Multi-freq: one shared capture under `captures/` while **any** listen freq is hot (OR trigger / hang on best SNR). Process writes channel/audio/json **only** for freqs that were above `snr_threshold_db`, both cut to the same first→last hot span. `_rx.json` carries `hot_channel_freqs_hz` and `channel_active_samples`; per-channel JSON adjusts `file_start_time` / `iq_timing` to the slice start for xcorr.
