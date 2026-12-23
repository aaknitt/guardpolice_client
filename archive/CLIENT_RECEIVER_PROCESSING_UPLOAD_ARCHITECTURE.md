# GuardPolice Client: Receiver, Processing, and Upload Architecture

## Purpose

This document captures:
- The current end-to-end architecture (capture -> processing -> upload).
- Operational lessons learned while tuning AM demod quality.
- Recommended future changes, including dead-code cleanup.

It is intended as a living engineering note for future maintenance.

## High-Level Data Flow

1. `rtl_wavetrap_snr.py` (GNU Radio + Soapy RTL-SDR) runs continuously.
2. On SNR trigger, it records full-rate stereo I/Q WAV (`recordings/*.wav`) with 1PPS timing pulse logic.
3. On capture close, it renames the WAV to `{open_unix}_{gnss_unix}.wav` then writes sidecars:
   - `{open}_{gnss}.json` — copy of dump1090 `aircraft.json` at close (ADS-B snapshot for upload/metadata).
   - `{open}_{gnss}_rx.json` — RX metadata (`rx_lo_hz`, `channel_freq_hz`, `iq_sample_rate_hz`), plus **`recording_file_open_unix_s`** and **`gnss_pulse_filename_anchor_unix_s`** (same integers as in the WAV basename).
4. It launches `process_recording.py -f <capture.wav>`.
5. `process_recording.py`:
   - Detects PPS pulse/time anchor.
   - Builds a 100 kS/s channelized I/Q stream in memory.
   - Writes `recordings/<stem>_channel.wav`.
   - AM-demods to `recordings/<stem>_audio.wav`.
   - Writes processing metadata JSON (`recordings/<stem>.json`), including the same **`recording_file_open_unix_s`** / **`gnss_pulse_filename_anchor_unix_s`** in `iq_timing` (parsed from the full-rate WAV stem), plus timing/PPS diagnostics.
   - Optionally uploads (`guardpolice_upload.py`) and then applies cleanup policy.

### Three JSON artifacts per transmission (why it looks noisy)

They serve different roles; only the middle one drives RF plumbing:

| File pattern | Produced by | Role |
|---|---|---|
| `recordings/<open>_<gnss>.json` | rtl_wavetrap (copy) | Frozen ADS‑B/dump1090 snapshot for ingest sidecar attachment. Not merged with RF timing. |
| `recordings/<open>_<gnss>_rx.json` | rtl_wavetrap | Receiver facts for **channel mixing** (`channel_freq_hz - rx_lo_hz`) plus the two basename epochs duplicated as explicit fields. |
| `recordings/<stem>.json` | process_recording | Pipeline output paths, **`iq_timing`** (PPS / fallback / uploads), echoes basename epochs next to **`iq_start_unix_approx`**. **`<stem>`** is truncated from **`iq_timing.iq_start_unix_approx`** when building output filenames (`<stem>_channel.wav`, `_audio.wav`, `.json`), so this stem **may differ** from `<open>` on the WAV if fractional seconds were used — see `full_rate_capture_basename_no_ext` inside that JSON for the original WAV stem. |

## Capture Layer Details (`rtl_wavetrap_snr.py`)

- RF source: RTL-SDR via Soapy in complex float (`fc32`).
- Center frequency:
  - `center_freq = config.freq * 1e6 - tune_offset_hz`
  - Manual gain is used (RTL AGC disabled).
- Capture format:
  - Full-rate WAV written as PCM16 stereo I/Q.
  - A fixed `0.5` complex headroom multiplier is applied before I/Q quantization.
- Triggering:
  - SNR estimate from FFT bin of interest vs estimated noise floor.
- Capture metadata:
  - `*_rx.json` is critical for accurate post-mix computation in processing.

### Sample-loss watchdog

`rtl_wavetrap_snr.py` runs a continuous background thread that compares the SDR source's `nitems_written(0)` to wall-clock × `gui_samp_rate`, and also takes a per-recording snapshot at WAV open/close. The output appears in both the console and `logfile/guardpolice.log`:

- **Continuous (every ~10 s, INFO):**
  ```
  sample watchdog: src_n=309977088 t=129.157s cum_miss=+0.065 ms eff_rate=2399998.790726 Hz
  ```
  Healthy receiver shows `cum_miss` in the µs–ms range and `eff_rate` within ~few ppm of `fs`. Persistent positive drift = device clock running slow or device is dropping samples.
- **Per-window WARN** if a 1-second window misses by > `_wd_warn_window_ms` (default 1.0 ms): indicates a likely USB/host overrun even when librtlsdr stays quiet.
- **Per-recording (at file close, INFO or WARN):**
  ```
  recording closed: recordings/<stem>.wav | wall_dur=… sink_samples=…
  expected=… miss=±… ms (effective rate=… Hz) src_delta=…
  ```
  - `sink_samples` = stereo frames written to the WAV.
  - `src_delta` = samples produced by the SDR source while the recording was open.
  - **If `src_delta == sink_samples`**, the GR pipeline is healthy and no in-pipeline drops occurred; any `miss_ms` is then attributable to wall-clock / sample-rate skew rather than dropped samples.
  - WARN threshold = `_wd_warn_cum_ms` (default 5.0 ms).

This was added after a cross-station investigation in which two receivers' files appeared to disagree by ~50 ms on a transmission and ~100 ms on the first PPS pulse. The watchdog confirmed neither receiver was actually dropping samples and neither had a meaningful clock-rate mismatch (~0.5 ppm on both); the apparent skew was the `alignToTow` settling artifact described below.

## PPS / GPS Time-Pulse Anchoring

This is how the client establishes a UTC anchor on each capture and why the design ended up the way it did. The settings here are tightly coupled across three files (`rtl_wavetrap_snr.py`, `find_pps_edge.py`, `process_recording.py`) — changing one without the others will silently misanchor recordings.

### Physical method (PIN diode + GPS time pulse)

- A u-blox GPS module's TimePulse output (TP0) is wired through a small driver into a PIN diode that briefly attenuates the RF front end.
- When the GPS pulse is **high**, the PIN is on → RF magnitude **drops**. So the falling RF edge in the recorded I/Q corresponds to the **rising** edge of the GPS TimePulse — which (with `alignToTow` set) is exactly GPS time-of-week (TOW), i.e. the integer-second top of UTC ± a few tens of ns.
- The recorder gates this scheme during each capture: PIN is *off* during the actual transmission (so the audio is clean), then GPS-TP gating is enabled in a brief window after the transmission ends, and the WAV is closed shortly afterwards.

### Why 1 Hz (not 10 Hz, not 20 Hz)

Earlier versions of the recorder used a 20 Hz, 30 % duty pulse train so multiple PIN dips were captured at the tail of each WAV — more edges = better fit precision. The downside was discovered during cross-station alignment work: at any pulse rate other than 1 Hz, the rising edges between any two stations are **not** at the same wall-clock instants because each station's `turn_pps_on` UBX write lands at a different point inside its 50 ms (20 Hz) or 100 ms (10 Hz) period. Only the TOW-aligned boundary is common across stations.

At 1 Hz, every pulse rising edge is at TOW, so two stations recording the same physical event produce TimePulse edges that share a wall-clock truth. This is essential for the cross-station math in `mlat_test_calcs.py` / `cross_cor_test_*`.

The trade-off: fewer edges per file means slightly higher position uncertainty in the L1 template fit (~√3 worse with one pulse vs three). At fs = 2.4 MS/s and a 100 ms pulse this is sub-µs in absolute terms — well below the 100 kS/s channel rate that downstream cross-correlation operates at — so the loss is invisible in practice.

### The `alignToTow` settling artifact (the first pulse is garbage)

When `turn_pps_on` (CFG-TP5 with `alignToTow` set) is written **mid-period**, the u-blox firmware does **not** start emitting full TOW-aligned pulses immediately. Empirically (10 % duty configured at 1 Hz), two pulses are produced in the first ~1.1 s after the UBX write:

1. A **settling pulse** that is *not* a clean TOW-aligned pulse:
   - Its **falling edge is locked to TOW_N + duty** (= TOW_N + 0.1 s at 10 % duty) — the firmware uses this falling edge to set up the aligned grid going forward.
   - Its **rising edge is asynchronous to GPS time** — the pulse width has been observed at ~50 ms on a 100 ms-duty configuration, so the rising edge lands ~50 ms before TOW_N + duty.
   - In other words: it is a partial pulse whose width tells you nothing about the configured duty and whose rising edge is **not** TOW.
2. The **first true TOW-aligned pulse** at TOW_(N+1) (one full second *after* the GNRMC for TOW_N — confirm with the timeline below). Width = configured duty (100 ms at 10 %).

Subsequent pulses (TOW_(N+2), TOW_(N+3), …) are also TOW-aligned and full-width.

**The settling pulse carries no usable timing information** (wrong width, wrong phase) and **must not be the detector's anchor**. Detection rules and recorder timing are designed so this is impossible by construction.

> *Historical note:* an earlier revision of this document and of `rtl_wavetrap_snr.py` assumed the first TOW-aligned pulse was at TOW_N (the same TOW whose GNRMC the recorder waits for). Field evidence later showed that the only pulse near TOW_N is the settling pulse, and the first full-width TOW-aligned pulse is at TOW_(N+1). The recorder now anchors on `parsed_gnrmc + 1` and sleeps long enough (1.5 s) to capture the real TOW_(N+1) pulse. Earlier recordings made with the `sleep(0.5)` / `pulse_time = parsed_gnrmc` combination contain *only* the settling pulse and have an off-by-one-second UTC anchor; they should be considered untrustworthy for cross-station math.

### Recorder timeline guarantees (per recording)

There are two clocks worth keeping straight: wall-clock-from-`turn_pps_on` (call it **t**) and wall-clock-from-the-`GNRMC`-for-TOW_N (call it **τ**). The state machine sleeps in **τ**, not in **t**, so timing constraints are easiest to verify in **τ**.

```
t = 0                turn_pps_on written (state Active → 1PPS_ON in timer_function).
                     Serial RX buffer flushed (drops in-flight GNRMC for TOW_(N-1)).
t ∈ [0, 1.0)         GPS reaches the next TOW boundary, TOW_N. A settling pulse
                     appears with its falling edge at TOW_N + duty
                     (= TOW_N + 0.1 s at 10%). Rising edge ~50 ms earlier,
                     asynchronous to TOW — this pulse is NOT a usable anchor.
TOW_N + ~0.08 s      GNRMC for TOW_N finishes arriving over 9600-baud UART.
                     parser returns TOW_N. Staleness check passes (TOW_N >
                     pps_start_time). Recorder sets pulse_time = TOW_N + 1
                     and enters the sleep branch. ── this is τ = 0 ──
τ ≈ +0.92            TOW_(N+1) arrives. First *true* TOW-aligned pulse fires
                     here, full configured duty (100 ms).
τ ≈ +1.5             sleep returns. turn_pps_off written.
τ ≈ +1.6             next 100 ms timer tick closes the WAV
                     (≈ TOW_(N+1) + 0.68 s).
τ ≈ +1.92            TOW_(N+2) *would* fire here — but PPS was already turned
                     off ~320 ms earlier, so it does not appear in the file.
```

Properties this guarantees:

- Every WAV contains exactly **one** TOW-aligned, full-width pulse (the one at TOW_(N+1)), with both rising and falling edges fully in the file.
- That pulse's falling edge sits ~580 ms before file end (TOW_(N+1) + 0.1 → file ends at ~TOW_(N+1) + 0.68), comfortably exceeding the detector template's 0.15 s right-margin requirement.
- The file **never** contains TOW_(N+2) or later — so the detector cannot lock onto a TOW-aligned-but-one-second-late pulse and produce a 1.000 s aliased anchor.
- The settling pulse is in the file but ~1.1 s before file end — well outside the detector's 0.7 s tail-search window. Even if it leaked in, its rising edge is at the wrong time and its width is wrong, so the 0.4 s template cannot fit it cleanly.
- `pulse_time` written into the filename (= `parsed_gnrmc + 1`) equals exactly the UTC second at which the TOW_(N+1) pulse rose in the file.

The post-GNRMC sleep duration (`1.5` s in `rtl_wavetrap_snr.py`) is what enforces this. Constraints:

- **Lower bound**: must extend past the TOW_(N+1) pulse falling edge plus the template right-margin → `S ≥ uart_delay + 1.0 + duty_seconds + template_right_margin ≈ 0.08 + 1.0 + 0.1 + 0.15 = 1.33 s`. We use 1.5 s for headroom against UART jitter and Qt timer phase.
- **Upper bound**: must turn PPS off before TOW_(N+2) starts → `S < 2.0 - uart_delay - tick_jitter ≈ 1.85 s`.

If duty cycle changes, recompute the lower bound; the upper bound is duty-independent.

### What if there's no valid GPS fix?

If `gps_valid` is False at the moment the state machine would transition Active → 1PPS_ON, the recorder skips the entire 1PPS cycle: it does **not** write `turn_pps_on`, it sets `pulse_time = ''`, and it goes straight to 1PPS_OFF / file close. In that case there is no PPS pulse anywhere in the file.

The recorder writes `"pps_pulse_present": false` into the `_rx.json` sidecar to declare this explicitly. `process_recording.py` reads that flag and, when it is False, **skips `detect_marker_time` entirely** rather than running the L1 detector on noise and producing a spurious anchor. Older captures without the flag default to running the detector, preserving backward compatibility.

### Detector template (`find_pps_edge.py`)

`STEP_PATTERN` is a piecewise-constant `mean → min → mean` reference in linear I^2 + Q^2 units. The L1 detector slides this template across the tail of the file and reports the position of minimum `Σ |ref − power|`.

Current template for 1 Hz, 10 % duty:

```python
STEP_PATTERN = [
    (0.150, True),    # 0.150 s of "mean" (no PIN) before the pulse
    (0.100, False),   # 0.100 s of "min" (PIN on) — must equal the actual pulse width
    (0.150, True),    # 0.150 s of "mean" after the pulse
]
MARKER_OFFSET_SEC = 0.150  # marker = template_start + 0.150 s = pulse falling edge = TOW
```

Two design constraints:

- The `min` segment width must **equal** the actual TOW pulse width, otherwise the L1 score becomes a flat-bottomed valley (template "fits" anywhere the pulse-width-minus-template-min plateau allows) and `argmin` becomes noise-dominated. Observed during early debug: a 30 ms template against a 50 ms pulse gave a 40 ms flat L1 plateau.
- The `mean` segments on each side must be ≥ the *largest possible* settling pulse (worst case ≈ duty_seconds) so the template cannot slide left and accidentally fit the settling pulse. With 100 ms pulses, 150 ms mean on each side is comfortable.

After the discrete `argmin`, `refine_minimum_quadratic_window` does a sub-sample quadratic fit around the valley vertex; the marker time is the refined or discrete min plus `MARKER_OFFSET_SEC`. `process_recording.py` uses the discrete (non-refined) min by default for stability.

### Coupling between duty cycle and template width

This is the one rule to remember when changing settings: **the `min` segment of `STEP_PATTERN` must equal the actual GPS pulse width**.

If you change `enable_gps_1pps.py` / `turn_pps_on` to a different duty cycle, you **must** also update `STEP_PATTERN`'s `min` width:

| Duty (1 Hz) | Pulse width | `STEP_PATTERN` min | Mean framing (each side) |
|---|---|---|---|
| 5 % | 50 ms | 0.050 | ≥ 0.100 (worst-case settling) |
| 10 % | 100 ms | 0.100 | ≥ 0.150 (current) |
| 20 % | 200 ms | 0.200 | ≥ 0.250 |

The recorder's post-GNRMC sleep is fine for any duty ≤ ~40 % at 1 Hz.

### Cross-receiver behaviour to be aware of

Two u-blox modules can produce **different actual pulse widths** when given identical CFG-TP5 ratio bytes. Observed in the field: one module honored a 5 % duty request as 50 ms, another rendered the same UBX message as ~18–20 ms. The `pulseLenRatio` field is interpreted with different precision/quantization on different module families and firmwares, especially below ~10 % duty. Workarounds:

- Increase duty to ≥ 10 % (current setting). Above this, both modules track ratio cleanly.
- Or switch CFG-TP5 to **`isLength` mode** (set flag bit 4) and specify the absolute pulse length in microseconds. This is more deterministic across u-blox families. `archive/enable_gps_1pps.py` currently uses ratio mode; adding `--pulse-len-us` would address the portability concern definitively.

## Processing Layer Details (`process_recording.py`, `get_ch_bw_from_wav.py`, `demod_am_from_wav.py`)

### Channelization

- Input: full-rate I/Q WAV.
- Mix frequency:
  - Preferred: `mix_hz = channel_freq_hz - rx_lo_hz` from `*_rx.json`.
  - Fallback: legacy `tune_offset_hz` from config.
- Filter/resample:
  - Channel LPF cutoff from `config.channel_lpf_hz`.
  - Optional linear-phase FIR path (`linear_phase_channel: true`) or IIR path.
  - Resample to 100 kS/s.

### AM Demod

- Current active settings in config:
  - `demod.enable_complex_dc_blocker: false`
  - `demod.fine_freq_correct: false`
  - `demod.envelope_mode: "aggressive"` (note: valid modes are `slow` or `aggressive`)
- Paths available in code:
  - `slow`: envelope tracking style (`|x|` with slow carrier estimate and normalization).
  - `aggressive`: legacy pre-envelope complex AGC path.
- Optional fine-frequency correction exists (`auto`/`fft_peak`/`phase_median`) but can be disabled.

### Audio Output

- Demod output: mono WAV at 8 kHz (float by default; int16 optional).
- Audio DC/high-pass handling happens post-demod in audio domain.

## Upload Layer Details (`guardpolice_upload.py`)

- Endpoint: `POST {upload.base_url}/v1/captures`
- Multipart fields:
  - `metadata` (JSON as form value),
  - `iq` — **the 8 kHz mono demod audio WAV** (server upsamples on its end as needed). Earlier versions sent the 100 kHz channel I/Q WAV here; that was changed because the receiving side wanted a single small audio artifact rather than baseband I/Q. Field name kept as `iq` for backward compatibility with the server schema.
  - `audio` (MP3 of the same demod audio WAV, produced via ffmpeg).
- Optional ADS-B snapshot embedded in metadata from dump1090 JSON.
- Uses `requests` when installed, otherwise `urllib`.
- Configurable timeout, auth token, node metadata.

## Cleanup Policy

Controlled by `cleanup` config:
- Conditional cleanup after successful upload only (optional).
- Independent flags for deleting:
  - full-rate I/Q WAV,
  - channel I/Q WAV,
  - demod audio WAV,
  - output JSON,
  - ADS-B sidecar JSON,
  - temp upload MP3.

## Lessons Learned

1. Accurate post-mix requires true RX LO metadata.
   - Relying only on `tune_offset_hz` is fragile.
   - `*_rx.json` significantly improved correctness.

2. Complex DC blocker before AM envelope was a major quality risk.
   - The fast path complex DC subtraction (`x - moving average(x)`) altered signal behavior before `|x|`.
   - In real operation, disabling it (`enable_complex_dc_blocker: false`) eliminated the observed "bad/underwater" artifacts.

3. Fine frequency correction can help in some files, but is not universally required.
   - It is now optional and should remain opt-in until long-term evidence supports default enablement.

4. Older NumPy compatibility matters on target devices.
   - Avoid `np.asarray(..., copy=...)` patterns unsupported by older NumPy builds.

5. Configuration clarity is important.
   - `envelope_mode` currently supports `slow` and `aggressive`.
   - Any value like `"fast"` silently falls back in code paths; this can hide user intent.

6. Always anchor TDOA on a **TOW-aligned** pulse, never the settling pulse, and **only one** TOW-aligned pulse in the gating window.
   - With u-blox `alignToTow`, the first observable pulse after a CFG-TP5 write is a non-aligned, partial-width "settling" pulse whose falling edge is locked to TOW_N + duty but whose **rising edge is asynchronous to GPS time** — useless across stations.
   - The first *true* TOW-aligned pulse fires at **TOW_(N+1)**, one full second after the GNRMC for TOW_N. The recorder therefore sets `pulse_time = parsed_gnrmc + 1` and sleeps long enough (~1.5 s) past the GNRMC to capture TOW_(N+1) in the file.
   - Just as bad: if the gating window contains **two** TOW-aligned pulses (TOW_(N+1) and TOW_(N+2)), the L1 detector matches both equally well and may lock onto either, but `pulse_time` was set to TOW_(N+1) — so a TOW_(N+2) lock produces a downstream UTC anchor off by **exactly 1.000 second** in a way that's hard to spot in audio QA.
   - The recorder window length and the detector tail width must jointly guarantee that the searched portion of the WAV contains **exactly the TOW_(N+1) pulse** — excluding both the earlier settling pulse and the later TOW_(N+2) pulse. See **PPS / GPS Time-Pulse Anchoring** above.
   - **Earlier-revision warning:** a prior version of this code did `pulse_time = parsed_gnrmc` and `sleep(0.5)`, on the assumption that the first TOW-aligned pulse fires at TOW_N. Field evidence later showed that the pulse near TOW_N is only the settling pulse; the real TOW-aligned pulse is at TOW_(N+1). Recordings made under that prior revision contain only the settling pulse and have an off-by-one-second anchor — discard them for cross-station math.

7. Pulse-rate choice for cross-station alignment is a **design** choice, not a precision choice.
   - Higher rates (10 Hz, 20 Hz) give more pulse edges per file → marginally better single-station fit precision.
   - But only the 1 Hz TOW-aligned edge is a **common reference** between independently triggered receivers. Sub-µs single-station precision is wasted if the cross-station event is wrong by 50 ms.
   - The pipeline now uses 1 Hz, accepting the ~√3 worse single-station fit (still sub-µs at fs = 2.4 MS/s, well below the 100 kS/s downstream rate) in exchange for cross-station validity.

8. u-blox modules can interpret CFG-TP5 ratio bytes differently across families.
   - Observed in the field: identical CFG-TP5 bytes producing 50 ms on one module and ~18–20 ms on another at the same nominal duty.
   - Mitigations: stay above ~10 % duty (current setting), and/or switch to `isLength` mode (absolute µs, more deterministic across families). See **Cross-receiver behaviour to be aware of** above.

9. Upload `iq` field carries demod audio, not channel I/Q.
   - The server-side ingest expects an 8 kHz mono audio WAV under the `iq` form field name (kept for schema compatibility).
   - If we need to ship raw I/Q for offline science later, it should be a *separate* multipart field, not a re-overload of `iq`.

10. The serial buffer must be flushed at `turn_pps_on` to avoid a "stale GNRMC" race.
    - Each Qt-timer tick reads available UART bytes and tries to extract the *latest* `$GNRMC...\r\n` from `self.serial_buffer`. If a sentence is mid-transmission at tick boundary, the parser returns `None` that tick and the partial bytes persist into the next tick.
    - GNRMC transmission at 9600 baud lasts ~80 ms — about **8 % of every second**. So roughly 8 % of the time, the `Active → 1PPS_ON` transition happens *while* a GNRMC for the **previous** TOW is still being shifted out the UART.
    - Without flushing, the next tick finishes assembling that earlier sentence, and the `1PPS_ON + parsed_gnrmc` branch fires using a TOW that **predates `turn_pps_on`** — i.e. a TOW where no PPS pulse was ever produced. The recorder would then close the file too early to contain the real TOW_(N+1) pulse, so `find_pps_edge` has no real pulse to lock onto and produces a garbage anchor.
    - Fix in `rtl_wavetrap_snr.py`'s `Active → 1PPS_ON` branch: immediately after `ser.write(turn_pps_on)`, both flush the OS UART buffer (`self.ser.reset_input_buffer()`) and clear the in-memory `self.serial_buffer`. Belt-and-braces validation in the `1PPS_ON` branch additionally rejects any GNRMC whose timestamp is `<= self.pps_start_time`, with a `_log.warning` so the race is visible in logs if it ever fires anyway.
    - Pre-condition: wall-clock must be NTP-synced to within < 1 s of GPS time (already required by the gnss_anchor logic).

11. Recorder declares pulse presence in `_rx.json`; processing trusts it.
    - The recorder writes `"pps_pulse_present": true|false` into the `_rx.json` sidecar at file close. True for a normal 1 Hz cycle that completed; False when the recorder bailed `Active → 1PPS_OFF` because `gps_valid` was False at end-of-Active (no 1PPS pulse ever produced for that recording).
    - `process_recording.py` reads the flag and **skips `detect_marker_time` entirely** when it is False — running the L1 detector on a pulse-less tail just produces a spurious anchor locked onto noise, which is worse than admitting "no anchor available." `iq_timing.iq_time_source` then naturally falls through to the filename-second-epoch fallback and the output JSON records `pps_pulse_present_from_sidecar: false` for downstream traceability.
    - Older recordings without the field default to running the detector (backward compatible).

## Why disabling complex DC blocker is acceptable

Disabling the pre-envelope complex DC blocker is not inherently "wrong":
- AM envelope demod can tolerate carrier offset in ideal conditions.
- We still perform post-demod audio conditioning (HPF/mean removal).
- Empirical A/B testing on this deployment showed better audio with blocker disabled.

Risk to monitor:
- If a strong true DC spur appears in certain captures, re-evaluate with per-file diagnostics rather than re-enabling globally by default.

## Proposed Future Improvements (Prioritized)

### P0 (short term, high value)

1. Make stable defaults explicit:
   - Keep `enable_complex_dc_blocker: false`.
   - Keep `fine_freq_correct: false` unless a file-specific need appears.
   - Use explicit valid envelope mode (`slow` or `aggressive`) everywhere.

2. Add config validation at startup:
   - Warn/error on unknown enum-like values (for example invalid `envelope_mode`).
   - Validate numeric ranges once, early.

3. Add demod diagnostics toggle:
   - Log chosen demod path and key parameters per file.
   - Optional debug dump of pre/post key signals for one capture.

### P1 (medium term)

4. Consolidate processing config handling:
   - Centralize demod/channel defaults in one module.
   - Avoid duplicated fallback logic between scripts.

5. Improve offline reproducibility harness:
   - Add a small script to re-run demod variants on one saved `*_channel.wav` and compare outputs quickly.

6. Consider keeping channel I/Q as float format option:
   - Current channel WAV write is PCM16 and may hide subtle clipping/quantization effects.
   - Optional float archival mode can improve analysis quality.

### P2 (cleanup and debt reduction)

7. Dead-code and legacy-path review:
   - Reassess the GNU Radio legacy demod path in `demod_am_from_wav.py --gr`.
   - Remove old comments/flags that no longer match runtime behavior.
   - Prune stale helper scripts once replaced by tested equivalents.

8. Documentation pass:
   - Align README/docs with actual accepted config values and defaults.
   - Add one "known-good" config profile for deployment.

## Candidate Dead Code / Redundant Paths to Revisit

These are candidates for removal only after a stability soak period:
- Legacy GNU Radio demod fallback path in `demod_am_from_wav.py` (`--gr`) if no longer used operationally.
- Any demod fine-frequency branches not used in production after validation period.
- Old comments mentioning outdated behavior (for example terminology mismatches like `offset_freq_khz` carrying Hz values).

Do not remove immediately:
- Keep alternate paths behind flags until we have enough regression recordings to confirm no hidden dependency.

## Open Questions

1. Should we standardize on `slow` or `aggressive` envelope mode for production?
2. Do we want to enforce strict config validation (hard-fail) or warn-and-continue?
3. Should channel I/Q archival become float (or dual-write) for troubleshooting quality regressions?

## Suggested Near-Term Action Plan

1. Run for several days on current stable settings.
2. Tag a "known good" config snapshot.
3. Build a short regression corpus of captures with historically bad audio.
4. Then perform targeted removal of confirmed-unused code paths.

