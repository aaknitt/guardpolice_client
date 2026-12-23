# LiveATC / Icecast feed plan (client)

Optional per-channel audio feed to LiveATC (or any Icecast server), alongside GuardPolice capture/upload. This is the implementation plan for the **native live path** in our client — not rtl-airband on a shared Pluto IQ feed.

**Related:** `CLIENT_RECEIVER_PROCESSING_UPLOAD_ARCHITECTURE.md`, `PLUTO_RECEIVER.md`, server `docs/BACKEND_SCALING_PLAN.md` (orthogonal).

---

## 1. Goals

- Per listen frequency, configure destinations: **`guardpolice`**, **`liveatc`**, or **both**.
- LiveATC gets **SNR/squelch-gated voice**, not 24×7 open squelch hash — but the **Icecast mount stays connected** (silence / near-silence when idle).
- **LiveATC-only** channels skip GuardPolice post steps (no channel IQ artifacts, no upload, no `process_recording`).
- GuardPolice TDOA path stays event-driven: gated full-rate/channel IQ + post demod for map audio.
- Prefer **one SDR owner** (`receivers/pluto.py` / iqwire). Do not require Soapy multi-client or rtl-airband on the same Pluto stream.

## 2. Non-goals

- Replacing GuardPolice channel IQ / MLAT with streamed audio.
- Making post-process MP3 clips the primary Icecast source (store-and-forward / liquidsoap) — allowed only as a prototype, not the target.
- Forcing rtl-airband to consume iqwire via SoapyRemote (possible in theory; wrong owner of timing/LO; two demod stacks).
- Bundling LiveATC account provisioning — operators still arrange mounts with LiveATC; we only implement the source client.

## 3. Why native (not rtl-airband + Soapy share)

| Approach | Verdict |
|----------|---------|
| **Bake Icecast into GP client** | Best for Pluto/LibreSDR stations that already run our timed IQ consumer. |
| **rtl-airband on a separate RTL** | Fine for LiveATC-only (or audio-only) sites; no share needed. |
| **Soapy / SoapyRemote “share” one Pluto** | One process still owns the device. Bridging iqwire → Soapy for rtl-airband is a custom tee **plus** a second demod; loses our PPS/timing stack unless GP remains the source of truth anyway. |

**Rule:** the process that holds iqwire is the IQ server. Icecast is an **output** of that process (or a thin sibling fed by an internal tee we control). rtl-airband remains a **peer product on its own radio**, not a co-tenant on the TDOA SDR.

---

## 4. Target architecture

```
iqwire (Pluto/LibreSDR)
    │
    ▼
receivers/pluto.py (single IQ owner)
    │
    ├── per-channel SNR / activity (existing trap ideas)
    │
    ├── [dest includes liveatc]
    │       continuous cheap channelize → AM → squelch → MP3 → Icecast (persistent mount)
    │
    └── [dest includes guardpolice]
            SNR open/close → WAV + _rx.json → process_recording
                → channel IQ + AM audio + upload (unchanged)
```

### Demod: shared code, not one shared live instance for TDOA

| Use | Demod | Notes |
|-----|--------|------|
| Icecast | **Live** AM + squelch instance per LiveATC channel | Low latency; silence when idle; mount always up |
| GuardPolice map MP3 | **Post** AM on gated channel IQ (today’s `demod_am_from_wav`) | Matches uploaded IQ window / trim |
| GuardPolice `iq.wav` | Channelize only (no AM) | Required for server xcorr |

Reuse **`demod_am_from_wav` primitives** (envelope, AGC, rates) in the live path; do **not** make the live stream the source of truth for MLAT IQ. Optional later optimization: fill upload MP3 from a ring buffer of the live demod for the same active window (nice-to-have, not Stage 1).

### LiveATC-only channel

- Run live AM → Icecast only.
- Do **not** arm GP capture for that freq (no hot→record for GP, or record but skip spawn/upload — prefer **never open** GP artifacts).
- No `process_recording`, no GuardPolice HTTP.

### Both

- Live path always on for that freq.
- Existing gated capture + `process_recording` + upload unchanged for GP artifacts.

### GuardPolice-only

- Current behavior; no Icecast thread/connection.

---

## 5. Configuration sketch

Extend channel plan (exact schema TBD; keep backward compatible with bare `freqs_mhz: […]`):

```json
{
  "freqs_mhz": [126.875, 125.35, 121.5],
  "channels": [
    {
      "mhz": 126.875,
      "destinations": ["guardpolice", "liveatc"],
      "liveatc": {
        "server": "audio-in.liveatc.net",
        "port": 8010,
        "mount": "YOUR_MOUNT",
        "username": "source",
        "password": "…",
        "bitrate_kbps": 16,
        "sample_rate_hz": 16000,
        "name": "Local TWR",
        "genre": "ATC"
      }
    },
    {
      "mhz": 121.5,
      "destinations": ["liveatc"],
      "liveatc": { "server": "…", "port": 8010, "mount": "…", "password": "…" }
    },
    {
      "mhz": 125.35,
      "destinations": ["guardpolice"]
    }
  ],
  "liveatc": {
    "enabled": true,
    "squelch_snr_db": 10,
    "squelch_hang_ms": 500,
    "reconnect_s": 5
  }
}
```

Legacy: missing `channels` / `destinations` ⇒ treat every `freqs_mhz` entry as `["guardpolice"]` only.

Secrets: prefer env or a side file for Icecast passwords later; plaintext in config is OK for Stage 1 on a locked field host.

---

## 6. Live audio pipeline (Stage 1 design)

Per LiveATC-configured channel, while streaming IQ:

1. **Mix / channel LPF / decimate** to a modest audio-oriented rate (e.g. 16–48 kS/s complex), cheaper than the linear-phase TDOA path (IIR or short FIR acceptable).
2. **AM demod** → mono float.
3. **Squelch** from SNR (reuse trap estimator ideas or a simple channel-power vs noise). Open: pass audio; closed: zeros (or soft fade). Hang time to avoid chop.
4. **Encode** CBR MP3 (16 kbps typical for LiveATC-class feeds).
5. **Icecast source** client (`libshout` via binding, or a small subprocess). Persistent connection; reconnect with backoff.
6. **Metrics:** mount up/down, reconnects, open-squelch duty cycle, encode backlog.

CPU: only channels with `liveatc` in destinations. Cap concurrent LiveATC channels if needed (config).

### Threading / process model

Prefer a **dedicated thread or process** per mount (or one encoder process with N channels) so Icecast backpressure never stalls the IQ callback / GP capture writer. IQ → lock-free/ring buffer → live worker.

---

## 7. Interaction with existing GP capture

- **SNR trap / lead-trail / active windows** remain authoritative for GuardPolice.
- Live squelch thresholds may mirror `snr_threshold_db` or use `liveatc.squelch_snr_db` independently (LiveATC often wants slightly different hang than TDOA open/close).
- When both are enabled, a transmission may: open Icecast squelch **and** open a GP recording — independent state machines sharing the same IQ clock.
- Closing a GP capture still spawns `process_recording` only if that event included at least one GP destination channel that was hot (today’s emit gate). LiveATC-only energy must not force upload.

---

## 8. Implementation phases

### Phase 0 — Decisions / spikes (short)

- [ ] Confirm LiveATC mount parameters with a test Icecast (local `icecast2` or a spare mount): bitrate, sample rate, TLS, source user.
- [ ] Spike: Python `libshout` / `python-shout` vs ffmpeg `icecast://` subprocess vs thin C helper — pick one maintainable on Pi-class hosts.
- [ ] Spike: live AM CPU cost at 3.072 MS/s for 1 vs N channels on the field machine.

### Phase 1 — MVP (Pluto stream path)

- [ ] Config schema: `destinations` + `liveatc` block; legacy default GP-only.
- [ ] `LiveAtcPublisher` (name TBD): ring buffer in, MP3+Icecast out, reconnect, silence when squelched.
- [ ] Hook from `receivers/pluto.py` IQ path for channels with `liveatc`.
- [ ] Skip GP record/process/upload when the only hot destinations are LiveATC (or never arm GP for LiveATC-only freqs).
- [ ] Logging + simple status line (mount connected, squelch open).
- [ ] Document operator setup (LiveATC volunteer process + our config keys) in `PLUTO_RECEIVER.md` or a short `LIVEATC.md`.

### Phase 2 — Hardening

- [ ] Independent squelch/hang tuning; optional audio HPF/LPF for ATC intelligibility.
- [ ] Backpressure / drop strategy if encoder lags (never block IQ).
- [ ] Multi-channel stress; CPU cap; disable live path under `process_max_concurrent`-style overload if needed.
- [ ] Password via env (`GUARDPOLICE_LIVEATC_PASSWORD` or per-mount).
- [ ] Optional: reuse live audio ring for GP upload MP3 when both destinations fired (dedupe demod).

### Phase 3 — Optional / later

- [ ] RTL path parity (archived `rtl_wavetrap_snr`) if those hosts should dual-feed without a second dongle.
- [ ] Local Icecast monitor mount for pre-LiveATC soak tests.
- [ ] Explicit “do not use Soapy tee” note left as-is; separate RTL + rtl-airband documented as the supported alt topology.

---

## 9. Alt topology (supported, out of tree)

```
[Pluto + GP client]          → GuardPolice only
[RTL + rtl-airband]          → LiveATC only
```

No IQ sharing. Prefer this when LiveATC and TDOA are on different hardware or different sites.

---

## 10. Risks

| Risk | Mitigation |
|------|------------|
| Live demod steals CPU from capture/channelize | Cheap filters; dedicated thread; limit LiveATC channel count; drop audio not IQ |
| Icecast stalls block streaming | Decouple via ring buffer; timeout reconnect |
| Squelch too open → LiveATC noise complaints | Conservative SNR + hang; match their feed QA |
| Squelch too tight → clipped calls | Align hang with GP `hang_tail_*` experience |
| Dual AGC/demod drift vs map audio | Accept difference; or Phase 2 ring-buffer reuse for GP MP3 |
| Credential leak in config | Env/side file; file perms |

---

## 11. Success criteria

- Channel A → GP only: behavior identical to today.
- Channel B → LiveATC only: mount stays up; voice on SNR open; **no** `process_recording` / upload.
- Channel C → both: LiveATC hears the call with low latency; GuardPolice still gets timed channel IQ + map audio + upload.
- Killing Icecast server: IQ/GP capture continues; live path reconnects without restarting the streamer.
- No Soapy/rtl-airband required on the Pluto host for this feature.
