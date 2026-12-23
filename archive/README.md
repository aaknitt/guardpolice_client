# Archived GuardPolice client receivers

Active path: `../guardpolice_client.py` with `../receivers/pluto.py` (continuous iqwire / `stream_start`).

Nothing here is maintained, and most scripts no longer run as they are.

Moved here when we standardized on the stream trap:

| File | What it was |
|------|-------------|
| `pluto_wavetrap.py` | One-shot / looped PPS-gated `capture` on `:5562` |
| `pluto_wavetrap_snr.py` | 1 Hz gated-block SNR trap (stream fallback) |
| `rtl_wavetrap_snr.py` | GNU Radio + Soapy RTL-SDR PIN-diode path |
| `find_pps_edge.py` | RTL RF PPS watermark detector (lazy-loaded by `process_recording` for old WAVs) |
| `CLIENT_RECEIVER_PROCESSING_UPLOAD_ARCHITECTURE.md` | RTL-era architecture notes |
| `TDOA-AM-Receiver-Setup.md` | Original system plan, mostly about the server |
| `*.grc`, `demod_am_from_wav_already_xlated.py` | GNU Radio flowgraphs behind the demodulator and channelizer |

Shared helpers used by the live path now live in `../pluto_ctl.py` and `../gp_snr.py`.
