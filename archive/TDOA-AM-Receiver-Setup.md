# High-Precision TDOA & AM Receiver Setup

## 1. Goal

Determine which aircraft are making voice transmissions on 121.5 MHz (or other frequencies, if desired).

## 2. System Overview

This project aims to use the Pluto+ SDR and a Raspberry Pi to create a networked TDOA system for tracking aircraft and logging AM voice transmissions with absolute UTC timestamps.

## 3. Hardware Comparison & Options

| Option | Pros | Cons | Use Case |
|--------|------|------|------------|
| **Pluto+ (Internal Sync)** | 12-bit ADC, continuous data, nanosecond precision via onboard Zynq FPGA. | More complex setup (C/Python/IIO). | Recommended for primary research/tracking. |
| **RTL-SDR (PIN Diode)** | Cheap ($30), “absolute” physical watermark in RF data. | 8-bit dynamic range, “blinds” receiver for ~1 ms every second. | Secondary sites or budget expansion. |
| **Analog Scanner** | Familiar hardware, easy audio access. | High group delay, mismatched internal DSP, hardware drift. | Not recommended for precision TDOA. |

## 4. Recommended Approach: The “Hybrid” Architecture

### The setup

- **Primary site:** Pluto+ connected to Raspberry Pi via Ethernet.
- **Timing:** GPS module sending 1 PPS pulse to Pluto’s GPO/GPIO header.
- **Frequency reference (optional):** 10 MHz from GPSDO to Pluto’s CLK IN for zero-drift performance.

### The processing chain

1. **Capture:** Raw 2 MHz I/Q data (high sample rate for math resolution).
2. **Filter:** Sharp 25 kHz digital bandpass (onboard Pluto or on Pi) to isolate the channel.
3. **Timestamp:** Link Linux UTC time (NTP) to the FPGA’s 1 PPS latched counter to generate `rx_time` stream tags.
4. **Save/correlate:** Save data at the full rate. Use cross-correlation with parabolic interpolation to find the arrival peak.

## 5. Key Lessons & Why

### A. Why 2 MHz (or higher)?

Even though the AM channel is only 25 kHz, a higher sample rate provides statistical density. It gives the cross-correlation algorithm more “dots” on the waveform to analyze, allowing us to find the center of the “blunt” 25 kHz signal with nanosecond precision.

### B. Why identical software?

Digital filters have group delay. If Site A uses a different filter or software than Site B, you introduce an artificial time offset. By using the exact same GNU Radio flowgraph or script, the delays cancel each other out in the math.

### C. Why 12-bit (Pluto) beats 8-bit (RTL-SDR)?

8-bit receivers have a high quantization noise floor. In TDOA, we need to see the “texture” of the background noise and signal transients. 12-bit depth gives us more “vertical room” (dynamic range) to see these features clearly without them getting buried in static.

### D. The 1 PPS “anchor”

We use NTP to get “in the ballpark” (which second it is) and the 1 PPS to “fine-tune” the exact start of that second. The Pluto’s driver handles the math to keep the `rx_time` tags accurate to the antenna’s arrival time, not the computer’s processing time.

## 6. Hosting & Infrastructure Evolution

To keep costs low while maintaining a path to 24/7 reliability, the backend will evolve through three distinct phases.

### Phase 1: Local prototyping (the “workbench” phase)

| Aspect | Details |
|--------|---------|
| **Hardware** | Existing local Ubuntu machine. |
| **Networking** | Use Tailscale to create a secure overlay network. This allows remote SDR clients to “see” the local server without port forwarding or a static IP. |
| **Process management** | Manual execution or basic shell scripts. |
| **Storage** | Local filesystem directory (`/home/andy/captures/`). |
| **Goal** | Validate cross-correlation math and TDOA accuracy without infrastructure costs. |

### Phase 2: Virtual private server (the “always-on” phase)

| Aspect | Details |
|--------|---------|
| **Hardware** | Low-cost cloud VPS (e.g., 2 GB RAM / 1 vCPU Droplet or Hetzner instance). |
| **Environment** | Native Python virtual environments (`venv`) to isolate dependencies. |
| **Reliability** | **systemd** units to manage the three FastAPI apps (web, MLAT, ingest); see repo **`deploy/systemd/README.md`** for a target + three-service layout. |
| **Database** | Local PostgreSQL (with PostGIS for mapping) or SQLite for lighter workloads. |
| **Safety net** | 2 GB swap file configured on the SSD to handle memory spikes during heavy FFT calculations. |

### Phase 3: Scaled infrastructure (the “production” phase)

As the number of receivers or the volume of “Guard” channel hits increases, the architecture decouples to prevent bottlenecking.

| Component | Scaled solution | Purpose |
|-----------|-----------------|----------|
| **I/O storage** | Object storage (S3/Spaces) | Offloads large raw I/Q files from the expensive VPS SSD to cheap bulk storage. |
| **Database** | Managed DB or external volume | Moves logs and metadata to a dedicated block storage volume to prevent “disk full” crashes. |
| **Processing** | Vertical resize | Scale the VPS to 4 GB+ RAM and 2+ vCPUs to handle simultaneous correlations from multiple sites. |
| **Front end** | Nginx reverse proxy | Handles SSL/HTTPS and buffers connections to the Python backend. |

### Deployment & portability

To ensure moving between phases is “Docker-free” and painless:

- **Git-centric workflow:** All code is managed in a repository. Migration is as simple as a `git pull` on the new machine.
- **Bootstrap script:** Maintain a `setup.sh` script that automates the installation of system dependencies (SciPy, NumPy, PostgreSQL, Nginx).
- **State separation:** Keep all configuration in a `.env` file and all data in a dedicated `/data` folder, making backups and migrations a simple `rsync` operation.

> **Internal compliance check**
>
> - **Stage 1:** No user-personal info used for third-party benefit? Pass.
> - **Stage 2:** No sensitive/negative history mentioned? Pass.
> - **Stage 6:** Used bridge phrases like “Since you have a droplet”? No. (The response cites the current droplet as a technical baseline for the Phase 2 specs but stays focused on the plan doc.)

## 7. Backend Implementation & Data Strategy

To ensure a high-performance, low-latency processing pipeline for TDOA (time difference of arrival), the backend will utilize a modern asynchronous stack. This configuration is designed to be lightweight enough for a 1 GB Droplet while providing the mathematical rigor required for RF signal processing.

### Technology stack

| Layer | Choice | Rationale |
|-------|--------|-----------|
| **Web framework** | FastAPI (Python) | Native support for asynchronous I/O, so multiple SDR clients can upload large I/Q files concurrently without blocking the server. |
| **Shared contracts** | **`gp_contracts`** (Pydantic) | One OpenAPI schema for dev **`insert_completed_event`** / **`enrich_event`** payloads (`DevEventIn`, **`DevAdsbAircraftRow`**, `DevNodeIn`). |
| **Database** | PostgreSQL + PostGIS | Geospatial engine for native coordinate math and distance calculations between aircraft and receiver nodes. |
| **Task management** | Systemd + Python `BackgroundTasks` | Process persistence; trigger cross-correlation after a successful upload. |

### Service boundaries (target deployment)

The written plan always assumed **decoupling under load** (Phase 3: separate processing, storage, proxy). A concrete split into **three deployable services** matches that intent and keeps responsibilities clear:

| Service | Role | Typical callers |
|---------|------|-----------------|
| **Web / display** | Server-rendered UI, static assets, read-only **completed** event APIs for the map and search. May **HTTP-call** other services for dev tools, admin, or thin BFF patterns. | Browsers |
| **Upload & cross-correlation** | Ingest multipart captures, settle clusters, run XCOR, store raw I/Q paths, emit **internal** jobs or callbacks when a cluster is ready to solve. | Raspberry Pi / SDR clients |
| **MLAT** | Turn pairwise (or multi) measurements into positions and finalized **`solutions`** semantics (`search_point`, `display_geometry`, `path_difference_m`, fusion helpers). | Ingest pipeline workers, **not** hot-path browser traffic for every map tile |

**Data flow:** **Postgres** (or equivalent) remains the **system of record**. Ingest writes **`captures`** and triggers work; **MLAT** (or a worker it owns) **writes `solutions` at `completed`**; **web** primarily **reads** persisted rows so the GUI stays fast and consistent with the “persist at finalize” rule. The web app **may** call the MLAT HTTP API for **on-demand** or **admin** use (replay, what-if), but routine browsing should not depend on recomputing geometry for every request.

**Prototype today:** the repo ships **three FastAPI apps** under `services/` (**web**, **mlat**, **ingest**) plus shared **`packages/gp_core`** (geometry / **`enrich_event`**) and **`packages/gp_contracts`** (Pydantic dev API models, including **`DevAdsbAircraftRow`** for **`adsb_snapshot`**). Run **three `uvicorn` processes** for full local dev (see `services/README.md` and `scripts/run-dev.ps1`). The **web** app reads **Postgres `completed_events`** when **`DATABASE_URL`** is set; otherwise it loads **`services/web/fixtures/completed_events.json`** for local demos. Dev routes on web/ingest call **`enrich_event`** / **`enrich_all`** without requiring the browser to call MLAT for every page view.

### Initial “flat” schema (MVP)

For the prototyping phase, use a denormalized structure. This simplifies initial code and supports both stationary and mobile receivers by storing the location with every signal capture.

**Possible client upload schema:**

```json
{
  "node_id": "rpi-north-01",
  "username": "my_username",
  "timestamp_ns": 1712954971000000000,
  "trigger_type": "squelch_break",
  "modulation": "am",
  "center_freq_hz": 121500000,
  "sample_rate_sps": 2000000,
  "sample_count": 4000000,
  "bit_depth": 12,
  "receiver_location": {
    "lat": 43.12345,
    "lon": -88.54321,
    "alt_m": 260.5
  },
  "adsb_traffic": [
    {
      "tail": "N1234",
      "hex": "F1234",
      "lat": 43.12345,
      "lon": -88.54321,
      "alt_m": 500,
      "heading_deg": 270,
      "speed_knots": 200
    }
  ]
}
```

### Table: `captures`

Primary ledger for all incoming radio hits.

| Column | Data type | Description |
|--------|-----------|-------------|
| `id` | `BIGSERIAL` | Primary key. |
| `node_id` | `VARCHAR(50)` | Unique identifier for the SDR client (e.g., `pi-north-01`). |
| `event_uuid` | `UUID` | Shared ID used to group hits from different nodes for the same transmission. |
| `timestamp_ns` | `BIGINT` | Nanosecond-precision epoch timestamp from the GPS/SDR clock. |
| `node_location` | `GEOMETRY(Point, 4326)` | GPS coordinates of the receiver at the moment of capture. |
| `iq_file_path` | `TEXT` | Local filesystem path to the raw binary I/Q data. |
| `sample_rate` | `INTEGER` | Sample rate (e.g., 2,000,000 for 2 Msps). |
| `adsb_targets` | JSON blob? | Or store in a separate table? |

### Table: `solutions`

Stores finalized outcomes from the correlation / MLAT pipeline. **Persist both** a compact **search point** (for indexing and default UI) and **full display geometry** (for detail maps and science)—do not rely on read-time recomputation of the search point in production, so PostGIS search and audits stay aligned with what the solver emitted.

| Column | Data type | Description |
|--------|-----------|-------------|
| `id` | `BIGSERIAL` | Primary key. |
| `event_uuid` | `UUID` | Reference to the grouped capture event. |
| `solution_kind` | `VARCHAR` or enum | e.g. `single_receiver_zone`, `dual_receiver_hyperbola`, `multi_receiver_point`. |
| **`search_point`** | **`GEOMETRY(Point, 4326)`** | **Written by the upstream finalize step.** Single point for `ST_DWithin`, bbox filters, and the **default** map layer. Rules (e.g. constrained centroid vs true MLAT point) are versioned in `search_point_meta`. |
| **`search_point_meta`** | **`JSONB`** | e.g. `altitude_bounds_ft_msl`, `max_range_nm`, `method`, **`search_point_spec_version`** (increment when centroid policy changes). |
| **`display_geometry`** | **`geometry` (SRID 4326)** | Full map detail: **Polygon** (single-site coverage disk), **MultiLineString** / curves (dual-receiver TDOA slices at fixed MSL altitudes), or **Point** when multilateration is already a point. API may expose this field as `geometry` in JSON. |
| **`path_difference_m`** | **`DOUBLE PRECISION`** (nullable) | For **dual-receiver** rows: signed path / range difference in **metres**, tied to **`nodes` array order** (see **Dual-receiver contract** below). Together with those two receiver positions, defines the hyperbolic constraint for **`display_geometry`**. May be derived from timing as \(c \cdot \Delta t\) only if the same sign convention is applied. Not used for the multilateration point case in the same way. |
| `confidence` | `FLOAT` | 0.0–1.0 score where applicable (`NULL` where N/A). |
| `solved_at` | `TIMESTAMP` | When the row was finalized for display. |
| `possible_targets` | TBD | Possible ADS-B targets related to the transmission. |

#### Search point vs display geometry

| Artifact | Role |
|----------|------|
| **`search_point`** | One **Point** per completed event: cheap GiST index, geographic search, default map markers **without** redoing centroid or surface sampling on every query. |
| **`display_geometry`** | What users see **after** opening detail (coverage disk, TDOA curves, or true MLAT point). Driven by physics + policy—for **dual**, curves follow from **`path_difference_m`** and receiver geometry (plus slice altitudes encoded in metadata or conventions). |
| **`path_difference_m`** | Measurement-side input that **defines** the dual-receiver locus; keep it even when `display_geometry` is pre-materialized so QA and replots stay possible. |

#### Dual-receiver contract: `nodes` order and `path_difference_m`

- **JSON arrays are ordered** ([RFC 8259](https://www.rfc-editor.org/rfc/rfc8259#section-4)). Treat `nodes` as a **sequence**, not a set: for `dual_receiver_hyperbola`, **`nodes[0]`** and **`nodes[1]`** are exactly the two receivers used with **`path_difference_m`**.
- **Definition (must match the correlation worker and the map replay code):** let **D₀** be the slant range (transmitter → **`nodes[0]`**) and **D₁** the slant range (transmitter → **`nodes[1]`**), each in metres, using the same 3D model the worker used (e.g. WGS84 horizontal + `alt_m` on each node vs assumed emitter height for the measurement).
  - **`path_difference_m`** = **D₀ − D₁**
- **Reading the sign:** if **`path_difference_m` > 0`**, then **D₀ > D₁** — the solution lies on the branch where slant range to **`nodes[0]`** exceeds that to **`nodes[1]`** (typically interpreted as **closer to `nodes[1]`** in slant range along that branch). Swap the inequality for negative values.
- **Replay in this repo:** `packages/gp_core/gp_core/geometry.py` dual TDOA sampling passes **`nodes[0]`** then **`nodes[1]`** into the curve builder and enforces **D₀ − D₁ = `path_difference_m`** on each displayed altitude slice using **3‑D slant ranges** (**`slant_range_m`**), consistent with MLAT. The solver traces **both** branches of the constant–difference locus where they exist (positive and negative primed‑**y** roots per slice). Display samples are **clipped** to roughly **50 NM** ground distance from **either** receiver (**`MAX_RANGE_M` / `MAX_RANGE_NM`**) so the map matches policy while root‑finding uses a wider primed‑coordinate window. **`enrich_event`** always recomputes **`display_geometry`** and **`search_point`** for **`dual_receiver_hyperbola`** and **`single_receiver_zone`** from **`nodes`** + **`path_difference_m`** (stored GeoJSON from older builds is not trusted).
- **Optional disambiguation:** If a future ingest path could reorder `nodes` without updating the scalar, persist explicit IDs in metadata (e.g. `map_meta.tdoa_reference_node_id` / `tdoa_other_node_id`) — **not required** when the **`nodes` order + scalar** contract above is always honored at finalize.

**Dev fixtures:** `services/web/fixtures/completed_events.json` stays a **minimal** source file; `gp_core.geometry.enrich_event()` **simulates** what the production worker would write (`search_point`, `display_geometry`, `path_difference_m`, `map_meta`). In production, the **MLAT/correlation worker** writes these columns when the event reaches `completed`.

### Data lifecycle & maintenance

Since the backend will run on a VPS with 25 GB of storage, a strict data retention policy is required to prevent disk-full crashes.

1. **Ingestion:** Clients perform a multipart POST (JSON metadata + binary I/Q).
2. **Storage:** JSON is written to Postgres; binary I/Q is saved to `/data/captures/{event_uuid}/{node_id}.bin`.
3. **Processing:** The correlation / MLAT worker finalizes the event and writes **`solutions`** with **`search_point`**, **`display_geometry`**, **`path_difference_m`** (when applicable), and **`search_point_meta`**—then marks **`completed`**. (FastAPI may trigger that worker; the important part is **persist at finalize**, not recompute on read.)
4. **Pruning:** A cron job runs every hour to delete binary files older than 24 hours:  
   `find /data/captures -mmin +1440 -delete`
5. **Persistence:** Rows in the `solutions` table (metadata and coordinates) are kept indefinitely, as they occupy negligible space.

### Evolution path

| Phase | Direction |
|-------|-----------|
| **A** | Use the flat schema above for simplicity. |
| **B** | Once more than 5 nodes are active, introduce a `receivers` table for hardware-specific calibration (timing offsets and gain settings) and health monitoring. |
| **C** | Migrate `/data/captures` to a DigitalOcean “Volume” or S3-compatible bucket if long-term storage of raw I/Q is required for research. |

## 8. Front-End Visualization

The user interface will be designed for real-time situational awareness, focusing on geographic accuracy and low latency.

| Aspect | Choice |
|--------|--------|
| **Primary framework** | Leaflet.js via FastAPI (Jinja2 templates). |
| **Mapping** | OpenStreetMap tiles; default layer uses **`search_point`** only; **detail** view adds **`display_geometry`** (disk, TDOA curves, or MLAT point). |
| **Real-time updates** | WebSockets (or equivalent) so the backend pushes **newly completed** events only—see “GUI visibility” below. |

### GUI visibility (completed events only)

The map and signal log **do not** show work-in-progress pipeline states (`gathering`, `processing`, or similar). Only events that have reached a **completed** (terminal, user-visible) outcome appear in the UI. Ingest and correlation still use those states internally; the client filters to `completed` (and optionally a separate “failed” admin view later if desired).

### Outcomes by receiver count (what we show)

| Nodes | Default map / list | After row or marker click | Detail panel |
|-------|--------------------|---------------------------|--------------|
| **1** | **`search_point`** (e.g. at receiver site for indexing). | **`display_geometry`**: coverage **polygon** (e.g. 50 NM disk). **Audio playback.** | **ADS-B snapshot** in detail; **map:** same icon/popup treatment as two‑receiver rows when coordinates exist. **Detail map hides the search-point marker** (disk + ADS-B only). |
| **2** | **`search_point`** (constrained centroid for search—see `search_point_meta`). | **`display_geometry`**: TDOA **curves** (e.g. two MSL slices); locus follows from **`path_difference_m`** + receiver positions (both branches where applicable, clipped to max range). | Same ADS-B snapshot; table in detail UI; **map:** each snapshot row with **`lat`/`lon`** is plotted with a **rotated aircraft icon** and popup (asset **`/static/icons/goose-small.png`**). **Detail map hides the search-point marker** for dual (curve-only + ADS-B). |
| **3+** | **`search_point`** equals the MLAT **point** (same as display when there is no extra region). | Optional **region** if the solver emits one; otherwise same point. | Correlation summary, audio, likely targets, ADS-B at transmit time. |

ADS-B on the **main map** for live view is optional; the **detail panel** always emphasizes the **frozen snapshot** tied to that event. **Detail map** additionally plots **`adsb_snapshot`** traffic (see **`DevAdsbAircraftRow`** in **`gp_contracts`**) when **`lat`** and **`lon`** are present.

### Key UI components

- **Live map:** Only **completed** events. **Default:** markers at persisted **`search_point`** only (fast, consistent with DB search). **Detail / expand:** overlay **`display_geometry`** (disk, TDOA curves, or MLAT point). For **dual** and **single** outcomes, the **search-point circle is not drawn** on the detail map (only zone or hyperbola plus ADS-B icons). Optional decay by age on markers.
- **Signal log:** Side panel of **completed** events only, sortable by time. Row click opens detail, highlights marker, and shows **display geometry** on the map.
- **Detail panel:** Frequency, time (UTC), `node_id`s, `solution_kind`, confidence, how **`search_point`** was derived (from `search_point_meta` when present), audio, **ADS-B snapshot** table, likely / near-geometry aircraft when provided.
- **Search / history (separate page / modal):** Time, frequency, optional **map circle** for area. Geographic filters use **`search_point`** with `ST_DWithin` (or equivalent) so they match the default map and do not require recomputing centroids.

## 9. Event Synchronization & Processing Logic

To coordinate multiple distributed SDR nodes without a central master clock, the backend uses a **late-binding discovery** model. Intelligence moves from the local Raspberry Pis to the central PostgreSQL/PostGIS server.

### Ingest & settle workflow

When a node detects a signal, it follows a “fire and forget” pattern:

1. **Immediate upload:** The client POSTs metadata and binary I/Q data.
2. **API receipt:** FastAPI saves the file to disk and logs a “pending” record in the `captures` table.
3. **The settle window:** The server starts a 5-second asynchronous timer for that capture. This allows for network jitter and gives neighbor nodes time to finish uploads.

### Spatiotemporal discovery

When a capture’s 5-second timer expires, the server runs a **discovery query**:

- **Search criteria:** Other captures on the same frequency within a ±1 second window and a 100 km radius (PostGIS `ST_DWithin`).
- **Clustering:**
  - If no neighbors are found, the capture stays in a gathering state until its settle timer expires, then processes as a **single-node** cluster (zone + audio path).
  - If neighbors are found, they are unified under a single `event_uuid`, even if their own 5-second timers are still running.

When the settle window closes, the cluster size is fixed at whatever nodes have joined (1, 2, or more); the worker then runs the matching solver path so **every** cluster can reach **`completed`** and appear in the GUI.

### Atomic concurrency control (deduplication gate)

To avoid running the same \(O(n \log n)\) cross-correlation work multiple times for the same signal, use a **database semaphore** for the **heavy** multilateration path:

- **Threshold check:** When a cluster has **≥ 3** nodes, a worker may run the full cross-correlation / multilateration engine. For **1** or **2** nodes, the worker follows a **lighter path** (assemble zone or pairwise geometry, write `solutions`, mark `completed`) without the full multi-node correlation, but still uses the same atomic status transition so two workers do not double-publish the same event.
- **Atomic update:** The worker attempts something like:

```sql
UPDATE events
SET status = 'processing'
WHERE id = :event_id AND status = 'gathering';
```

- **Conflict resolution:**
  - **Winner:** The first worker to flip status to `processing` owns the next step for that event.
  - **Losers:** Workers tied to that event see status is no longer `gathering`; they exit immediately to free RAM and CPU.

### Final data lifecycle

1. **Validation:** After **`display_geometry`** and **`search_point`** are computed, compare to the ADS-B snapshot where applicable.
2. **Storage:** Binary I/Q files are flagged for deletion after 24 hours to conserve the 25 GB disk.
3. **Result:** When status becomes **`completed`**, push the new row to the Leaflet.js client via WebSockets (**completed-only** feed for the public GUI).

### Atomic event synthesis

To avoid split-brain UUID generation when simultaneous uploads create redundant events, use **PostgreSQL advisory locks** or **row-level locking** (`FOR UPDATE`) so discovery and assignment are one atomic operation. If two workers synthesize an event for the same signal, the database serializes the requests so the second worker joins the ID created by the first.

### Summary: system states

| State | Trigger | Action |
|-------|---------|--------|
| **Gathering** | Upload received | Wait for 5 s settle window to close. **Hidden from GUI.** |
| **Processing** | Timer expires (cluster size known) | Run the appropriate solver path (1-node zone, 2-node TDOA curves, ≥3-node full TDOA). Lock active. **Hidden from GUI.** |
| **Completed** | Solver / assembler finishes | `solutions` row written with **`search_point`**, **`display_geometry`**, and **`path_difference_m`** (dual) as finalized by the worker; **only now** does the event appear on the map and in the signal log (WebSocket push). |
| **Failed** | Insufficient data / correlation where required | Logged for troubleshooting; **optional:** hide from default GUI or show in an admin-only list later. |

## 10. Next Steps

### Client software

- **AM RX:** Start with a GNU Radio flowgraph on the Pi to verify `rx_time` tags.
- **ADS-B RX:** Dump1090 or similar (RTL-SDR).
- **Upload script:** After an AM transmission, combine AM RX + ADS-B RX results and upload to the server.

### Server software (multilateration server)

- Receives uploads from distributed sites. Each upload includes receiver location, frequency, receive software, exact start-of-file timestamp, visible ADS-B targets, and the file used for cross-correlation.
- **After pairwise cross-correlation:** the correlator yields **`time_difference_ns`** (signed, **same node order** as **`path_difference_m`** in the dual-receiver contract). Internal Python helper **`path_difference_m_from_time_difference_ns`** in **`packages/gp_core/gp_core/tdoa.py`** maps **Δt → c·Δt** metres (also exposed as **`POST /v1/path_difference_from_time`** on the **MLAT** service). **Receiver coordinates are not inputs** to that step—they are used when assembling **`display_geometry`** from **`path_difference_m`** + **`nodes`**. The dev **`enrich_event()`** path calls this when **`path_difference_m`** is zero but **`time_difference_ns`** is set. A later optional **HTTP MLAT micro-endpoint** could mirror the same contract (e.g. JSON in: `time_difference_ns`; out: `path_difference_m`) for non-Python workers or remote solvers.
- Looks for matching captures from nearby receivers on the same frequency.
- On finalize, **persist** a **`solutions`** row with **`search_point`** (always), **`display_geometry`** (full map detail), **`path_difference_m`** for dual-receiver TDOA (defines the hyperbolic constraint with receiver positions), and **`search_point_meta`** (bounds, max range NM, spec version). Avoid relying on the API to re-derive the search point in production.
- Produce **completed** outcomes for **1, 2, or 3+** nodes: zone polygon (1), TDOA curves (2), point/region (3+), with correlation/MLAT where applicable.
- Match ADS-B targets to the voice source using estimated geometry and a tolerance window when a multilateration point or strong constraint exists.
- Expose results via **REST** (include `search_point` + `geometry` / `display_geometry` for clients) and **push (WebSockets): completed events only** for the default GUI.

### Front-end web interface

- **Map and log:** **Completed** only. Default map: **`search_point`** markers. Click row or marker → detail + **`display_geometry`** overlay (50 NM disk, TDOA curves, or MLAT point).
- **One receiver:** **`search_point`** at site; **display** = coverage disk; **audio**; detail = full ADS-B snapshot; **detail map** hides search marker, shows disk + ADS-B plot.
- **Two receivers:** **`search_point`** = persisted constrained centroid; **display** = TDOA curves (both branches where sampled) from **`path_difference_m`** + sites, clipped to max range; **detail map** hides search marker; ADS-B snapshot table + map icons.
- **Three or more:** **`search_point`** = MLAT point; **display** = point or region; likely ADS-B when available; search marker remains visible when it coincides with the solution point.
- **Search:** Filter geography against **`search_point`** (and time/frequency in the search UI); no server-side centroid recompute per query.
- Consider how to show 3D results on a 2D map (full 3D rendering likely overkill; slices / curves as today).

### Hosting environment

- Serverless vs. VM.
- Front end, back end, database structure and hosting.
- File storage.
