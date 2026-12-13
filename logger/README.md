# `logger/` — Murmur PC-side UART logger

Serial bridge and analysis pipeline for the mesh **collector/leader** node (N1).
It reads the `BEGIN_MATRIX / D / END_MATRIX` stream over UART, writes the
canonical CSV outputs, computes MDS positions, mirrors a filtered session log,
and (optionally) drives a live matplotlib position viewer.

The CLI entry point is [`scripts/BX_test_logger.py`](../scripts/BX_test_logger.py);
all parsing / MDS / formatting logic lives in this package so the entry point
stays a thin wrapper.

- Wire protocol (shared by firmware, this logger, and the Android app):
  [`uart_protocol/UART_PROTOCOL.md`](../uart_protocol/UART_PROTOCOL.md)
- Compact log-format spec: [`FORMAT.md`](FORMAT.md)

---

## Install

```bash
pip install -r requirements.txt      # pyserial, numpy, matplotlib, pytest
```

The firmware toolchain (Keil / ARMCC) is separate and not covered here.

---

## Quick start

Connect the collector board's COM port and run from the repo root:

```bash
python scripts/BX_test_logger.py --port COM7 --session run01 --plot
```

If `--port` is omitted the tool auto-detects the UART (and re-prompts until one
is connected). Once running, an interactive prompt lets you drive the firmware:

```
> t1        # trigger phase 1 .. t9 for phase 9
> quit      # (or exit / q) stop; sends t0 to halt auto-ranging, then closes
```

On exit the tool sends `t0` (stop auto-ranging) and captures the firmware's
final response into the log before closing the port.

---

## The two default launchers

Both of these run the logger with the **same** fixed arguments —
`--session full_mesh --overwrite` — so every "generic" run lands in the
`full_mesh_*` output files:

| Launcher | Command |
|----------|---------|
| [`scripts/run BX_test_logger.bat`](../scripts/run%20BX_test_logger.bat) | `python BX_test_logger.py --session full_mesh --overwrite` |
| [`scripts/flash_all.py`](../scripts/flash_all.py) ("Run BX_test_logger now?") | `python BX_test_logger.py --session full_mesh --overwrite` |

`--overwrite` starts a **fresh** file set: the `.log` and `_mds_positions.csv`
truncate themselves on the first write, and the append-mode
`_distance_matrices.csv` is reset once at session start (in
`make_session_paths`). Without `--overwrite`, an existing output file for the
same session name raises `FileExistsError` instead of being clobbered.

To save a specific experiment, pass your own `--session <name>` — its files are
kept separate and are protected from accidental overwrite.

---

## Output files

Written to `logs/` (or `--output-dir`), all prefixed with the session name
(default `bx_YYYY-MM-DD_HHMMSS` when `--session` is omitted):

| File | Contents | Write mode |
|------|----------|-----------|
| `<session>_distance_matrices.csv` | One row per matrix snapshot: `iteration, timestamp_iso, node_count, d_i_j_cm…`. The numeric source of truth. | **append** (reset once at session start) |
| `<session>_mds_positions.csv` | Latest MDS `x_cm, y_cm` per node. Feeds the live viewer. | **atomic full rewrite** each snapshot |
| `<session>.log` | Filtered/formatted session mirror (see `--log-format`). | truncated at open |
| _(optional)_ raw capture | Untouched serial bytes, when `--raw-capture` is set. | binary tee |

> **Note on the two CSVs:** `distance_matrices.csv` accumulates history *within
> a session* on purpose (one row per ranging cycle). `mds_positions.csv` only
> ever holds the current frame because the viewer wants the live state, not a
> log.

---

## All CLI modes

### Serial / session

| Flag | Default | Purpose |
|------|---------|---------|
| `--port PORT` | auto-detect | Serial port (e.g. `COM7`, `/dev/ttyUSB0`). |
| `--baud BAUD` | `460800` | Baud rate. |
| `--session NAME` | `bx_<timestamp>` | Prefix for all output files. |
| `--output-dir DIR` | `logs/` | Where output files are written. |
| `--log FILE` | `<session>.log` | Explicit log-file path override. |
| `--overwrite` | off | Start fresh; skip the "file exists" guard and reset the distance CSV. |

### MDS / positions

| Flag | Default | Purpose |
|------|---------|---------|
| `--mds` / `--no-mds` | on | Toggle MDS position estimation and the positions CSV. |
| `--outlier-cm N` | off | Gate: any pair distance `> N cm` is flagged in the log **and** repaired/skipped before MDS (the raw distance CSV is written *before* the gate, so it is never patched). |
| `--smooth-alpha A` | off | Display-only EMA on MDS positions, `0 < A ≤ 1` (lower = smoother/laggier). Affects only the positions CSV/viewer, never the distance CSV. |

### Live viewer

| Flag | Default | Purpose |
|------|---------|---------|
| `--plot` / `--no-plot` | off | Launch the matplotlib live position viewer ([`live_view.py`](live_view.py)) in a separate process. |
| `--matlab` / `--no-matlab` | — | Deprecated aliases for `--plot` / `--no-plot`. |

### Logging / diagnostics

| Flag | Default | Purpose |
|------|---------|---------|
| `--log-format {compact,verbose,raw}` | `compact` | Log-file format (see below). |
| `--verbose` | off | Print extra MDS / validation detail to **stdout** (independent of `--log-format`). |
| `--raw-capture FILE` | off | Tee untouched serial bytes to `FILE` in parallel. |
| `--warning-flush N` | `50` | Compact mode: emit a rolling warning summary every `N` matrices (`0` disables the rolling line). |

### `--log-format` modes

- **`compact`** (default) — LLM-friendly: session-relative timestamps, packed
  register dumps with diffs, collapsed heartbeats, one matrix header followed
  by bare numeric rows, rolling warning summaries, and a per-pair distance
  summary at close. When the firmware is built with `DEBUG_MODE=1` it also emits
  `STATS` lines, which the aggregator turns into a `## DS-TWR STAGE COUNTERS`
  table. Spec: [`FORMAT.md`](FORMAT.md).
- **`verbose`** — the original line-by-line output; every line gets an absolute
  `[HH:MM:SS.mmm]` stamp.
- **`raw`** — each line verbatim with a session-relative stamp (thin, still
  file-friendly).

---

## Common recipes

```bash
# Field default: live plot, compact log (what the launchers run)
python scripts/BX_test_logger.py --session full_mesh --overwrite --plot

# Save a named experiment, gate 6 m outliers, smooth the viewer
python scripts/BX_test_logger.py --session test_03_300_cm --outlier-cm 600 --smooth-alpha 0.3 --plot

# Debug a wire-protocol issue: raw log + untouched byte capture, no MDS
python scripts/BX_test_logger.py --session debug01 --log-format raw --raw-capture debug01.raw --no-mds

# Reproduce the legacy verbose log
python scripts/BX_test_logger.py --session run01 --log-format verbose
```

Replay a positions CSV in the standalone viewer (no serial needed):

```bash
python -m logger.live_view logs/full_mesh_mds_positions.csv
```

---

## Package layout

```
serial reader (source.py) ─▶ bounded queue ─▶ consumer thread (pipeline.py)
                                                 ├─▶ distance CSV   (csv_writer.py)
                                                 ├─▶ MDS positions  (mds.py → csv_writer.py)
                                                 └─▶ compact .log   (format.py → sink.py)
                                                        └─▶ live viewer (live_view.py)
```

The reader thread only enqueues snapshots; a dedicated consumer runs the heavy
chain (disk I/O, MDS, GUI launch) so serial intake never stalls and byte loss
is impossible — overload drops whole *display frames* explicitly instead.

| Module | Concern |
|--------|---------|
| [`source.py`](source.py) | Serial reader thread + COM-port auto-detection. |
| [`parser.py`](parser.py) | `LeaderMatrixParser` + `MatrixSnapshot` — the wire-protocol parser. |
| [`pipeline.py`](pipeline.py) | `SnapshotPipeline` + the consumer loop (formatter → CSV → outlier gate → MDS → positions). |
| [`csv_writer.py`](csv_writer.py) | Distance-matrix CSV (append) + MDS-positions CSV (atomic rewrite). |
| [`mds.py`](mds.py) | Classical MDS, reflection-continuity, outlier patching, EMA smoothing. |
| [`format.py`](format.py) | `Compact` / `Verbose` / `Raw` formatter strategies. |
| [`events.py`](events.py) | Typed events from the line classifier (dispatch by type, not string match). |
| [`stats.py`](stats.py) | Streaming aggregators for the compact formatter's summaries. |
| [`sink.py`](sink.py) | Thread-safe console + file sink (shared lock). |
| [`live_view.py`](live_view.py) | Matplotlib live position viewer (`--plot`, or standalone). |

---

## Tests

```bash
pytest                       # full suite under tests/
pytest --cov=logger          # with coverage
```
