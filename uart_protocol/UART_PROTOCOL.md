# Murmur UART Protocol — Canonical Contract

> **מסמך חוזה (B0).** זהו מקור האמת היחיד לפרוטוקול ה-UART בין הקולקטור לבין כל
> לקוח (לוגר PC ב-Python, אפליקציית אנדרואיד ב-Kotlin). כל שינוי כאן הוא שינוי
> *מכוון* שמחייב עדכון של ה-firmware ושל כל הלקוחות יחד. גוף המסמך באנגלית
> בכוונה — חוזה מכונה צריך להיות חד-משמעי ולהתיישר עם הערות הקוד.
>
> **Status:** Reflects firmware as of 2026-07-09 (post-merge of `main`). Extracted
> from the source files listed under *Source of Truth* — those files win if this
> doc ever drifts. Changes vs. the 2026-06-22 revision: STATS gained a trailing
> `Mr` field, and a `BEGIN_PARTIAL_MATRIX` frame is now emitted on incomplete cycles.

---

## 0. Source of Truth

| Concern | File | Symbols |
|---------|------|---------|
| Frame emission (Collector → Host) | `BPHero_UWB_BP400_Location/BP-UWB_LIB/Src/node_ranging.c` | `node_ranging_export_collector_matrix`, `node_ranging_export_partial_matrix`, `node_ranging_emit_matrix_block`, `node_ranging_collector_report_incomplete`, `node_ranging_uart_write_line` |
| Command intake (Host → Collector) | `BPHero_UWB_BP400_Location/BP-UWB_LIB/Src/node_test.c` | `node_test_command_is_supported`, `node_test_execute_command` |
| Link layer + RX line buffer | `BPHero_UWB_BP400_Location/STM32F1_UWB/Core/Src/usart.c` | `MX_USART1_UART_Init`, `uart_rx_get_command` |
| Reference parser (consumer) | `logger/parser.py` | `LeaderMatrixParser`, `PartialMatrixSnapshot`, `validate_matrix_snapshot` |
| STATS field parser (consumer) | `logger/events.py` | STATS regex (`Mr` tolerant), `m_received_collector` |
| Debug gating | `BPHero_UWB_BP400_Location/BP-UWB_LIB/Inc/bphero_uwb.h` | `DEBUG_MODE` |

---

## 1. Physical / Link Layer

| Parameter | Value |
|-----------|-------|
| Peripheral | USART1 (STM32F103) |
| Pins | PA9 = TX, PA10 = RX |
| Baud rate | **460800** |
| Frame format | **8N1** — 8 data bits, no parity, 1 stop bit |
| Flow control | **None** |
| Oversampling | 16 |

The Collector is the only node that drives the host UART. Slaves report their
counters over the air (UWB), not over UART.

---

## 2. Framing & Line Terminators

- **Both directions are ASCII, line-oriented.** One logical message = one line.
- **Collector → Host:** every line terminated with **`\r\n`** (CRLF).
  See `node_ranging_uart_write_line` (appends `{'\r','\n'}`).
- **Host → Collector:** a command line is terminated with **`\n` OR `\r`**
  (either accepted). Max command length = **16 bytes** including terminator
  (`UART_CMD_MAX_LEN`); overlong lines are silently truncated.
- Parsers MUST `strip()` each line and ignore empty lines.

---

## 3. Collector → Host

### 3.1 Distance-Matrix Frame (always emitted)

Emitted once per ranging cycle by `node_ranging_export_collector_matrix`
(gated on `is_collector`). Structure:

```
BEGIN_MATRIX,<N>
D,<r>,<c>,<cm>          ← repeated, one per measured pair
...
END_MATRIX
```

| Line | Format | Rules |
|------|--------|-------|
| Open | `BEGIN_MATRIX,<N>` | `<N>` = node_count, integer ≥ 1. Exactly 2 comma-fields. |
| Pair | `D,<r>,<c>,<cm>` | `<r>`,`<c>` are **1-indexed** node ids; `<cm>` = distance in **centimeters** (integer). |
| Close | `END_MATRIX` | Terminates the frame; consumer emits a snapshot. |

**Pair-line invariants** (from firmware emit loop + `parser.py`):

- **Upper triangle only:** firmware emits pairs with `r < c`, exactly
  `N·(N−1)/2` lines when all pairs were measured.
- The matrix is **symmetric**: consumer sets `m[r][c] = m[c][r] = cm`.
- **Diagonal is always 0** and is never transmitted (`r == c` never emitted).
- A pair **not measured this cycle** is simply absent → its cell stays `0`
  (i.e. `0 cm` = dropout / missing, not a real zero distance).
- Distance unit is **centimeters**, integer. (Range up to ~400 m → values up
  to ~40000.) A garbage/wrapped value (e.g. ~65000) indicates a bad estimate;
  see the host-side outlier gate.

### 3.2 Partial-Matrix Frame (incomplete cycles)

When a ranging cycle ends **incomplete** (a new Beacon arrives before every pair
was received), the collector first emits the partially-filled matrix so the host
can still see what *was* measured, then an error line (§3.4). Emitted by
`node_ranging_export_partial_matrix` via the shared `node_ranging_emit_matrix_block`
helper — **not** gated on `DEBUG_MODE`.

```
BEGIN_PARTIAL_MATRIX,<N>
D,<r>,<c>,<cm>          ← same format as §3.1; unmeasured pairs carry cm = 0
...
END_PARTIAL_MATRIX
```

- **Byte-identical body to §3.1** (same `BEGIN…,<N>` / `D,r,c,cm` upper-triangle
  loop / close), only the open/close tags differ (`…_PARTIAL_MATRIX`).
- Semantically distinct from a complete matrix: at least one pair is `0` (dropout).
- A consumer MUST distinguish the tags exactly: `BEGIN_PARTIAL_MATRIX` is **not**
  a `BEGIN_MATRIX` (they differ at the 7th character), and likewise for the close.
- Handling contract (§5): a partial frame is delivered on a **separate** callback
  and **does not** advance the completed-matrix iteration counter.
- Canonical CSV (`*_distance_matrices.csv`) is built from **complete** matrices
  only; partial frames are display/diagnostic and are not appended to it.

### 3.3 STATS Line (DEBUG_MODE only)

Emitted after `END_MATRIX` when firmware is built with `DEBUG_MODE = 1`.
The **leader's own row is emitted first**, then one row per slave seen so far.

```
STATS,N=<addr>,P=<p>,A=<a>,F=<f>,H=<h>,B=<b>,Pr=<pr>,As=<as>,Fr=<fr>,Mt=<mt>,Mr=<mr>
```

The **wire format is identical in both ranging protocols**, but the counter
SEMANTICS depend on the firmware build (`USE_INTERLEAVED_DSTWR`, see §3.3.1):

| Field | Pairwise meaning | Interleaved meaning |
|-------|------------------|---------------------|
| `N`  | node address of this row | (same) |
| `P`  | Polls sent (unicast, one per pair slot) | Broadcast Polls sent (one per initiator slot) |
| `A`  | Acks received | `'Q'` responses collected (up to ⌈N/2⌉ per Poll) |
| `F`  | Finals (`'F'`) sent | `'G'` finals sent (one per slot, carries all timestamps) |
| `H`  | HPDWARN count (delayed TX rejected) | (same) |
| `B`  | Beacons received (leader's own `B` always 0) | (same) |
| `Pr` | Polls received | Broadcast Polls received **as a listed responder** |
| `As` | Acks sent | `'Q'` responses sent |
| `Fr` | Finals received | `'G'` frames received (**includes overhears** of other initiators' slots) |
| `Mt` | M-broadcasts sent | `'D'` distance-table reports sent (one per cycle) |
| `Mr` | M-broadcasts **received at the collector** | `'D'` reports **received at the collector** |

- **All counters are cumulative since boot**, NOT per-cycle. The host computes
  per-cycle values as **deltas between successive STATS lines** for the same `N`.
- **`Mr` is optional / trailing.** Firmware built before the `Mr` addition omits
  it; the reference regex in `logger/events.py` is tolerant (`(?:,Mr=(\d+))?`),
  treating an absent field as 0. Consumers MUST accept a STATS line with or
  without `Mr`.
- Drop-localisation hints (host-side, from deltas) — **protocol-dependent**:
  - Pairwise: `ΔP==0` → node didn't initiate this slot; `ΔP>ΔA` → Poll sent but
    Ack lost on air; `ΔA>ΔF` → Final TX failed.
  - Interleaved: `ΔA>ΔF` is **NORMAL** (several `'Q'`s per one `'G'`) — do NOT
    apply the pairwise rules. Meaningful signals: `ΔP>0,ΔF==0` → the initiator
    never collected every `'Q'`, no `'G'` was sent and the whole slot's
    measurements died; `ΔP==0` → node has no initiator slot (expected every
    cycle for the sink and the collector). Broadcast legs (`P`/`Pr`, `F`/`Fr`)
    have no 1:1 TX→RX relation, so TX−RX subtraction is invalid; loss claims
    are supported only for `'Q'` (`ΣAs` vs `ΣA`) and `'D'` (`ΣMt` vs `ΣMr`).
- The reference `parser.py` **ignores** STATS lines (they are consumed by the
  logger's stats/format layer, not the matrix parser).

#### 3.3.1 Protocol-Mode Detection (host-side)

There is **no on-wire indicator** of which ranging protocol produced the
stream — matrix frames and STATS lines are byte-identical in shape. Hosts
determine the mode out-of-band:

- Reference hosts read `USE_INTERLEAVED_DSTWR` from
  `BPHero_UWB_BP400_Location/BP-UWB_LIB/Src/bphero_uwb.h` (the same
  best-effort header sync used for `DEBUG_MODE`); `scripts/BX_test_logger.py`
  also accepts a manual override (`--interleaved {auto,0,1}`) for analysing
  captures from foreign firmware.
- Documented limitation: a future firmware revision may advertise the mode
  explicitly (e.g. a field on the Beacon or STATS line); until then a
  mode-mismatched host misreads STATS semantics but parses matrices correctly.

### 3.4 Error Lines (incomplete/empty cycles)

Emitted from `node_ranging_collector_handle_beacon` after the partial frame (§3.2),
driven by cycle completeness — **not** gated on `DEBUG_MODE`.

| Line | When |
|------|------|
| `ERR_MATRIX_EMPTY` | A cycle ended with **zero** measured pairs. |
| `ERR_MATRIX_INCOMPLETE,missing=<a>-<b>;<c>-<d>;...` | Some pairs were not received this cycle; lists each missing `a-b` pair (1-indexed, `;`-separated). |
| `ERR_MATRIX_EXPORT_BACKLOG_OVERFLOW,count=<K>` | A new Beacon closed a cycle while an older full cycle was still pending on UART export, so the just-ended active cycle was dropped to avoid cross-cycle mixing. `<K>` is cumulative since boot. |

### 3.5 Diagnostic / Noise Lines (informative)

When `DEBUG_MODE = 1` the stream also carries human-readable diagnostics that
are **not part of the protocol** and MUST be ignored by the matrix parser
(match only the prefixes in §3.1–3.4). Examples:

```
reg[XX]=HHHHHHHHH                 ← DW1000 register dumps
[N<id>] EVT <e> peer=.. phase=.. val=..
LINK / PING / LISTEN / PHASE ...  ← state-machine events
```

A conformant consumer treats any line not matching a known prefix as a
log/diagnostic line and skips it for matrix purposes.

---

## 4. Host → Collector (Commands)

Only the **Collector** consumes commands (`uart_rx_get_command`); it forwards
*supported* commands to the leader over the air. Command grammar from
`node_test_command_is_supported` / `node_test_execute_command`:

| Command | Effect |
|---------|--------|
| `t0` or `stop` | **Stop** continuous ranging (disable phase-4 auto-ranging). Idempotent. |
| `t1` / `t2` | Single-shot trigger of phase 1 / phase 2 to **all** peers. |
| `t1<peer>` / `t2<peer>` | Same, targeted at one peer, `<peer>` ∈ `1..9`. |
| `t3` | Phase 3 (single). |
| `t4` | **Start** phase-4 **continuous** auto-ranging (the normal "run experiment" command). |
| `t4c` / `t4C` | Same as `t4` — continuous. |
| `t4<N>` | Phase-4 for exactly `<N>` iterations, `<N>` a positive decimal integer. |

Notes:

- Unknown / malformed commands are rejected by the Collector (not forwarded).
- The reference logger sends **`t4`** (typed by the user) to begin a run and
  **`t0\n`** automatically on shutdown to stop auto-ranging before closing the
  port — see `BX_test_logger.py` (`ser.write(b"t0\n")`).
- Line terminator on commands: append `\n` (the logger uses `cmd + "\n"`).

---

## 5. Canonical Parsing Rules (normative)

Mirror of `LeaderMatrixParser.feed`. A conformant consumer:

1. `strip()` the line; ignore if empty.
2. If it starts with `BEGIN_MATRIX` **or** `BEGIN_PARTIAL_MATRIX`: split on `,`.
   Require **exactly 2 fields** and `N = int(field[1]) ≥ 1`, else reset state and
   ignore. Allocate an `N×N` matrix of zeros; enter "in-matrix" state and record
   the block kind (`complete` vs `partial`). Match `BEGIN_PARTIAL_MATRIX` **before**
   `BEGIN_MATRIX` if using `startsWith`, or compare the full tag.
3. While **not** in-matrix, ignore everything except a new begin tag.
4. If in-matrix and line starts with `END_MATRIX` (complete) or
   `END_PARTIAL_MATRIX` (partial): the close tag **must match** the block kind
   opened in step 2 — if it does not, reset state and ignore. Otherwise finalize:
   - `complete` → increment the iteration counter, emit the matrix **snapshot**.
   - `partial`  → emit a **partial snapshot** on a *separate* callback; **do not**
     increment the iteration counter.
   Then reset state.
5. If in-matrix and line starts with `D,`: split on `,`. Require **exactly 4
   fields**; parse `a,b,cm` as ints. Drop the line if `a==b` or `a,b` out of
   `1..N`. Else set `m[a-1][b-1] = m[b-1][a-1] = cm`. (Identical for both kinds.)
6. Any other in-matrix line is ignored (diagnostics, STATS).

**Snapshot** = `{ iteration (1-based, incremented per END_MATRIX only), node_count
N, distances NxN (symmetric, zero diagonal), timestamp (host wall-clock) }`.
**Partial snapshot** = same fields minus the iteration counter (it is not advanced).

**Validation warnings** (non-fatal, from `validate_matrix_snapshot`): report
once per `a<b` pair — negative value, zero/missing value, or asymmetry. Diagonal
must be 0.

---

## 6. Worked Example (6 nodes, DEBUG_MODE on)

```
BEGIN_MATRIX,6
D,1,2,348
D,1,3,105
D,1,4,390
D,1,5,242
D,1,6,482
D,2,3,353
D,2,4,117
D,2,5,408
D,2,6,273
D,3,4,340
D,3,5,98
D,3,6,399
D,4,5,336
D,4,6,122
D,5,6,339
END_MATRIX
STATS,N=255,P=156,A=156,F=156,H=0,B=78,Pr=78,As=78,Fr=78,Mt=78,Mr=390
STATS,N=1,P=...,A=...,F=...,H=...,B=...,Pr=...,As=...,Fr=...,Mt=...,Mr=...
```

15 `D` lines = 6·5/2, the full upper triangle. The resulting matrix is 6×6,
symmetric, zero diagonal. (A firmware built before the `Mr` addition emits the
same lines without the trailing `,Mr=…`.)

A cycle that lost pair 3–5 would instead surface as a partial frame:

```
BEGIN_PARTIAL_MATRIX,6
D,1,2,348
... (13 measured pairs) ...
D,3,5,0                  ← the missing pair, cm = 0
D,5,6,339
END_PARTIAL_MATRIX
ERR_MATRIX_INCOMPLETE,missing=3-5;
```

---

## 7. Conformance Notes for the Kotlin Port

- Match §5 exactly — it is the spec the golden test (`logs/*_distance_matrices.csv`)
  validates against.
- Treat `cm` as **integer**; do not parse distances as float.
- **Partial frames (§3.2):** distinguish `BEGIN_PARTIAL_MATRIX` / `END_PARTIAL_MATRIX`
  from the complete tags — if using `startsWith`, test the `_PARTIAL_` tags first.
  Deliver partial frames on a separate callback, never advance the iteration
  counter, and keep them out of the canonical `*_distance_matrices.csv`
  (display/diagnostic only, matching `logger/parser.py`'s `PartialMatrixSnapshot`).
- **`Mr` (§3.3):** if you ever parse STATS, treat `Mr` as an optional trailing
  field (absent on older firmware ⇒ 0).
- **STATS semantics are protocol-dependent (§3.3):** a future StatsPanel (plan
  item B2) MUST interpret the fields per the dual-semantics table and detect
  the mode per §3.3.1 — applying the pairwise delta rules to an interleaved
  stream misclassifies every healthy cycle as final-lost. `MatrixParser` is
  unaffected either way.
- Be liberal in what you ignore: anything not matching `BEGIN_MATRIX` /
  `BEGIN_PARTIAL_MATRIX` / `D,` / `END_MATRIX` / `END_PARTIAL_MATRIX` (and, if
  needed, `STATS,` / `ERR_`) is a diagnostic line.
- Commands: emit ASCII + `\n`. The only two the app needs for the core flow are
  **`t4`** (start) and **`t0`** (stop); the `t1..t3` / `t4<N>` forms are optional.
- STATS/ERR parsing is **DEBUG_MODE-dependent** — do not assume they are present.
