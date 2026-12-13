# Compact `.log` Format

A line-oriented, LLM-friendly mirror of a Murmur Mesh leader session.  Designed
to be ~2-10× smaller (more on noisy runs) than the verbose serial mirror while
staying fully parseable and human-readable.

## Conventions
- **Time** `t` is **seconds from logger start**, a float with 1-2 decimals.
  There is no wall-clock stamp per line.  The wall-clock session start appears
  once in the header.
- Distances are **integer centimeters**; the `cm` unit is implicit (never
  written in rows).
- In a matrix row, **`0` = no measurement that frame** (a real dropout),
  **`.` = pair absent from that frame** (e.g. node count changed mid-session;
  rare).
- Lines starting with `#` are comments / metadata.  Lines starting with `## `
  are **section headers**.
- All identifiers are verbatim from the firmware (`reg` names, `d_a_b`, node
  addresses, `MTX`).

## Sections (in order)

1. **Header** - `#` comment lines:
   ```
   # <session_name> -- compact log
   # port=COM7 baud=460800 start=2026-05-25 14:51:52
   # t = seconds from logger start
   ```

2. **`## REGISTER DUMP`** *(optional)* - packed tokens, several per line, no
   timestamps.  Single regs use `XX=VAL`; sub-regs use `FILE:OFF=VAL`.  A
   later re-dump emits one line: `reg diff @t=<t>: 06:old->new 0F:old->new ...`.

3. **`## TIMELINE / EVENTS`** - one event per line: `<t>  <text>`.
   The first occurrence of an event is emitted immediately.  Consecutive
   identical repeats are later collapsed into one summary line:
   `<t>  <text> repeated xK (t0-t1)`.
   Matrix-export backlog drops are rendered explicitly as
   `ERR_MATRIX_EXPORT_BACKLOG_OVERFLOW count=<K> dropped_cycle=true`, and are
   included in the cycle reconciliation summary.

4. **`## RANGING MATRIX TIME SERIES`** - the payload:
   ```
   # nodes=3; value=cm; 0=no measurement that frame
        t  1-2  1-3  2-3
     14.63   54   64   98
     15.05   55   63   94
   ```
   The header lists pairs in canonical upper-triangle order; each row is
   `<t>` followed by one integer per pair.  Rolling warning summaries appear
   in-line as `# warnings @t=<t>: 1-2:N 2-3:M` every `--warning-flush`
   matrices (default 50).

5. **`## MATRIX WARNING SUMMARY`** *(emitted on close, if any warnings)* -
   aggregated counts, one per pair: `a-b: <count>`.

6. **`## DS-TWR STAGE COUNTERS`** *(emitted on close; DEBUG_MODE firmware
   only)* - per-node counter tables + a cross-node delivery summary.  The
   layout is **mode-dependent** (STATS semantics differ between the pairwise
   and interleaved protocols — see `uart_protocol/UART_PROTOCOL.md` §3.3; the
   logger picks the mode from `USE_INTERLEAVED_DSTWR` / `--interleaved`):
   - *Pairwise:* classification columns `ok / idle / ack-lost / hpdwarn /
     final-lost`, then `Poll/Ack/Final TX vs RX lost-on-air` sums and the
     per-pair `M received at collector ... coverage` line.
   - *Interleaved:* a `# interleaved semantics:` header line, classification
     columns `ok / no-slot / q-lost / hpdwarn` (`q-lost` = the initiator never
     collected every `'Q'`, so no `'G'` went out and the whole slot died),
     and a delivery summary limited to legs with a 1:1 TX/RX relation:
     `Q responses ... delivery=%` and `D reports at collector ... coverage=%`
     (broadcast Poll/`'G'` legs are reported as raw counts with no loss claim).

7. **`## PER-PAIR DISTANCE STATS`** *(emitted on close)* - one row per pair:
   ```
   # pair  valid  drop0  min  med  max  mean   std
     1-2    408     4    47   56   66  56.6   3.4
   ```

8. **`## NOTABLE`** *(emitted on close)* - auto-generated bullets: run length,
   per-pair dropout counts, outlier counts (if `--outlier-cm` enabled).

## Minimal parser (matrix series -> rows)

```python
def parse_matrix_series(path):
    rows, pairs, in_series = [], None, False
    for line in open(path, encoding="utf-8"):
        s = line.rstrip("\n")
        if s.startswith("## RANGING MATRIX"):
            in_series = True; continue
        if s.startswith("##"):                # any other section ends the series
            in_series = False; continue
        if not in_series or not s.strip() or s.startswith("#"):
            continue
        toks = s.split()
        if pairs is None:                     # first non-comment line is the header
            pairs = toks[1:]; continue        # ["1-2","1-3",...]
        t = float(toks[0])
        vals = [None if v == "." else int(v) for v in toks[1:]]
        rows.append((t, dict(zip(pairs, vals))))
    return pairs, rows                        # rows: [(t, {"1-2":54, ...}), ...]
```

`0` stays `0` (real dropout); `.` becomes `None` (pair not reported that frame).

## Notes
- Generic over node count: N=3 -> 3 pairs, N=6 -> 15 pairs; only the header
  width changes.
- The companion `{session}_distance_matrices.csv` remains the canonical
  structured source; the `.log` is the compact, narratable view (events +
  series + summaries).
- `--log-format verbose` preserves the legacy `[HH:MM:SS.mmm] <line>` shape,
  but derives the wall-clock stamp from the monotonic UART receive time so
  formatter or sink processing does not shift it.
- `--raw-capture FILE` tees the untouched serial byte stream in parallel so
  no information is ever truly lost.
- A per-item formatter failure is contained and written directly through the
  shared sink as `# LOGGER_ERROR t=<t> stage=<method> exception=<type>: ...`;
  later UART lines and matrix frames continue to be processed.
