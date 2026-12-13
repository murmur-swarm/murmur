#!/usr/bin/env python3
"""
NX_serial_logger.py

Real-time UWB serial logger — supports Star, Mesh, and Matrix output formats.

Star format (binary):  14-byte frames with 'mr\\x02' header
Mesh format (text):    "N1: 2=245cm 3=187cm\\r\\n"
Matrix format (text):  "MTX[3]: 1-2=165cm 1-3=278cm 2-3=102cm\\r\\n"

Dependencies:
    pip install pyserial
"""

import argparse
import sys
import csv
import re
from datetime import datetime
from typing import IO, Optional, Tuple
import serial


# ── ANSI colors ──
COLOR_YELLOW = "\033[33m"
COLOR_RESET = "\033[0m"

# ── Star mode: binary protocol constants ──
FRAME_SIZE = 14
HEADER = b"mr\x02"
TRAILER_LF = 0x0A
TRAILER_CR = 0x0D
INVALID_DISTANCE = 0xFFFF

# ── Mesh mode: text line regex ──
# Matches: "N1: 2=245cm 3=187cm"
MESH_LINE_RE = re.compile(r"^N(\d+):((?:\s+\d+=\d+cm)+)\s*$")
MESH_PAIR_RE = re.compile(r"(\d+)=(\d+)cm")

# ── Matrix line regex (Leader only) ──
# Matches: "MTX[3]: 1-2=165cm 1-3=278cm 2-3=102cm"
MTX_LINE_RE = re.compile(r"^MTX\[(\d+)\]:((?:\s+\d+-\d+=\d+cm)+)\s*$")
MTX_PAIR_RE = re.compile(r"(\d+)-(\d+)=(\d+)cm")

# ── Collision line regex (Leader only) ──
# Matches: "COL: N1=42 N2=18 N3=7"
COL_LINE_RE = re.compile(r"^COL:((?:\s+N\d+=\d+)+)\s*$")
COL_PAIR_RE = re.compile(r"N(\d+)=(\d+)")

# ── STAT line regex ──
# Matches: "STAT: tx=200 ok=180(90%) ->N2:95/100 ->N3:82/100"
STAT_LINE_RE = re.compile(r"^STAT:")
STAT_PEER_RE = re.compile(r"->N(\d+):(\d+)/(\d+)")

STATUS_INTERVAL = 50


# ── Helper utilities ──

def get_timestamp() -> str:
    """Return current time as HH:MM:SS.mmm string."""
    return datetime.now().strftime('%H:%M:%S.%f')[:-3]


def format_distance(distance_cm: int) -> Tuple[str, str]:
    """Format distance in cm to (display_str, csv_str) in meters."""
    if distance_cm == INVALID_DISTANCE or distance_cm == 0:
        return ("----", "")
    meters = distance_cm / 100.0
    return (f"{meters:.2f}", f"{meters:.3f}")


def write_csv_row(writer: csv.writer, csv_file: IO[str],
                  row: list, flush: bool = False):
    """Write a single CSV row, optionally flushing."""
    writer.writerow(row)
    if flush:
        csv_file.flush()


def log_distances(distances: dict, timestamp: str, row_type: str,
                  node_label: str, peer_prefix: str,
                  raw_field: str, writer: csv.writer, csv_file: IO[str],
                  invalid_check=None) -> str:
    """
    Format + log distances shared by Star and Mesh modes.
    Returns the display string (e.g. "N2=1.45m  N3=2.10m").
    """
    parts = []
    for peer in sorted(distances):
        cm = distances[peer]
        disp, csv_m = format_distance(cm)
        parts.append(f"{peer_prefix}{peer}={disp}m")

        is_invalid = invalid_check(cm) if invalid_check else (cm <= 0)
        write_csv_row(writer, csv_file, [
            timestamp, row_type, node_label, f'{peer_prefix}{peer}',
            '' if is_invalid else cm, csv_m, raw_field
        ])

    return "  ".join(parts)


# ── Parsers ──

def parse_frame_star(frame: bytes) -> Optional[dict]:
    """Parse a 14-byte Star-mode binary frame."""
    if len(frame) != FRAME_SIZE:
        return None
    if frame[0:3] != HEADER:
        return None
    if frame[12] != TRAILER_LF or frame[13] != TRAILER_CR:
        return None

    tag_id = frame[3]
    frame_number = frame[4] | (frame[5] << 8)
    d0_cm = frame[6] | (frame[7] << 8)
    d1_cm = frame[8] | (frame[9] << 8)
    d2_cm = frame[10] | (frame[11] << 8)

    return {
        'mode': 'star',
        'node_id': tag_id,
        'frame_number': frame_number,
        'distances': {1: d0_cm, 2: d1_cm, 3: d2_cm}
    }


def parse_line_mesh(line: str) -> Optional[dict]:
    """
    Parse a Mesh-mode text line.
    Example: "N1: 2=245cm 3=187cm" → {node_id:1, distances:{2:245, 3:187}}
    """
    m = MESH_LINE_RE.match(line.strip())
    if not m:
        return None

    node_id = int(m.group(1))
    pairs = MESH_PAIR_RE.findall(m.group(2))
    distances = {int(peer): int(cm) for peer, cm in pairs}

    return {
        'mode': 'mesh',
        'node_id': node_id,
        'frame_number': None,
        'distances': distances
    }


def parse_line_matrix(line: str) -> Optional[dict]:
    """
    Parse a Leader matrix line.
    Example: "MTX[3]: 1-2=165cm 1-3=278cm 2-3=102cm"
    Returns: {node_count:3, pairs:{(1,2):165, (1,3):278, (2,3):102}}
    """
    m = MTX_LINE_RE.match(line.strip())
    if not m:
        return None

    node_count = int(m.group(1))
    raw_pairs = MTX_PAIR_RE.findall(m.group(2))
    pairs = {(int(a), int(b)): int(cm) for a, b, cm in raw_pairs}

    return {
        'mode': 'matrix',
        'node_count': node_count,
        'pairs': pairs
    }


def parse_line_collisions(line: str) -> Optional[dict]:
    """
    Parse a collision summary line.
    Example: "COL: N1=42 N2=18 N3=7"
    Returns: {collisions: {1:42, 2:18, 3:7}}
    """
    m = COL_LINE_RE.match(line.strip())
    if not m:
        return None

    raw = COL_PAIR_RE.findall(m.group(1))
    collisions = {int(node): int(count) for node, count in raw}

    return {
        'mode': 'collisions',
        'collisions': collisions
    }


# ── Display helpers ──

def print_matrix(mtx_data: dict, timestamp: str):
    """Pretty-print a distance matrix."""
    n = mtx_data['node_count']
    pairs = mtx_data['pairs']

    # Build NxN matrix
    matrix = [[0] * n for _ in range(n)]
    for (a, b), cm in pairs.items():
        matrix[a-1][b-1] = cm
        matrix[b-1][a-1] = cm

    header = "     " + "".join(f"  N{i+1:d}  " for i in range(n))
    print(f"\n[{timestamp}] Distance Matrix ({n} nodes):")
    print(header)

    for r in range(n):
        row_str = f"  N{r+1} "
        for c in range(n):
            if r == c:
                row_str += "   --  "
            elif matrix[r][c] > 0:
                row_str += f" {matrix[r][c]/100:5.2f} "
            else:
                row_str += "   --  "
        print(row_str)
    print()


# ── Mesh line handlers ──

def handle_stat_line(line: str, timestamp: str,
                     writer: csv.writer, csv_file: IO[str]) -> bool:
    """Handle STAT debug line. Returns True if line was consumed."""
    if not STAT_LINE_RE.match(line):
        return False

    peers = STAT_PEER_RE.findall(line)
    print(f"{COLOR_YELLOW}[{timestamp}] {line}{COLOR_RESET}")

    if peers:
        peer_str = "  ".join(
            f"->N{n}:{ok}/{tx}({int(ok)*100//int(tx) if int(tx) else 0}%)"
            for n, ok, tx in peers
        )
        print(f"  Per-peer: {peer_str}")

    for n, ok, tx in peers:
        pct = int(ok) * 100 // int(tx) if int(tx) else 0
        write_csv_row(writer, csv_file, [
            timestamp, 'STAT', '', f'N{n}',
            f'{ok}/{tx}', f'{pct}%', line
        ])
    csv_file.flush()
    return True


def handle_collision_line(line: str, timestamp: str,
                          writer: csv.writer, csv_file: IO[str]) -> bool:
    """Handle COL collision line. Returns True if line was consumed.""" 
    col_data = parse_line_collisions(line)
    if col_data is None:
        return False

    parts = [f"N{n}={c}" for n, c in sorted(col_data['collisions'].items())]
    print(f"[{timestamp}] COL: {' | '.join(parts)}")

    for n, c in sorted(col_data['collisions'].items()):
        write_csv_row(writer, csv_file, [
            timestamp, 'COL', f'N{n}', '', c, '', line
        ])
    csv_file.flush()
    return True


def handle_matrix_line(line: str, timestamp: str,
                       writer: csv.writer, csv_file: IO[str]) -> bool:
    """Handle MTX matrix line. Returns True if line was consumed."""
    mtx_data = parse_line_matrix(line)
    if mtx_data is None:
        return False

    print_matrix(mtx_data, timestamp)

    for (a, b), cm in mtx_data['pairs'].items():
        disp, csv_m = format_distance(cm)
        write_csv_row(writer, csv_file, [
            timestamp, 'MTX', '', f'{a}-{b}',
            cm if cm > 0 else '', csv_m, line
        ])
    csv_file.flush()
    return True


# ── CSV setup ──

def open_csv(filename: str) -> Tuple[IO[str], csv.writer]:
    """Open CSV file for append with header if new."""
    try:
        with open(filename, 'r') as f:
            has_header = len(f.read(1)) > 0
    except FileNotFoundError:
        has_header = False

    file_handle = open(filename, 'a', newline='', buffering=1)
    writer = csv.writer(file_handle)

    if not has_header:
        writer.writerow(['timestamp', 'type', 'node_id', 'peer', 'value', 'detail', 'raw'])
        file_handle.flush()

    return file_handle, writer


# ── Main loops ──

def run_mesh_mode(ser, csv_writer, csv_file, args):
    """Read text lines from serial and parse Mesh + Matrix formats."""
    total_lines = 0
    total_matrix = 0
    bad_lines = 0

    print("Mode: MESH (text lines + matrix)")
    print("Expecting: N<id>: <peer>=<cm>cm ... | MTX[n]: ...\n")

    line_buf = ""

    while True:
        incoming = ser.read(ser.in_waiting or 1)
        if not incoming:
            continue

        try:
            line_buf += incoming.decode('ascii', errors='ignore')
        except Exception:
            continue

        while '\n' in line_buf:
            line, line_buf = line_buf.split('\n', 1)
            line = line.strip()
            if not line:
                continue

            timestamp = get_timestamp()

            # Dispatch to specialized handlers
            if handle_stat_line(line, timestamp, csv_writer, csv_file):
                continue

            if handle_collision_line(line, timestamp, csv_writer, csv_file):
                continue

            if handle_matrix_line(line, timestamp, csv_writer, csv_file):
                total_matrix += 1
                continue

            # Try mesh distance line
            data = parse_line_mesh(line)
            if data is None:
                bad_lines += 1
                print(f"  [{timestamp}] {line}")
                write_csv_row(writer=csv_writer, csv_file=csv_file, row=[
                    timestamp, 'RAW', '', '', '', '', line
                ])
                continue

            total_lines += 1
            dist_str = log_distances(
                data['distances'], timestamp, 'DIST',
                f'N{data["node_id"]}', 'N', line,
                csv_writer, csv_file,
                invalid_check=lambda cm: cm <= 0
            )
            print(f"[{timestamp}] N{data['node_id']}: {dist_str}")

            if total_lines % args.flush_every == 0:
                csv_file.flush()
            if total_lines % STATUS_INTERVAL == 0:
                print(f"--- {total_lines} readings, {total_matrix} matrices, {bad_lines} other ---")


def run_star_mode(ser, csv_writer, csv_file, args):
    """Read binary frames from serial and parse Star format."""
    total_frames = 0
    dropped_bytes = 0
    buffer = bytearray()

    print("Mode: STAR (binary 14-byte frames)")
    print("Expecting header: 6D 72 02 ...\n")

    while True:
        incoming = ser.read(ser.in_waiting or 1)
        if incoming:
            buffer.extend(incoming)

        while len(buffer) >= FRAME_SIZE:
            header_idx = buffer.find(HEADER)

            if header_idx == -1:
                discard = len(buffer) - 2
                if discard > 0:
                    dropped_bytes += discard
                    buffer = buffer[-2:]
                break

            if header_idx > 0:
                dropped_bytes += header_idx
                buffer = buffer[header_idx:]

            if len(buffer) < FRAME_SIZE:
                break

            frame_bytes = bytes(buffer[:FRAME_SIZE])
            frame_data = parse_frame_star(frame_bytes)

            if frame_data is None:
                dropped_bytes += 1
                buffer = buffer[1:]
                continue

            total_frames += 1
            timestamp = get_timestamp()

            dist_str = log_distances(
                frame_data['distances'], timestamp, 'DIST',
                f"Tag{frame_data['node_id']}", 'A',
                f"frame#{frame_data['frame_number']}",
                csv_writer, csv_file,
                invalid_check=lambda cm: cm == INVALID_DISTANCE
            )
            print(f"[{timestamp}] Tag{frame_data['node_id']} #{frame_data['frame_number']}: {dist_str}")

            if total_frames % args.flush_every == 0:
                csv_file.flush()
            if total_frames % STATUS_INTERVAL == 0:
                print(f"--- {total_frames} frames, {dropped_bytes} dropped bytes ---")

            buffer = buffer[FRAME_SIZE:]


def main():
    parser = argparse.ArgumentParser(
        description='Real-time UWB serial logger (Star + Mesh + Matrix)'
    )
    parser.add_argument('--port', default='COM7',
                        help='Serial port (default: COM7)')
    parser.add_argument('--baud', type=int, default=460800,
                        help='Baud rate (default: 460800)')
    parser.add_argument('--csv', default='mesh_log.csv',
                        help='Output CSV file (default: mesh_log.csv)')
    parser.add_argument('--flush-every', type=int, default=1,
                        help='Flush CSV every N frames (default: 1)')
    parser.add_argument('--mode', choices=['mesh', 'star', 'auto'], default='auto',
                        help='Protocol mode (default: auto-detect)')

    args = parser.parse_args()

    # Open serial port
    try:
        ser = serial.Serial(args.port, args.baud, timeout=0.5)
        print(f"Opened {args.port} at {args.baud} baud")
    except serial.SerialException as e:
        print(f"Error opening {args.port}: {e}", file=sys.stderr)
        sys.exit(1)

    # Open CSV
    try:
        csv_file, csv_writer = open_csv(args.csv)
        print(f"Logging to {args.csv}")
    except Exception as e:
        print(f"Error opening CSV: {e}", file=sys.stderr)
        ser.close()
        sys.exit(1)

    # Auto-detect mode
    mode = args.mode
    if mode == 'auto':
        print("Auto-detecting protocol... (waiting for data)")
        ser.timeout = 3.0
        sample = ser.read(64)
        ser.timeout = 0.5

        if HEADER in sample:
            mode = 'star'
        elif b'N' in sample and b'cm' in sample:
            mode = 'mesh'
        else:
            mode = 'mesh'
            if sample:
                print(f"  Got: {sample[:40]}...")
            print("  Defaulting to mesh mode")

    print(f"{'='*50}")

    try:
        if mode == 'mesh':
            run_mesh_mode(ser, csv_writer, csv_file, args)
        else:
            run_star_mode(ser, csv_writer, csv_file, args)

    except KeyboardInterrupt:
        print("\n\nStopped by user.")

    except Exception as e:
        print(f"\nError: {e}", file=sys.stderr)

    finally:
        ser.close()
        csv_file.close()
        print(f"Log saved to: {args.csv}")


if __name__ == '__main__':
    main()
