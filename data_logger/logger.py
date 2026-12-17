#!/usr/bin/env python3
import argparse
import csv
import sys
import time
from datetime import datetime
from pathlib import Path
from typing import NoReturn

import serial

G = 9.80665
FLUSH_INTERVAL_S = 1.0
SYNC_TIMEOUT_S = 10.0   # max wait for the first H line after opening the port
SILENCE_TIMEOUT_S = 5.0  # the accelerometer streams at 800 Hz, so silence means a hung device


def fail(message) -> NoReturn:
    sys.exit(f"error: {message}")


def parse_header(fields) -> dict[str, str]:
    meta = dict(item.split("=", 1) for item in fields[1:])
    if "lsb_mg" not in meta:
        fail("H line has no lsb_mg field")
    return meta


def wait_for_header(ser) -> dict[str, str]:
    # Opening the port usually resets the ESP32.
    # Ignore boot-ROM noise until the application header appears.
    deadline = time.monotonic() + SYNC_TIMEOUT_S

    while time.monotonic() < deadline:
        raw = ser.readline()

        if not raw:
            continue

        marker = raw.find(b"H,fw=")
        if marker >= 0:
            header = raw[marker:].decode("ascii", errors="strict").strip()
            return parse_header(header.split(","))

    fail(f"no H line within {SYNC_TIMEOUT_S:.0f} s")


def main():
    ap = argparse.ArgumentParser(description="Log ESP32 fan-sensor stream to CSV files.")
    ap.add_argument("--port", default="/dev/ttyUSB0")
    ap.add_argument("--baud", type=int, default=460800)
    ap.add_argument("--outdir", type=Path, default=Path("./data"))
    args = ap.parse_args()

    try:
        ser = serial.Serial(args.port, args.baud, timeout=1.0)
    except serial.SerialException as e:
        fail(str(e))

    meta = wait_for_header(ser)
    ms2_per_lsb = float(meta["lsb_mg"]) / 1000.0 * G

    prefix = args.outdir / f"session_{datetime.now():%Y%m%d_%H%M%S}"
    files = {
        #"A": (open(f"{prefix}_accel.csv", "w", newline=""), ["seq", "t_us", "ax_ms2", "ay_ms2", "az_ms2"]),
        "A": (open(f"{prefix}_accel.csv", "w", newline=""), ["seq", "t_us", "ax", "ay", "az"]),
        "T": (open(f"{prefix}_temp.csv", "w", newline=""), ["t_us", "ambient_c", "motor_c"]),
        "F": (open(f"{prefix}_tach.csv", "w", newline=""), ["t_us", "pulses", "interval_us"]),
    }
    writers = {k: csv.writer(f) for k, (f, _) in files.items()}
    for k, (_, header) in files.items():
        writers[k].writerow(header)
    print(f"logging to {prefix}_{{accel,temp,tach}}.csv ({meta})", file=sys.stderr)

    expected_seq = None
    last_flush = last_data = time.monotonic()
    try:
        while True:
            try:
                raw = ser.readline()
            except serial.SerialException as e:
                fail(f"serial read failed: {e}")
            now = time.monotonic()
            if not raw:
                if now - last_data > SILENCE_TIMEOUT_S:
                    fail(f"no data for {SILENCE_TIMEOUT_S:.0f} s")
                continue
            last_data = now

            text = raw.decode("ascii", errors="replace").rstrip("\r\n")
            if not raw.endswith(b"\n"):
                fail(f"incomplete line: {text!r}")
            f = text.split(",")
            try:
                kind = f[0]
                if kind == "A" and len(f) == 6:
                    seq, t_us, x, y, z = (int(v) for v in f[1:])
                    if expected_seq is not None and seq != expected_seq:
                        print(f"warning: accel seq jumped {expected_seq} -> {seq}", file=sys.stderr)
                    expected_seq = seq + 1
                    writers["A"].writerow([seq, t_us, x, y, z])
                    
                    #writers["A"].writerow([seq, t_us, f"{x * ms2_per_lsb:.5f}",
                    #                       f"{y * ms2_per_lsb:.5f}", f"{z * ms2_per_lsb:.5f}"])
                elif kind == "T" and len(f) == 4:
                    writers["T"].writerow([int(f[1]), f"{float(f[2]):.2f}", f"{float(f[3]):.2f}"])
                elif kind == "F" and len(f) == 4:
                    writers["F"].writerow([int(f[1]), int(f[2]), int(f[3])])
                elif kind == "E" and len(f) == 4:
                    if f[2].startswith("FATAL"):
                        fail(f"device reported {f[2]}")
                    print(f"device event: {text}", file=sys.stderr)
                elif kind == "H":
                    fail("device sent H again: it was reset mid-recording")
                else:
                    fail(f"unrecognised line: {text!r}")
            except ValueError:
                fail(f"malformed line: {text!r}")

            if now - last_flush >= FLUSH_INTERVAL_S:
                for fh, _ in files.values():
                    fh.flush()
                last_flush = now
    except KeyboardInterrupt:
        pass
    finally:
        for fh, _ in files.values():
            fh.close()
        ser.close()


if __name__ == "__main__":
    main()
