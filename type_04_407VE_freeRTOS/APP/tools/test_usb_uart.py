#!/usr/bin/env python3
"""
USB/UART text-protocol tester for message_app.

Usage examples:
  python test_usb_uart.py --port COM7 --baud 115200 --run-basic
  python test_usb_uart.py --port COM7 --cmd "STATUS?"
  python test_usb_uart.py --port COM7 --cmd "SEND_TIME=50" --cmd "MODE=CAN"
  python test_usb_uart.py --port COM7 --cmd "MCU_REBOOT"
  python test_usb_uart.py --port COM7 --parity N --stopbits 1 --cmd "STATUS?"
"""

from __future__ import annotations

import argparse
import re
import sys
import time
from typing import Optional

try:
    import serial  # pyserial
except ImportError:
    print("Missing dependency: pyserial. Install with: pip install pyserial")
    raise


ACK_RE = re.compile(r"ACK CMD=(\d+) ST=(\d+) ARG=(\d+) VAL=(\d+)")
STATUS_PREFIX = "STATUS "


def parse_parity(value: str) -> str:
    v = value.upper()
    mapping = {
        "N": serial.PARITY_NONE,
        "E": serial.PARITY_EVEN,
        "O": serial.PARITY_ODD,
        "M": serial.PARITY_MARK,
        "S": serial.PARITY_SPACE,
    }
    if v not in mapping:
        raise argparse.ArgumentTypeError("parity must be one of: N/E/O/M/S")
    return mapping[v]


def parse_stopbits(value: float) -> float:
    if value == 1:
        return serial.STOPBITS_ONE
    if value == 1.5:
        return serial.STOPBITS_ONE_POINT_FIVE
    if value == 2:
        return serial.STOPBITS_TWO
    raise argparse.ArgumentTypeError("stopbits must be 1, 1.5 or 2")


def now_ms() -> int:
    return int(time.time() * 1000.0)


def parse_ack(line: str) -> Optional[dict]:
    match = ACK_RE.search(line)
    if not match:
        return None
    return {
        "cmd": int(match.group(1)),
        "status": int(match.group(2)),
        "arg": int(match.group(3)),
        "val": int(match.group(4)),
    }


def send_command(ser: serial.Serial, cmd: str, timeout_s: float) -> tuple[Optional[dict], Optional[str]]:
    wire = cmd if cmd.endswith("\r\n") else f"{cmd}\r\n"
    ser.write(wire.encode("ascii", errors="ignore"))
    ser.flush()
    print(f"[TX] {cmd}")

    deadline = time.time() + timeout_s
    ack = None
    status_line = None
    while time.time() < deadline:
        raw = ser.readline()
        if not raw:
            continue
        line = raw.decode("ascii", errors="ignore").strip()
        if not line:
            continue
        print(f"[RX] {line}")

        if line.startswith(STATUS_PREFIX):
            status_line = line
        parsed = parse_ack(line)
        if parsed is not None:
            ack = parsed
            break

    return ack, status_line


def run_basic(ser: serial.Serial, timeout_s: float) -> int:
    steps = [
        "STATUS?",
        "COMM=OFF",
        "COMM=ON",
        "SEND_TIME=100",
        "MODE=CAN",
        "IMU_TEMP_SET=3500",
        "GET=STATUS",
    ]
    failures = 0
    for cmd in steps:
        ack, _ = send_command(ser, cmd, timeout_s)
        if ack is None:
            print(f"[FAIL] No ACK for command: {cmd}")
            failures += 1
            continue
        if ack["status"] != 0:
            print(f"[FAIL] ACK status != 0 for command: {cmd}, ack={ack}")
            failures += 1
        else:
            print(f"[PASS] ACK OK: {ack}")
    return failures


def main() -> int:
    parser = argparse.ArgumentParser(description="USB/UART tester for message_app text commands")
    parser.add_argument("--port", required=True, help="Serial port, e.g. COM7 or /dev/ttyUSB0")
    parser.add_argument("--baud", type=int, default=115200, help="Baudrate (default: 115200)")
    parser.add_argument(
        "--parity",
        type=parse_parity,
        default=serial.PARITY_NONE,
        help="UART parity N/E/O/M/S (default: N)",
    )
    parser.add_argument(
        "--stopbits",
        type=parse_stopbits,
        default=serial.STOPBITS_ONE,
        help="UART stopbits 1/1.5/2 (default: 1)",
    )
    parser.add_argument(
        "--bytesize",
        type=int,
        choices=[7, 8],
        default=8,
        help="UART data bits 7/8 (default: 8)",
    )
    parser.add_argument("--timeout", type=float, default=1.5, help="ACK timeout in seconds")
    parser.add_argument("--run-basic", action="store_true", help="Run built-in command sequence")
    parser.add_argument("--cmd", action="append", default=[], help="Send one command, can be repeated")
    args = parser.parse_args()

    if not args.run_basic and not args.cmd:
        parser.error("Provide --run-basic or at least one --cmd")

    start = now_ms()
    failures = 0
    try:
        with serial.Serial(
            port=args.port,
            baudrate=args.baud,
            bytesize=serial.EIGHTBITS if args.bytesize == 8 else serial.SEVENBITS,
            parity=args.parity,
            stopbits=args.stopbits,
            timeout=0.05,
        ) as ser:
            # Let CDC/UART settle for a short moment.
            time.sleep(0.1)
            ser.reset_input_buffer()
            ser.reset_output_buffer()

            if args.run_basic:
                failures += run_basic(ser, args.timeout)

            for cmd in args.cmd:
                ack, _ = send_command(ser, cmd, args.timeout)
                if ack is None:
                    print(f"[FAIL] No ACK for command: {cmd}")
                    failures += 1
                elif ack["status"] != 0:
                    print(f"[FAIL] ACK status != 0 for command: {cmd}, ack={ack}")
                    failures += 1
                else:
                    print(f"[PASS] ACK OK: {ack}")
    except serial.SerialException as exc:
        print(f"[ERROR] Serial open/use failed: {exc}")
        return 2

    elapsed = now_ms() - start
    print(f"\nDone in {elapsed} ms, failures={failures}")
    return 1 if failures else 0


if __name__ == "__main__":
    sys.exit(main())
