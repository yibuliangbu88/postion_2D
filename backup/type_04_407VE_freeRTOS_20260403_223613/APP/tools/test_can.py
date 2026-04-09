#!/usr/bin/env python3
"""
CAN protocol tester for message_app.

Usage examples:
  python test_can.py --interface pcan --channel PCAN_USBBUS1 --bitrate 500000 run-basic
  python test_can.py --interface socketcan --channel can0 get-status
  python test_can.py --interface socketcan --channel can0 set-send-time --ms 100
  python test_can.py --interface socketcan --channel can0 mcu-reboot
  python test_can.py --interface socketcan --channel can0 monitor --seconds 10
"""

from __future__ import annotations

import argparse
import sys
import time
from typing import Optional

try:
    import can
except ImportError:
    print("Missing dependency: python-can. Install with: pip install python-can")
    raise


CAN_ID_CTRL = 0x321
CAN_ID_DATA = 0x322

HEAD0 = 0x0F
HEAD1 = 0xA5
TAIL = 0xAA

CMD_COMM_ENABLE = 0x01
CMD_MODE_SWITCH = 0x02
CMD_SEND_TIME = 0x03
CMD_IMU_TEMP_CTRL = 0x04
CMD_GET_STATUS = 0x05
CMD_IMU_CALIB = 0x06
CMD_IMU_REBOOT = 0x07
CMD_IMU_SAVE_PARAM = 0x08
CMD_MCU_REBOOT = 0x09

ACK_OK = 0

MODE_UART = 1
MODE_CAN = 2


def pack_u32_le(v: int) -> list[int]:
    return [v & 0xFF, (v >> 8) & 0xFF, (v >> 16) & 0xFF, (v >> 24) & 0xFF]


def parse_i16_le(lo: int, hi: int) -> int:
    val = lo | (hi << 8)
    if val >= 0x8000:
        val -= 0x10000
    return val


def build_cmd(cmd: int, p0: int = 0, p1: int = 0, p2: int = 0, p3: int = 0) -> can.Message:
    data = [HEAD0, HEAD1, cmd, p0 & 0xFF, p1 & 0xFF, p2 & 0xFF, p3 & 0xFF, TAIL]
    return can.Message(arbitration_id=CAN_ID_CTRL, is_extended_id=False, data=data)


def decode_ack(msg: can.Message) -> Optional[dict]:
    d = list(msg.data)
    if msg.arbitration_id != CAN_ID_CTRL or len(d) != 8:
        return None
    if d[0] != 0xA5 or d[7] != 0x5A:
        return None
    val = d[4] | (d[5] << 8) | (d[6] << 16)
    return {"cmd": d[1], "status": d[2], "arg": d[3], "val": val}


def decode_status(msg: can.Message) -> Optional[dict]:
    d = list(msg.data)
    if msg.arbitration_id != CAN_ID_CTRL or len(d) != 8:
        return None
    if d[0] != 0x5A:
        return None
    send_cur = d[4] | (d[5] << 8)
    return {
        "comm_enable": d[1],
        "mode_run": d[2],
        "mode_boot": d[3],
        "send_cur_ms": send_cur,
        "imu_temp_en": d[6],
        "imu_temp_degC_int": d[7],
    }


def decode_telemetry(msg: can.Message) -> Optional[dict]:
    d = list(msg.data)
    if msg.arbitration_id != CAN_ID_DATA or len(d) < 8:
        return None
    x_cm = parse_i16_le(d[0], d[1])
    y_cm = parse_i16_le(d[2], d[3])
    yaw_cdeg = parse_i16_le(d[4], d[5])
    return {
        "x_cm": x_cm,
        "y_cm": y_cm,
        "yaw_deg": yaw_cdeg / 100.0,
        "slip": d[6],
        "motion_state": d[7],
    }


def send_and_wait_ack(
    bus: can.BusABC, msg: can.Message, expect_cmd: int, timeout_s: float = 1.5
) -> tuple[Optional[dict], Optional[dict]]:
    bus.send(msg)
    print(f"[TX] id=0x{msg.arbitration_id:03X} data={' '.join(f'{b:02X}' for b in msg.data)}")

    deadline = time.time() + timeout_s
    last_status = None
    while time.time() < deadline:
        rx = bus.recv(timeout=0.05)
        if rx is None:
            continue
        st = decode_status(rx)
        if st is not None:
            last_status = st
            print(f"[RX][STATUS] {st}")
            continue

        ack = decode_ack(rx)
        if ack is not None:
            print(f"[RX][ACK] {ack}")
            if ack["cmd"] == expect_cmd:
                return ack, last_status
            continue

        tele = decode_telemetry(rx)
        if tele is not None:
            print(f"[RX][DATA] {tele}")
            continue

    return None, last_status


def run_basic(bus: can.BusABC, timeout_s: float) -> int:
    failures = 0

    seq = [
        ("COMM OFF", build_cmd(CMD_COMM_ENABLE, 0), CMD_COMM_ENABLE),
        ("GET STATUS", build_cmd(CMD_GET_STATUS), CMD_GET_STATUS),
        ("COMM ON", build_cmd(CMD_COMM_ENABLE, 1), CMD_COMM_ENABLE),
        ("SET SEND_TIME 100", build_cmd(CMD_SEND_TIME, *pack_u32_le(100)), CMD_SEND_TIME),
        ("MODE CAN (next boot)", build_cmd(CMD_MODE_SWITCH, MODE_CAN), CMD_MODE_SWITCH),
        ("IMU TEMP 35.00C", build_cmd(CMD_IMU_TEMP_CTRL, 1, 0xAC, 0x0D, 0), CMD_IMU_TEMP_CTRL),
    ]

    for name, frame, cmd in seq:
        print(f"\n=== {name} ===")
        ack, _ = send_and_wait_ack(bus, frame, cmd, timeout_s=timeout_s)
        if ack is None:
            print("[FAIL] No ACK")
            failures += 1
            continue
        if ack["status"] != ACK_OK:
            print(f"[FAIL] ACK status != 0, ack={ack}")
            failures += 1
        else:
            print("[PASS] ACK OK")

    return failures


def cmd_set_mode(bus: can.BusABC, mode: str, timeout_s: float) -> int:
    mode_val = MODE_CAN if mode.lower() == "can" else MODE_UART
    ack, _ = send_and_wait_ack(bus, build_cmd(CMD_MODE_SWITCH, mode_val), CMD_MODE_SWITCH, timeout_s)
    if ack is None or ack["status"] != ACK_OK:
        return 1
    return 0


def cmd_set_send_time(bus: can.BusABC, ms: int, timeout_s: float) -> int:
    payload = pack_u32_le(ms)
    ack, _ = send_and_wait_ack(bus, build_cmd(CMD_SEND_TIME, *payload), CMD_SEND_TIME, timeout_s)
    if ack is None or ack["status"] != ACK_OK:
        return 1
    return 0


def cmd_comm(bus: can.BusABC, enable: bool, timeout_s: float) -> int:
    ack, _ = send_and_wait_ack(bus, build_cmd(CMD_COMM_ENABLE, 1 if enable else 0), CMD_COMM_ENABLE, timeout_s)
    if ack is None or ack["status"] != ACK_OK:
        return 1
    return 0


def cmd_get_status(bus: can.BusABC, timeout_s: float) -> int:
    ack, st = send_and_wait_ack(bus, build_cmd(CMD_GET_STATUS), CMD_GET_STATUS, timeout_s)
    if st is None:
        print("[WARN] Did not receive STATUS frame before ACK timeout")
    if ack is None or ack["status"] != ACK_OK:
        return 1
    return 0


def cmd_imu_temp(bus: can.BusABC, enable: int, target_cdeg: int, timeout_s: float) -> int:
    lo = target_cdeg & 0xFF
    hi = (target_cdeg >> 8) & 0xFF
    ack, _ = send_and_wait_ack(bus, build_cmd(CMD_IMU_TEMP_CTRL, enable, lo, hi, 0), CMD_IMU_TEMP_CTRL, timeout_s)
    if ack is None or ack["status"] != ACK_OK:
        return 1
    return 0


def cmd_imu_cali(bus: can.BusABC, which: str, timeout_s: float) -> int:
    arg = 1 if which.lower() == "acc" else 2
    ack, _ = send_and_wait_ack(bus, build_cmd(CMD_IMU_CALIB, arg), CMD_IMU_CALIB, timeout_s)
    if ack is None or ack["status"] != ACK_OK:
        return 1
    return 0


def cmd_imu_simple(bus: can.BusABC, cmd: int, timeout_s: float) -> int:
    ack, _ = send_and_wait_ack(bus, build_cmd(cmd), cmd, timeout_s)
    if ack is None or ack["status"] != ACK_OK:
        return 1
    return 0


def cmd_monitor(bus: can.BusABC, seconds: float) -> int:
    print(f"Monitoring CAN for {seconds:.1f}s ...")
    deadline = time.time() + seconds
    while time.time() < deadline:
        rx = bus.recv(timeout=0.1)
        if rx is None:
            continue
        ack = decode_ack(rx)
        if ack is not None:
            print(f"[ACK] {ack}")
            continue
        st = decode_status(rx)
        if st is not None:
            print(f"[STATUS] {st}")
            continue
        tele = decode_telemetry(rx)
        if tele is not None:
            print(f"[DATA] {tele}")
            continue
        print(f"[RAW] id=0x{rx.arbitration_id:03X} data={' '.join(f'{b:02X}' for b in rx.data)}")
    return 0


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(description="CAN tester for message_app")
    parser.add_argument("--interface", required=True, help="python-can interface, e.g. pcan/socketcan")
    parser.add_argument("--channel", required=True, help="CAN channel, e.g. PCAN_USBBUS1 or can0")
    parser.add_argument("--bitrate", type=int, default=500000, help="Bitrate (default: 500000)")
    parser.add_argument("--timeout", type=float, default=1.5, help="ACK timeout in seconds")

    sub = parser.add_subparsers(dest="subcmd", required=True)

    sub.add_parser("run-basic", help="Run built-in regression sequence")

    p_comm = sub.add_parser("comm", help="Set COMM enable")
    p_comm.add_argument("--enable", choices=["on", "off"], required=True)

    p_mode = sub.add_parser("set-mode", help="Set mode for next boot")
    p_mode.add_argument("--mode", choices=["can", "uart"], required=True)

    p_send = sub.add_parser("set-send-time", help="Set SEND_TIME for next boot (ms)")
    p_send.add_argument("--ms", type=int, required=True)

    sub.add_parser("get-status", help="Request status frame + ACK")

    p_temp = sub.add_parser("imu-temp", help="Set IMU temperature control")
    p_temp.add_argument("--enable", type=int, choices=[0, 1], required=True)
    p_temp.add_argument("--target-cdeg", type=int, required=True, help="0.01 degC unit")

    p_cali = sub.add_parser("imu-cali", help="IMU calibration command")
    p_cali.add_argument("--which", choices=["acc", "gyro"], required=True)

    sub.add_parser("imu-reboot", help="IMU reboot command")
    sub.add_parser("imu-save", help="IMU save parameters command")
    sub.add_parser("mcu-reboot", help="Whole MCU reboot command")

    p_mon = sub.add_parser("monitor", help="Monitor ACK/STATUS/DATA")
    p_mon.add_argument("--seconds", type=float, default=10.0)

    return parser


def main() -> int:
    parser = build_parser()
    args = parser.parse_args()

    try:
        bus = can.Bus(interface=args.interface, channel=args.channel, bitrate=args.bitrate)
    except Exception as exc:
        print(f"[ERROR] Open CAN bus failed: {exc}")
        return 2

    failures = 0
    try:
        if args.subcmd == "run-basic":
            failures += run_basic(bus, timeout_s=args.timeout)
        elif args.subcmd == "comm":
            failures += cmd_comm(bus, enable=(args.enable == "on"), timeout_s=args.timeout)
        elif args.subcmd == "set-mode":
            failures += cmd_set_mode(bus, mode=args.mode, timeout_s=args.timeout)
        elif args.subcmd == "set-send-time":
            failures += cmd_set_send_time(bus, ms=args.ms, timeout_s=args.timeout)
        elif args.subcmd == "get-status":
            failures += cmd_get_status(bus, timeout_s=args.timeout)
        elif args.subcmd == "imu-temp":
            failures += cmd_imu_temp(
                bus, enable=args.enable, target_cdeg=args.target_cdeg, timeout_s=args.timeout
            )
        elif args.subcmd == "imu-cali":
            failures += cmd_imu_cali(bus, which=args.which, timeout_s=args.timeout)
        elif args.subcmd == "imu-reboot":
            failures += cmd_imu_simple(bus, CMD_IMU_REBOOT, timeout_s=args.timeout)
        elif args.subcmd == "imu-save":
            failures += cmd_imu_simple(bus, CMD_IMU_SAVE_PARAM, timeout_s=args.timeout)
        elif args.subcmd == "mcu-reboot":
            failures += cmd_imu_simple(bus, CMD_MCU_REBOOT, timeout_s=args.timeout)
        elif args.subcmd == "monitor":
            failures += cmd_monitor(bus, seconds=args.seconds)
        else:
            parser.error(f"Unsupported subcmd: {args.subcmd}")
    finally:
        try:
            bus.shutdown()
        except Exception:
            pass

    print(f"\nDone, failures={failures}")
    return 1 if failures else 0


if __name__ == "__main__":
    sys.exit(main())
