#!/usr/bin/env python3
"""Serial visualizer for the CH32V307 odometry protocol.

Binary telemetry frame, 16 bytes, little endian:
AA 55 | X float32 mm | Y float32 mm | Yaw float32 deg | CRC8 | A5
CRC8 is CRC-8/ATM over bytes 2..13 only (poly 0x07, init 0x00).
The device still accepts ASCII commands terminated by CR/LF.
"""
from __future__ import annotations

import csv
import struct
import threading
import time
import tkinter as tk
from tkinter import filedialog, messagebox, ttk
from collections import deque
from dataclasses import dataclass
from datetime import datetime

try:
    import serial
    from serial.tools import list_ports
except ImportError as exc:
    raise SystemExit("Install dependency first: python -m pip install pyserial") from exc

FRAME_LEN = 16
HEADER = b"\xAA\x55"
TAIL = 0xA5
MAX_POINTS = 4000


def crc8(data: bytes) -> int:
    crc = 0
    for value in data:
        crc ^= value
        for _ in range(8):
            crc = ((crc << 1) ^ 0x07) & 0xFF if crc & 0x80 else (crc << 1) & 0xFF
    return crc


@dataclass
class Pose:
    timestamp: float
    x_mm: float
    y_mm: float
    yaw_deg: float


class ProtocolParser:
    def __init__(self, on_pose, on_text, on_error):
        self.buf = bytearray()
        self.on_pose = on_pose
        self.on_text = on_text
        self.on_error = on_error
        self.frames = 0
        self.crc_errors = 0
        self.sync_errors = 0

    def feed(self, data: bytes) -> None:
        self.buf.extend(data)
        while self.buf:
            start = self.buf.find(HEADER)
            if start < 0:
                # Keep incomplete ASCII responses until CR/LF arrives. Also keep a
                # trailing 0xAA because it may be the first byte of the next frame.
                keep = 1 if self.buf[-1:] == HEADER[:1] else 0
                searchable = self.buf[:-keep] if keep else self.buf
                line_end = max(searchable.rfind(b"\n"), searchable.rfind(b"\r"))
                if line_end >= 0:
                    text = bytes(self.buf[:line_end + 1])
                    del self.buf[:line_end + 1]
                    if text.strip():
                        self.on_text(text)
                    continue
                if len(self.buf) > 4096:
                    text = bytes(self.buf[:-keep] if keep else self.buf)
                    if keep:
                        self.buf[:] = self.buf[-1:]
                    else:
                        self.buf.clear()
                    if text.strip():
                        self.on_text(text)
                return
            if start:
                text = bytes(self.buf[:start])
                del self.buf[:start]
                if text.strip():
                    self.on_text(text)
            if len(self.buf) < FRAME_LEN:
                return
            frame = bytes(self.buf[:FRAME_LEN])
            if frame[-1] != TAIL:
                self.sync_errors += 1
                self.on_error("tail")
                del self.buf[0]
                continue
            expected = crc8(frame[2:14])
            if frame[14] != expected:
                self.crc_errors += 1
                self.on_error("crc")
                del self.buf[0]
                continue
            x_mm, y_mm, yaw_deg = struct.unpack_from("<fff", frame, 2)
            del self.buf[:FRAME_LEN]
            self.frames += 1
            self.on_pose(Pose(time.time(), x_mm, y_mm, yaw_deg))


class PoseMonitor(tk.Tk):
    def __init__(self):
        super().__init__()
        self.title("CH32V307 Odometry Monitor")
        self.geometry("1120x720")
        self.minsize(900, 600)
        self.serial = None
        self.reader_thread = None
        self.stop_reader = threading.Event()
        self.parser = ProtocolParser(self.on_pose, self.on_text, self.on_parse_error)
        self.points = deque(maxlen=MAX_POINTS)
        self.poses = deque(maxlen=MAX_POINTS)
        self.csv_file = None
        self.csv_writer = None
        self.port_var = tk.StringVar()
        self.baud_var = tk.StringVar(value="115200")
        self.status_var = tk.StringVar(value="Disconnected")
        self.x_var = tk.StringVar(value="0.00 mm")
        self.y_var = tk.StringVar(value="0.00 mm")
        self.yaw_var = tk.StringVar(value="0.00 deg")
        self.rate_var = tk.StringVar(value="0.0 Hz")
        self.stats_var = tk.StringVar(value="Frames 0 | CRC errors 0 | Sync errors 0")
        self.command_var = tk.StringVar(value="STATUS?")
        self._last_pose_time = None
        self._last_draw = 0.0
        self._build_ui()
        self.refresh_ports()
        self.after(100, self.refresh_ui)
        self.protocol("WM_DELETE_WINDOW", self.close)

    def _build_ui(self):
        style = ttk.Style(self)
        try:
            style.theme_use("clam")
        except tk.TclError:
            pass
        top = ttk.Frame(self, padding=8)
        top.pack(fill="x")
        ttk.Label(top, text="Port").pack(side="left")
        self.port_box = ttk.Combobox(top, textvariable=self.port_var, width=18, state="readonly")
        self.port_box.pack(side="left", padx=(4, 12))
        ttk.Button(top, text="Refresh", command=self.refresh_ports).pack(side="left")
        ttk.Label(top, text="Baud").pack(side="left", padx=(16, 4))
        ttk.Combobox(top, textvariable=self.baud_var, values=("115200", "230400", "460800"), width=10).pack(side="left")
        self.connect_btn = ttk.Button(top, text="Connect", command=self.toggle_connection)
        self.connect_btn.pack(side="left", padx=12)
        ttk.Label(top, textvariable=self.status_var).pack(side="left", padx=8)

        cards = ttk.Frame(self, padding=(8, 0, 8, 8))
        cards.pack(fill="x")
        for title, variable in (("Global X", self.x_var), ("Global Y", self.y_var), ("Yaw", self.yaw_var), ("Rate", self.rate_var)):
            card = ttk.LabelFrame(cards, text=title, padding=10)
            card.pack(side="left", fill="x", expand=True, padx=4)
            ttk.Label(card, textvariable=variable, font=("Segoe UI", 16, "bold")).pack()

        body = ttk.PanedWindow(self, orient="horizontal")
        body.pack(fill="both", expand=True, padx=8, pady=4)
        left = ttk.Frame(body)
        right = ttk.Frame(body, padding=(8, 0, 0, 0))
        body.add(left, weight=4)
        body.add(right, weight=2)
        self.canvas = tk.Canvas(left, background="#101820", highlightthickness=0)
        self.canvas.pack(fill="both", expand=True)
        self.canvas.bind("<Configure>", lambda _event: self.draw_plot())

        command_box = ttk.LabelFrame(right, text="Device Configuration", padding=8)
        command_box.pack(fill="x")
        ttk.Entry(command_box, textvariable=self.command_var).pack(fill="x", pady=(0, 6))
        ttk.Button(command_box, text="Send ASCII Command", command=self.send_command).pack(fill="x")
        presets = [
            ("STATUS?", "STATUS?"),
            ("Set 20 ms", "SEND_TIME=20ms"),
            ("Enable stream", "COMM=ON"),
            ("Clear position", "POS_CLEAR"),
            ("Reboot MCU", "MCU_REBOOT"),
        ]
        for label, command in presets:
            ttk.Button(command_box, text=label, command=lambda c=command: self.send_text(c)).pack(fill="x", pady=2)
        ttk.Button(command_box, text="Save CSV", command=self.save_csv).pack(fill="x", pady=(8, 2))
        ttk.Button(command_box, text="Clear Plot", command=self.clear_plot).pack(fill="x", pady=2)

        log_box = ttk.LabelFrame(right, text="Text / ACK Log", padding=6)
        log_box.pack(fill="both", expand=True, pady=(8, 0))
        self.log = tk.Text(log_box, height=12, width=35, state="disabled", wrap="none")
        self.log.pack(side="left", fill="both", expand=True)
        scroll = ttk.Scrollbar(log_box, command=self.log.yview)
        scroll.pack(side="right", fill="y")
        self.log.configure(yscrollcommand=scroll.set)
        ttk.Label(self, textvariable=self.stats_var, anchor="w", padding=8).pack(fill="x")

    def refresh_ports(self):
        ports = [p.device for p in list_ports.comports()]
        self.port_box["values"] = ports
        if ports and self.port_var.get() not in ports:
            self.port_var.set(ports[0])

    def toggle_connection(self):
        if self.serial and self.serial.is_open:
            self.disconnect()
        else:
            self.connect()

    def connect(self):
        if not self.port_var.get():
            messagebox.showwarning("Serial", "Select a serial port first")
            return
        try:
            self.serial = serial.Serial(self.port_var.get(), int(self.baud_var.get()), timeout=0.1)
        except (serial.SerialException, ValueError) as exc:
            messagebox.showerror("Serial", str(exc))
            return
        self.stop_reader.clear()
        self.reader_thread = threading.Thread(target=self.reader_loop, daemon=True)
        self.reader_thread.start()
        self.connect_btn.configure(text="Disconnect")
        self.status_var.set(f"Connected {self.port_var.get()} @ {self.baud_var.get()}")

    def disconnect(self):
        self.stop_reader.set()
        if self.serial:
            try:
                self.serial.close()
            except serial.SerialException:
                pass
        self.serial = None
        self.connect_btn.configure(text="Connect")
        self.status_var.set("Disconnected")

    def reader_loop(self):
        while not self.stop_reader.is_set():
            try:
                data = self.serial.read(256) if self.serial else b""
                if data:
                    self.parser.feed(data)
            except serial.SerialException as exc:
                self.on_text(str(exc).encode())
                break

    def on_pose(self, pose: Pose):
        self.poses.append(pose)
        self.points.append((pose.x_mm, pose.y_mm))
        if self.csv_writer:
            self.csv_writer.writerow([datetime.fromtimestamp(pose.timestamp).isoformat(timespec="milliseconds"), pose.x_mm, pose.y_mm, pose.yaw_deg])
            self.csv_file.flush()

    def on_text(self, data: bytes):
        text = data.decode("utf-8", errors="replace").strip()
        if text:
            self.after(0, lambda: self.append_log(text))

    def on_parse_error(self, kind):
        self.after(0, self.update_stats)

    def append_log(self, text):
        self.log.configure(state="normal")
        self.log.insert("end", text + "\n")
        self.log.see("end")
        self.log.configure(state="disabled")

    def send_text(self, command):
        self.command_var.set(command)
        self.send_command()

    def send_command(self):
        if not self.serial or not self.serial.is_open:
            messagebox.showwarning("Serial", "Connect to the device first")
            return
        command = self.command_var.get().strip()
        if command:
            self.serial.write((command + "\r\n").encode("ascii", errors="ignore"))
            self.append_log("> " + command)

    def clear_plot(self):
        self.points.clear()
        self.poses.clear()
        self.draw_plot()

    def save_csv(self):
        if self.csv_file:
            self.csv_file.close()
            self.csv_file = None
            self.csv_writer = None
            self.append_log("CSV recording stopped")
            return
        path = filedialog.asksaveasfilename(defaultextension=".csv", filetypes=(("CSV", "*.csv"), ("All files", "*.*")))
        if path:
            self.csv_file = open(path, "w", newline="", encoding="utf-8-sig")
            self.csv_writer = csv.writer(self.csv_file)
            self.csv_writer.writerow(["timestamp", "global_x_mm", "global_y_mm", "yaw_deg"])
            self.append_log("CSV recording started: " + path)

    def refresh_ui(self):
        if self.poses:
            pose = self.poses[-1]
            self.x_var.set(f"{pose.x_mm:.2f} mm")
            self.y_var.set(f"{pose.y_mm:.2f} mm")
            self.yaw_var.set(f"{pose.yaw_deg:.2f} deg")
            if self._last_pose_time is not None:
                dt = pose.timestamp - self._last_pose_time
                if dt > 0:
                    self.rate_var.set(f"{1.0 / dt:.1f} Hz")
            self._last_pose_time = pose.timestamp
        self.update_stats()
        if time.monotonic() - self._last_draw > 0.05:
            self.draw_plot()
        self.after(100, self.refresh_ui)

    def update_stats(self):
        self.stats_var.set(f"Frames {self.parser.frames} | CRC errors {self.parser.crc_errors} | Sync errors {self.parser.sync_errors} | Points {len(self.points)}")

    def draw_plot(self):
        self.canvas.delete("all")
        width = max(self.canvas.winfo_width(), 100)
        height = max(self.canvas.winfo_height(), 100)
        margin = 45
        self.canvas.create_line(margin, height // 2, width - 15, height // 2, fill="#506070")
        self.canvas.create_line(width // 2, 15, width // 2, height - margin, fill="#506070")
        self.canvas.create_text(width - 35, height // 2 - 12, text="X", fill="#9cc9ff")
        self.canvas.create_text(width // 2 + 12, 25, text="Y", fill="#9cc9ff")
        self.canvas.create_text(margin + 4, height // 2 + 14, text="0", fill="#a0aab5")
        if not self.points:
            self.canvas.create_text(width // 2, height // 2, text="Waiting for AA 55 telemetry...", fill="#b8c4d0")
            return
        xs = [p[0] for p in self.points]
        ys = [p[1] for p in self.points]
        span = max(max(xs) - min(xs), max(ys) - min(ys), 100.0)
        center_x = (max(xs) + min(xs)) / 2.0
        center_y = (max(ys) + min(ys)) / 2.0
        scale = min((width - 2 * margin) / span, (height - 2 * margin) / span)
        coords = []
        for x, y in self.points:
            sx = width / 2 + (x - center_x) * scale
            sy = height / 2 - (y - center_y) * scale
            coords.extend((sx, sy))
        if len(coords) >= 4:
            self.canvas.create_line(*coords, fill="#55d6be", width=2, smooth=False)
        sx, sy = coords[-2:]
        self.canvas.create_oval(sx - 4, sy - 4, sx + 4, sy + 4, fill="#ffcf66", outline="")
        self._last_draw = time.monotonic()

    def close(self):
        self.disconnect()
        if self.csv_file:
            self.csv_file.close()
        self.destroy()


if __name__ == "__main__":
    PoseMonitor().mainloop()
