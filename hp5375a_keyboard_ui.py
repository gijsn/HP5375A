#!/usr/bin/env python3
"""Clickable HP 5375A keyboard panel with optional Arduino serial output.

Install Pillow and, if using a serial connection, pyserial:
    python -m pip install pillow pyserial

Run without serial (clicks are shown in the event log):
    python hp5375a_keyboard_ui.py

Run with a serial port:
    python hp5375a_keyboard_ui.py --port COM5 --baud 115200
    python hp5375a_keyboard_ui.py --port /dev/ttyACM0 --baud 115200

The UI sends one key ID per line. The Arduino can update the panel lights with
lines such as ``X>A:ON``, ``WAIT:OFF``, or ``START:ON``, or with a JSON object
such as ``{"x_gt_a": true, "wait": false, "start": true}``.
"""

from __future__ import annotations

import argparse
import json
import re
import tkinter as tk
from dataclasses import dataclass
from pathlib import Path
from tkinter import ttk
from typing import Any

from PIL import Image, ImageFilter, ImageTk

try:
    import serial  # type: ignore[import-not-found]
except ImportError:
    serial = None


BASE_DIR = Path(__file__).resolve().parent
PANEL_IMAGE = BASE_DIR / "hp5375a_front_panel.png"
if not PANEL_IMAGE.is_file():
    PANEL_IMAGE = BASE_DIR / "upload" / "hp5375a_front_panel.png"
IMAGE_SIZE = (1672, 941)
# These are tight crops around the original printed glyphs in the supplied
# 1672 x 941 panel image. The glyph pixels are recolored directly, preserving
# the photo's exact typeface and placement. The mode names on the top buttons
# are also supported as lights, including RUN, START, STEP, LEARN, and MANUAL.
INDICATOR_BOXES = {
    "wait": (393, 136, 450, 164),
    "pause": (545, 136, 615, 164),
    "x_gt_a": (710, 105, 770, 130),
    "x_lt_b": (710, 171, 770, 203),
    "main": (866, 136, 920, 164),
    "sub": (986, 140, 1031, 164),
    "start": (1094, 167, 1154, 194),
    "run": (1195, 168, 1238, 193),
    "step": (1286, 167, 1336, 193),
    "learn": (1372, 166, 1432, 193),
    "manual": (1463, 166, 1536, 192),
}


@dataclass(frozen=True)
class Key:
    key_id: str
    label: str
    box: tuple[int, int, int, int]
    data: dict[str, Any]


def operation(key_id: str, label: str, box: tuple[int, int, int, int],
              octal: str, edcba: str) -> Key:
    return Key(key_id, label, box, {
        "kind": "operation",
        "keyboard_key_code_octal": octal,
        "keyboard_key_code_edcba": edcba,
    })


def special(key_id: str, label: str, box: tuple[int, int, int, int],
            **data: Any) -> Key:
    return Key(key_id, label, box, data)


# Hitboxes are in original composite-image pixels (1672 x 941). Turn on
# “Show hitboxes” in the UI to inspect or adjust them.
KEYS = [
    # Upper black strip: pushbuttons only. Rotary and slide controls are not
    # mapped to clicks because they are not keys.
    special("start", "START", (1082, 135, 1167, 220), kind="panel_control"),
    special("run", "RUN", (1178, 135, 1264, 220), kind="panel_control"),
    special("step", "STEP", (1269, 135, 1355, 220), kind="panel_control"),
    special("learn", "LEARN", (1360, 135, 1446, 220), kind="panel_control"),
    special("manual", "MANUAL", (1451, 135, 1537, 220), kind="panel_control"),

    # Left-hand conditional and program keys.
    operation("if_x_>_a", "IF x > a", (127, 357, 226, 558), "14", "HLLHH"),
    operation("if_x_<_b", "IF x < b", (236, 357, 339, 558), "15", "HLLHL"),
    operation("pause", "PAUSE", (126, 563, 222, 666), "01", "HHHHL"),
    operation("skip_step", "SKIP STEP", (237, 563, 339, 666), "00", "HHHHH"),
    operation("repeat", "REPEAT", (126, 670, 222, 777), "24", "LHLHH"),
    operation("xfer_prog", "XFER PROG", (237, 670, 339, 777), "04", "HHLHH"),
    operation("display_x", "DISPLAY x", (119, 780, 352, 883), "10", "HLHHH"),

    # A/B/C/Z and X/Y register-transfer column.
    operation("a_swap_x", "a ↔ x", (457, 360, 565, 460), "21", "LHHHL"),
    operation("a_copy_xy", "a ↓ x,y ", (566, 360, 675, 460), "23", "LHHLL"),
    operation("b_swap_x", "b ↔ x", (457, 462, 565, 562), "31", "LLHHL"),
    operation("b_copy_xy", "b ↓ xy", (566, 462, 675, 562), "33", "LLHLL"),
    operation("c_swap_x", "c ↔ x", (457, 565, 565, 668), "30", "LLHHH"),
    operation("c_copy_xy", "c ↓ xy", (566, 565, 675, 668), "32", "LLHLH"),
    operation("z_swap_x", "z ↔ x", (457, 671, 565, 775), "35", "LLLHL"),
    operation("z_copy_xy", "z ↓ xy", (566, 671, 675, 775), "37", "LLLLL"),
    operation("y_swap_x", "y ↔ x", (457, 779, 565, 884), "25", "LHLHL"),
    operation("x_copy_y", "x ↓ y ", (566, 779, 675, 884), "27", "LHLLL"),

    # Arithmetic, register, module and plug-in keys.
    operation("clear_x", "CLEAR x", (781, 360, 890, 461), "26", "LHLLH"),
    operation("clear_xyz", "CLEAR x y z", (892, 360, 1002, 461), "36", "LLLLH"),
    operation("sqrt_x", "√x", (1005, 360, 1116, 461), "05", "HHLHL"),
    operation("one_copy_xy", "1 ↓ xy ", (781, 462, 890, 563), "20", "LHHHH"),
    operation("n_copy_xy", "N ↓ xy ", (892, 462, 1002, 563), "22", "LHHLH"),
    operation("divide", "÷", (1005, 462, 1116, 563), "16", "HLLLH"),
    operation("ten_x", "10x", (781, 565, 890, 667), "11", "HLHHL"),
    operation("x_over_ten", "x/10", (892, 565, 1002, 667), "34", "LLLHH"),
    operation("multiply", "x", (1005, 565, 1116, 667), "17", "HLLLL"),
    operation("module_a", "MODULE A", (781, 670, 890, 775), "02", "HHHLH"),
    operation("module_b", "MODULE B", (781, 779, 890, 884), "06", "HHLLH"),
    operation("plugin", "PLUG-IN", (892, 670, 1002, 884), "03", "HHHLL"),
    operation("subtract", "-", (1005, 670, 1116, 775), "13", "HLHLL"),
    operation("add", "+", (1005, 779, 1116, 884), "12", "HLHLH"),

    # Numeric keypad. KD is the manual's active-level pattern in D,C,B,A order.
    special("enter_minus", "ENTER MINUS", (1214, 360, 1333, 459),
            kind="load_control", load_program_octal="15",
            load_program_edcba="HLLHL", kd_dcba="LLLL", negative=True),
    special("enter_prefix", "ENTER PREFIX", (1333, 360, 1443, 459),
            kind="exponent_prefix", exponent_dcba="LLLH"),
    special("clear_entry", "CLEAR ENTRY", (1443, 360, 1546, 459),
            kind="mainframe_operation", mainframe_code_octal="25",
            mainframe_code_edcba="LHLHL"),
]

NUMBERS = [
    # (label, id, box, digit KD code, exponent code, key legend exponent)
    ("7 / K", "digit_7", (1214, 461, 1333, 563), "LHHH", "LLHH", "K"),
    ("8 / M", "digit_8", (1333, 461, 1443, 563), "HLLL", "LHHL", "M"),
    ("9 / G", "digit_9", (1443, 461, 1546, 563), "HLLH", "HLLH", "G"),
    ("4 / m", "digit_4", (1214, 565, 1333, 669), "LHLL", "LLHH", "m"),
    ("5 / µ", "digit_5", (1333, 565, 1443, 669), "LHLH", "LHHL", "µ"),
    ("6 / n", "digit_6", (1443, 565, 1546, 669), "LHHL", "HLLH", "n"),
    ("1 / p", "digit_1", (1214, 671, 1333, 773), "LLLH", "HHLL", "p"),
    ("2 / f", "digit_2", (1333, 671, 1443, 773), "LLHL", "HHHH", "f"),
    ("3 / T", "digit_3", (1443, 671, 1550, 773), "LLHH", "HHLL", "T"),
    ("0", "digit_0", (1214, 777, 1452, 883), "LLLL", "LLLL", "0"),
    ("decimal point", "decimal_point", (1457, 777, 1557, 883), "LLLL", "HHHH", "."),
]
for label, key_id, box, kd, exponent, exponent_label in NUMBERS:
    KEYS.append(special(
        key_id, label, box,
        kind="digit",
        load_program_octal="15",  # LOAD
        load_program_edcba="HLLHL",
        kd_dcba=kd,
        exponent_dcba=exponent,
        exponent_label=exponent_label,
    ))


def serial_packet(key: Key) -> str:
    """Return the key ID used by the line-oriented serial protocol."""
    # return {"key": key.key_id, "label": key.label, **key.data}
    return f"{key.key_id}"


STATUS_ALIASES = {
    "x_gt_a": ("x>a", "ifx>a", "xgta", "ifxgta", "xgreaterthana"),
    "x_lt_b": ("x<b", "ifx<b", "xltb", "ifxltb", "xlessthanb"),
    "wait": ("wait",),
    "pause": ("pause",),
    "main": ("main",),
    "sub": ("sub",),
    "start": ("start",),
    "run": ("run",),
    "step": ("step",),
    "learn": ("learn",),
    "manual": ("manual",),
}


def _status_bool(value: Any) -> bool | None:
    if isinstance(value, bool):
        return value
    if isinstance(value, (int, float)) and value in (0, 1):
        return bool(value)
    if isinstance(value, str):
        value = value.strip().casefold()
        if value in {"1", "on", "true", "high", "active", "set", "yes"}:
            return True
        if value in {"0", "off", "false", "low", "inactive", "clear", "no"}:
            return False
    return None


def parse_status_line(line: str) -> dict[str, bool]:
    """Parse indicator status text received from the Arduino.

    Accepts a bare indicator name (on), a name followed by ON/OFF or 1/0,
    and JSON objects with indicator names as keys. Bare names mean on.
    """
    line = line.strip()
    if not line:
        return {}

    try:
        decoded = json.loads(line)
    except (json.JSONDecodeError, TypeError):
        decoded = None

    if isinstance(decoded, dict):
        parsed: dict[str, bool] = {}
        names = {
            "x>a": "x_gt_a", "ifx>a": "x_gt_a", "xgta": "x_gt_a",
            "x<b": "x_lt_b", "ifx<b": "x_lt_b", "xltb": "x_lt_b",
            "wait": "wait", "pause": "pause", "main": "main", "sub": "sub",
            "start": "start", "run": "run", "step": "step",
            "learn": "learn", "manual": "manual",
        }
        for raw_name, value in decoded.items():
            name = re.sub(r"[^a-z0-9<>]", "", str(raw_name).casefold())
            indicator = names.get(name)
            state = _status_bool(value)
            if indicator and state is not None:
                parsed[indicator] = state
        if parsed:
            return parsed
        status = decoded.get("status", decoded.get("indicator", ""))
        if isinstance(status, str):
            return parse_status_line(status)
        event = decoded.get("key", decoded.get("event", ""))
        if isinstance(event, str):
            return parse_status_line(event)
        return {}
    if isinstance(decoded, str):
        line = decoded.strip()

    compact = re.sub(r"[\s_]+", "", line).casefold()
    for indicator, aliases in STATUS_ALIASES.items():
        for alias in aliases:
            if compact.startswith(alias):
                suffix = compact[len(alias):].strip(":=,;|")
                state = True if not suffix else _status_bool(suffix)
                if state is not None:
                    return {indicator: state}
    return {}


class KeyboardUI:
    def __init__(self, root: tk.Tk, port: str | None, baud: int) -> None:
        self.root = root
        self.root.title("HP 5375A Keyboard Emulator")
        self.root.minsize(900, 540)
        self.serial_port = None
        self.rx_buffer = bytearray()
        self.indicator_states = {name: False for name in INDICATOR_BOXES}
        self.port_arg = port
        self.baud = baud
        self.show_boxes = tk.BooleanVar(value=False)
        self.status = tk.StringVar(value="Disconnected — clicks are logged locally")
        self.current_scale = 1.0
        self.photo: ImageTk.PhotoImage | None = None
        self.panel: Image.Image | None = None
        self.image_item: int | None = None
        self.visible_hitboxes: dict[str, int] = {}
        self.hover_id: str | None = None

        if not PANEL_IMAGE.is_file():
            raise FileNotFoundError(f"Panel image not found: {PANEL_IMAGE}")
        self.panel = Image.open(PANEL_IMAGE).convert("RGB")
        self.indicator_masks = self._make_indicator_masks()
        self.indicator_photo: ImageTk.PhotoImage | None = None

        toolbar = ttk.Frame(root, padding=(8, 8, 8, 4))
        toolbar.pack(fill="x")
        ttk.Checkbutton(toolbar, text="Show hitboxes", variable=self.show_boxes,
                        command=self.draw_hitboxes).pack(side="left")
        ttk.Label(toolbar, text="Arduino port:").pack(side="left", padx=(18, 4))
        self.port_entry = ttk.Entry(toolbar, width=18)
        self.port_entry.insert(0, port or "")
        self.port_entry.pack(side="left")
        ttk.Button(toolbar, text="Connect", command=self.connect_serial).pack(side="left", padx=5)
        ttk.Button(toolbar, text="Disconnect", command=self.disconnect_serial).pack(side="left")
        ttk.Label(toolbar, textvariable=self.status).pack(side="left", padx=(14, 0))

        self.canvas = tk.Canvas(root, background="#242424", highlightthickness=0)
        self.canvas.pack(fill="both", expand=True, padx=8, pady=(4, 6))
        self.canvas.bind("<Configure>", self.redraw)
        self.canvas.bind("<Motion>", self.on_motion)
        self.canvas.bind("<Leave>", self.on_leave)
        self.canvas.bind("<Button-1>", self.on_click)

        footer = ttk.Frame(root, padding=(8, 0, 8, 8))
        footer.pack(fill="x")
        self.last_event = tk.StringVar(value="Click a key to see its event here.")
        ttk.Label(footer, textvariable=self.last_event).pack(side="left")

        if self.port_arg:
            self.connect_serial()
        self.root.protocol("WM_DELETE_WINDOW", self.close)
        self.root.after(40, self.poll_serial)

    def redraw(self, _event: tk.Event | None = None) -> None:
        if self.panel is None:
            return
        width = max(1, self.canvas.winfo_width())
        height = max(1, self.canvas.winfo_height())
        scale = min(width / self.panel.width, height / self.panel.height)
        draw_w = max(1, round(self.panel.width * scale))
        draw_h = max(1, round(self.panel.height * scale))
        resized = self.panel.resize((draw_w, draw_h), Image.Resampling.LANCZOS)
        self.photo = ImageTk.PhotoImage(resized)
        self.current_scale = scale
        self.canvas.delete("all")
        x = (width - draw_w) // 2
        y = (height - draw_h) // 2
        self.image_item = self.canvas.create_image(x, y, anchor="nw", image=self.photo)
        self.image_origin = (x, y)
        self.draw_hitboxes()

    def draw_hitboxes(self) -> None:
        if not hasattr(self, "image_origin"):
            return
        self.canvas.delete("hotspot")
        self.visible_hitboxes.clear()
        ox, oy = self.image_origin
        for key in KEYS:
            x1, y1, x2, y2 = key.box
            coords = (ox + x1 * self.current_scale, oy + y1 * self.current_scale,
                      ox + x2 * self.current_scale, oy + y2 * self.current_scale)
            visible = self.show_boxes.get() or key.key_id == self.hover_id
            if visible:
                rect = self.canvas.create_rectangle(
                    *coords,
                    fill="#1687ff" if key.key_id != self.hover_id else "#ffae00",
                    stipple="gray50",
                    outline="#f8f8f8",
                    width=2,
                    tags=("hotspot", key.key_id),
                )
                self.visible_hitboxes[key.key_id] = rect
        self.draw_indicators()

    def draw_indicators(self) -> None:
        """Glow the original printed letters without redrawing their font."""
        if not hasattr(self, "image_origin"):
            return
        self.canvas.delete("indicator")
        ox, oy = self.image_origin
        overlay = self._make_indicator_overlay()
        draw_size = (max(1, round(self.panel.width * self.current_scale)),
                     max(1, round(self.panel.height * self.current_scale)))
        overlay = overlay.resize(draw_size, Image.Resampling.LANCZOS)
        self.indicator_photo = ImageTk.PhotoImage(overlay)
        self.canvas.create_image(
            ox, oy, anchor="nw", image=self.indicator_photo, tags=("indicator",)
        )
        for name, (x1, y1, x2, y2) in INDICATOR_BOXES.items():
            left = ox + x1 * self.current_scale
            top = oy + y1 * self.current_scale
            right = ox + x2 * self.current_scale
            bottom = oy + y2 * self.current_scale
            if self.show_boxes.get():
                self.canvas.create_rectangle(
                    left, top, right, bottom, fill="", outline="#00d8ff",
                    dash=(3, 2), width=1, tags=("indicator",),
                )

    def _make_indicator_masks(self) -> dict[str, Image.Image]:
        """Extract each legend's original bright glyph pixels from the photo."""
        assert self.panel is not None
        masks = {}
        for name, box in INDICATOR_BOXES.items():
            masks[name] = self.panel.crop(box).convert("L").point(
                lambda level: max(0, min(255, (level - 125) * 4))
            )
        return masks

    def _make_indicator_overlay(self) -> Image.Image:
        """Build a transparent orange glow from the original lettering pixels."""
        assert self.panel is not None
        overlay = Image.new("RGBA", self.panel.size, (0, 0, 0, 0))
        for name, (left, top, _right, _bottom) in INDICATOR_BOXES.items():
            if not self.indicator_states[name]:
                continue
            mask = self.indicator_masks[name]
            glow_alpha = mask.filter(ImageFilter.GaussianBlur(4.0)).point(
                lambda level: int(level * 0.76)
            )
            glow = Image.new("RGBA", mask.size, (255, 92, 8, 0))
            glow.putalpha(glow_alpha)
            overlay.alpha_composite(glow, (left, top))

            letters = Image.new("RGBA", mask.size, (255, 174, 63, 0))
            letters.putalpha(mask.point(lambda level: int(level * 0.96)))
            overlay.alpha_composite(letters, (left, top))
        return overlay

    def key_at(self, x: float, y: float) -> Key | None:
        ox, oy = self.image_origin
        px = (x - ox) / self.current_scale
        py = (y - oy) / self.current_scale
        for key in reversed(KEYS):
            x1, y1, x2, y2 = key.box
            if x1 <= px <= x2 and y1 <= py <= y2:
                return key
        return None

    def on_motion(self, event: tk.Event) -> None:
        key = self.key_at(event.x, event.y)
        new_id = key.key_id if key else None
        if new_id != self.hover_id:
            self.hover_id = new_id
            self.draw_hitboxes()
            if key:
                self.root.configure(cursor="hand2")
            else:
                self.root.configure(cursor="")

    def on_leave(self, _event: tk.Event) -> None:
        self.hover_id = None
        self.root.configure(cursor="")
        self.draw_hitboxes()

    def on_click(self, event: tk.Event) -> None:
        key = self.key_at(event.x, event.y)
        if key is None:
            return
        packet = serial_packet(key)
        payload = json.dumps(packet, ensure_ascii=False, separators=(",", ":"))
        self.last_event.set(payload)
        if self.serial_port is not None:
            try:
                self.serial_port.write((key.key_id + "\n").encode("utf-8"))
                print((key.key_id + "\n"))
                self.status.set(f"Sent {key.label} to {self.serial_port.port}")
            except Exception as exc:
                self.status.set(f"Serial write failed: {exc}")

    def poll_serial(self) -> None:
        """Read complete Arduino lines without blocking Tk's event loop."""
        try:
            if self.serial_port is not None and self.serial_port.is_open:
                available = self.serial_port.in_waiting
                if available:
                    self.rx_buffer.extend(self.serial_port.read(available))
                    if len(self.rx_buffer) > 4096 and b"\n" not in self.rx_buffer:
                        self.rx_buffer.clear()
                        self.status.set("Arduino status line was too long; receive buffer cleared")
                    while b"\n" in self.rx_buffer:
                        raw_line, _, remainder = self.rx_buffer.partition(b"\n")
                        self.rx_buffer = bytearray(remainder)
                        line = raw_line.decode("utf-8", errors="replace").strip("\r \t")
                        if line:
                            self.handle_serial_line(line)
        except Exception as exc:
            self.status.set(f"Serial read failed: {exc}")
        finally:
            self.root.after(40, self.poll_serial)

    def handle_serial_line(self, line: str) -> None:
        updates = parse_status_line(line)
        self.last_event.set(f"Arduino RX: {line}")
        if not updates:
            return
        self.indicator_states.update(updates)
        self.draw_indicators()
        descriptions = []
        for key, on in updates.items():
            descriptions.append(f"{key.replace('_', ' ')} {'ON' if on else 'OFF'}")
        self.status.set("Arduino status: " + ", ".join(descriptions))

    def connect_serial(self) -> None:
        port = self.port_entry.get().strip()
        if not port:
            self.status.set("Enter a serial port, or leave disconnected for local clicks")
            return
        if serial is None:
            self.status.set("pyserial is missing; install it with: python -m pip install pyserial")
            return
        self.disconnect_serial()
        try:
            self.serial_port = serial.Serial(port, self.baud, timeout=0.1)
            self.status.set(f"Connected to {port} at {self.baud} baud")
        except Exception as exc:
            self.serial_port = None
            self.status.set(f"Could not open {port}: {exc}")

    def disconnect_serial(self) -> None:
        if self.serial_port is not None:
            try:
                self.serial_port.close()
            finally:
                self.serial_port = None
                self.rx_buffer.clear()
        self._set_all_indicators(False)
        self.status.set("Disconnected — clicks are logged locally")

    def _set_all_indicators(self, on: bool) -> None:
        self.indicator_states = {name: on for name in INDICATOR_BOXES}
        self.draw_indicators()

    def close(self) -> None:
        self.disconnect_serial()
        self.root.destroy()


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--port", help="Arduino serial port, e.g. COM5 or /dev/ttyACM0")
    parser.add_argument("--baud", type=int, default=115200, help="serial baud rate (default: 115200)")
    args = parser.parse_args()
    root = tk.Tk()
    KeyboardUI(root, args.port, args.baud)
    root.mainloop()


if __name__ == "__main__":
    main()
