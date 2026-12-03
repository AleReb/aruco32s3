"""Dibuja los ArUco detectados por la XIAO y su profundidad, por USB serie."""

import argparse
import json
import math
import sys
import time
import tkinter as tk

import serial


class Visor:
    def __init__(self, root, port):
        self.root = root
        self.port = port
        self.pending = bytearray()
        self.frame = None
        self.size = (320, 240)
        self.markers = []
        self.last_seen = 0
        self.fps = "—"

        root.title("ArUco · posición y profundidad")
        self.canvas = tk.Canvas(root, width=560, height=420, bg="#101419", highlightthickness=0)
        self.canvas.pack(fill="both", expand=True)
        self.status = tk.Label(root, anchor="w", padx=8, pady=4)
        self.status.pack(fill="x")
        self.canvas.bind("<Configure>", lambda event: self.draw())
        self.draw()
        root.after(30, self.poll)

    def parse(self, line):
        if line.startswith(b"res="):
            fields = dict(token.split(b"=", 1) for token in line.split() if b"=" in token)
            if fields.get(b"res") in (b"160x120", b"320x240"):
                width, height = map(int, fields[b"res"].split(b"x"))
                if self.size != (width, height):
                    self.size = width, height
                    self.markers.clear()
            self.fps = fields.get(b"fps", b"?").decode("ascii", errors="replace")
            return True
        if not line.startswith(b"{"):
            return False

        try:
            record = json.loads(line)
            frame, marker_id = record["frame"], record["id"]
            width, height = record["size_px"]
            corners = record["corners_px"]
            if not (isinstance(frame, int) and isinstance(marker_id, int)
                    and isinstance(width, int) and isinstance(height, int)
                    and width > 0 and height > 0 and len(corners) == 4):
                return False
            points = [(float(x), float(y)) for x, y in corners]
            if not all(math.isfinite(v) for point in points for v in point):
                return False
            depth = record["z_mm"]
            if depth is not None and (not math.isfinite(depth) or depth <= 0):
                depth = None
        except (ValueError, TypeError, KeyError, OverflowError):
            return False

        if frame != self.frame or self.size != (width, height):
            self.markers.clear()
        self.frame = frame
        self.size = width, height
        self.last_seen = time.monotonic()
        self.markers.append((marker_id, points, depth, record.get("pose") == "calibrada"))
        return True

    def poll(self):
        try:
            self.pending.extend(self.port.read(min(self.port.in_waiting, 16384)))
        except (OSError, serial.SerialException) as error:
            self.markers.clear()
            self.draw()
            self.status.config(text=f"Puerto desconectado · {error}")
            return

        lines = self.pending.split(b"\n")
        self.pending = lines.pop()
        if len(self.pending) > 8192:
            self.pending.clear()
        changed = False
        for line in lines:
            if self.parse(bytes(line.strip())):
                changed = True
        if self.markers and time.monotonic() - self.last_seen > 1.5:
            self.markers.clear()
            changed = True
        if changed:
            self.draw()
        self.root.after(30, self.poll)

    def draw(self):
        c = self.canvas
        c.delete("all")
        w, h = c.winfo_width(), c.winfo_height()
        iw, ih = self.size
        scale = min(w / iw, h / ih)
        left, top = (w - iw * scale) / 2, (h - ih * scale) / 2
        right, bottom = left + iw * scale, top + ih * scale
        c.create_rectangle(left, top, right, bottom, fill="#1b2631", outline="")
        c.create_line(left, h / 2, right, h / 2, fill="#344452", dash=(4, 6))
        c.create_line(w / 2, top, w / 2, bottom, fill="#344452", dash=(4, 6))
        if not self.markers:
            c.create_text(w / 2, h / 2, text="Esperando un marcador", fill="#bdcdd6")
        for marker_id, points, depth, calibrated in self.markers:
            vertices = [(left + x * scale, top + y * scale) for x, y in points]
            c.create_polygon(vertices, fill="#175b62", outline="#81ebe0", width=2)
            c.create_line(*vertices[0], *vertices[1], fill="#ffcb71", width=3)
            x = sum(px for px, py in vertices) / 4
            y = sum(py for px, py in vertices) / 4
            z = "Z sin medida" if depth is None else f"Z {'=' if calibrated else '≈'} {depth / 10:.1f} cm"
            c.create_text(x, y, text=f"ID {marker_id}\n{z}", fill="white", justify="center")
        self.status.config(text=f"{self.port.port}    ·    {iw} × {ih}    ·    {self.fps} FPS")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--puerto", default="/dev/ttyACM0", help="Puerto serie de la XIAO")
    args = parser.parse_args()
    port = serial.Serial(baudrate=115200, timeout=0, exclusive=True)
    port.dtr = port.rts = False
    port.port = args.puerto
    try:
        with port:
            root = tk.Tk()
            Visor(root, port)
            root.mainloop()
    except (serial.SerialException, tk.TclError) as error:
        print(f"No se pudo abrir el visor: {error}", file=sys.stderr)
        return 1
    return 0


if __name__ == "__main__":
    sys.exit(main())
