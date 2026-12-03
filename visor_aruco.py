"""Muestra las detecciones de ArUco y calibra el robot seguidor por USB serie."""

import argparse
import binascii
import json
import math
import sys
import time
import tkinter as tk
from tkinter import filedialog, ttk

import serial
from serial.tools import list_ports


AJUSTES_ROBOT = (
    ("Pulso máximo de avance (ms)", 20, 240, 5),
    ("Pulso máximo de giro (ms)", 20, 150, 5),
    ("Pausa para volver a mirar (ms)", 80, 2000, 20),
)
AJUSTES_PWM = (
    ("Potencia de avance (%)", 0, 100, 5),
    ("Potencia de giro (%)", 0, 100, 5),
)


class Visor:
    def __init__(self, root, initial_port=None):
        self.root = root
        self.port = None
        self.pending = bytearray()
        self.frame = None
        self.size = (320, 240)
        self.markers = []
        self.last_seen = 0
        self.fps = "—"
        self.photo = None
        self.photo_header = None
        self.pixels = bytearray()
        self.photo_deadline = 0
        self.connection_note = "Desconectado"
        self.robot_config = None
        self.robot_pwm = None
        self.robot_request = None
        self.robot_deadline = 0

        root.title("ArUco · cámara y profundidad")
        bar = ttk.Frame(root, padding=(6, 4))
        bar.pack(fill="x")
        ttk.Label(bar, text="Puerto").pack(side="left")
        self.port_box = ttk.Combobox(bar, width=20, postcommand=self.refresh_ports)
        self.port_box.pack(side="left", padx=4, fill="x", expand=True)
        self.connect_button = ttk.Button(bar, text="Conectar", command=self.toggle_port)
        self.connect_button.pack(side="left")

        actions = ttk.Frame(root, padding=(6, 2))
        actions.pack(fill="x")
        ttk.Label(actions, text="Resolución").pack(side="left")
        self.mode_box = ttk.Combobox(actions, values=("160x120", "320x240"), width=10)
        self.mode_box.pack(side="left", padx=4)
        self.mode_box.bind("<<ComboboxSelected>>", self.change_mode)
        self.take_button = ttk.Button(actions, text="Tomar foto", command=self.request_photo)
        self.take_button.pack(side="left", padx=6)
        self.copy_to_sd = tk.BooleanVar(value=False)
        self.sd_check = ttk.Checkbutton(actions, text="Copiar a microSD", variable=self.copy_to_sd)
        self.sd_check.pack(side="left")

        self.tabs = ttk.Notebook(root)
        self.tabs.pack(fill="both", expand=True)
        self.canvas = tk.Canvas(self.tabs, width=520, height=340, bg="#101419", highlightthickness=0)
        self.tabs.add(self.canvas, text="Marcadores")
        self.canvas.bind("<Configure>", lambda event: self.draw())

        self.photo_tab = ttk.Frame(self.tabs)
        self.tabs.add(self.photo_tab, text="Foto")
        self.photo_note = ttk.Label(self.photo_tab, text="Sin captura", padding=4)
        self.photo_note.pack(side="top", fill="x")
        self.sd_note = ttk.Label(self.photo_tab, padding=(4, 0))
        self.sd_note.pack(side="top", fill="x")
        self.save_button = ttk.Button(self.photo_tab, text="Guardar PNG…", state="disabled",
                                      command=self.save_photo)
        self.save_button.pack(side="bottom", pady=4)
        self.preview = tk.Label(self.photo_tab, bg="#101419")
        self.preview.pack(fill="both", expand=True)

        self.build_robot_tab()

        console_tab = ttk.Frame(self.tabs)
        self.tabs.add(console_tab, text="Serial")
        scroll = ttk.Scrollbar(console_tab)
        scroll.pack(side="right", fill="y")
        self.console = tk.Text(console_tab, width=58, height=12, state="disabled", wrap="char",
                               bg="#101419", fg="#cfe7df", yscrollcommand=scroll.set)
        self.console.pack(fill="both", expand=True)
        scroll.config(command=self.console.yview)
        self.status = ttk.Label(root, anchor="w", padding=(6, 3))
        self.status.pack(fill="x")

        devices = self.refresh_ports()
        preferred = initial_port or next((p.device for p in devices if p.vid == 0x303a), None)
        self.port_box.set(preferred or (devices[0].device if devices else ""))
        self.update_controls()
        self.draw()
        if preferred:
            self.toggle_port()
        root.protocol("WM_DELETE_WINDOW", self.close)
        self.poll_timer = root.after(30, self.poll)

    def build_robot_tab(self):
        self.robot_tab = ttk.Frame(self.tabs, padding=12)
        self.tabs.add(self.robot_tab, text="Robot")
        self.robot_values = [tk.StringVar() for _ in AJUSTES_ROBOT]
        self.pwm_values = [tk.StringVar() for _ in AJUSTES_PWM]
        self.pwm_enabled = tk.BooleanVar(value=False)
        self.robot_inputs = []
        self.pwm_inputs = []
        settings = AJUSTES_ROBOT + AJUSTES_PWM
        for row, ((label, low, high, step), value) in enumerate(zip(settings, self.robot_values + self.pwm_values)):
            ttk.Label(self.robot_tab, text=label).grid(row=row, column=0, sticky="w", pady=3)
            field = ttk.Spinbox(self.robot_tab, from_=low, to=high, increment=step, width=7, textvariable=value)
            field.grid(row=row, column=1, sticky="w", padx=(8, 0), pady=3)
            group = self.robot_inputs if row < len(AJUSTES_ROBOT) else self.pwm_inputs
            group.append(field)

        row = len(settings)
        self.pwm_check = ttk.Checkbutton(self.robot_tab, text="Activar PWM en D9/D10 con la ranura microSD vacía",
                                         variable=self.pwm_enabled)
        self.pwm_check.grid(row=row, columnspan=2, sticky="w", pady=(6, 0))

        buttons = ttk.Frame(self.robot_tab)
        buttons.grid(row=row + 1, columnspan=2, sticky="w", pady=(8, 5))
        self.robot_read = ttk.Button(buttons, text="Leer de la placa", command=lambda: self.send_robot("estado"))
        self.robot_read.pack(side="left")
        self.robot_save = ttk.Button(buttons, text="Guardar en la placa", command=self.save_robot)
        self.robot_save.pack(side="left", padx=5)
        self.robot_pause = ttk.Button(buttons, text="Pausar", command=self.toggle_robot_pause)
        self.robot_pause.pack(side="left")

        tests = ttk.LabelFrame(self.robot_tab, text="Probar un pulso con el seguimiento pausado", padding=6)
        tests.grid(row=row + 2, columnspan=2, sticky="w", pady=4)
        self.robot_tests = []
        for label, movement in (("Avance", "avance"), ("Izquierda", "izq"), ("Derecha", "der")):
            button = ttk.Button(tests, text=label,
                                command=lambda direction=movement: self.send_robot(f"robot probar {direction}"))
            button.pack(side="left", padx=3)
            self.robot_tests.append(button)

        self.robot_note = ttk.Label(self.robot_tab, text="Conecta la XIAO con el firmware del robot.", wraplength=460)
        self.robot_note.grid(row=row + 3, columnspan=2, sticky="w", pady=(8, 4))
        self.robot_seen = ttk.Label(self.robot_tab)
        self.robot_seen.grid(row=row + 4, columnspan=2, sticky="w")

    def refresh_ports(self):
        devices = sorted(list_ports.comports())
        self.port_box.configure(values=[p.device for p in devices])
        return devices

    def update_controls(self):
        connected = self.port is not None
        self.connect_button.configure(text="Desconectar" if connected else "Conectar")
        self.port_box.configure(state="disabled" if connected else "normal")
        ready = connected and not self.photo_deadline
        camera_ready = ready and self.robot_config is None
        self.mode_box.configure(state="readonly" if camera_ready else "disabled")
        self.take_button.configure(state="normal" if camera_ready else "disabled")
        self.sd_check.configure(state="normal" if camera_ready else "disabled")
        can_read_robot = ready and self.robot_request is None
        can_edit_robot = can_read_robot and self.robot_config is not None
        paused = self.robot_config is not None and self.robot_config[3]
        self.robot_read.configure(state="normal" if can_read_robot else "disabled")
        for widget in (*self.robot_inputs, self.robot_save, self.robot_pause):
            widget.configure(state="normal" if can_edit_robot else "disabled")
        can_edit_pwm = can_edit_robot and self.robot_pwm is not None
        for widget in (*self.pwm_inputs, self.pwm_check):
            widget.configure(state="normal" if can_edit_pwm else "disabled")
        self.robot_pause.configure(text="Reanudar" if paused else "Pausar")
        for button in self.robot_tests:
            button.configure(state="normal" if can_edit_robot and paused else "disabled")

    def toggle_port(self):
        if self.port is not None:
            self.disconnect("Desconectado")
            return
        name = self.port_box.get().strip()
        if not name:
            self.connection_note = "Selecciona un puerto"
            self.draw()
            return
        port = serial.Serial(baudrate=115200, timeout=0, write_timeout=0.3, exclusive=True)
        port.dtr = port.rts = False
        port.port = name
        try:
            port.open()
        except (OSError, serial.SerialException) as error:
            port.close()
            self.disconnect(str(error))
            return
        self.port = port
        self.mode_box.set("")
        self.update_controls()
        self.draw()
        self.send_robot("estado")

    def disconnect(self, message):
        if self.port is not None:
            self.port.close()
        self.port = None
        self.pending.clear()
        self.markers.clear()
        self.frame = None
        self.fps = "—"
        self.mode_box.set("")
        self.connection_note = message
        self.robot_config = self.robot_pwm = self.robot_request = None
        self.robot_deadline = 0
        for value in self.robot_values + self.pwm_values:
            value.set("")
        self.pwm_enabled.set(False)
        self.robot_note.configure(text="Conecta la XIAO con el firmware del robot.")
        self.robot_seen.configure(text="")
        if self.photo_deadline:
            self.end_photo("Captura interrumpida por desconexión")
        self.update_controls()
        self.draw()

    def close(self):
        self.root.after_cancel(self.poll_timer)
        if self.port is not None:
            self.port.close()
        self.root.destroy()

    def log(self, text):
        follow = self.console.yview()[1] >= 0.999
        self.console.configure(state="normal")
        self.console.insert("end", text + "\n")
        excess = int(self.console.index("end-1c").split(".")[0]) - 501
        if excess > 0:
            self.console.delete("1.0", f"{excess + 1}.0")
        if follow:
            self.console.see("end")
        self.console.configure(state="disabled")

    def send(self, command):
        if self.port is None:
            return False
        try:
            self.port.write((command + "\n").encode("ascii"))
        except (OSError, serial.SerialException) as error:
            self.disconnect(str(error))
            return False
        self.log("> " + command)
        return True

    def send_robot(self, command):
        if self.robot_request is None and self.send(command):
            self.robot_request = command
            self.robot_deadline = time.monotonic() + 3
            self.robot_note.configure(text="Esperando respuesta de la placa…")
            self.update_controls()

    def finish_robot_request(self, message):
        self.robot_request = None
        self.robot_deadline = 0
        self.robot_note.configure(text=message)
        self.update_controls()

    def save_robot(self):
        settings = AJUSTES_ROBOT
        fields = self.robot_values
        if self.robot_pwm is not None:
            settings += AJUSTES_PWM
            fields = fields + self.pwm_values
        numbers = []
        for (label, low, high, _), field in zip(settings, fields):
            try:
                value = int(field.get())
            except ValueError:
                value = low - 1
            if not low <= value <= high:
                self.robot_note.configure(text=f"{label} debe estar entre {low} y {high}.")
                return
            numbers.append(value)
        if self.robot_pwm is not None:
            numbers.append(int(self.pwm_enabled.get()))
        self.send_robot("robot ajustar " + " ".join(map(str, numbers)))

    def toggle_robot_pause(self):
        if self.robot_config is not None:
            self.send_robot("robot seguir" if self.robot_config[3] else "robot pausa")

    def receive_robot(self, line):
        fields = line.decode(errors="replace").split(maxsplit=2)
        if len(fields) != 3:
            return
        _, kind, payload = fields
        request = self.robot_request or ""
        if kind == "config":
            try:
                advance, turn, pause, paused = map(int, payload.split())
            except ValueError:
                return
            if paused not in (0, 1):
                return
            first = self.robot_config is None
            self.robot_config = advance, turn, pause, bool(paused)
            if first or request == "estado" or request.startswith("robot ajustar "):
                for field, value in zip(self.robot_values, self.robot_config[:3]):
                    field.set(value)
            if first:
                self.mode_box.set("320x240")
                self.tabs.select(self.robot_tab)
                self.draw()
            mode = "Seguimiento pausado." if paused else "Seguimiento activo."
            if self.robot_pwm is not None:
                mode += " PWM activo." if self.robot_pwm[2] else " PWM desactivado."
            self.finish_robot_request(f"Ajuste guardado. {mode}" if request.startswith("robot ajustar ") else mode)
        elif kind == "pwm":
            try:
                advance, turn, enabled = map(int, payload.split())
            except ValueError:
                return
            if not (0 <= advance <= 100 and 0 <= turn <= 100 and enabled in (0, 1)):
                return
            self.robot_pwm = advance, turn, bool(enabled)
            for field, value in zip(self.pwm_values, (advance, turn)):
                field.set(value)
            self.pwm_enabled.set(bool(enabled))
            self.update_controls()
        elif kind == "vista" and self.robot_config is not None:
            parts = payload.split(maxsplit=2)
            if len(parts) == 3:
                marker, side, motion = parts
                subject = "Sin ArUco" if marker == "-1" else f"ArUco {marker} · lado {side} px"
                self.robot_seen.configure(text=f"{subject} · {motion}")
        elif kind == "prueba":
            self.finish_robot_request(f"Pulso de prueba enviado · {payload}")
        elif kind == "error":
            self.finish_robot_request(payload)

    def change_mode(self, event=None):
        self.send("res " + self.mode_box.get())

    def request_photo(self):
        if self.photo_deadline or not self.send("foto sd" if self.copy_to_sd.get() else "foto"):
            return
        self.tabs.select(self.photo_tab)
        self.photo_note.configure(text="Esperando la captura…")
        self.sd_note.configure(text="Esperando microSD…" if self.copy_to_sd.get() else "")
        self.photo_deadline = time.monotonic() + 10
        self.update_controls()

    def end_photo(self, message):
        self.photo_header = None
        self.pixels.clear()
        self.photo_deadline = 0
        self.photo_note.configure(text=message)
        self.update_controls()

    def receive_photo(self, line):
        if not self.photo_deadline:
            return
        try:
            if line.startswith(b"foto inicio "):
                _, _, w, h, frame, crc = line.split()
                width, height = int(w), int(h)
                if (width, height) not in ((160, 120), (320, 240)):
                    raise ValueError("resolución inesperada")
                self.photo_header = width, height, int(frame), int(crc, 16)
                self.pixels.clear()
                self.photo_note.configure(text=f"Recibiendo foto de {width} × {height}…")
            elif line.startswith(b"foto sd "):
                self.sd_note.configure(text=line[8:].decode(errors="replace"))
            elif line.startswith(b"foto error"):
                self.end_photo(line.decode(errors="replace"))
                return
            elif line.startswith(b"Comandos:"):
                self.end_photo("El firmware conectado no reconoce el comando foto")
                return
            elif self.photo_header is None:
                raise ValueError("falta la cabecera")
            elif line.startswith(b"@"):
                self.pixels.extend(binascii.unhexlify(line[1:]))
                w, h, _, _ = self.photo_header
                if len(self.pixels) > w * h:
                    raise ValueError("sobran píxeles")
            elif line == b"foto fin":
                w, h, frame, crc = self.photo_header
                if len(self.pixels) != w * h or binascii.crc32(self.pixels) != crc:
                    raise ValueError("los datos están incompletos o dañados")
                pgm = f"P5\n{w} {h}\n255\n".encode() + self.pixels
                self.photo = tk.PhotoImage(data=pgm, format="PPM")
                self.preview.configure(image=self.photo)
                self.save_button.configure(state="normal")
                self.end_photo(f"{self.port.port} · Fotograma {frame} · {w} × {h}")
                return
            self.photo_deadline = time.monotonic() + 10
        except (ValueError, tk.TclError) as error:
            self.end_photo(f"No se pudo mostrar la foto · {error}")

    def save_photo(self):
        path = filedialog.asksaveasfilename(parent=self.root, defaultextension=".png",
                                            filetypes=[("Imagen PNG", "*.png")])
        if path:
            try:
                self.photo.write(path, format="png")
            except tk.TclError as error:
                self.photo_note.configure(text=f"No se pudo guardar · {error}")

    def parse(self, line):
        if line in (b"res 160x120", b"res 320x240"):
            self.mode_box.set(line[4:].decode())
            self.size = tuple(map(int, line[4:].split(b"x")))
            self.markers.clear()
            return True
        if line.startswith(b"res="):
            fields = dict(token.split(b"=", 1) for token in line.split() if b"=" in token)
            if fields.get(b"res") in (b"160x120", b"320x240"):
                self.mode_box.set(fields[b"res"].decode())
                width, height = map(int, fields[b"res"].split(b"x"))
                if self.size != (width, height):
                    self.size = width, height
                    self.markers.clear()
            self.fps = fields.get(b"fps", b"?").decode("ascii", errors="replace")
            if self.robot_config is None and self.robot_request == "estado":
                self.finish_robot_request("La placa tiene el firmware de cámara. Carga el del robot para calibrar el movimiento.")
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
        self.mode_box.set(f"{width}x{height}")
        self.last_seen = time.monotonic()
        self.markers.append((marker_id, points, depth, record.get("pose") == "calibrada"))
        return True

    def poll(self):
        if self.port is not None:
            try:
                self.pending.extend(self.port.read(min(self.port.in_waiting, 32768)))
            except (OSError, serial.SerialException) as error:
                self.disconnect(f"Puerto desconectado · {error}")

        lines = self.pending.split(b"\n")
        self.pending = lines.pop()
        if len(self.pending) > 8192:
            self.pending.clear()
        changed = False
        for raw in lines:
            line = bytes(raw.rstrip(b"\r"))
            if line.startswith(b"@"):
                self.receive_photo(line)
                continue
            self.log(line.decode(errors="replace"))
            if line.startswith(b"robot "):
                self.receive_robot(line)
            elif line.startswith((b"foto ", b"Comandos:")):
                self.receive_photo(line)
            elif self.parse(line):
                changed = True
        if self.photo_deadline and time.monotonic() >= self.photo_deadline:
            self.end_photo("Tiempo de espera agotado. Puedes volver a tomar la foto.")
        if self.robot_deadline and time.monotonic() >= self.robot_deadline:
            self.finish_robot_request("La placa no respondió. Puedes volver a leer el ajuste.")
        if self.markers and time.monotonic() - self.last_seen > 1.5:
            self.markers.clear()
            changed = True
        if changed:
            self.draw()
        self.poll_timer = self.root.after(30, self.poll)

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
        details = "Robot seguidor" if self.robot_config else f"{iw} × {ih}    ·    {self.fps} FPS"
        self.status.config(text=f"{self.port.port}    ·    {details}" if self.port else self.connection_note)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--puerto", help="Puerto serie al que conectar al iniciar")
    args = parser.parse_args()
    try:
        root = tk.Tk()
        Visor(root, args.puerto)
        root.mainloop()
    except (serial.SerialException, tk.TclError) as error:
        print(f"No se pudo abrir el visor: {error}", file=sys.stderr)
        return 1
    return 0


if __name__ == "__main__":
    sys.exit(main())
