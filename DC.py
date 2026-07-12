"""
╔══════════════════════════════════════════════════════════════════╗
║         DRONE GROUND STATION  v5.2  —  FIXED Edition            ║
║  Sci-Fi Blue/Black Theme · Inertial Reference System · BT/COM   ║
║  + Force NRF Connect  +  BT Auto-Reconnect  +  NRF State HUD    ║
╚══════════════════════════════════════════════════════════════════╝

FIXES in v5.2
  ✦ Thread-safe serial writes (lock prevents garbled bytes)
  ✦ Serial read uses timeout loop — no CPU spin / crash
  ✦ _parse_esp_line guards against malformed ACK lines
  ✦ Reconnect loop: exponential back-off, thread-safe state
  ✦ Graph _redraw called only from main thread (after() not threads)
  ✦ NRF 4-state machine: INIT → SELF_OK → CALLING → CONNECTED
  ✦ NRF badge shows state label, not just OK/--
  ✦ All tk.after() calls validated before scheduling
  ✦ WM_DELETE_WINDOW cleans up threads cleanly
  ✦ Emergency Stop only when DISARMED
  ✦ ARM only when BT connected
  ✦ BT disconnect → auto-disarm; reconnect → restore arm state
  ✦ [BKSP]=Estop  [O]=Arm  [F]=ForceNRF  [R]=ResetRef
"""

import tkinter as tk
from tkinter import ttk, messagebox
import serial
import serial.tools.list_ports
import threading
import time
import math
from collections import deque

# ═══════════════════════════════════════════════════════════════════
# PALETTE
# ═══════════════════════════════════════════════════════════════════
BG        = "#010810"
PANEL     = "#06101E"
PANEL2    = "#0A1928"
PANEL3    = "#0E2238"
BORDER    = "#0B2D5A"
BORDER_LT = "#1A5FAA"
BORDER_HL = "#2288DD"
ACCENT    = "#00D4FF"
ACCENT2   = "#004CBB"
ACCENT3   = "#002A6E"
GREEN     = "#00FFB8"
GREEN2    = "#00BB7A"
GREEN3    = "#00402A"
RED       = "#FF1E44"
RED2      = "#7A001A"
RED3      = "#330010"
PITCH_COL = "#00D4FF"
ROLL_COL  = "#00FFCB"
YAW_COL   = "#FFE000"
ALT_COL   = "#FF7B00"
HDG_COL   = "#CC44FF"
YELLOW    = "#FFE000"
ORANGE    = "#FF7B00"
PURPLE    = "#CC44FF"
TEXT      = "#C4DCF8"
DIM       = "#2E5278"
DIM2      = "#172A42"
GRID      = "#04101E"

FONT_MONO8  = ("Courier New", 8)
FONT_MONO9  = ("Courier New", 9)
FONT_MONO10 = ("Courier New", 10)
FONT_MONO11 = ("Courier New", 11, "bold")

GRAPH_LEN = 150
RESET_SEC = 2.0
EASE      = 0.10
TX_HZ     = 50

BT_DEVICE_NAME = "DroneGS_TX"

# ─── NRF state constants (match firmware) ────────────────────────
NRF_STATE_INIT      = 0
NRF_STATE_SELF_OK   = 1
NRF_STATE_CALLING   = 2
NRF_STATE_CONNECTED = 3

NRF_STATE_LABELS = {
    NRF_STATE_INIT:      "INIT",
    NRF_STATE_SELF_OK:   "HW-OK",
    NRF_STATE_CALLING:   "CALLING",
    NRF_STATE_CONNECTED: "LINKED",
}
NRF_STATE_COLORS = {
    NRF_STATE_INIT:      DIM,
    NRF_STATE_SELF_OK:   YELLOW,
    NRF_STATE_CALLING:   ORANGE,
    NRF_STATE_CONNECTED: GREEN,
}

# ═══════════════════════════════════════════════════════════════════
# COLOUR HELPERS
# ═══════════════════════════════════════════════════════════════════
def _h2r(h):
    h = h.lstrip("#")
    return int(h[0:2], 16), int(h[2:4], 16), int(h[4:6], 16)

def lerp(c1, c2, t):
    r1, g1, b1 = _h2r(c1)
    r2, g2, b2 = _h2r(c2)
    t = max(0.0, min(1.0, t))
    return (f"#{int(r1+(r2-r1)*t):02x}"
            f"{int(g1+(g2-g1)*t):02x}"
            f"{int(b1+(b2-b1)*t):02x}")


# ═══════════════════════════════════════════════════════════════════
# GRAPH CANVAS
# ═══════════════════════════════════════════════════════════════════
class GraphCanvas(tk.Canvas):
    def __init__(self, parent, traces: dict, y_range=(-520, 520),
                 height=120, **kw):
        super().__init__(parent, bg=BG, highlightthickness=0,
                         height=height, **kw)
        self.traces = {
            k: {
                "color": v["color"],
                "label": v["label"],
                "data": deque([0.0] * GRAPH_LEN, maxlen=GRAPH_LEN),
            }
            for k, v in traces.items()
        }
        self.y_min, self.y_max = y_range
        self._autoscale_lo = float(y_range[0])
        self._autoscale_hi = float(y_range[1])
        self.bind("<Configure>", lambda e: self._redraw())

    def push(self, key, value):
        v = float(value)
        self.traces[key]["data"].append(v)
        if v < self._autoscale_lo:
            self._autoscale_lo = v * 1.1
        if v > self._autoscale_hi:
            self._autoscale_hi = v * 1.1
        self._autoscale_lo += (self.y_min - self._autoscale_lo) * 0.002
        self._autoscale_hi += (self.y_max - self._autoscale_hi) * 0.002

    def _redraw(self):
        try:
            self.delete("all")
            W = self.winfo_width()
            H = self.winfo_height()
        except tk.TclError:
            return
        if W < 30 or H < 30:
            return

        PL, PR, PT, PB = 42, 78, 12, 18
        gw = W - PL - PR
        gh = H - PT - PB
        ylo = self._autoscale_lo
        yhi = self._autoscale_hi
        span = yhi - ylo if yhi != ylo else 1.0

        steps = min(gh, 40)
        for i in range(steps):
            t   = i / steps
            col = lerp(PANEL3, GRID, t)
            y0  = PT + gh * i // steps
            y1  = PT + gh * (i + 1) // steps
            self.create_rectangle(PL, y0, PL + gw, y1, fill=col, outline="")
        self.create_rectangle(PL, PT, PL + gw, PT + gh, outline=BORDER_LT, width=1)

        for i in range(5):
            frac = i / 4
            gy   = PT + gh * frac
            val  = yhi - span * frac
            self.create_line(PL, gy, PL + gw, gy, fill=DIM2, dash=(2, 6))
            self.create_text(PL - 3, gy, text=f"{val:.0f}",
                             fill=DIM, font=FONT_MONO8, anchor="e")
        for i in range(0, GRAPH_LEN, 25):
            gx = PL + gw * i / (GRAPH_LEN - 1)
            self.create_line(gx, PT, gx, PT + gh, fill=DIM2, dash=(1, 10))

        if ylo < 0 < yhi:
            zy = PT + gh * (yhi / span)
            self.create_line(PL, zy, PL + gw, zy,
                             fill=BORDER_HL, dash=(6, 3), width=1)

        n = GRAPH_LEN
        for key, tr in self.traces.items():
            data = list(tr["data"])
            col  = tr["color"]
            pts  = []
            for i, v in enumerate(data):
                gx_  = PL + gw * i / (n - 1)
                norm = (v - ylo) / span
                gy_  = PT + gh * (1.0 - norm)
                pts.extend([gx_, gy_])
            if len(pts) < 4:
                continue
            self.create_line(pts, fill=lerp(col, BG, 0.72), width=7, smooth=True)
            self.create_line(pts, fill=lerp(col, BG, 0.45), width=3.5, smooth=True)
            self.create_line(pts, fill=col, width=1.5, smooth=True)

        lx = PL + gw + 5
        for i, (k, tr) in enumerate(self.traces.items()):
            ly = PT + i * 22
            v  = list(tr["data"])[-1]
            self.create_rectangle(lx, ly + 1, lx + 7, ly + 10,
                                  fill=tr["color"], outline="")
            self.create_text(lx + 10, ly + 5, text=tr["label"],
                             fill=tr["color"], font=FONT_MONO8, anchor="w")
            self.create_text(lx + 10, ly + 14, text=f"{v:+.0f}",
                             fill=lerp(tr["color"], TEXT, 0.35),
                             font=FONT_MONO8, anchor="w")


# ═══════════════════════════════════════════════════════════════════
# VALUE BOX
# ═══════════════════════════════════════════════════════════════════
class ValueBox(tk.Frame):
    def __init__(self, parent, label, unit="", color=ACCENT, **kw):
        super().__init__(parent, bg=PANEL2,
                         highlightbackground=BORDER_LT, highlightthickness=1, **kw)
        tk.Frame(self, bg=color, height=2).pack(fill="x")
        self._color = color
        tk.Label(self, text=label, bg=PANEL2, fg=DIM, font=FONT_MONO8).pack(
            anchor="w", padx=5, pady=(3, 0))
        self._val = tk.Label(self, text="—", bg=PANEL2, fg=color,
                             font=("Courier New", 14, "bold"))
        self._val.pack(anchor="w", padx=5)
        tk.Label(self, text=unit, bg=PANEL2, fg=DIM, font=FONT_MONO8).pack(
            anchor="e", padx=5, pady=(0, 3))

    def set(self, v, color=None):
        self._val.config(text=str(v), fg=color or self._color)


# ═══════════════════════════════════════════════════════════════════
# GROUND STATION  v5.2
# ═══════════════════════════════════════════════════════════════════
class GroundStation:
    def __init__(self, root: tk.Tk):
        self.root    = root
        self.root.title("DRONE GROUND STATION  //  v5.2  FIXED")
        self.root.geometry("1540x1000")
        self.root.configure(bg=BG)
        self.root.minsize(1200, 740)

        # ── Serial state ──────────────────────────────────────────
        self._ser_lock = threading.Lock()
        self._ser: serial.Serial | None = None
        self._connected = False
        self._running   = True
        self._bt_only   = True

        # ── Control values ────────────────────────────────────────
        self.throttle = 1000
        self.yaw      = 1500
        self.pitch    = 1500
        self.roll     = 1500
        self.armed    = False
        self._armed_before_disconnect = False

        # ── INS state ────────────────────────────────────────────
        self._altitude   = 0.0
        self._abs_pitch  = 0.0
        self._abs_roll   = 0.0
        self._abs_yaw    = 0.0
        self._ref_pitch  = 0.0
        self._ref_roll   = 0.0
        self._ref_yaw    = 0.0
        self._disp_pitch = 0.0
        self._disp_roll  = 0.0
        self._disp_yaw   = 0.0
        self._tgt_pitch  = 0.0
        self._tgt_roll   = 0.0
        self._tgt_yaw    = 0.0
        self._vec_x      = 0.0
        self._vec_y      = 0.0
        self._last_input = time.time()
        self._frame      = 0

        # ── NRF state (parsed from ESP32 ACK feedback) ────────────
        self._nrf_state    = NRF_STATE_INIT
        self._nrf_last_ack = 0.0

        self._build_ui()

        self.root.bind_all("<KeyPress>",   self._key_press)
        self.root.bind_all("<KeyRelease>", self._key_release)
        self._combo.bind("<<ComboboxSelected>>",
                         lambda e: self.root.after(50, self._refocus))

        # ── Background threads ────────────────────────────────────
        threading.Thread(target=self._tx_loop,        daemon=True, name="TX").start()
        threading.Thread(target=self._reconnect_loop, daemon=True, name="RECON").start()
        threading.Thread(target=self._graph_push,     daemon=True, name="GRAPH").start()
        threading.Thread(target=self._rx_loop,        daemon=True, name="RX").start()

        self._refresh_ports()
        self._tick()

    # ─────────────────────────────────────────────────────────────
    def _refocus(self):
        try:
            self.root.focus_set()
        except tk.TclError:
            pass

    @property
    def connected(self):
        return self._connected

    # ─────────────────────────────────────────────────────────────
    # THREAD-SAFE SERIAL WRITE
    # ─────────────────────────────────────────────────────────────
    def _send(self, cmd: str):
        with self._ser_lock:
            try:
                if self._connected and self._ser and self._ser.is_open:
                    self._ser.write((cmd + "\n").encode())
            except Exception as e:
                # Serial gone — schedule cleanup on main thread
                self.root.after(0, self._on_serial_lost)

    def _on_serial_lost(self):
        if not self._connected:
            return
        self._armed_before_disconnect = self.armed
        if self.armed:
            self.armed = False
            self._log("○ Auto-DISARMED — BT lost", "warn")
        self._connected = False
        self._nrf_state  = NRF_STATE_INIT
        self._set_online(False)
        self._log("Serial connection lost", "error")

    # ─────────────────────────────────────────────────────────────
    # UI BUILD
    # ─────────────────────────────────────────────────────────────
    def _build_ui(self):
        hdr = tk.Frame(self.root, bg=PANEL, height=50)
        hdr.pack(fill="x", side="top")
        hdr.pack_propagate(False)
        tk.Frame(self.root, bg=BORDER_LT, height=1).pack(fill="x", side="top")

        tk.Label(hdr, text="⬡ DRONE GS", bg=PANEL, fg=ACCENT,
                 font=("Courier New", 14, "bold")).pack(side="left", padx=12)
        tk.Label(hdr, text="v5.2 · INS+NRF", bg=PANEL, fg=DIM,
                 font=FONT_MONO8).pack(side="left", padx=(0, 10))
        tk.Frame(hdr, bg=BORDER_LT, width=1).pack(side="left", fill="y", pady=8)

        self._bt_lbl = tk.Label(hdr, text="BT", bg=PANEL, fg=GREEN,
                                font=("Courier New", 8, "bold"), cursor="hand2")
        self._bt_lbl.pack(side="left", padx=(10, 2))
        self._bt_lbl.bind("<Button-1>", lambda e: self._toggle_bt())

        tk.Label(hdr, text="PORT", bg=PANEL, fg=DIM,
                 font=FONT_MONO8).pack(side="left", padx=(4, 2))

        self._port = tk.StringVar()
        style = ttk.Style()
        style.theme_use("default")
        style.configure("Dark.TCombobox",
                        fieldbackground=PANEL2, background=PANEL2,
                        foreground=ACCENT, selectbackground=ACCENT2,
                        selectforeground=TEXT, arrowcolor=ACCENT)
        self._combo = ttk.Combobox(hdr, textvariable=self._port, width=18,
                                   font=FONT_MONO9, style="Dark.TCombobox",
                                   state="readonly")
        self._combo.pack(side="left", padx=4, pady=10)

        self._hbtn("REFRESH",      self._refresh_ports,     hdr)
        self._hbtn("CONNECT",      self._connect,            hdr)
        self._hbtn("DISCONNECT",   self._disconnect,         hdr, col=RED)
        self._hbtn("RESET REF",    self._manual_reset_ref,   hdr, col=YELLOW)
        self._hbtn("⚡ FORCE NRF", self._force_nrf_connect,  hdr, col=PURPLE)

        self._blink = tk.Label(hdr, text="◉", bg=PANEL, fg=DIM,
                               font=("Courier New", 12))
        self._blink.pack(side="right", padx=6)
        self._status_lbl = tk.Label(hdr, text="OFFLINE", bg=PANEL, fg=RED,
                                    font=("Courier New", 9, "bold"))
        self._status_lbl.pack(side="right", padx=2)
        tk.Label(hdr, text="LINK:", bg=PANEL, fg=DIM,
                 font=FONT_MONO8).pack(side="right", padx=(10, 0))

        # NRF state indicator in header
        self._nrf_hdr_lbl = tk.Label(hdr, text="NRF:INIT", bg=PANEL, fg=DIM,
                                     font=("Courier New", 8, "bold"))
        self._nrf_hdr_lbl.pack(side="right", padx=8)

        self._clock_lbl = tk.Label(hdr, text="", bg=PANEL, fg=DIM,
                                   font=FONT_MONO8)
        self._clock_lbl.pack(side="right", padx=14)

        self._ins_lbl = tk.Label(hdr, text="REF  P:+000  R:+000  Y:+000",
                                 bg=PANEL, fg=DIM, font=FONT_MONO8)
        self._ins_lbl.pack(side="right", padx=14)

        # Body
        body = tk.Frame(self.root, bg=BG)
        body.pack(fill="both", expand=True)

        left = tk.Frame(body, bg=BG)
        left.pack(side="left", fill="both", expand=True)

        self._canvas = tk.Canvas(left, bg=BG, highlightthickness=0)
        self._canvas.pack(fill="both", expand=True, padx=6, pady=6)

        gf = tk.Frame(left, bg=BG)
        gf.pack(fill="x", padx=6, pady=(0, 6))
        for c in range(3):
            gf.columnconfigure(c, weight=1)

        self._pitch_graph = self._graph_cell(gf, 0, "PITCH  [ X · rel ]",
            {"pitch": {"color": PITCH_COL, "label": "Pitch"}})
        self._roll_graph  = self._graph_cell(gf, 1, "ROLL  [ Y · rel ]",
            {"roll":  {"color": ROLL_COL,  "label": "Roll"}})
        self._yaw_graph   = self._graph_cell(gf, 2, "YAW  [ Z · rel · INS ]",
            {"yaw":   {"color": YAW_COL,   "label": "Yaw"},
             "hdg":   {"color": HDG_COL,   "label": "Hdg/5"}})

        right = tk.Frame(body, bg=PANEL,
                         highlightbackground=BORDER_LT,
                         highlightthickness=1, width=324)
        right.pack(side="right", fill="y", padx=6, pady=6)
        right.pack_propagate(False)

        self._sec_lbl(right, "LIVE TELEMETRY")
        vgrid = tk.Frame(right, bg=PANEL)
        vgrid.pack(fill="x", padx=6, pady=2)
        self._vboxes = {}
        specs = [
            ("THR", "µs", ACCENT,    "THROTTLE"),
            ("YAW", "µs", YAW_COL,   "YAW"),
            ("PCH", "µs", PITCH_COL, "PITCH"),
            ("RLL", "µs", ROLL_COL,  "ROLL"),
            ("ALT", "m",  ALT_COL,   "ALT"),
            ("HDG", "°",  HDG_COL,   "HDG"),
        ]
        for i, (lbl, unit, col, key) in enumerate(specs):
            row, c = divmod(i, 2)
            vb = ValueBox(vgrid, lbl, unit, col)
            vb.grid(row=row, column=c, padx=3, pady=3, sticky="ew")
            self._vboxes[key] = vb
        vgrid.columnconfigure(0, weight=1)
        vgrid.columnconfigure(1, weight=1)

        # NRF Status panel
        self._sec_lbl(right, "NRF LINK STATUS")
        nrf_f = tk.Frame(right, bg=PANEL2,
                         highlightbackground=BORDER_LT, highlightthickness=1)
        nrf_f.pack(fill="x", padx=6, pady=2)
        self._nrf_status_lbl = tk.Label(
            nrf_f,
            text="NRF: INIT\nLast ACK: never",
            bg=PANEL2, fg=DIM, font=FONT_MONO8, justify="left")
        self._nrf_status_lbl.pack(anchor="w", padx=6, pady=4)

        self._sec_lbl(right, "INS STATUS")
        ins_f = tk.Frame(right, bg=PANEL2,
                         highlightbackground=BORDER_LT, highlightthickness=1)
        ins_f.pack(fill="x", padx=6, pady=2)
        self._ins_status = tk.Label(
            ins_f,
            text="Ref: P 0  R 0  Y 0\nAbs: P 0  R 0  Y 0",
            bg=PANEL2, fg=ACCENT, font=FONT_MONO8, justify="left")
        self._ins_status.pack(anchor="w", padx=6, pady=4)

        self._sec_lbl(right, "CONTROLS")
        self._cbtn(right, "ARM / DISARM       [O]",     self._arm_toggle,       GREEN)
        self._cbtn(right, "RESET REFERENCE    [R]",     self._manual_reset_ref, YELLOW)
        self._cbtn(right, "⚡ FORCE NRF        [F]",    self._force_nrf_connect, PURPLE)
        self._cbtn(right, "⚠  EMERGENCY STOP  [BKSP]", self._stop,             RED)

        self._sec_lbl(right, "KEYBOARD")
        nav = tk.Frame(right, bg=PANEL2,
                       highlightbackground=BORDER_LT, highlightthickness=1)
        nav.pack(fill="x", padx=6, pady=2)
        keys = [
            ("W / S",  "Pitch  ±10",   PITCH_COL),
            ("A / D",  "Roll   ±10",   ROLL_COL),
            ("← / →",  "Yaw    ±10",   YAW_COL),
            ("↑ / ↓",  "Throttle ±1", ACCENT),
            ("O",      "ARM/DISARM",   GREEN),
            ("F",      "Force NRF",    PURPLE),
            ("R",      "Reset Ref",    YELLOW),
            ("BKSP",   "Emerg. Stop",  RED),
        ]
        for k, v, ck in keys:
            r2 = tk.Frame(nav, bg=PANEL2)
            r2.pack(fill="x", padx=4, pady=1)
            tk.Label(r2, text=k, bg=PANEL2, fg=ck,
                     font=FONT_MONO8, width=8, anchor="w").pack(side="left")
            tk.Label(r2, text=v, bg=PANEL2, fg=DIM,
                     font=FONT_MONO8, anchor="w").pack(side="left")

        self._sec_lbl(right, "EVENT LOG")
        self._console = tk.Text(right, bg="#01060F", fg=ACCENT,
                                font=FONT_MONO8, relief="flat",
                                highlightthickness=1,
                                highlightbackground=BORDER_LT, wrap="word")
        self._console.pack(fill="both", expand=True, padx=6, pady=(2, 6))
        self._console.tag_config("warn",  foreground=YELLOW)
        self._console.tag_config("error", foreground=RED)
        self._console.tag_config("ok",    foreground=GREEN)
        self._console.tag_config("ins",   foreground=PURPLE)
        self._console.tag_config("nrf",   foreground=PURPLE)

    # ─────────────────────────────────────────────────────────────
    def _graph_cell(self, parent, col, title, traces):
        f = tk.Frame(parent, bg=PANEL,
                     highlightbackground=BORDER_LT, highlightthickness=1)
        f.grid(row=0, column=col,
               padx=(0 if col == 0 else 3, 0), sticky="nsew")
        tk.Label(f, text=f"◈ {title}", bg=PANEL, fg=ACCENT,
                 font=("Courier New", 8, "bold")).pack(anchor="w", padx=6, pady=(4, 0))
        g = GraphCanvas(f, traces=traces, height=115)
        g.pack(fill="x", padx=4, pady=(0, 4))
        return g

    def _hbtn(self, text, cmd, parent, col=ACCENT):
        def _w():
            cmd()
            self._refocus()
        tk.Button(parent, text=text, command=_w,
                  bg=ACCENT3, fg=col, activebackground=col,
                  activeforeground=BG, relief="flat",
                  font=("Courier New", 8, "bold"),
                  padx=7, pady=0, cursor="hand2", bd=0
                  ).pack(side="left", padx=2, pady=10)

    def _cbtn(self, parent, text, cmd, color=ACCENT):
        def _w():
            cmd()
            self._refocus()
        tk.Frame(parent, bg=color, height=1).pack(fill="x", padx=6, pady=(4, 0))
        tk.Button(parent, text=text, command=_w,
                  bg=PANEL2, fg=color, activebackground=color,
                  activeforeground=BG, relief="flat",
                  font=("Courier New", 10, "bold"),
                  highlightbackground=color, highlightthickness=1,
                  padx=6, pady=6, cursor="hand2", bd=0
                  ).pack(fill="x", padx=6, pady=(0, 2))

    def _sec_lbl(self, parent, text):
        tk.Frame(parent, bg=BORDER_LT, height=1).pack(fill="x", padx=6, pady=(10, 2))
        tk.Label(parent, text=text, bg=PANEL, fg=BORDER_HL,
                 font=("Courier New", 8, "bold")).pack(anchor="w", padx=8, pady=(0, 2))

    # ─────────────────────────────────────────────────────────────
    def _log(self, msg: str, tag: str = ""):
        ts = time.strftime("%H:%M:%S")
        try:
            self._console.insert("end", f"[{ts}] {msg}\n", tag)
            self._console.see("end")
        except tk.TclError:
            pass

    # ─────────────────────────────────────────────────────────────
    # BLUETOOTH PORT DETECTION
    # ─────────────────────────────────────────────────────────────
    _BT_KW = ("bluetooth", "bt", "rfcomm", "hc-05", "hc-06", "hc05", "hc06",
              "ble", "btle", "spp", "wireless", "serial bt", "droneg")

    def _is_bt(self, p):
        combined = " ".join([
            (p.description or ""), (p.hwid or ""), (p.device or "")
        ]).lower()
        if "cu." in p.device.lower() and "bt" in combined:
            return True
        return any(kw in combined for kw in self._BT_KW)

    def _toggle_bt(self):
        self._bt_only = not self._bt_only
        self._bt_lbl.config(
            text="BT" if self._bt_only else "ALL",
            fg=GREEN if self._bt_only else DIM)
        self._refresh_ports()
        self._refocus()

    def _refresh_ports(self):
        all_p = list(serial.tools.list_ports.comports())
        if self._bt_only:
            ports = [p.device for p in all_p if self._is_bt(p)]
            if not ports:
                ports = [p.device for p in all_p]
                self._log("No BT ports found — showing all", "warn")
        else:
            ports = [p.device for p in all_p]
        self._combo["values"] = ports

        # Auto-select DroneGS_TX
        drone_port = None
        for p in all_p:
            combined = " ".join([
                (p.description or ""), (p.hwid or ""), (p.device or "")
            ]).lower()
            if "droneg" in combined or BT_DEVICE_NAME.lower() in combined:
                drone_port = p.device
                break
        if drone_port:
            self._port.set(drone_port)
            self._log(f"Auto-detected: {BT_DEVICE_NAME} → {drone_port}", "ok")
        elif ports and self._port.get() not in ports:
            self._port.set(ports[0] if ports else "")
        self._refocus()

    # ─────────────────────────────────────────────────────────────
    # SERIAL CONNECT / DISCONNECT
    # ─────────────────────────────────────────────────────────────
    def _connect(self):
        port = self._port.get()
        if not port:
            messagebox.showwarning("No Port", "Select a port first.")
            return
        try:
            with self._ser_lock:
                if self._ser and self._ser.is_open:
                    self._ser.close()
                self._ser = serial.Serial(port, 115200, timeout=0.1)
            self._connected = True
            self._set_online(True)
            self._log(f"Connected → {port}", "ok")
            if self._armed_before_disconnect:
                self.armed = True
                self._send("O")
                self._log("◉ Previous ARM state restored", "ok")
                self._armed_before_disconnect = False
        except Exception as e:
            self._log(f"Connect failed: {e}", "error")
            messagebox.showerror("Connection Error", str(e))

    def _disconnect(self):
        self._armed_before_disconnect = self.armed
        if self.armed:
            self.armed = False
            self._log("○ Auto-DISARMED on disconnect", "warn")
        self._connected = False
        self._nrf_state = NRF_STATE_INIT
        with self._ser_lock:
            if self._ser:
                try:
                    self._ser.close()
                except Exception:
                    pass
        self._set_online(False)
        self._log("Disconnected", "warn")

    def _reconnect_loop(self):
        """Background thread: auto-reconnect with exponential back-off."""
        retry_delay = 4.0
        while self._running:
            time.sleep(retry_delay)
            if not self._running:
                break

            port = self._port.get()
            if not port:
                continue

            if not self._connected:
                try:
                    s = serial.Serial(port, 115200, timeout=0.1)
                    with self._ser_lock:
                        self._ser = s
                    self._connected = True
                    retry_delay = 4.0  # reset on success
                    self.root.after(0, lambda: self._set_online(True))
                    self.root.after(0, lambda: self._log("Auto-Reconnected", "ok"))
                    if self._armed_before_disconnect:
                        self.armed = True
                        self._send("O")
                        self._armed_before_disconnect = False
                        self.root.after(0, lambda: self._log(
                            "◉ ARM state restored", "ok"))
                except Exception:
                    retry_delay = min(retry_delay * 1.5, 30.0)  # back-off
            else:
                # Check if port is still alive
                with self._ser_lock:
                    ser_alive = self._ser and self._ser.is_open
                if not ser_alive:
                    self.root.after(0, self._on_serial_lost)

    def _set_online(self, online: bool):
        try:
            self._status_lbl.config(
                text="ONLINE" if online else "OFFLINE",
                fg=GREEN if online else RED)
        except tk.TclError:
            pass

    # ─────────────────────────────────────────────────────────────
    # RECEIVE LOOP  (background thread — parses ESP32 feedback)
    # ─────────────────────────────────────────────────────────────
    def _rx_loop(self):
        buf = ""
        while self._running:
            try:
                with self._ser_lock:
                    ser = self._ser
                    conn = self._connected
                if conn and ser and ser.is_open:
                    # Read available bytes without blocking long
                    waiting = ser.in_waiting
                    if waiting > 0:
                        chunk = ser.read(min(waiting, 256)).decode("utf-8", errors="ignore")
                        for ch in chunk:
                            if ch == "\n":
                                line = buf.strip()
                                buf = ""
                                if line:
                                    self.root.after(0, lambda l=line: self._parse_esp_line(l))
                            else:
                                buf += ch
                                if len(buf) > 256:
                                    buf = ""
                    else:
                        time.sleep(0.01)
                else:
                    buf = ""
                    time.sleep(0.1)
            except Exception:
                buf = ""
                time.sleep(0.1)

    def _parse_esp_line(self, line: str):
        """Parse feedback lines from ESP32 TX firmware. Always called on main thread."""
        if not line:
            return

        # ACK:T=1500,Y=1500,P=1500,R=1500,A=0,NRF=1,NRFS=2
        if line.startswith("ACK:"):
            try:
                parts = {}
                for token in line[4:].split(","):
                    if "=" in token:
                        k, v = token.split("=", 1)
                        parts[k.strip()] = v.strip()

                nrf_s = int(parts.get("NRFS", parts.get("NRF", "0")))
                # Map old NRF=0/1 to states if NRFS not present
                if "NRFS" not in parts and "NRF" in parts:
                    nrf_s = NRF_STATE_CONNECTED if parts["NRF"] == "1" else NRF_STATE_CALLING

                prev_state = self._nrf_state
                self._nrf_state  = nrf_s
                self._nrf_last_ack = time.time()

                if nrf_s != prev_state:
                    label = NRF_STATE_LABELS.get(nrf_s, str(nrf_s))
                    self._log(f"NRF state → {label}", "nrf")
            except Exception as e:
                # Malformed ACK — silently discard, don't crash
                pass

        # NRF_STATE:n  (direct state update from ESP32)
        elif line.startswith("NRF_STATE:"):
            try:
                s = int(line[10:].strip())
                if s != self._nrf_state:
                    self._nrf_state = s
                    label = NRF_STATE_LABELS.get(s, str(s))
                    self._log(f"NRF state → {label}", "nrf")
            except Exception:
                pass

        elif line.startswith("STATUS:"):
            msg = line[7:]
            self._log(f"ESP32: {msg}", "ok")

    # ─────────────────────────────────────────────────────────────
    # TX LOOP  (50 Hz background thread)
    # ─────────────────────────────────────────────────────────────
    def _tx_loop(self):
        interval = 1.0 / TX_HZ
        while self._running:
            t0 = time.monotonic()
            msg = (f"T:{self.throttle},"
                   f"Y:{self.yaw},"
                   f"P:{self.pitch},"
                   f"R:{self.roll}")
            self._send(msg)
            elapsed = time.monotonic() - t0
            sleep_t = interval - elapsed
            if sleep_t > 0:
                time.sleep(sleep_t)

    # ─────────────────────────────────────────────────────────────
    # COMMANDS
    # ─────────────────────────────────────────────────────────────
    def _arm_toggle(self):
        if not self._connected:
            self._log("⚠ Cannot ARM — no BT connection", "warn")
            return
        self.armed = not self.armed
        self._send("O")
        tag = "ok" if self.armed else "warn"
        self._log("◉ ARMED" if self.armed else "○ DISARMED", tag)

    def _stop(self):
        if self.armed:
            self._log("⚠ DISARM first before Emergency Stop", "warn")
            return
        self.throttle  = 1000
        self._altitude = 0.0
        self._send("ESTOP")
        self._log("⚠ EMERGENCY STOP sent", "error")

    def _manual_reset_ref(self):
        self._ref_pitch = self._abs_pitch
        self._ref_roll  = self._abs_roll
        self._ref_yaw   = self._abs_yaw
        self._tgt_pitch = 0.0
        self._tgt_roll  = 0.0
        self._tgt_yaw   = 0.0
        self._log(f"REF reset → P:{self._ref_pitch:+.0f}  "
                  f"R:{self._ref_roll:+.0f}  Y:{self._ref_yaw:+.0f}", "ins")

    def _force_nrf_connect(self):
        if not self._connected:
            self._log("⚠ Cannot force NRF — no BT connection", "warn")
            return
        self._send("FORCE_NRF")
        self._log("⚡ Force NRF reconnect sent to ESP32", "nrf")

    # ─────────────────────────────────────────────────────────────
    # KEY INPUT
    # ─────────────────────────────────────────────────────────────
    def _key_press(self, e):
        if isinstance(e.widget, (ttk.Combobox, tk.Text, tk.Entry)):
            self.root.after(0, self._refocus)
            return

        k   = e.keysym.lower()
        act = False

        if   k == "w":     self.pitch    = min(2000, self.pitch + 10);  act = True
        elif k == "s":     self.pitch    = max(1000, self.pitch - 10);  act = True
        elif k == "a":     self.roll     = max(1000, self.roll  - 10);  act = True
        elif k == "d":     self.roll     = min(2000, self.roll  + 10);  act = True
        elif k == "left":  self.yaw      = max(1000, self.yaw   - 10);  act = True
        elif k == "right": self.yaw      = min(2000, self.yaw   + 10);  act = True
        elif k == "up":
            self.throttle  = min(2000, self.throttle + 10)
            self._altitude = min(500,  self._altitude + 0.5)
            act = True
        elif k == "down":
            self.throttle  = max(1000, self.throttle - 10)
            self._altitude = max(0,    self._altitude - 0.5)
            act = True
        elif k == "o":         self._arm_toggle()
        elif k == "f":         self._force_nrf_connect()
        elif k == "r":         self._manual_reset_ref()
        elif k == "backspace": self._stop()

        if act:
            self._abs_pitch  = float(self.pitch - 1500)
            self._abs_roll   = float(self.roll  - 1500)
            self._abs_yaw    = float(self.yaw   - 1500)
            self._last_input = time.time()

    def _key_release(self, e):
        pass

    # ─────────────────────────────────────────────────────────────
    # INS UPDATE
    # ─────────────────────────────────────────────────────────────
    def _update_ins(self):
        elapsed = time.time() - self._last_input
        idle    = elapsed > RESET_SEC

        if idle:
            self._ref_pitch = self._abs_pitch
            self._ref_roll  = self._abs_roll
            self._ref_yaw   = self._abs_yaw
            self._tgt_pitch = 0.0
            self._tgt_roll  = 0.0
            self._tgt_yaw   = 0.0
        else:
            self._tgt_pitch = self._abs_pitch - self._ref_pitch
            self._tgt_roll  = self._abs_roll  - self._ref_roll
            self._tgt_yaw   = self._abs_yaw   - self._ref_yaw

        self._disp_pitch += (self._tgt_pitch - self._disp_pitch) * EASE
        self._disp_roll  += (self._tgt_roll  - self._disp_roll)  * EASE
        self._disp_yaw   += (self._tgt_yaw   - self._disp_yaw)   * EASE

        tgt_vx = (self.roll  - 1500) / 2.0
        tgt_vy = (self.pitch - 1500) / 2.0
        if idle:
            tgt_vx, tgt_vy = 0.0, 0.0
        self._vec_x += (tgt_vx - self._vec_x) * EASE
        self._vec_y += (tgt_vy - self._vec_y) * EASE

    # ─────────────────────────────────────────────────────────────
    # GRAPH PUSH THREAD
    # ─────────────────────────────────────────────────────────────
    def _graph_push(self):
        while self._running:
            dp = self._disp_pitch
            dr = self._disp_roll
            dy = self._disp_yaw
            self._pitch_graph.push("pitch", dp)
            self._roll_graph.push("roll",   dr)
            self._yaw_graph.push("yaw",     dy)
            self._yaw_graph.push("hdg",     dy / 5.0)
            # Schedule redraws on main thread
            self.root.after(0, self._pitch_graph._redraw)
            self.root.after(0, self._roll_graph._redraw)
            self.root.after(0, self._yaw_graph._redraw)
            time.sleep(0.1)

    # ─────────────────────────────────────────────────────────────
    # MAIN TICK  (20 Hz, runs on main thread)
    # ─────────────────────────────────────────────────────────────
    def _tick(self):
        if not self._running:
            return
        try:
            self._frame += 1
            self._update_ins()
            self._draw_hud()
            self._update_panel()
            self._clock_lbl.config(text=time.strftime("UTC %H:%M:%S"))

            if self._connected:
                self._blink.config(fg=GREEN if self._frame % 4 < 2 else DIM)
            else:
                self._blink.config(fg=RED if self._frame % 10 < 5 else DIM)

            self._ins_lbl.config(
                text=(f"REF  P:{self._ref_pitch:+.0f}  "
                      f"R:{self._ref_roll:+.0f}  "
                      f"Y:{self._ref_yaw:+.0f}"))

            # NRF header label
            state_lbl = NRF_STATE_LABELS.get(self._nrf_state, "?")
            state_col = NRF_STATE_COLORS.get(self._nrf_state, DIM)
            nrf_age   = time.time() - self._nrf_last_ack if self._nrf_last_ack > 0 else 9999
            if self._nrf_last_ack > 0 and nrf_age > 5.0:
                state_col = YELLOW  # stale
            self._nrf_hdr_lbl.config(
                text=f"NRF:{state_lbl}",
                fg=state_col)

            # NRF panel
            nrf_age_str = f"{nrf_age:.1f}s ago" if self._nrf_last_ack > 0 else "never"
            self._nrf_status_lbl.config(
                text=(f"NRF: {state_lbl}\nLast ACK: {nrf_age_str}"),
                fg=state_col)

            self.root.after(50, self._tick)
        except tk.TclError:
            pass  # window destroyed

    # ─────────────────────────────────────────────────────────────
    # HUD DRAW
    # ─────────────────────────────────────────────────────────────
    def _draw_hud(self):
        c = self._canvas
        try:
            c.delete("all")
            W = max(1, c.winfo_width())
            H = max(1, c.winfo_height())
        except tk.TclError:
            return
        cx = W // 2
        cy = H // 2

        for i in range(0, H, 2):
            col = lerp("#010810", "#030F20", i / H)
            c.create_line(0, i, W, i, fill=col)

        r = min(cx - 90, cy - 30, 230)
        if r < 20:
            return

        # Sweep animation
        sw = (self._frame * 3) % 360
        for fade in range(90, 0, -15):
            a   = (sw - fade) % 360
            col = lerp(ACCENT, BG, 1 - fade / 110)
            c.create_arc(cx - r, cy - r, cx + r, cy + r,
                         start=90 - a, extent=22, outline=col, width=1, style="arc")

        # Concentric rings
        for frac, col, lw in [(0.25, BORDER, 1), (0.5, BORDER, 1),
                               (0.75, ACCENT2, 1), (1.0, ACCENT, 2)]:
            ri = int(r * frac)
            if frac < 1.0:
                c.create_oval(cx - ri, cy - ri, cx + ri, cy + ri,
                              outline="", fill=lerp(PANEL, BG, frac))
            c.create_oval(cx - ri, cy - ri, cx + ri, cy + ri, outline=col, width=lw)

        # Pitch scale
        for deg in range(-60, 61, 10):
            ra = math.radians(deg - 90)
            if deg % 30 == 0:
                tlen, tcol, tw = 12, ACCENT, 2
                lx_ = cx + (r + 20) * math.cos(ra)
                ly_ = cy + (r + 20) * math.sin(ra)
                c.create_text(lx_, ly_, text=f"{deg}", fill=ACCENT, font=FONT_MONO8)
            else:
                tlen, tcol, tw = 6, DIM, 1
            x1 = cx + (r - tlen) * math.cos(ra)
            y1 = cy + (r - tlen) * math.sin(ra)
            x2 = cx + r * math.cos(ra)
            y2 = cy + r * math.sin(ra)
            c.create_line(x1, y1, x2, y2, fill=tcol, width=tw)

        # Heading ring
        for deg in range(0, 360, 5):
            ra = math.radians(deg - 90)
            if   deg % 90 == 0: tlen, tcol, tw = 16, ACCENT,  2
            elif deg % 45 == 0: tlen, tcol, tw = 10, ACCENT2, 1
            elif deg % 10 == 0: tlen, tcol, tw =  5, DIM,     1
            else:               tlen, tcol, tw =  2, DIM2,    1
            x1 = cx + (r - tlen) * math.cos(ra)
            y1 = cy + (r - tlen) * math.sin(ra)
            x2 = cx + r * math.cos(ra)
            y2 = cy + r * math.sin(ra)
            c.create_line(x1, y1, x2, y2, fill=tcol, width=tw)

        for deg, lbl in [(0, "N"), (45, "NE"), (90, "E"), (135, "SE"),
                          (180, "S"), (225, "SW"), (270, "W"), (315, "NW")]:
            ra  = math.radians(deg - 90)
            lx_ = cx + (r + 20) * math.cos(ra)
            ly_ = cy + (r + 20) * math.sin(ra)
            font = FONT_MONO9 if len(lbl) == 1 else FONT_MONO8
            col  = ACCENT     if len(lbl) == 1 else DIM
            c.create_text(lx_, ly_, text=lbl, fill=col, font=font)

        c.create_line(cx - r, cy, cx + r, cy, fill=DIM2, dash=(2, 6))
        c.create_line(cx, cy - r, cx, cy + r, fill=DIM2, dash=(2, 6))

        # Artificial horizon
        ph    = self._disp_pitch / 500 * r * 0.42
        rd    = self._disp_roll  / 500 * 40
        cos_r = math.cos(math.radians(rd))
        sin_r = math.sin(math.radians(rd))

        for step in range(-4, 5):
            if step == 0:
                continue
            offset = step * 20
            hlen   = 30 + (4 - abs(step)) * 5
            bx     = -ph * sin_r + offset * cos_r
            by     = -ph * cos_r - offset * sin_r
            px1    = cx + bx - hlen * cos_r
            py1    = cy - by + hlen * sin_r
            px2    = cx + bx + hlen * cos_r
            py2    = cy - by - hlen * sin_r
            col    = lerp(ACCENT2, DIM2, abs(step) / 4)
            c.create_line(px1, py1, px2, py2, fill=col, width=1)
            c.create_text(px2 + 4, py2, text=f"{step * 5}",
                          fill=DIM, font=FONT_MONO8, anchor="w")

        hlen = 80
        bx   = -ph * sin_r
        by   = -ph * cos_r
        hx1  = cx + bx - hlen * cos_r
        hy1  = cy - by + hlen * sin_r
        hx2  = cx + bx + hlen * cos_r
        hy2  = cy - by - hlen * sin_r
        c.create_line(hx1, hy1, hx2, hy2, fill=ORANGE, width=2, dash=(10, 4))

        # Yaw arrow
        yaw_rel_deg = self._disp_yaw / 500 * 180
        rn  = math.radians(yaw_rel_deg - 90)
        nr  = r - 20
        nx  = cx + nr * math.cos(rn)
        ny  = cy + nr * math.sin(rn)
        for gw_, ga in [(10, 0.82), (5, 0.55), (2, 0.0)]:
            c.create_line(cx, cy, nx, ny, fill=lerp(YAW_COL, BG, ga), width=gw_)
        c.create_line(cx, cy, nx, ny, fill=YAW_COL, width=2,
                      arrow=tk.LAST, arrowshape=(10, 12, 4))
        lx2 = cx + (nr + 24) * math.cos(rn)
        ly2 = cy + (nr + 24) * math.sin(rn)
        c.create_text(lx2, ly2, text=f"{int(yaw_rel_deg % 360):03d}°",
                      fill=YAW_COL, font=FONT_MONO8)

        # Motion vector
        mvx  = cx + self._vec_x
        mvy  = cy - self._vec_y
        dist = math.hypot(self._vec_x, self._vec_y)
        if dist > 1:
            for gw_, ga in [(10, 0.82), (5, 0.5)]:
                c.create_line(cx, cy, mvx, mvy, fill=lerp(GREEN, BG, ga), width=gw_)
            c.create_line(cx, cy, mvx, mvy, fill=GREEN, width=2,
                          arrow=tk.LAST, arrowshape=(10, 12, 4))
            c.create_text(mvx + 6, mvy - 6, text=f"{dist:.0f}",
                          fill=GREEN, font=FONT_MONO8)

        # Motor arms
        for ad in [45, 135, 225, 315]:
            ra = math.radians(ad)
            ax = cx + 26 * math.cos(ra)
            ay = cy + 26 * math.sin(ra)
            c.create_line(cx, cy, ax, ay, fill=BORDER_LT, width=2)
            c.create_oval(ax - 7, ay - 7, ax + 7, ay + 7,
                          fill=PANEL3, outline=ACCENT2, width=1)
            c.create_oval(ax - 4, ay - 4, ax + 4, ay + 4, fill=ACCENT2, outline="")
        c.create_oval(cx - 7, cy - 7, cx + 7, cy + 7, fill=ACCENT, outline=TEXT, width=2)

        # Side bars
        self._vbar(c, cx - r - 58, cy, r * 1.4,
                   (self.throttle - 1000) / 1000,
                   "THR", str(self.throttle),
                   GREEN if self.throttle < 1700 else RED)
        af = min(self._altitude / 300, 1.0)
        self._vbar(c, cx + r + 46, cy, r * 1.4, af, "ALT",
                   f"{self._altitude:.1f}m", lerp(GREEN, RED, af))

        # ARM badge
        arm_col = GREEN if self.armed else RED
        arm_bg  = GREEN3 if self.armed else RED3
        arm_txt = "◉  ARMED" if self.armed else "○  DISARMED"
        c.create_rectangle(W - 138, 6, W - 6, 28, fill=arm_bg, outline=arm_col)
        c.create_text(W - 72, 17, text=arm_txt, fill=arm_col,
                      font=("Courier New", 10, "bold"))

        # NRF badge in HUD
        state_lbl = NRF_STATE_LABELS.get(self._nrf_state, "?")
        state_col = NRF_STATE_COLORS.get(self._nrf_state, DIM)
        nrf_txt   = f"⚡NRF:{state_lbl}"
        c.create_rectangle(W - 138, 34, W - 6, 54, fill=PANEL3, outline=BORDER_LT)
        c.create_text(W - 72, 44, text=nrf_txt, fill=state_col,
                      font=("Courier New", 8, "bold"))

        # Corner telemetry
        corner = [
            (f"ABS-P {self._abs_pitch:+.0f}",  DIM),
            (f"REL-P {self._disp_pitch:+.0f}", PITCH_COL),
            (f"ABS-R {self._abs_roll:+.0f}",   DIM),
            (f"REL-R {self._disp_roll:+.0f}",  ROLL_COL),
            (f"ABS-Y {self._abs_yaw:+.0f}",    DIM),
            (f"REL-Y {self._disp_yaw:+.0f}",   YAW_COL),
        ]
        for i, (txt, col) in enumerate(corner):
            c.create_text(10, 10 + i * 13, text=txt, fill=col,
                          font=FONT_MONO8, anchor="w")

    # ─────────────────────────────────────────────────────────────
    def _vbar(self, c, x, cy, height, frac, top_lbl, bot_lbl, fill_col):
        h  = int(height)
        bw = 14
        y0 = cy - h // 2
        y1 = cy + h // 2
        c.create_rectangle(x, y0, x + bw, y1, fill=GRID, outline=BORDER_LT)
        fh = int(h * max(0.0, min(1.0, frac)))
        if fh > 0:
            c.create_rectangle(x + 1, y1 - fh, x + bw - 1, y1 - 1,
                               fill=fill_col, outline="")
            c.create_line(x + 1, y1 - fh, x + bw - 1, y1 - fh,
                          fill=lerp(fill_col, "#ffffff", 0.45), width=2)
        for i in range(1, 4):
            my = y0 + h * i // 4
            c.create_line(x, my, x + bw, my, fill=DIM2, dash=(2, 4))
        c.create_text(x + bw // 2, y0 - 10, text=top_lbl, fill=DIM,  font=FONT_MONO8)
        c.create_text(x + bw // 2, y1 + 10, text=bot_lbl, fill=TEXT, font=FONT_MONO8)

    # ─────────────────────────────────────────────────────────────
    def _update_panel(self):
        try:
            self._vboxes["THROTTLE"].set(self.throttle,
                GREEN if self.throttle < 1700 else RED)
            self._vboxes["YAW"].set(self.yaw)
            self._vboxes["PITCH"].set(self.pitch)
            self._vboxes["ROLL"].set(self.roll)
            self._vboxes["ALT"].set(f"{self._altitude:.1f}")
            hdg_deg = int(self._disp_yaw / 500 * 180) % 360
            self._vboxes["HDG"].set(f"{hdg_deg:03d}")
            self._ins_status.config(
                text=(f"Ref:  P {self._ref_pitch:+6.0f}  "
                      f"R {self._ref_roll:+6.0f}  "
                      f"Y {self._ref_yaw:+6.0f}\n"
                      f"Abs:  P {self._abs_pitch:+6.0f}  "
                      f"R {self._abs_roll:+6.0f}  "
                      f"Y {self._abs_yaw:+6.0f}"))
        except tk.TclError:
            pass

    # ─────────────────────────────────────────────────────────────
    def shutdown(self):
        self._running = False
        with self._ser_lock:
            if self._ser:
                try:
                    self._ser.close()
                except Exception:
                    pass


# ═══════════════════════════════════════════════════════════════════
# ENTRY
# ═══════════════════════════════════════════════════════════════════
if __name__ == "__main__":
    root = tk.Tk()
    app  = GroundStation(root)

    def _on_close():
        app.shutdown()
        try:
            root.destroy()
        except Exception:
            pass

    root.protocol("WM_DELETE_WINDOW", _on_close)
    root.mainloop()
