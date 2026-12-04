"""Diffy pick control panel. Run with  python gui.py"""

import json
import math
import os
import queue
import subprocess
import sys
import threading
import time
import tkinter as tk
import types
from pathlib import Path
from tkinter import messagebox, ttk
from tkinter.scrolledtext import ScrolledText

import serial.tools.list_ports

import guitar
import pickzero
from guitar import Demos, Guitar, MidiIn, merged
from link import Recorder, RobotError

BG, PANEL, FIELD, LINE = "#0b0b0f", "#15141c", "#211e2c", "#2c2938"
FG, MUTED, PURPLE, PURPLE_HI = "#e6e3f0", "#8a86a0", "#7c4dff", "#b39dff"
GREEN, RED, ORANGE, GRAY, UNKNOWN = "#34d399", "#ef4444", "#f59e0b", "#5f5b70", "#5f5b70"
RAIL, GHOST, PICK, TRAIL, BAND, STRING = "#3a3747", "#34d399", PURPLE_HI, "#4a2f9a", "#16151d", "#c9a24a"
ARM_MM, STOP_DEG = 45, 45  # drawing only

LOG_DIR = Path(__file__).parent / "logs"
PICK_ZERO = "Zero is the pick pointing straight down, halfway between its hard stops."
TIPS = {
    "status": "Work down this tab in order.",
    "uart": "Reads the encoders for the dashed outline. Untick if unplugged.",
    "drivers": "Free drive turns the motors off so everything moves by hand.",
    "pick": PICK_ZERO + " Set it by eye and press Set pick zero here, or press Find hard stops. That swings the "
            "pick slowly into both stops and zeros halfway, so park the carriage where the pick swings clear of the "
            "strings and the frame first. It then teaches the encoders, and from then on every Hold reads the pick "
            "angle from them, even after a power cycle. Teach encoders does the same after a zero by eye. "
            "Both need a passing UART test and the newer firmware.",
    "carriage": "Unlock, jog to the end of travel, then Set far end here.",
    "jog": "Left and right jog the carriage. Up and down raise and lower the tip, with the carriage keeping it "
           "over the same spot. Shift for bigger steps. Tip height needs the pick zeroed.",
    "strings": "Go to rests the tip right on top of the string, which shows how far off it is. Tilt the pick until "
               "the tip rests on top of a string, then Set here. That records where the "
               "string is and how high its top sits. With the pick straight down, Set here records only where it "
               "is. Set height records only the height. If they all drift from home together, Shift all moves "
               "every string by the same amount. To here moves them all so the chosen string is under the tip.",
    "angles": "Heights are measured from each string's top, so every string gets the same pluck even if they sit "
              "at different heights. The diagram shows a middle string and how long one pluck takes.",
    "radius": "Type it in, or measure. Put the tip over a string with the pick straight down and press Mark straight. "
              "Tilt the pick 20 degrees or more, jog the carriage until the tip is over the same string, "
              "then press Mark tilted.",
    "demos": "Needs homing and pick zero first.",
    "songs": "Songs are .txt tabs or .mid files in the songs folder. A tab's Bar lines list plucks like 4(D) and strums "
             "like Strum 4-3-2 (2 beats). Slow Strum drags slowly, and a header like [Chorus - x2] repeats its bars. "
             "A MIDI file's notes go to the string tuned closest to each one, so set Tuning to how the guitar is strung, "
             "low string first. A chord strums from its lowest string to its highest. Chords roll plucks just a "
             "chord's own strings one after another instead, so the strings between them stay quiet. The log says "
             "how many notes landed on their own string.",
    "midi": "Create a port in loopMIDI and send an Ableton track to it.",
}
FIELD_TIPS = {
    "Clear": "How far the tip stays above the highest string top while travelling, and at the start and end "
             "of every pluck. Just enough that nothing touches when the pick passes over the strings.",
    "Dig": "How far the tip goes below each string's top at the bottom of a pluck. More digs in harder and "
           "plays louder. Less if the tip catches.",
    "Strum dig": "How far the tip goes below the string tops while dragging across all six for a strum.",
    "Path": "How the tip gets to each string and under it. low keeps the tip down in the gaps and lifts it only to "
            "pass over a string it should not play, so a repeated note or the next string the same way is a quick "
            "slide. It is the fastest by far. u lifts after every pluck and dips under the string in one curve. "
            "square goes straight down beside the string, across, and straight up.",
    "Lean": "Which way the pick tilts during a pluck. lead points the tip the way it is sweeping and flips the tilt "
            "in the gap next to the string when the direction changes. hop never flips. It always sweeps the way "
            "the tip leans and travels over the string to its far side when it has to, which is faster. trail "
            "points the tip back. fixed never flips and sweeps whichever way is nearer.",
    "Width": "How far the tip travels side to side during a pluck, as a fraction of the gap between strings.",
    "Pulley center difference": "Distance from the pulley center, where the pick pivots, to the pick tip.",
}


class Tooltip:
    def __init__(self, widget, text):
        self.widget, self.text, self.tip = widget, text, None
        widget.bind("<Enter>", self.show, add="+")
        widget.bind("<Leave>", self.hide, add="+")

    def show(self, _=None):
        if self.tip:
            return
        x, y = self.widget.winfo_rootx(), self.widget.winfo_rooty() + self.widget.winfo_height() + 4
        self.tip = tk.Toplevel(self.widget)
        self.tip.wm_overrideredirect(True)
        self.tip.wm_geometry(f"+{x}+{y}")
        tk.Label(self.tip, text=self.text, justify="left", wraplength=380, background=PANEL, foreground=FG,
                 relief="solid", borderwidth=1, padx=8, pady=6).pack()

    def hide(self, _=None):
        if self.tip:
            self.tip.destroy()
            self.tip = None


class EncoderView:
    """Where the encoders say the mechanism is. Takes a reference while holding still, and learns each
    encoder's direction from a small commanded move. In free drive it follows the mechanism by hand."""

    def __init__(self):
        self.sign, self.ref = [None, None], None

    def reset(self):
        self.ref = None

    def learned(self):
        return None not in self.sign

    def steps(self, steps, enc, enabled, still):
        if steps is None or enc is None:
            return None
        if self.ref is None:
            if enabled and still:
                self.ref = (steps, enc)
            return None
        s0, e0 = self.ref
        out = []
        for m in (0, 1):
            ds = steps[m] - s0[m]
            de = (enc[m] - e0[m]) * 1600 / 65536  # 65536 encoder counts per turn
            if self.sign[m] is None and enabled and abs(ds) > 8 and abs(de) > 4:
                self.sign[m] = 1 if ds * de > 0 else -1
            if self.sign[m] is None:
                return None
            out.append(s0[m] + self.sign[m] * de)
        return out


def fk(steps, signs):
    """Motor steps to the mechanism's (x, phi), same maths as the firmware."""
    sa, sb, sp = signs
    a = sa * steps[0] * 90 / 1600
    b = sb * steps[1] * 90 / 1600
    return 0.5 * (a + b), sp * 0.5 * (b - a) / 0.25


class App:
    def __init__(self, root):
        self.root = root
        root.title("Diffy pick")
        root.geometry("1220x820")
        self.cfg, self.cal = guitar.load()
        self.link = None
        self.log_q = queue.Queue()
        self.task, self.task_name = None, ""
        self.cancel = threading.Event()
        self.enc = EncoderView()
        self.uart_tested = False
        self.scan_found = {}
        self.unlocked = False
        self.dirty = False
        self.trail = []
        self.prev = {"h": False, "z": False, "pose": None, "still": 0}
        self.jog_target, self.jog_time = None, 0.0
        self.jog_side = -1  # which way the pick leans when a height jog lifts it from straight down
        self.midi = None
        self._build()
        self.refresh_ports()
        root.protocol("WM_DELETE_WINDOW", self.on_close)
        root.after(50, self.tick)

    # ------------------------------------------------------------ layout
    def _frame(self, parent, title, tip):
        head = ttk.Label(parent, text=f"{title}  ⓘ", cursor="question_arrow")
        Tooltip(head, TIPS[tip])
        f = ttk.LabelFrame(parent, labelwidget=head, padding=6)
        f.pack(fill="x", pady=(8, 0))
        return f

    def _label(self, parent, text):
        lab = ttk.Label(parent, text=text + " ⓘ", cursor="question_arrow")
        lab.pack(side="left")
        Tooltip(lab, FIELD_TIPS[text])
        return lab

    def _row(self, parent):
        r = ttk.Frame(parent)
        r.pack(fill="x", pady=2)
        return r

    def _buttons(self, parent, items):
        r = self._row(parent)
        out = []
        for text, cmd in items:
            b = ttk.Button(r, text=text, command=cmd)
            b.pack(side="left", padx=(0, 4))
            out.append(b)
        return out

    def _build(self):
        top = ttk.Frame(self.root, padding=6)
        top.pack(fill="x")
        ttk.Label(top, text="Port").pack(side="left")
        self.port_var = tk.StringVar(value=merged(self.cfg, self.cal, "port") or "")
        self.port_box = ttk.Combobox(top, textvariable=self.port_var, width=30)
        self.port_box.pack(side="left", padx=4)
        ttk.Button(top, text="Refresh", command=self.refresh_ports).pack(side="left")
        self.conn_btn = ttk.Button(top, text="Connect", command=self.toggle_connect)
        self.conn_btn.pack(side="left", padx=6)
        self.conn_var = tk.StringVar(value="Not connected")
        ttk.Label(top, textvariable=self.conn_var).pack(side="left", padx=6)
        tk.Button(top, text="E-STOP", command=self.estop, bg=RED, fg="white", activebackground="#b91c1c", relief="flat",
                  font=("TkDefaultFont", 10, "bold"), padx=10).pack(side="right")
        ttk.Button(top, text="Stop", command=self.stop).pack(side="right", padx=6)
        self.save_btn = ttk.Button(top, text="Save calibration", command=self.save)
        self.save_btn.pack(side="right", padx=12)
        ttk.Button(top, text="Logs", command=self.open_logs).pack(side="right")
        ttk.Button(top, text="Mark", command=self.mark).pack(side="right", padx=4)
        self.record_var = tk.BooleanVar(value=False)
        ttk.Checkbutton(top, text="Record", variable=self.record_var, command=self.record_toggled).pack(side="right")

        body = ttk.Frame(self.root, padding=(6, 0, 6, 6))
        body.pack(fill="both", expand=True)
        left = ttk.Frame(body)
        left.pack(side="left", fill="both", expand=True)
        self.canvas = tk.Canvas(left, width=720, height=360, bg=BG, highlightthickness=1,
                                highlightbackground=LINE)
        self.canvas.pack(fill="both", expand=True)
        self.read_var = tk.StringVar()
        ttk.Label(left, textvariable=self.read_var, font=("TkFixedFont", 10)).pack(anchor="w", pady=(4, 2))
        self.log = ScrolledText(left, height=10, font=("TkFixedFont", 9), state="disabled", bg=PANEL, fg=FG,
                                relief="flat", highlightthickness=1, highlightbackground=LINE)
        self.log.vbar.config(bg=PANEL, troughcolor=BG, activebackground=PURPLE, relief="flat")
        self.log.pack(fill="x")

        nb = ttk.Notebook(body, width=440)
        nb.pack(side="right", fill="y", padx=(8, 0))
        self._build_setup(nb)
        self._build_jog(nb)
        self._build_play(nb)

        keys = {"<Left>": (-1, 0), "<Right>": (1, 0), "<Shift-Left>": (-10, 0), "<Shift-Right>": (10, 0)}
        for key, (dx, dphi) in keys.items():
            self.root.bind(key, lambda e, dx=dx, dphi=dphi: self.key_jog(e, dx, dphi))
        for key, dy in (("<Up>", 0.1), ("<Down>", -0.1), ("<Shift-Up>", 0.5), ("<Shift-Down>", -0.5)):
            self.root.bind(key, lambda e, dy=dy: self.key_jog(e, 0, 0, dy))

    def _scroll_tab(self, nb, text):
        """A notebook tab that scrolls when its contents are taller than the window."""
        outer = ttk.Frame(nb)
        nb.add(outer, text=text)
        cv = tk.Canvas(outer, bg=BG, highlightthickness=0, yscrollincrement=20)
        sb = ttk.Scrollbar(outer, orient="vertical", command=cv.yview)
        cv.configure(yscrollcommand=sb.set)
        sb.pack(side="right", fill="y")
        cv.pack(side="left", fill="both", expand=True)
        f = ttk.Frame(cv, padding=8)
        win = cv.create_window(0, 0, window=f, anchor="nw")
        f.bind("<Configure>", lambda e: cv.configure(scrollregion=cv.bbox("all")))
        cv.bind("<Configure>", lambda e: cv.itemconfigure(win, width=e.width))

        def wheel(e):
            try:
                w = self.root.winfo_containing(e.x_root, e.y_root)
            except (KeyError, tk.TclError):
                return
            while w is not None and w is not cv:
                w = w.master
            if w is None or f.winfo_reqheight() <= cv.winfo_height():
                return
            cv.yview_scroll(-3 if (e.num == 4 or e.delta > 0) else 3, "units")
        for ev in ("<MouseWheel>", "<Button-4>", "<Button-5>"):
            self.root.bind_all(ev, wheel, add="+")
        return f

    def _build_setup(self, nb):
        f = self._scroll_tab(nb, "Setup")
        ck = self._frame(f, "Status", "status")
        ck.pack_configure(pady=0)
        self.check = {}
        items = (("uart", "UART"), ("hold", "Drivers"), ("pick", "Pick zero"),
                 ("home", "Carriage home"), ("far", "Far end"), ("strings", "Strings"))
        for i, (key, label) in enumerate(items):
            r, col = i % 3, (i // 3) * 3
            dot = tk.Label(ck, text="●", fg=GRAY, bg=BG, font=("TkDefaultFont", 12))
            dot.grid(row=r, column=col, sticky="w")
            ttk.Label(ck, text=label).grid(row=r, column=col + 1, sticky="w")
            val = ttk.Label(ck, text="", foreground=MUTED, width=11)
            val.grid(row=r, column=col + 2, sticky="w", padx=(6, 6))
            self.check[key] = (dot, val)

        u = self._frame(f, "1. UART", "uart")
        self.use_uart = tk.BooleanVar(value=bool(merged(self.cfg, self.cal, "uart").get("use", True)))
        ttk.Checkbutton(self._row(u), text="Use UART", variable=self.use_uart,
                        command=self.uart_toggled).pack(side="left")
        self.uart_btns = self._buttons(u, (("Test UART", self.do_uart_test), ("Scan A", lambda: self.do_scan("A")),
                                           ("Scan B", lambda: self.do_scan("B")), ("Use scan", self.use_scan)))
        self.uart_var = tk.StringVar()
        ttk.Label(u, textvariable=self.uart_var, wraplength=390, justify="left").pack(anchor="w", pady=(4, 0))

        d = self._frame(f, "2. Drivers", "drivers")
        self._buttons(d, (("Free drive", lambda: self.set_free(True)), ("Hold", lambda: self.set_free(False))))

        p = self._frame(f, "3. Pick zero", "pick")
        self._buttons(p, (("Set pick zero here", self.do_pick_zero), ("Flip direction", self.do_flip)))
        self._buttons(p, (("Find hard stops", self.do_find_stops), ("Teach encoders", self.do_teach_enc),
                          ("Pick from encoders", self.do_enc_pick)))

        c = self._frame(f, "4. Carriage", "carriage")
        self._buttons(c, (("Home on switch", self.do_home), ("Unlock far end", self.do_unlock),
                          ("Set far end here", self.do_far)))
        self.uart_toggled(initial=True)

    def _build_jog(self, nb):
        f = ttk.Frame(nb, padding=8)
        nb.add(f, text="Jog")
        c = self._frame(f, "Carriage, mm", "jog")
        r = self._row(c)
        for d in (-10, -1, -0.1, 0.1, 1, 10):
            ttk.Button(r, text=f"{d:+g}", width=5, command=lambda d=d: self.jog(d, 0)).pack(side="left", padx=1)
        h = self._frame(f, "Tip height, mm", "jog")
        r = self._row(h)
        for d in (-1, -0.5, -0.1, 0.1, 0.5, 1):
            ttk.Button(r, text=f"{d:+g}", width=5, command=lambda d=d: self.jog_y(d)).pack(side="left", padx=1)
        p = self._frame(f, "Pick, degrees", "jog")
        r = self._row(p)
        for d in (-5, -1, -0.2, 0.2, 1, 5):
            ttk.Button(r, text=f"{d:+g}", width=5, command=lambda d=d: self.jog(0, d)).pack(side="left", padx=1)
        g = self._frame(f, "Go to", "jog")
        r = self._row(g)
        ttk.Label(r, text="x").pack(side="left")
        self.go_x = ttk.Entry(r, width=8)
        self.go_x.pack(side="left", padx=(2, 8))
        ttk.Label(r, text="pick").pack(side="left")
        self.go_phi = ttk.Entry(r, width=8)
        self.go_phi.pack(side="left", padx=(2, 8))
        ttk.Button(r, text="Go", command=self.go_to).pack(side="left")
        s = self._frame(f, "Speed", "jog")
        self.speed_var = tk.DoubleVar(value=0.5)
        tk.Scale(s, variable=self.speed_var, from_=0.05, to=1.0, resolution=0.05, orient="horizontal",
                 command=lambda v: self.set_speed(), bg=BG, fg=FG, troughcolor=PANEL, activebackground=PURPLE_HI,
                 highlightthickness=0, sliderrelief="flat").pack(fill="x")

    def _build_play(self, nb):
        f = self._scroll_tab(nb, "Play")
        s = self._frame(f, "Strings", "strings")
        r = self._row(s)
        ttk.Label(r, text="String").pack(side="left")
        self.string_var = tk.StringVar(value="6")
        ttk.Combobox(r, textvariable=self.string_var, values=[str(n) for n in range(6, 0, -1)], width=3,
                     state="readonly").pack(side="left", padx=4)
        for text, cmd in (("Go to", self.go_string), ("Pluck", self.pluck_string)):
            ttk.Button(r, text=text, command=cmd).pack(side="left", padx=(0, 4))
        r = self._row(s)
        for text, cmd in (("Set here", self.set_string), ("Set height", lambda: self.set_string(height_only=True))):
            ttk.Button(r, text=text, command=cmd).pack(side="left", padx=(0, 4))
        r = self._row(s)
        ttk.Label(r, text="Shift all").pack(side="left")
        for text, dx in (("-1", -1.0), ("-0.25", -0.25), ("+0.25", 0.25), ("+1", 1.0)):
            ttk.Button(r, text=text, width=5, command=lambda d=dx: self.shift_strings(d)).pack(side="left", padx=(4, 0))
        ttk.Button(r, text="To here", command=self.shift_to_here).pack(side="left", padx=(8, 0))
        self.strings_var = tk.StringVar()
        ttk.Label(s, textvariable=self.strings_var, font=("TkFixedFont", 9), justify="left").pack(anchor="w", pady=4)

        a = self._frame(f, "Pluck and strum", "angles")
        g = guitar.gestures(self.cfg, self.cal)
        self.clear_var = tk.DoubleVar(value=float(g.get("clear_mm", 1.2)))
        self.dig_var = tk.DoubleVar(value=float(g.get("dig_mm", 1.3)))
        self.strum_dig_var = tk.DoubleVar(value=float(g.get("strum_dig_mm", 1.0)))
        self.width_var = tk.DoubleVar(value=float(g.get("pluck_width", 0.6)))
        self.radius_var = tk.DoubleVar(value=float(g.get("tip_radius", 51.6)))
        r = self._row(a)
        for label, var, lo, hi, inc in (("Clear", self.clear_var, 0.2, 10, 0.1), ("Dig", self.dig_var, 0, 5, 0.1)):
            self._label(r, label)
            sb = ttk.Spinbox(r, textvariable=var, from_=lo, to=hi, increment=inc, width=5, command=self.angles_changed)
            sb.pack(side="left", padx=(4, 10))
            sb.bind("<Return>", lambda e: self.angles_changed())
            sb.bind("<FocusOut>", lambda e: self.angles_changed())
        r = self._row(a)
        self._label(r, "Path")
        self.shape_var = tk.StringVar(value=str(g.get("pluck_shape", "u")))
        cb = ttk.Combobox(r, textvariable=self.shape_var, values=["low", "u", "square"], width=7, state="readonly")
        cb.pack(side="left", padx=(4, 10))
        cb.bind("<<ComboboxSelected>>", lambda e: self.angles_changed())
        self._label(r, "Lean")
        self.lean_var = tk.StringVar(value=str(g.get("pluck_lean", "lead")))
        cb = ttk.Combobox(r, textvariable=self.lean_var, values=["lead", "hop", "trail", "fixed"], width=6, state="readonly")
        cb.pack(side="left", padx=(4, 10))
        cb.bind("<<ComboboxSelected>>", lambda e: self.angles_changed())
        r = self._row(a)
        for label, var, lo, hi, inc in (("Width", self.width_var, 0.2, 1.0, 0.05),
                                        ("Strum dig", self.strum_dig_var, 0, 5, 0.1)):
            self._label(r, label)
            sb = ttk.Spinbox(r, textvariable=var, from_=lo, to=hi, increment=inc, width=5, command=self.angles_changed)
            sb.pack(side="left", padx=(4, 10))
            sb.bind("<Return>", lambda e: self.angles_changed())
            sb.bind("<FocusOut>", lambda e: self.angles_changed())

        self.diagram = tk.Canvas(a, width=410, height=200, bg=BG, highlightthickness=0)
        self.diagram.pack(anchor="w", pady=(6, 0))

        p = self._frame(f, "Pulley center difference", "radius")
        r = self._row(p)
        sb = ttk.Spinbox(r, textvariable=self.radius_var, from_=5, to=120, increment=0.5, width=6,
                         command=self.angles_changed)
        sb.pack(side="left")
        sb.bind("<Return>", lambda e: self.angles_changed())
        sb.bind("<FocusOut>", lambda e: self.angles_changed())
        ttk.Label(r, text="mm").pack(side="left", padx=(2, 10))
        self.rad_marks = {}
        for text, key in (("Mark straight", "a"), ("Mark tilted", "b")):
            ttk.Button(r, text=text, command=lambda k=key: self.radius_mark(k)).pack(side="left", padx=2)
        self.rad_var = tk.StringVar(value="")
        ttk.Label(p, textvariable=self.rad_var).pack(anchor="w", pady=(4, 0))

        d = self._frame(f, "Demos", "demos")
        names = Demos.NAMES
        for i in range(0, len(names), 3):
            r = self._row(d)
            for n in names[i:i + 3]:
                ttk.Button(r, text=n.capitalize(), width=12, command=lambda n=n: self.run_demo(n)).pack(side="left", padx=1)

        so = self._frame(f, "Songs", "songs")
        r = self._row(so)
        self.song_var = tk.StringVar(value=next((p.name for p in guitar.song_files()), ""))
        self.song_box = ttk.Combobox(r, textvariable=self.song_var, values=[p.name for p in guitar.song_files()],
                                     width=20, state="readonly", postcommand=self.refresh_songs)
        self.song_box.pack(side="left")
        self.song_box.bind("<<ComboboxSelected>>", lambda e: self.song_selected())
        ttk.Label(r, text="BPM").pack(side="left", padx=(8, 0))
        self.bpm_var = tk.DoubleVar(value=90)
        ttk.Spinbox(r, textvariable=self.bpm_var, from_=20, to=240, increment=5, width=5).pack(side="left", padx=4)
        ttk.Button(r, text="Play", command=self.play_song).pack(side="left", padx=(4, 0))
        r = self._row(so)
        ttk.Label(r, text="Tuning").pack(side="left")
        self.tuning_var = tk.StringVar(value=str(merged(self.cfg, self.cal, "tuning") or guitar.STANDARD))
        e = ttk.Entry(r, textvariable=self.tuning_var, width=22)
        e.pack(side="left", padx=4)
        e.bind("<Return>", lambda ev: self.tuning_changed())
        e.bind("<FocusOut>", lambda ev: self.tuning_changed())
        ttk.Button(r, text="Standard", command=lambda: (self.tuning_var.set(guitar.STANDARD),
                                                        self.tuning_changed())).pack(side="left")
        r = self._row(so)
        ttk.Label(r, text="Chords").pack(side="left")
        self.chords_var = tk.StringVar(value=str(self.cal.get("song_chords", "strum")))
        cb = ttk.Combobox(r, textvariable=self.chords_var, values=["strum", "roll"], width=7, state="readonly")
        cb.pack(side="left", padx=4)
        cb.bind("<<ComboboxSelected>>", lambda e: (self.cal.__setitem__("song_chords", self.chords_var.get()),
                                                   self.mark_dirty()))
        self.song_selected()

        m = self._frame(f, "MIDI from Ableton", "midi")
        r = self._row(m)
        self.midi_var = tk.StringVar()
        self.midi_box = ttk.Combobox(r, textvariable=self.midi_var, width=28)
        self.midi_box.pack(side="left")
        ttk.Button(r, text="Refresh", command=self.refresh_midi).pack(side="left", padx=4)
        self.listen_var = tk.BooleanVar(value=False)
        ttk.Checkbutton(self._row(m), text="Listen", variable=self.listen_var,
                        command=self.midi_toggled).pack(side="left")
        self.midi_status = tk.StringVar(value="Off")
        ttk.Label(m, textvariable=self.midi_status).pack(anchor="w", pady=(4, 0))
        self.update_strings_label()
        self.refresh_midi()
        self.draw_diagram()

    # ------------------------------------------------------------ recording
    def _new_recorder(self):
        meta = {"cfg": self.cfg, "cal": self.cal, "uart": self.use_uart.get(), "speed": self.speed_var.get(),
                "port": self.port_var.get()}
        rec = Recorder(LOG_DIR, json.loads(json.dumps(meta, default=str)))
        self.marks, self.last_cal = 0, None
        self.log_q.put(f"recording to {rec.path.name}")
        return rec

    def note(self, ev, **kv):
        if self.link and self.link.recorder:
            self.link.note(ev=ev, **kv)
        elif getattr(self, "pending_rec", None):
            self.pending_rec.rec("note", ev=ev, **kv)

    def record_toggled(self):
        lk = self.link
        if not lk:
            return
        if self.record_var.get() and not lk.recorder:
            lk.recorder = self._new_recorder()
        elif not self.record_var.get() and lk.recorder:
            r, lk.recorder = lk.recorder, None
            r.close()
            self.log_line(f"saved {r.path.name}")

    def mark(self):
        if self.link and self.link.recorder:
            self.marks = getattr(self, "marks", 0) + 1
            self.link.note(ev="mark", n=self.marks)
            self.log_line(f"mark {self.marks}")

    def open_logs(self):
        LOG_DIR.mkdir(exist_ok=True)
        if sys.platform == "win32":
            os.startfile(LOG_DIR)
        else:
            subprocess.Popen(["open" if sys.platform == "darwin" else "xdg-open", str(LOG_DIR)])

    # ------------------------------------------------------------ plumbing
    def log_line(self, text):
        self.log_q.put(text)
        self.note("log", m=text)

    def _on_line(self, line):
        if not line.startswith(("POSE", "OK", "DONE")):
            self.log_q.put(line)

    def error(self, msg):
        self.root.after(0, lambda: messagebox.showerror("Diffy pick", msg))

    def need_link(self):
        if not self.link:
            messagebox.showinfo("Diffy pick", "Connect first.")
        return bool(self.link)

    def need_hold(self):
        if not self.need_link():
            return False
        if not self.link.enabled:
            messagebox.showinfo("Diffy pick", "Press Hold first.")
            return False
        return True

    def busy(self):
        return bool(self.task and self.task.is_alive())

    def run_bg(self, name, fn, then=None, retry=False):
        if self.busy():
            if retry:
                self.root.after(100, lambda: self.run_bg(name, fn, then, retry))
            else:
                self.log_line(f"busy with {self.task_name}, ignoring {name}")
            return
        self.cancel.clear()
        self.task_name = name
        self.note("task", name=name, state="start")

        def work():
            try:
                fn()
                self.note("task", name=name, state="done")
                if then:
                    self.root.after(0, then)
            except RobotError as e:
                self.note("task", name=name, state="failed", error=str(e))
                self.log_line(f"{name}: {e}")
                if "stopped" not in str(e):
                    self.error(f"{name} failed. {e}")
            except Exception as e:  # keep the GUI alive
                self.note("task", name=name, state="failed", error=repr(e))
                self.log_line(f"{name}: {e}")
                self.error(f"{name} failed. {e}")

        self.task = threading.Thread(target=work, daemon=True)
        self.task.start()

    def mark_dirty(self):
        self.dirty = True
        snap = json.dumps(self.cal, sort_keys=True, default=str)
        if snap != getattr(self, "last_cal", None):  # every calibration change, as a full snapshot
            self.last_cal = snap
            self.note("cal", cal=json.loads(snap))

    # ------------------------------------------------------------ connection
    def refresh_ports(self):
        ports = [p.device for p in serial.tools.list_ports.comports()]
        self.port_box["values"] = ports
        if ports and not self.port_var.get():
            self.port_var.set(ports[0])

    def toggle_connect(self):
        if self.link:
            if self.link.recorder:
                self.link.recorder.close()
            self.link.close()
            self.link = None
            self.conn_var.set("Not connected")
            self.conn_btn.config(text="Connect")
            return
        port = self.port_var.get().strip()
        if not port:
            messagebox.showinfo("Diffy pick", "Pick a serial port first.")
            return
        self.conn_var.set(f"Connecting to {port}...")

        self.pending_rec = self._new_recorder() if self.record_var.get() else None  # catches the connect itself

        def connect():
            try:
                link = guitar.connect(port, self.cfg, self.cal, self.pending_rec)
            except Exception:
                if self.pending_rec:
                    self.pending_rec.close()
                    self.pending_rec = None
                self.root.after(0, lambda: self.conn_var.set("Not connected"))
                raise
            self.pending_rec = None
            link.listeners.append(self._on_line)
            link.cmd("SPEED", self.speed_var.get())
            if not self.use_uart.get():
                link.cmd("UARTOFF")
            self.link = link
            self.enc = EncoderView()
            self.uart_tested = False
            self.root.after(0, self.record_toggled)

        def done():
            self.cal["port"] = port
            self.conn_var.set(f"Connected to {port}")
            self.conn_btn.config(text="Disconnect")
            self.log_line("connected")

        self.run_bg("connect", connect, done)

    def on_close(self):
        if self.midi:
            self.midi.alive = False
            self.midi.close()
        if self.link:
            if self.link.recorder:
                self.link.recorder.close()
            self.link.close()
        self.root.destroy()

    # ------------------------------------------------------------ setup actions
    def stop(self):
        self.cancel.set()
        if self.link:
            try:
                self.link.stop()
            except RobotError as e:
                self.log_line(f"stop: {e}")

    def estop(self):
        self.cancel.set()
        if self.link:
            try:
                self.link.estop()
            except RobotError:
                pass
            self.log_line("E-STOP")

    def uart_toggled(self, initial=False):
        on = self.use_uart.get()
        if not initial:
            self.cal.setdefault("uart", {})["use"] = on
            self.mark_dirty()
            self.uart_tested = False
            self.enc = EncoderView()
            if self.link and not on:
                self.link.cmd("UARTOFF")
                self.link.uart_ok = False
        self.uart_var.set("Not tested" if on else "Off")

    def do_uart_test(self):
        if not self.need_link():
            return

        def work():
            ok, lines = self.link.uart_test()
            self.uart_tested = True
            hints = []
            for ln in lines:
                kv = dict(p.split("=") for p in ln.split()[2:] if "=" in p)
                m = ln.split()[1]
                good, none, bad = int(kv["ok"].split("/")[0]), int(kv["none"]), int(kv["bad"])
                if good == 0 and bad == 0:
                    hints.append(f"{m} no reply. Try Scan.")
                elif good == 0:
                    hints.append(f"{m} garbled {kv.get('raw', '')}")
                elif good < 10:
                    hints.append(f"{m} dropped {none + bad} of 10")
                if kv.get("en") == "2" and self.link.enabled:
                    hints.append(f"{m} reports disabled. Check its En setting.")
            text = "\n".join(["PASS" if ok else "FAIL"] + [" ".join(ln.split()[1:3]) for ln in lines] + hints)
            self.root.after(0, lambda: self.uart_var.set(text))
            if ok and self.link.enabled:
                self.root.after(0, self.after_hold)

        self.run_bg("UART test", work)

    def do_scan(self, motor):
        if not self.need_link():
            return

        def work():
            found = self.link.uart_scan(motor)
            if len(found) == 1:
                self.scan_found[motor] = found[0]
            msg = "\n".join(f"{k} {b} baud, {a}" for k, (b, a) in sorted(self.scan_found.items()))
            if not found:
                msg = f"{motor} not found. Power-cycle it and scan again."
            elif len(found) > 1:
                msg = f"{motor} found at {found}"
            self.root.after(0, lambda: self.uart_var.set(msg))

        self.run_bg(f"scan {motor}", work)

    def use_scan(self):
        if not self.scan_found or not self.need_link():
            return
        u = self.cal.setdefault("uart", {})
        for motor, (baud, addr) in self.scan_found.items():
            u[f"baud_{motor.lower()}"], u[f"addr_{motor.lower()}"] = baud, addr
        full = merged(self.cfg, self.cal, "uart")
        self.link.cmd("UARTCFG", full["baud_a"], full["addr_a"], full["baud_b"], full["addr_b"])
        self.scan_found = {}
        self.mark_dirty()
        self.do_uart_test()

    def set_free(self, free):
        if not self.need_link():
            return
        try:
            self.link.enable(not free)
        except RobotError as e:
            return self.error(str(e))
        self.log_line("free drive" if free else "holding")
        if not free:
            self.after_hold()

    def after_hold(self):
        """Take the pick angle from the encoders if they were taught. Then nudge the carriage 1 mm and back
        so the encoder outline learns each encoder's direction."""
        lk = self.link
        if not lk or not lk.enabled or not lk.uart_ok:
            return
        auto = bool(self.cal.get("enc_ref")) and not lk.zeroed
        if not auto and self.enc.learned():
            return

        def work():
            if auto:
                try:
                    phi = pickzero.zero_from_encoders(lk, self.cal)
                    self.enc.reset()
                    self.log_line(f"pick angle from the encoders, {phi:+.2f} deg")
                except RobotError as e:
                    self.log_line(f"pick from encoders failed. {e}")
            if self.enc.learned():
                return
            t0 = time.time()
            while self.enc.ref is None and time.time() - t0 < 3:
                time.sleep(0.05)
            x, phi = lk.pose
            lk.move(x + 1, phi, speed=0.3)
            lk.move(x, phi, speed=0.3)

        self.run_bg("pick from encoders" if auto else "encoder nudge", work, retry=True)

    def do_pick_zero(self):
        if not self.need_hold():
            return
        if not messagebox.askokcancel("Diffy pick", "Is the pick pointing straight down?"):
            return
        try:
            self.link.cmd("ZERO")
            self.link.zeroed = True
            self.enc.reset()
            self.log_line("pick zero set")
        except RobotError as e:
            self.error(str(e))

    def do_find_stops(self):
        if not self.need_hold():
            return
        if not self.link.uart_ok:
            return messagebox.showinfo("Diffy pick", "Find hard stops needs a passing UART test.")
        if not messagebox.askokcancel("Diffy pick", "The pick will swing slowly into both hard stops right here. "
                                      "Can it swing freely, clear of the strings and the frame?"):
            return

        def work():
            pickzero.find_stops(self.link, log=self.log_line, cancel=self.cancel)
            self.enc.reset()
            try:
                self.teach_encoders()
            except RobotError as e:
                self.log_line(f"teaching the encoders failed. {e}")
        self.run_bg("find hard stops", work, self.save)

    def teach_encoders(self):
        ref = pickzero.teach(self.link, self.cal)
        self.log_line(f"encoders taught, {ref['cpr']} counts per turn. Every Hold now reads the pick angle from them")

    def do_teach_enc(self):
        if not self.need_hold():
            return
        if not (self.link.uart_ok and self.link.zeroed):
            return messagebox.showinfo("Diffy pick", "Teaching the encoders needs a passing UART test and the "
                                       "pick zeroed. It tilts the pick 5 degrees and back, so keep it clear of "
                                       "the strings.")
        self.run_bg("teach encoders", self.teach_encoders, self.save)

    def do_enc_pick(self):
        if not self.need_hold():
            return
        if not self.cal.get("enc_ref"):
            return messagebox.showinfo("Diffy pick", "Teach the encoders once first.")

        def work():
            phi = pickzero.zero_from_encoders(self.link, self.cal)
            self.enc.reset()
            self.log_line(f"pick angle from the encoders, {phi:+.2f} deg")
        self.run_bg("pick from encoders", work)

    def check_belts(self):
        """After homing, compare the carriage with the encoders to catch a skipped belt tooth."""
        lk = self.link
        if not (self.cal.get("enc_ref") and lk.uart_ok):
            return
        try:
            dx = pickzero.after_home(lk, self.cal)
        except RobotError as e:
            return self.log_line(f"belt check skipped. {e}")
        if dx is None:
            self.log_line("encoders taught the carriage too. Each homing now checks the belts")
            self.root.after(0, self.mark_dirty)
        elif abs(dx) > pickzero.SKIP_MM:
            self.error(f"The encoders put the carriage {dx:+.2f} mm from where homing did. A belt probably "
                       "skipped a tooth, so the pick angle from the encoders is off too. Zero the pick again "
                       "and press Teach encoders.")
        else:
            self.log_line(f"belts match the encoders within {abs(dx):.2f} mm")

    def do_flip(self):
        if not self.need_link():
            return
        signs = list(merged(self.cfg, self.cal, "signs"))
        signs[2] = -signs[2]
        try:
            self.link.cmd("SIGNS", *signs)
        except RobotError as e:
            return self.error(str(e))
        self.cal["signs"] = signs
        self.enc = EncoderView()
        self.mark_dirty()
        messagebox.showinfo("Diffy pick", "Flipped. Zero and home again.")

    def do_home(self):
        if self.need_hold():
            def work():
                self.link.home()
                self.check_belts()
            self.run_bg("home carriage", work, self.enc.reset)

    def do_unlock(self):
        if not self.need_hold():
            return
        if not self.link.homed:
            return messagebox.showinfo("Diffy pick", "Home the carriage first.")
        if messagebox.askokcancel("Diffy pick", "Remove the far-end limit? Jog slowly."):
            self.link.cmd("TRAVEL", 2000)
            self.unlocked = True

    def do_far(self):
        if not self.need_hold():
            return
        if not self.link.homed:
            return messagebox.showinfo("Diffy pick", "Home the carriage first.")
        travel = round(self.link.pose[0] + 5, 1)  # the firmware keeps 5 mm clear of each end
        self.link.cmd("TRAVEL", travel)
        self.link.travel = travel
        self.cal["travel"] = travel
        self.unlocked = False
        self.mark_dirty()
        self.log_line(f"far end set at {travel} mm")

    def save(self):
        self.angles_changed()
        guitar.save_calibration(self.cal)
        self.note("saved", cal=json.loads(json.dumps(self.cal, default=str)))
        self.dirty = False
        self.log_line(f"saved {guitar.CALIBRATION.name}")

    # ------------------------------------------------------------ jog
    def set_speed(self):
        if self.link:
            try:
                self.link.cmd("SPEED", self.speed_var.get())
            except RobotError:
                pass

    def jog(self, dx, dphi):
        lk = self.link
        if not lk or not lk.pose or not lk.enabled:
            return
        now = time.time()
        base = self.jog_target if self.jog_target and now - self.jog_time < 1.0 else lk.pose
        self.jog_target, self.jog_time = (base[0] + dx, base[1] + dphi), now
        try:
            lk.move(*self.jog_target, wait=False)
        except RobotError as e:
            self.log_line(f"jog: {e}")

    def jog_y(self, dy):
        """Raise or lower the tip by dy mm, with the carriage keeping it over the same spot."""
        lk = self.link
        if not lk or not lk.pose or not lk.enabled:
            return
        if not lk.zeroed:
            return self.log_line("zero the pick first, so the tip height is known")
        try:
            R = float(self.radius_var.get())
        except (tk.TclError, ValueError):
            return
        now = time.time()
        x, phi = self.jog_target if self.jog_target and now - self.jog_time < 1.0 else lk.pose
        if abs(phi) > 0.05:
            self.jog_side = 1 if phi > 0 else -1
        tip = x + R * math.sin(math.radians(phi))
        h = R * (1 - math.cos(math.radians(phi))) + dy
        h = min(max(h, 0.0), R * (1 - math.cos(math.radians(guitar.PHI_MAX))))
        new = self.jog_side * math.degrees(math.acos(1 - h / R))
        self.jog_target, self.jog_time = (tip - R * math.sin(math.radians(new)), new), now
        try:
            lk.move(*self.jog_target, wait=False)
        except RobotError as e:
            self.log_line(f"jog: {e}")

    def key_jog(self, event, dx, dphi, dy=0.0):
        if not isinstance(event.widget, (tk.Entry, ttk.Entry, ttk.Spinbox, ttk.Combobox)):
            if dy:
                self.jog_y(dy)
            else:
                self.jog(dx, dphi)

    def go_to(self):
        if not self.need_hold():
            return
        try:
            x = float(self.go_x.get() or self.link.pose[0])
            phi = float(self.go_phi.get() or self.link.pose[1])
        except ValueError:
            return messagebox.showinfo("Diffy pick", "Enter numbers for x and pick.")
        self.link.move(x, phi, wait=False)

    # ------------------------------------------------------------ play
    def guitar(self):
        return Guitar(self.link, self.cfg, self.cal, log=self.log_line, cancel=self.cancel)

    def update_strings_label(self):
        s, h = self.cal.get("strings") or {}, self.cal.get("string_heights") or {}
        rows = [(f"{n}: {float(s[n]):6.1f} mm" if n in s else f"{n}:   not set ")
                + (f" top {float(h[n]):4.2f}" if n in h else " top  -  ") for n in range(6, 0, -1)]
        self.strings_var.set("   ".join(rows[:3]) + "\n" + "   ".join(rows[3:]))

    def go_string(self):
        if self.need_hold():
            n = int(self.string_var.get())
            self.run_bg(f"go to {n}", lambda: self.guitar().hover(n))

    def set_string(self, height_only=False):
        if not (self.need_hold() and self.link.pose):
            return
        g, n = self.guitar(), int(self.string_var.get())
        tip, top = round(g.tip_x(*self.link.pose), 2), round(g.height(self.link.pose[1]), 2)
        tilted = top >= 0.05  # straight down says nothing about the height
        self.note("set_string", string=n, tip=tip, top=top, height_only=height_only, x=self.link.pose[0],
                  phi=self.link.pose[1])
        if not height_only:
            self.cal.setdefault("strings", {})[n] = tip
        if tilted:
            self.cal.setdefault("string_heights", {})[n] = top
        msg = [] if height_only else [f"string {n} at {tip:.2f} mm"]
        if tilted and g.lean_mode in ("hop", "fixed") and (1 if self.link.pose[1] > 0 else -1) != g.play_side():
            msg.append("leaning the other way from how it plays, so the height may be off. Go to puts it on the right side")
        msg.append(f"top {top:.2f} mm" if tilted else "height unchanged, tilt until the tip rests on the string")
        self.log_line(", ".join(msg))
        self.mark_dirty()
        self.update_strings_label()
        self.draw_diagram()

    def shift_strings(self, dx):
        s = self.cal.get("strings") or {}
        if not s:
            return
        for n in s:
            s[n] = round(float(s[n]) + dx, 2)
        self.note("shift_strings", dx=round(dx, 3))
        self.log_line(f"strings shifted {dx:+.2f} mm")
        self.mark_dirty()
        self.update_strings_label()

    def shift_to_here(self):
        if not (self.need_hold() and self.link.pose):
            return
        n = int(self.string_var.get())
        s = self.cal.get("strings") or {}
        if n not in s:
            return messagebox.showinfo("Diffy pick", f"String {n} is not set yet.")
        self.shift_strings(self.guitar().tip_x(*self.link.pose) - float(s[n]))

    def pluck_string(self):
        if self.need_hold():
            n = int(self.string_var.get())
            self.run_bg(f"pluck {n}", lambda: self.guitar().pluck(n))

    def radius_mark(self, key):
        if not self.need_hold():
            return
        if not self.link.zeroed:
            return messagebox.showinfo("Diffy pick", "Set pick zero first.")
        self.rad_marks[key] = self.link.pose
        self.note("radius_mark", which=key, x=self.link.pose[0], phi=self.link.pose[1])
        a, b = self.rad_marks.get("a"), self.rad_marks.get("b")
        if not (a and b):
            self.rad_var.set(f"marked {'straight' if key == 'a' else 'tilted'} at x {self.link.pose[0]:.2f} mm, "
                             f"pick {self.link.pose[1]:.1f} deg")
            return
        ds = math.sin(math.radians(b[1])) - math.sin(math.radians(a[1]))
        if abs(ds) < 0.2:
            self.rad_var.set("Tilt further apart, at least 12 degrees between the marks.")
            return
        R = (a[0] - b[0]) / ds  # the tip stayed over the same string
        if not 2 < R < 200:
            self.rad_var.set(f"Got {R:.1f} mm, which looks wrong. Check the tip was over the same string both times.")
            return
        self.radius_var.set(round(R, 1))
        self.angles_changed()
        self.rad_marks.clear()
        self.rad_var.set(f"measured {R:.1f} mm. Save calibration to keep it")

    def angles_changed(self):
        g = self.cal.setdefault("gestures", {})
        try:
            clear, dig, strum_dig, width, R = (float(v.get()) for v in (self.clear_var, self.dig_var, self.strum_dig_var,
                                                                        self.width_var, self.radius_var))
        except (tk.TclError, ValueError):
            return  # half-typed number
        if not 5 <= R <= 120:
            return
        for old in ("clear_angle", "strum_angle", "pluck_depth", "pluck_dip", "lift_mm", "pluck_floor", "strum_mm"):
            g.pop(old, None)
        g.update(clear_mm=clear, dig_mm=dig, strum_dig_mm=strum_dig, pluck_width=width, tip_radius=R,
                 pluck_shape=self.shape_var.get(), pluck_lean=self.lean_var.get())
        self.draw_diagram()
        self.mark_dirty()

    def draw_diagram(self):
        """Left, the whole pick to scale. Right, the tip close up with the pluck path and its timing."""
        c = self.diagram
        c.delete("all")
        try:
            float(self.radius_var.get()), float(self.clear_var.get()), float(self.strum_dig_var.get())
            float(self.width_var.get()), float(self.dig_var.get())
        except (tk.TclError, ValueError):
            return
        speed = self.link.speed if self.link else float(self.speed_var.get())
        dummy = types.SimpleNamespace(travel=self.link.travel if self.link else 125.0, homed=False, speed=speed,
                                      note=lambda **kv: None)
        g = Guitar(dummy, self.cfg, self.cal)
        R, sp = g.R, g.spacing()
        f = ("TkDefaultFont", 8)
        ps = g.deg(g.strum_h)

        # whole pick
        px, py, k = 70, 18, 140 / R
        c.create_oval(px - 5, py - 5, px + 5, py + 5, outline=FG, width=2)
        c.create_text(px, py - 10, text="pulley", fill=MUTED, font=f)
        for phi, col, dash, w in ((0, MUTED, (3, 3), 1), (ps, ORANGE, (5, 3), 1), (g.up, PICK, None, 2)):
            a = math.radians(phi)
            c.create_line(px, py, px + R * k * math.sin(a), py + R * k * math.cos(a), fill=col, width=w, dash=dash)
        c.create_text(px - 6, py + 70, text=f"{R:.1f} mm", fill=MUTED, font=f, anchor="e")
        c.create_text(4, 172, anchor="nw", font=f, fill=PICK, text=f"lifted {g.up:.1f}°")
        c.create_text(4, 184, anchor="nw", font=f, fill=ORANGE, text=f"strum {ps:.1f}°")
        c.create_line(150, 6, 150, 194, fill=LINE)

        # tip close up
        zx, base = 300, 150
        z = min(190 / (2.4 * sp), 105 / max(g.lift, 1))  # px per mm
        Y = lambda h: base - h * z   # noqa: E731
        Xz = lambda t: zx + t * z    # noqa: E731
        sy = g.string_h
        levels = sorted(((0, MUTED, "lowest tip"), (g.strum_h, ORANGE, f"strum, dig {g.strum_dig:.2f}"),
                         (g.floor, GREEN, f"pluck bottom, dig {g.dig:.2f}"), (sy, STRING, f"string top {sy:.2f}"),
                         (g.lift, PICK, f"lifted, clear {g.clear:.2f}")),
                        key=lambda v: v[0])
        ly = 1e9
        for h, col, txt in levels:  # labels stacked upward so they never overlap
            c.create_line(205, Y(h), 405, Y(h), fill=col, dash=(2, 3))
            ly = min(Y(h), ly - 11)
            c.create_text(203, ly, anchor="e", font=f, fill=col, text=txt)
        for i in (-1, 0, 1):  # drawn with their tops on the line
            c.create_oval(Xz(i * sp) - 4, Y(sy), Xz(i * sp) + 4, Y(sy) + 8, fill=STRING, outline="")
        n = len(g.measured)
        c.create_text(Xz(0), Y(0) + 14, font=f, fill=STRING,
                      text=f"{n} of 6 string heights measured" if n < 6 else "all string heights measured")

        g.side = 1
        segs = g.segments(0.0, 1)
        pts = [seg(i / 24) for seg in segs for i in range(25)]
        c.create_line(*[v for t, phi in pts for v in (Xz(t), Y(g.height(phi)))], fill=GREEN, width=2, arrow="last")
        a = g.width * sp / 2
        wy = Y(g.lift) - 10
        c.create_line(Xz(-a), wy, Xz(a), wy, fill=GREEN, arrow="both")
        c.create_text(Xz(0), wy - 8, font=f, fill=GREEN, text=f"Width {g.width:.2f} = {2 * a:.1f} mm")
        v, T = g.string_speed()
        flip = g._duration(lambda e: (0.0, g.up * (1 - 2 * e)))
        c.create_text(160, 6, anchor="nw", font=f, fill=MUTED,
                      text=f"pluck {T * 1000:.0f} ms, crossing at {v:.0f} mm/s\n"
                           f"lean flip {flip * 1000:.0f} ms. At speed {speed:.2f}")

    def run_demo(self, name):
        if not self.need_hold():
            return
        self.angles_changed()
        demos = Demos(self.link, self.cfg, self.cal, self.cancel, scale=self.speed_var.get(), log=self.log_line)
        self.run_bg(name, lambda: demos.run(name))

    def refresh_songs(self):
        self.song_box["values"] = [p.name for p in guitar.song_files()]

    def song_selected(self):
        p = guitar.SONGS / self.song_var.get()
        if p.is_file():
            try:
                bpm = guitar.song_bpm(p)
            except Exception as e:  # a broken file or no mido
                return self.log_line(f"cannot read {p.name}. {e}")
            if bpm:
                self.bpm_var.set(bpm)

    def tuning_changed(self):
        text = " ".join(self.tuning_var.get().split())
        try:
            guitar.parse_tuning(text)
        except ValueError as e:
            return self.log_line(f"tuning not changed. {e}")
        if text != (merged(self.cfg, self.cal, "tuning") or guitar.STANDARD):
            self.cal["tuning"] = text
            self.mark_dirty()
            self.log_line(f"tuning {text}")

    def play_song(self):
        if not self.need_hold():
            return
        p = guitar.SONGS / self.song_var.get()
        if not p.is_file():
            return messagebox.showinfo("Diffy pick", "Pick a song. Tabs and MIDI files go in the songs folder.")
        try:
            bpm = float(self.bpm_var.get())
        except (tk.TclError, ValueError):
            return
        self.tuning_changed()
        try:
            events, fit = guitar.load_song(p, max(bpm, 1.0), self.tuning_var.get(), self.chords_var.get())
        except Exception as e:  # a broken file or no mido
            return messagebox.showinfo("Diffy pick", f"Cannot read {p.name}. {e}")
        if not events:
            return messagebox.showinfo("Diffy pick", "That song has nothing to play.")
        if not (self.link.homed and self.link.zeroed):
            return messagebox.showinfo("Diffy pick", "Home the carriage and zero the pick first.")
        self.angles_changed()
        g = self.guitar()
        self.log_line(f"{p.name} at {bpm:g} BPM. {fit}")

        def work():
            guitar.play_song(g, events, log=self.log_line)
            g.straighten()
        self.run_bg(f"song {p.stem}", work)

    def refresh_midi(self):
        try:
            names = guitar.midi_inputs()
        except Exception:  # no MIDI backend installed
            names = []
            self.midi_status.set("MIDI unavailable. Install python-rtmidi")
        self.midi_box["values"] = names
        want = merged(self.cfg, self.cal, "midi").get("input") or ""
        if not self.midi_var.get():
            self.midi_var.set(next((n for n in names if want.lower() in n.lower()), names[0] if names else ""))

    def midi_toggled(self):
        if not self.listen_var.get():
            if self.midi:
                self.midi.close()
            self.midi_status.set("Off")
            return
        name = self.midi_var.get()
        if not name:
            self.listen_var.set(False)
            return messagebox.showinfo("Diffy pick", "Pick a MIDI input first.")
        if not self.midi:
            self.midi = MidiIn(self.link, self.cfg, self.cal, log=self.log_line, can_play=lambda: not self.busy())
        try:
            self.midi.open(name)
        except Exception as e:
            self.listen_var.set(False)
            return self.error(f"Could not open {name}. {e}")
        self.midi_status.set("Listening")

    # ------------------------------------------------------------ refresh
    def tick(self):
        try:
            self._drain_log()
            if self.link:
                self._track()
                if self.midi:
                    self.midi.link = self.link
                    if self.listen_var.get():
                        ready = self.link.homed and self.link.zeroed and self.link.enabled
                        self.midi_status.set(("Listening" if ready else "Home and zero first") +
                                             (f". {self.midi.last}" if self.midi.last else ""))
            self._update_status()
            self._draw()
        finally:
            self.root.after(50, self.tick)

    def _drain_log(self):
        lines = []
        while not self.log_q.empty():
            lines.append(self.log_q.get_nowait())
        if lines:
            self.log.config(state="normal")
            self.log.insert("end", "\n".join(lines) + "\n")
            self.log.see("end")
            self.log.config(state="disabled")
        base = self.conn_var.get().split("  |")[0]
        self.conn_var.set(f"{base}  |  {self.task_name}..." if self.busy() else base)

    def _track(self):
        lk = self.link
        if (lk.homed and not self.prev["h"]) or (lk.zeroed and not self.prev["z"]):
            self.enc.reset()
        self.prev["h"], self.prev["z"] = lk.homed, lk.zeroed
        self.prev["still"] = self.prev["still"] + 1 if lk.pose == self.prev["pose"] else 0
        self.prev["pose"] = lk.pose
        if lk.pose:
            self.trail.append(lk.pose)
            del self.trail[:-60]

    def _set(self, key, color, text):
        dot, val = self.check[key]
        dot.config(fg=color)
        val.config(text=text)

    def _update_status(self):
        lk = self.link
        on = self.use_uart.get()
        if not lk:
            for k in self.check:
                self._set(k, GRAY, "")
        else:
            if not on:
                self._set("uart", GRAY, "off")
            else:
                self._set("uart", GREEN if lk.uart_ok else (RED if self.uart_tested else GRAY),
                          "passed" if lk.uart_ok else ("failed" if self.uart_tested else "not tested"))
            self._set("hold", GREEN if lk.enabled else ORANGE, "holding" if lk.enabled else "free drive")
            self._set("pick", GREEN if lk.zeroed else GRAY, "yes" if lk.zeroed else "no")
            self._set("home", GREEN if lk.homed else GRAY, "yes" if lk.homed else "no")
        travel = self.cal.get("travel")
        self._set("far", ORANGE if self.unlocked else (GREEN if travel else GRAY),
                  "unlocked" if self.unlocked else (f"{travel:g} mm" if travel else "not set"))
        n = len(self.cal.get("strings") or {})
        self._set("strings", GREEN if n == 6 else GRAY, f"{n} of 6")
        self.save_btn.config(text="Save calibration *" if self.dirty else "Save calibration")
        for b in self.uart_btns:
            b.config(state="normal" if on else "disabled")

    # ------------------------------------------------------------ drawing
    def _measured(self):
        lk = self.link
        if not lk.uart_ok or lk.steps is None or lk.pose is None:
            return None
        steps = self.enc.steps(lk.steps, lk.enc, lk.enabled, self.prev["still"] >= 6)
        if steps is None:
            return None
        signs = merged(self.cfg, self.cal, "signs")
        cx, cphi = fk(lk.steps, signs)
        mx, mphi = fk(steps, signs)
        return mx - (cx - lk.pose[0]), mphi - (cphi - lk.pose[1])

    def _draw(self):
        c = self.canvas
        c.delete("all")
        W, H = max(c.winfo_width(), 400), max(c.winfo_height(), 250)
        lk = self.link
        travel = self.link.travel if lk and lk.travel < 1000 else float(self.cal.get("travel", 125))
        lo = -20.0
        s = (W - 40) / max(travel + 40.0, 160.0)

        def X(mm):
            return 20 + (mm - lo) * s

        ry = 100
        arm = min(ARM_MM * s, H - ry - 70)
        ty = H - 18

        # soft limit bands, rail, switch, far end
        c.create_rectangle(X(0), ry - 40, X(5), ry + arm + 20, fill=BAND, outline="")
        c.create_rectangle(X(travel - 5), ry - 40, X(travel), ry + arm + 20, fill=BAND, outline="")
        c.create_line(X(-4), ry - 26, X(travel + 4), ry - 26, width=4, fill=RAIL)
        pressed = bool(lk and lk.sw)
        c.create_rectangle(X(-6), ry - 40, X(-1), ry - 12, fill=RED if pressed else RAIL, outline="")
        c.create_text(X(-3.5), ry - 50, text="switch", fill=RED if pressed else MUTED, font=("TkDefaultFont", 9))
        fc = ORANGE if self.unlocked else MUTED
        c.create_line(X(travel), ry - 40, X(travel), ry + arm + 20, dash=(4, 3), fill=fc)
        c.create_text(X(travel) - 4, ry - 50, anchor="e", fill=fc, font=("TkDefaultFont", 9),
                      text="unlocked" if self.unlocked else f"{travel:.0f} mm")

        # strings and scale
        gs = merged(self.cfg, self.cal, "gestures")
        rmm = float(gs.get("tip_radius", 25))
        rx = X(rmm) - X(0)  # tip radius to scale
        hs = self.cal.get("string_heights") or {}
        for n, sx in (self.cal.get("strings") or {}).items():
            top = float(hs.get(n, hs.get(str(n), gs.get("string_height", 1.3))))
            sy = ry + arm - top * arm / rmm + 4  # top of the string at its measured height
            c.create_oval(X(sx) - 4, sy - 4, X(sx) + 4, sy + 4, fill=STRING, outline="")
            c.create_text(X(sx), ry + arm + 14, text=str(n), fill=MUTED, font=("TkDefaultFont", 8))
        c.create_line(X(0), ty - 8, X(travel), ty - 8, fill=LINE)
        for mm in range(0, int(travel) + 1, 25 if travel <= 300 else 50):
            c.create_line(X(mm), ty - 12, X(mm), ty - 4, fill=MUTED)
            c.create_text(X(mm), ty + 4, text=f"{mm}", fill=MUTED, font=("TkDefaultFont", 8))

        if not lk or lk.pose is None:
            c.create_text(W / 2, H / 2, text="Not connected", fill=MUTED, font=("TkDefaultFont", 12))
            self.read_var.set("")
            return

        def carriage(x, phi, col, dash=None, width=2, x_known=True, phi_known=True):
            cx = X(x)
            bc, bd = (col, dash) if x_known else (UNKNOWN, (3, 3))
            c.create_rectangle(cx - 18, ry - 20, cx + 18, ry + 20, outline=bc, width=width, dash=bd)
            c.create_oval(cx - 11, ry - 11, cx + 11, ry + 11, outline=bc, width=width, dash=bd)
            ac, ad = (col, dash) if phi_known else (UNKNOWN, (3, 3))
            a = math.radians(phi)
            tip = (cx + rx * math.sin(a), ry + arm * math.cos(a))
            c.create_line(cx, ry, *tip, fill=ac, width=width + 2, dash=ad, capstyle="round")
            return cx, tip

        cx = X(lk.pose[0])
        for sgn in (-1, 1):
            a = math.radians(sgn * STOP_DEG)
            c.create_line(cx, ry, cx + arm * 0.55 * math.sin(a), ry + arm * 0.55 * math.cos(a), fill=LINE,
                          dash=(2, 3))
        zc = RAIL if lk.zeroed else ORANGE  # where zero is
        c.create_line(cx, ry + 22, cx, ry + arm + 12, fill=zc, dash=(4, 4))

        if len(self.trail) > 2 and lk.homed and lk.zeroed:  # where the tip has been
            pts = []
            for x, phi in self.trail:
                a = math.radians(phi)
                pts += [X(x) + rx * math.sin(a), ry + arm * math.cos(a)]
            c.create_line(*pts, fill=TRAIL, width=2, smooth=True)

        meas = self._measured()
        if meas:
            carriage(meas[0], meas[1], GHOST, dash=(6, 4), width=1)
        carriage(lk.pose[0], lk.pose[1], PICK if lk.enabled else ORANGE, x_known=lk.homed, phi_known=lk.zeroed)

        badges = []
        if not lk.enabled:
            badges.append(("FREE DRIVE", ORANGE))
        if self.listen_var.get():
            badges.append(("MIDI", GREEN))
        bxp = 12
        for text, col in badges:
            item = c.create_text(bxp, 12, anchor="nw", text=text, fill=col, font=("TkDefaultFont", 9, "bold"))
            bxp = c.bbox(item)[2] + 16
        r = f"x {lk.pose[0]:7.2f} mm   pick {lk.pose[1]:6.2f} deg"
        if lk.zeroed:
            try:
                R = float(self.radius_var.get())
                a = math.radians(lk.pose[1])
                r += f"   tip {lk.pose[0] + R * math.sin(a):7.2f} mm, {R * (1 - math.cos(a)):5.2f} up"
            except (tk.TclError, ValueError):
                pass
        if meas:
            r += f"      encoders  x {meas[0]:7.2f}   pick {meas[1]:6.2f}"
        self.read_var.set(r)


def dark_theme(root):
    st = ttk.Style(root)
    st.theme_use("clam")  # the only built-in theme that takes custom colours everywhere
    root.configure(bg=BG)
    root.option_add("*TCombobox*Listbox.background", FIELD)
    root.option_add("*TCombobox*Listbox.foreground", FG)
    root.option_add("*TCombobox*Listbox.selectBackground", PURPLE)
    st.configure(".", background=BG, foreground=FG, fieldbackground=FIELD, bordercolor=LINE,
                 darkcolor=BG, lightcolor=BG, troughcolor=PANEL, focuscolor=PURPLE,
                 selectbackground=PURPLE, selectforeground="white", insertcolor=FG)
    st.configure("TLabelframe", background=BG, bordercolor=LINE)
    st.configure("TLabelframe.Label", background=BG, foreground=PURPLE_HI)
    st.configure("TButton", background=PANEL, foreground=FG, bordercolor=LINE, padding=(4, 2))
    st.map("TButton", background=[("pressed", PURPLE), ("active", "#2a2140"), ("disabled", BG)],
           foreground=[("disabled", GRAY)], bordercolor=[("active", PURPLE)])
    st.configure("TCheckbutton", background=BG, foreground=FG, indicatorbackground=FIELD,
                 indicatorforeground=PURPLE_HI)
    st.map("TCheckbutton", background=[("active", BG)], indicatorbackground=[("selected", PURPLE)])
    for w in ("TCombobox", "TEntry", "TSpinbox"):
        st.configure(w, fieldbackground=FIELD, foreground=FG, background=PANEL, arrowcolor=PURPLE_HI)
        st.map(w, fieldbackground=[("readonly", FIELD)], foreground=[("readonly", FG)],
               bordercolor=[("focus", PURPLE)])
    st.configure("TNotebook", background=BG, bordercolor=LINE, tabmargins=(0, 4, 0, 0))
    st.configure("TNotebook.Tab", background=PANEL, foreground=MUTED, padding=(12, 4), bordercolor=LINE)
    st.map("TNotebook.Tab", background=[("selected", PURPLE)], foreground=[("selected", "white")])
    st.configure("Vertical.TScrollbar", background=PANEL, arrowcolor=MUTED)


def main():
    root = tk.Tk()
    dark_theme(root)
    App(root)
    root.mainloop()


if __name__ == "__main__":
    main()
