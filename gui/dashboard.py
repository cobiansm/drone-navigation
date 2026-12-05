# Dashboard 2D | dark mode | parameters, scenario editing, step-by-step simulation
# UI library: CustomTkinter (https://github.com/TomSchimansky/CustomTkinter)
import math
import os
import threading
import time
import tkinter as tk
import traceback
from tkinter import filedialog, messagebox

import customtkinter as ctk
from matplotlib.backends.backend_tkagg import FigureCanvasTkAgg
from matplotlib.figure import Figure

from drone import benchmark, calibration
from drone.exploration import frontiers
from drone.export_webots import ROOT, WORLDS_DIR, export, find_webots, open_in_webots
from drone.model import DIRS
from drone.params import Params
from drone.planners import PLANNERS
from drone.scenario import SIZE_MAX, SIZE_MIN, WALL, Scenario, from_params
from drone.sensor import cone_outline
from drone.simulation import Simulation

# Palette
BG = "#16181d"
CARD = "#1f2228"
FIELD = "#2a2d35"
BORDER = "#33373f"
TEXT = "#e6e8ee"
MUTED = "#8b919e"
ACCENT = "#2f6df6"
ACCENT_HOVER = "#2559cf"

CELL_FREE = "#2d313b"
CELL_WALL = "#8a93a6"
CELL_UNKNOWN = "#17191e"
GRID = "#262a32"
GOAL_COLOR = "#22c55e"
FRONTIER_COLOR = "#a855f7"
DRONE_COLOR = "#ff2d95"
PLAN_COLOR = "#7aa2ff"
FAIL_COLOR = "#f87171"

# Benchmark: one color per planner | DFS off by default (its huge values flatten the other bars)
PLANNER_COLORS = {"A*": ACCENT, "A* ideal": GOAL_COLOR, "AI": "#e2e8f0", "D* Lite": DRONE_COLOR,
                  "Greedy": "#facc15", "BFS 2D": "#06b6d4", "DFS 2D": FRONTIER_COLOR}
BENCH_OFF = ("DFS 2D",)
LIGHT_PLANNERS = ("AI", "Greedy")                                # dark checkmark on light colors
BENCH_MAPS = ["Current", "10", "20", "50"]
TABLE_COLUMNS = [("planner", "Planner"), ("success", "Reached"), ("time", "Flight time"), ("ratio", "vs optimal"),
                 ("turns", "Turns"), ("moves", "Moves"), ("replans", "Replans"), ("expanded", "Expanded"),
                 ("cpu_ms", "CPU"), ("discovered", "Map discovered")]

SIDEBAR_WIDTH = 300
SPEEDS = [(400, 1), (200, 1), (100, 1), (60, 2), (40, 3), (30, 5), (20, 8), (15, 13), (10, 25), (5, 60)]
MAP_TYPES = {"Random": "random", "Maze": "maze", "Empty": "empty"}
TOOLS = {"Wall": "wall", "Erase": "erase", "Goal": "goal", "Drone": "drone"}

# (field, label, min, max, step, format)
CONTROLS = {
    "Scenario": [
        ("size", "Size", SIZE_MIN, SIZE_MAX, 1, "{0:.0f} × {0:.0f}"),
        ("density", "Obstacle density", 0.0, 0.5, 0.01, "{:.2f}"),
        ("seed", "Seed", 0, 999, 1, "{:.0f}"),
    ],
    "Sensor": [
        ("fov", "Field of view", 10, 360, 5, "{:.0f}°"),
        ("view_range", "View distance", 1, 20, 1, "{:.0f} cells"),
    ],
    "Motion": [
        ("t_rot", "45° turn time", 0.0, 5.0, 0.05, "{:.2f} s"),
        ("t_move", "Straight move time", 0.1, 5.0, 0.05, "{:.2f} s"),
        ("t_diag", "Diagonal move time", 0.1, 7.0, 0.05, "{:.2f} s"),
        ("c_unknown", "Unknown cell cost", 0.0, 5.0, 0.1, "{:.1f} s"),
    ],
}
INTEGERS = ("size", "seed", "view_range")


def font(size=12, bold=False):
    return ctk.CTkFont(family="Segoe UI", size=size, weight="bold" if bold else "normal")


class Dashboard(ctk.CTk):
    def __init__(self):
        ctk.set_appearance_mode("dark")
        ctk.set_default_color_theme("blue")
        super().__init__(fg_color=BG)
        self.title("Drone navigation with limited visibility")

        # Window: fixed size, fits screen | CustomTkinter units = real pixels / Windows scaling
        self.scale = ctk.ScalingTracker.get_window_scaling(self)
        area_w, area_h = self._work_area()
        width, height = int(min(1440, area_w - 40)), int(min(880, area_h - 50))
        self.geometry(f"{width}x{height}+{int((area_w - width) / 2)}+{int(max(0, (area_h - height) / 2 - 15))}")
        self.resizable(False, False)
        self.win_w, self.win_h = width, height
        side = int(min((width - SIDEBAR_WIDTH - 100) / 2, height - 400))
        self.size_px = int(side * self.scale)          # each map, real pixels

        base = Params()
        self.vars = {name: tk.DoubleVar(value=getattr(base, name))
                     for group in CONTROLS.values() for name, *_ in group}
        self.vars["map_type"] = tk.StringVar(value=base.map_type)
        self.vars["hidden_goal"] = tk.BooleanVar(value=base.hidden_goal)
        self.var_map_type = tk.StringVar(value=self._label(MAP_TYPES, base.map_type))
        self.var_planner = tk.StringVar(value=next(iter(PLANNERS)))
        self.var_tool = tk.StringVar(value="Wall")
        self.var_speed = tk.DoubleVar(value=5)
        self.var_cone = tk.BooleanVar(value=True)
        self.var_plan = tk.BooleanVar(value=True)
        self.var_frontiers = tk.BooleanVar(value=True)

        self.scenario = from_params(self.params())
        self.sim = None
        self.running = False
        self._ticks = 0

        self._build()
        self.reset()

    # Work area (screen minus taskbar) | logical units
    def _work_area(self):
        try:
            import ctypes
            import ctypes.wintypes
            rect = ctypes.wintypes.RECT()
            ctypes.windll.user32.SystemParametersInfoW(0x30, 0, ctypes.byref(rect), 0)   # SPI_GETWORKAREA
            return (rect.right - rect.left) / self.scale, (rect.bottom - rect.top) / self.scale
        except (AttributeError, OSError):                                                # not Windows
            return self.winfo_screenwidth(), self.winfo_screenheight() - 80

    # Parameters
    @staticmethod
    def _label(mapping, value):
        return next(k for k, v in mapping.items() if v == value)

    def params(self):
        data = {k: v.get() for k, v in self.vars.items()}
        for k in INTEGERS:
            data[k] = int(round(float(data[k])))
        return Params.from_dict(data)

    def _set_params(self, data):
        for k, v in data.items():
            if k in self.vars:
                self.vars[k].set(v)
        self.var_map_type.set(self._label(MAP_TYPES, self.vars["map_type"].get()))

    # Layout
    def _build(self):
        sidebar = ctk.CTkScrollableFrame(self, width=SIDEBAR_WIDTH, fg_color=BG, scrollbar_button_color=FIELD)
        sidebar.pack(side="left", fill="y", padx=(14, 6), pady=14)
        self._param_panel(sidebar)

        right = ctk.CTkFrame(self, fg_color=BG)
        right.pack(side="left", fill="both", expand=True, padx=(6, 14), pady=14)
        self._toolbar(right)

        tabs = ctk.CTkTabview(right, fg_color=CARD, corner_radius=12,
                              segmented_button_fg_color=FIELD,
                              segmented_button_selected_color=ACCENT,
                              segmented_button_selected_hover_color=ACCENT_HOVER,
                              segmented_button_unselected_color=FIELD)
        tabs.pack(fill="both", expand=True, pady=(10, 0))
        self._sim_view(tabs.add("Simulation"))
        self._bench_view(tabs.add("Benchmark"))

    def _card(self, parent, title):
        frame = ctk.CTkFrame(parent, fg_color=CARD, corner_radius=12)
        frame.pack(fill="x", pady=(0, 10))
        ctk.CTkLabel(frame, text=title, font=font(13, True), text_color=TEXT).pack(anchor="w", padx=14, pady=(10, 2))
        return frame

    def _segmented(self, parent, values, variable, command=None):
        return ctk.CTkSegmentedButton(parent, values=values, variable=variable, command=command,
                                      fg_color=FIELD, selected_color=ACCENT, selected_hover_color=ACCENT_HOVER,
                                      unselected_color=FIELD, font=font(12))

    def _param_panel(self, parent):
        frame = self._card(parent, "Scenario")
        self._segmented(frame, list(MAP_TYPES), self.var_map_type,
                        lambda v: self.vars["map_type"].set(MAP_TYPES[v])).pack(fill="x", padx=14, pady=(6, 4))
        self._sliders(frame, CONTROLS["Scenario"])
        ctk.CTkButton(frame, text="Generate scenario", command=self.generate, height=34, corner_radius=8,
                      fg_color=ACCENT, hover_color=ACCENT_HOVER, font=font(12, True)).pack(fill="x", padx=14, pady=(8, 6))
        row = ctk.CTkFrame(frame, fg_color="transparent")
        row.pack(fill="x", padx=14, pady=(0, 6))
        for i, (text, action) in enumerate((("Save JSON", self.save), ("Load JSON", self.load))):
            ctk.CTkButton(row, text=text, command=action, height=30, corner_radius=8, fg_color=FIELD,
                          hover_color=BORDER, border_width=1, border_color=BORDER,
                          font=font(12)).pack(side="left", expand=True, fill="x", padx=(0, 4) if i == 0 else (4, 0))
        ctk.CTkButton(frame, text="Export to Webots", command=self.export_webots, height=30, corner_radius=8,
                      fg_color=FIELD, hover_color=BORDER, border_width=1, border_color=BORDER,
                      font=font(12)).pack(fill="x", padx=14, pady=(0, 12))

        frame = self._card(parent, "Mission")
        ctk.CTkSwitch(frame, text="Hidden goal (explore until seen)", variable=self.vars["hidden_goal"],
                      command=self.reset, progress_color=ACCENT, font=font(12),
                      text_color=TEXT).pack(anchor="w", padx=14, pady=(6, 12))

        for title in ("Sensor", "Motion"):
            frame = self._card(parent, title)
            self._sliders(frame, CONTROLS[title])
            ctk.CTkFrame(frame, fg_color="transparent", height=6).pack()
        row = ctk.CTkFrame(frame, fg_color="transparent")                # Motion card: Webots calibration
        row.pack(fill="x", padx=14, pady=(2, 4))
        self.calib_label = ctk.CTkLabel(frame, text="", text_color=MUTED, font=font(11), justify="left")
        self.calib_label.pack(anchor="w", padx=14, pady=(0, 12))
        self._show_calibration()
        for i, (text, action) in enumerate((("Load calibration", self.load_calibration),
                                            ("Default times", self.default_times))):
            ctk.CTkButton(row, text=text, command=action, height=30, corner_radius=8, fg_color=FIELD,
                          hover_color=BORDER, border_width=1, border_color=BORDER,
                          font=font(12)).pack(side="left", expand=True, fill="x", padx=(0, 4) if i == 0 else (4, 0))

        frame = self._card(parent, "Edit scenario")
        self._segmented(frame, list(TOOLS), self.var_tool).pack(fill="x", padx=14, pady=(6, 4))
        ctk.CTkLabel(frame, text="Click on the real world. Wall and Erase can be dragged;\n"
                                 "clicking the drone again turns it 45°. Right click removes.",
                     text_color=MUTED, font=font(11), justify="left").pack(anchor="w", padx=14, pady=(0, 12))

        ctk.CTkLabel(parent, text="Sensor and motion changes apply on reset.", text_color=MUTED,
                     font=font(11)).pack(anchor="w", padx=4)

    # Slider rows: label | value | slider
    def _sliders(self, parent, controls):
        for name, label, lo, hi, step, fmt in controls:
            row = ctk.CTkFrame(parent, fg_color="transparent")
            row.pack(fill="x", padx=14, pady=(6, 0))
            ctk.CTkLabel(row, text=label, text_color=MUTED, font=font(12)).pack(side="left")
            value = ctk.CTkLabel(row, text="", text_color=TEXT, font=font(12, True))
            value.pack(side="right")
            var = self.vars[name]

            def show(*_, var=var, value=value, fmt=fmt):
                try:
                    value.configure(text=fmt.format(float(var.get())))
                except (tk.TclError, ValueError):
                    pass

            var.trace_add("write", show)
            show()
            ctk.CTkSlider(parent, from_=lo, to=hi, number_of_steps=round((hi - lo) / step),
                          variable=var, height=16, button_color=TEXT, button_hover_color="#ffffff",
                          progress_color=ACCENT, fg_color=FIELD).pack(fill="x", padx=10, pady=(2, 0))

    def _toolbar(self, parent):
        bar = ctk.CTkFrame(parent, fg_color=CARD, corner_radius=12)
        bar.pack(fill="x")
        ctk.CTkOptionMenu(bar, values=list(PLANNERS), variable=self.var_planner,
                          command=lambda _: self.reset(), width=170, height=32, corner_radius=8,
                          fg_color=FIELD, button_color=FIELD, button_hover_color=BORDER,
                          dropdown_fg_color=FIELD, dropdown_hover_color=BORDER,
                          font=font(12)).pack(side="left", padx=(12, 10), pady=10)
        self.run_button = ctk.CTkButton(bar, text="▶  Start", width=110, height=32, corner_radius=8,
                                        fg_color=ACCENT, hover_color=ACCENT_HOVER, font=font(12, True),
                                        command=self.toggle)
        self.run_button.pack(side="left", padx=(0, 6))
        for text, action in (("Step", self.single_step), ("Run to end", self.run_to_end), ("⟲  Reset", self.reset)):
            ctk.CTkButton(bar, text=text, command=action, width=90, height=32, corner_radius=8,
                          fg_color=FIELD, hover_color=BORDER, font=font(12)).pack(side="left", padx=3)
        ctk.CTkLabel(bar, text="Speed", text_color=MUTED, font=font(12)).pack(side="left", padx=(14, 6))
        ctk.CTkSlider(bar, from_=1, to=10, number_of_steps=9, variable=self.var_speed, width=130, height=16,
                      button_color=TEXT, button_hover_color="#ffffff", progress_color=ACCENT,
                      fg_color=FIELD).pack(side="left", padx=(0, 12))

    def _sim_view(self, parent):
        maps = ctk.CTkFrame(parent, fg_color="transparent")
        maps.pack(fill="x", padx=6)
        self.canvas = {}
        for key, title in (("real", "Real world (editable)"), ("known", "Drone's known map")):
            col = ctk.CTkFrame(maps, fg_color="transparent")
            col.pack(side="left", expand=True)
            ctk.CTkLabel(col, text=title, font=font(13, True), text_color=TEXT).pack(anchor="w", pady=(0, 4))
            cv = tk.Canvas(col, width=self.size_px, height=self.size_px, bg=CARD, highlightthickness=0)
            cv.pack()
            self.canvas[key] = cv
        cv = self.canvas["real"]
        cv.bind("<Button-1>", self._click)
        cv.bind("<B1-Motion>", self._drag)
        cv.bind("<Button-3>", self._right_click)

        row = ctk.CTkFrame(parent, fg_color="transparent")
        row.pack(fill="x", padx=10, pady=(8, 4))
        self.status_label = ctk.CTkLabel(row, text="", text_color=MUTED, font=font(12))
        self.status_label.pack(side="left")
        for text, var in (("Cone", self.var_cone), ("Plan", self.var_plan), ("Frontiers", self.var_frontiers)):
            ctk.CTkCheckBox(row, text=text, variable=var, command=self._draw_layers, width=20,
                            checkbox_width=18, checkbox_height=18, corner_radius=5, border_width=2,
                            fg_color=ACCENT, hover_color=ACCENT_HOVER, border_color=BORDER,
                            font=font(12), text_color=TEXT).pack(side="right", padx=(12, 0))

        bottom = ctk.CTkFrame(parent, fg_color="transparent")
        bottom.pack(fill="both", expand=True, padx=6, pady=(0, 6))
        tiles = ctk.CTkFrame(bottom, fg_color="transparent")
        tiles.pack(side="left", fill="both", expand=True)
        self.tiles = {}
        names = [("status", "Status"), ("target", "Target"), ("time", "Time"), ("turns", "Turns"),
                 ("moves", "Moves"), ("replans", "Replans"), ("expanded", "Expanded"), ("cpu", "CPU")]
        for i, (key, title) in enumerate(names):
            t = ctk.CTkFrame(tiles, fg_color=FIELD, corner_radius=10)
            t.grid(row=i // 4, column=i % 4, sticky="nsew", padx=4, pady=3)
            ctk.CTkLabel(t, text=title, text_color=MUTED, font=font(11), height=16).pack(anchor="w", padx=10, pady=(5, 0))
            self.tiles[key] = ctk.CTkLabel(t, text="-", text_color=TEXT, font=font(14, True), height=22)
            self.tiles[key].pack(anchor="w", padx=10, pady=(0, 5))
        for c in range(4):
            tiles.grid_columnconfigure(c, weight=1)

        dpi = 100 * self.scale
        fig = Figure(figsize=(320 * self.scale / dpi, 135 * self.scale / dpi), dpi=dpi, facecolor=CARD)
        self.ax = fig.add_subplot(111)
        fig.subplots_adjust(left=0.12, bottom=0.3, right=0.97, top=0.85)
        self.chart = FigureCanvasTkAgg(fig, master=bottom)
        widget = self.chart.get_tk_widget()
        widget.configure(bg=CARD, highlightthickness=0)
        widget.pack(side="left", padx=(10, 0))

    # Scenario
    def generate(self):
        self.scenario = from_params(self.params())
        self.reset()

    def save(self):
        path = filedialog.asksaveasfilename(defaultextension=".json", initialdir=self._folder(),
                                            filetypes=[("Scenario", "*.json")])
        if path:
            self.scenario.save(path, self.params())

    # Webots calibration: action times measured in 3D -> motion parameters | report saved next to the results
    def load_calibration(self):
        folder = os.path.join(ROOT, "webots", "results")
        paths = filedialog.askopenfilenames(title="Webots result files (one or more)",
                                            initialdir=folder if os.path.isdir(folder) else ROOT,
                                            filetypes=[("Webots result", "*.json")])
        if not paths:
            return
        try:
            results = calibration.load_results(paths)
            times, _ = calibration.calibrate(results)
            text = calibration.summary_text(results)
        except (ValueError, KeyError, OSError) as exc:
            messagebox.showerror("Calibration", f"Could not read the files:\n{exc}")
            return
        if not times:
            messagebox.showerror("Calibration", "The files have no measured actions.")
            return
        calibration.save(results)                   # from now on every Webots export plans with these times
        report = os.path.normpath(os.path.join(os.path.dirname(paths[0]), "calibration.txt"))
        with open(report, "w", encoding="utf-8") as f:
            f.write(text + "\n")
        self._show_calibration()
        messagebox.showinfo("Calibration", f"{text}\n\nWebots exports will now plan with these times "
                                           f"(the 2D sliders keep their values).\nReport saved to {report}")

    def _show_calibration(self):
        self.calib_label.configure(text=calibration.describe(calibration.load()))

    def default_times(self):
        base = Params()
        for param in ("t_rot", "t_move", "t_diag"):
            self.vars[param].set(getattr(base, param))
        self.reset()

    # Export: .wbt + scenario JSON in webots/worlds | planner = the one selected in the toolbar
    def export_webots(self):
        path = filedialog.asksaveasfilename(defaultextension=".wbt", initialdir=WORLDS_DIR,
                                            initialfile="scenario.wbt", filetypes=[("Webots world", "*.wbt")])
        if not path:
            return
        cal = calibration.load()                    # real times measured in Webots, if there is a calibration
        try:
            export(self.scenario, calibration.apply(self.params(), cal), path, planner=self.var_planner.get())
        except (OSError, ValueError) as e:
            messagebox.showerror("Could not export", str(e))
            return
        info = f"World saved to:\n{path}\n\nPlanner: {self.var_planner.get()}\n{calibration.describe(cal)}"
        if not find_webots():
            messagebox.showinfo("Exported", f"{info}\n\nWebots was not found on this computer: open the world "
                                            "in Webots manually and press Play.")
            return
        if messagebox.askyesno("Exported", f"{info}\n\nOpen it in Webots now? (then press Play)"):
            try:
                open_in_webots(path)
            except OSError as e:
                messagebox.showerror("Could not open Webots", str(e))

    def load(self):
        path = filedialog.askopenfilename(initialdir=self._folder(), filetypes=[("Scenario", "*.json")])
        if not path:
            return
        try:
            self.scenario, data = Scenario.load(path)
        except ValueError as e:
            messagebox.showerror("Could not load", str(e))
            return
        if data:
            self._set_params(data)
        self.vars["size"].set(self.scenario.rows)
        self.reset()

    @staticmethod
    def _folder():
        folder = os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "scenarios")
        os.makedirs(folder, exist_ok=True)
        return folder

    # Mouse editing
    def _cell(self, event):
        r = int((event.y - self.oy) // self.cs)
        c = int((event.x - self.ox) // self.cs)
        return (r, c) if self.scenario.inside(r, c) else None

    def _tool(self):
        return TOOLS[self.var_tool.get()]

    def _click(self, event):
        cell = self._cell(event)
        if cell is None:
            return
        tool = self._tool()
        if tool == "goal":
            self.scenario.toggle_goal(*cell)
        elif tool == "drone":
            self.scenario.place_drone(*cell)
        else:
            self._paint(cell)
            return
        self.reset()

    def _drag(self, event):
        if self._tool() in ("wall", "erase"):
            cell = self._cell(event)
            if cell is not None:
                self._paint(cell)

    def _paint(self, cell):
        before = self.scenario.cells[cell[0]][cell[1]]
        if self._tool() == "wall":
            self.scenario.add_wall(*cell)
        else:
            self.scenario.remove_wall(*cell)
        if self.scenario.cells[cell[0]][cell[1]] != before:
            self.reset()

    def _right_click(self, event):
        cell = self._cell(event)
        if cell is not None:
            self.scenario.remove_at(*cell)
            self.reset()

    # Simulation control
    def reset(self):
        self.running = False
        self.run_button.configure(text="▶  Start")
        self.sim = Simulation(self.scenario, self.params(), PLANNERS[self.var_planner.get()]())
        self.sim.take_new()
        self._draw_all()

    def toggle(self):
        if self.running:
            self.running = False
            self.run_button.configure(text="▶  Resume")
            return
        if self.sim.finished:
            self.reset()
        self.running = True
        self.run_button.configure(text="⏸  Pause")
        self._tick()

    def single_step(self):
        self.running = False
        self.run_button.configure(text="▶  Resume")
        self._advance(1)

    def run_to_end(self):
        self.running = False
        self._advance(10 ** 7)
        self.run_button.configure(text="▶  Start")

    def _tick(self):
        if not self.running:
            return
        delay, steps = SPEEDS[int(round(self.var_speed.get())) - 1]
        if self._advance(steps):
            self.after(delay, self._tick)
        else:
            self.running = False
            self.run_button.configure(text="▶  Start")

    # Run steps + redraw | False when finished or failed
    def _advance(self, steps):
        try:
            for _ in range(steps):
                if not self.sim.step():
                    break
        except NotImplementedError as e:
            self.running = False
            messagebox.showinfo("Not implemented yet", f"{e}\n\nMeanwhile you can use "
                                                       "'D* Lite' or 'BFS 2D'.")
            return False
        except Exception:
            self.running = False
            messagebox.showerror("Planner error", traceback.format_exc(limit=6))
            return False
        self._paint_cells(self.sim.take_new())
        self._draw_layers()
        self._ticks += 1
        if self.sim.finished or self._ticks % 5 == 0:
            self._update_chart()
        return not self.sim.finished

    # Drawing
    def _draw_all(self):
        scn = self.scenario
        self.cs = min(self.size_px / scn.cols, self.size_px / scn.rows)
        self.ox = (self.size_px - self.cs * scn.cols) / 2
        self.oy = (self.size_px - self.cs * scn.rows) / 2
        self.rects = {}
        for key, cv in self.canvas.items():
            cv.delete("all")
            ids = {}
            for r in range(scn.rows):
                for c in range(scn.cols):
                    x0, y0 = self.ox + c * self.cs, self.oy + r * self.cs
                    ids[(r, c)] = cv.create_rectangle(x0, y0, x0 + self.cs, y0 + self.cs, outline=GRID)
            self.rects[key] = ids
        for (r, c), rid in self.rects["real"].items():
            self.canvas["real"].itemconfig(rid, fill=CELL_WALL if scn.is_wall(r, c) else CELL_FREE)
        for cell, rid in self.rects["known"].items():
            self.canvas["known"].itemconfig(rid, fill=self._known_color(cell))
        self._draw_layers()
        self._update_chart()

    def _known_color(self, cell):
        state = self.sim.kmap.state(cell)
        if state is None:
            return CELL_UNKNOWN
        return CELL_WALL if state == WALL else CELL_FREE

    def _paint_cells(self, cells):
        cv, ids = self.canvas["known"], self.rects["known"]
        for cell in cells:
            cv.itemconfig(ids[cell], fill=self._known_color(cell))

    def _xy(self, r, c):
        return self.ox + c * self.cs, self.oy + r * self.cs

    def _center(self, r, c):
        return self.ox + (c + 0.5) * self.cs, self.oy + (r + 0.5) * self.cs

    # Layers: frontiers, goal, target, cone, trail, plan, drone
    def _draw_layers(self):
        for cv in self.canvas.values():
            cv.delete("layer")
        cs = self.cs
        exploring = [d for d in self.sim.drones if d.exploring and not d.done]
        if exploring and self.var_frontiers.get():
            half = max(1.5, cs * 0.18)
            for r, c in frontiers(self.sim.kmap):
                x, y = self._center(r, c)
                self.canvas["known"].create_rectangle(x - half, y - half, x + half, y + half,
                                                      fill=FRONTIER_COLOR, outline="", tags="layer")
        for key, cv in self.canvas.items():
            for r, c in self.scenario.goals:
                if key == "known" and self.sim.drones and not self.sim.goal_known(self.sim.drones[0]):
                    continue                          # drone does not know where the goal is yet
                x, y = self._center(r, c)
                rad = max(3, cs * 0.42)
                cv.create_oval(x - rad, y - rad, x + rad, y + rad, fill=GOAL_COLOR, outline="", tags="layer")
            for d in exploring:
                if d.target is not None:
                    x, y = self._center(*d.target)
                    rad = max(4, cs * 0.5)
                    cv.create_polygon(x, y - rad, x + rad, y, x, y + rad, x - rad, y, fill="", width=2,
                                      outline=FRONTIER_COLOR, tags="layer")
            for d in self.sim.drones:
                r, c, h = d.state
                if self.var_cone.get() and not d.done:
                    pts = [v for pr, pc in cone_outline(r, c, h, self.sim.p, scenario=self.scenario) for v in self._xy(pr, pc)]
                    cv.create_polygon(pts, fill=DRONE_COLOR, stipple="gray25", outline=DRONE_COLOR, tags="layer")
                if len(d.trail) > 1:
                    pts = [v for s in d.trail for v in self._center(s[0], s[1])]
                    cv.create_line(pts, fill=DRONE_COLOR, width=max(1, cs * 0.12), tags="layer")
                if self.var_plan.get() and d.plan and not d.done:
                    pts = [v for s in [d.state] + d.plan for v in self._center(s[0], s[1])]
                    if len(pts) >= 4:
                        cv.create_line(pts, fill=PLAN_COLOR, dash=(3, 3), width=1, tags="layer")
                self._draw_drone(cv, r, c, h)
        self._update_tiles()

    def _draw_drone(self, cv, r, c, h):
        x, y = self._center(r, c)
        ang = math.atan2(*DIRS[h])
        rad = max(4, self.cs * 0.6)
        pts = []
        for delta, k in ((0, 1.0), (2.5, 0.75), (-2.5, 0.75)):
            pts += [x + rad * k * math.cos(ang + delta), y + rad * k * math.sin(ang + delta)]
        cv.create_polygon(pts, fill=DRONE_COLOR, outline="white", width=1, tags="layer")

    def _update_tiles(self):
        metrics = self.sim.metrics()
        if metrics:
            m = metrics[0]
            target = m["target"]
            values = {"status": m["status"], "target": f"{target[0]}, {target[1]}" if target else "-",
                      "time": f"{m['time']:.1f} s", "turns": m["turns"], "moves": m["moves"],
                      "replans": m["replans"], "expanded": m["expanded"], "cpu": f"{m['cpu_ms']:.1f} ms"}
        else:
            values = {k: "-" for k in self.tiles}
            values["status"] = "no drone"
        for key, label in self.tiles.items():
            label.configure(text=str(values[key]))
        mode = "Hidden goal" if self.sim.p.hidden_goal else "Known goal"
        if self.sim.p.hidden_goal and self.sim.drones:
            mode += " · seen" if self.sim.goal_known(self.sim.drones[0]) else " · not seen yet"
        if self.sim.planner.full_map:
            mode += " · full map (ideal)"
        self.status_label.configure(text=f"{mode}   ·   {self.sim.actions} actions   ·   "
                                         f"Map discovered {self.sim.kmap.percent():.1f} %")

    def _update_chart(self):
        ax = self.ax
        ax.clear()
        ax.set_facecolor(CARD)
        if self.sim.history:
            t, pct = zip(*self.sim.history)
            ax.plot(t, pct, color=ACCENT, linewidth=1.8)
            ax.fill_between(t, pct, color=ACCENT, alpha=0.15)
        ax.set_title("Map discovered (%)", fontsize=9, color=TEXT, loc="left")
        ax.set_xlabel("simulated time (s)", fontsize=8, color=MUTED)
        ax.set_ylim(0, 100)
        ax.tick_params(labelsize=7, colors=MUTED)
        for spine in ax.spines.values():
            spine.set_color(BORDER)
        ax.grid(color=BORDER, alpha=0.6, linewidth=0.6)
        self.chart.draw_idle()

    # Benchmark tab: selected planners on the current map or on several generated maps
    # Same parameters as the Simulation tab | summary table + charts | CSV with every run
    def _bench_view(self, parent):
        top = ctk.CTkFrame(parent, fg_color="transparent")
        top.pack(fill="x", padx=10, pady=(4, 4))
        ctk.CTkLabel(top, text="Planners", font=font(13, True), text_color=TEXT).pack(side="left", padx=(0, 12))
        self.bench_vars = {}
        for name in PLANNERS:
            var = tk.BooleanVar(value=name not in BENCH_OFF)
            self.bench_vars[name] = var
            color = PLANNER_COLORS.get(name, ACCENT)
            ctk.CTkCheckBox(top, text=name, variable=var, width=20, checkbox_width=18, checkbox_height=18,
                            corner_radius=5, border_width=2, fg_color=color, hover_color=color,
                            checkmark_color=BG if name in LIGHT_PLANNERS else "#ffffff",
                            border_color=BORDER, font=font(12), text_color=TEXT).pack(side="left", padx=(0, 14))
        self.bench_button = ctk.CTkButton(top, text="Run benchmark", command=self.run_bench, width=150, height=32,
                                          corner_radius=8, fg_color=ACCENT, hover_color=ACCENT_HOVER,
                                          font=font(12, True))
        self.bench_button.pack(side="right")

        row = ctk.CTkFrame(parent, fg_color="transparent")
        row.pack(fill="x", padx=10, pady=(0, 4))
        ctk.CTkLabel(row, text="Maps", font=font(13, True), text_color=TEXT).pack(side="left", padx=(0, 12))
        self.var_bench_maps = tk.StringVar(value=BENCH_MAPS[0])
        self._segmented(row, BENCH_MAPS, self.var_bench_maps).pack(side="left")
        self.bench_csv = ctk.CTkButton(row, text="Export CSV", command=self.export_bench_csv, width=150, height=28,
                                       corner_radius=8, fg_color=FIELD, hover_color=BORDER, border_width=1,
                                       border_color=BORDER, font=font(12), state="disabled")
        self.bench_csv.pack(side="right")
        self.bench_status = ctk.CTkLabel(row, text="Current: the map of the Simulation tab. 10 / 20 / 50: generated "
                                                   "maps with its type, size and density.",
                                         text_color=MUTED, font=font(12))
        self.bench_status.pack(side="left", padx=(14, 0))

        self.bench_table = ctk.CTkFrame(parent, fg_color=FIELD, corner_radius=10)
        self.bench_table.pack(fill="x", padx=10, pady=(0, 6))
        self._bench_table([])

        dpi = 100 * self.scale
        width = self.win_w - SIDEBAR_WIDTH - 90
        height = max(220, self.win_h - 250 - 26 * len(PLANNERS))
        fig = Figure(figsize=(width * self.scale / dpi, height * self.scale / dpi), dpi=dpi, facecolor=CARD)
        self.bench_axes = fig.subplots(2, 2).flatten()
        fig.subplots_adjust(left=0.06, right=0.98, top=0.91, bottom=0.1, hspace=0.6, wspace=0.16)
        self.bench_chart = FigureCanvasTkAgg(fig, master=parent)
        widget = self.bench_chart.get_tk_widget()
        widget.configure(bg=CARD, highlightthickness=0)
        widget.pack(padx=6, pady=(0, 6))
        self.bench_data = None
        self._bench_charts(None)

    # Current setup in one line (what the benchmark used)
    def _bench_setup(self, p, data):
        goal = "hidden goal" if p.hidden_goal else "known goal"
        if data["maps"] == 1 and data["runs"][0]["seed"] is None:
            where = f"current {self.scenario.rows}×{self.scenario.cols} map"
        else:
            seeds = [r["seed"] for r in data["runs"]]
            where = f"{data['maps']} {p.map_type} {p.size}×{p.size} maps, seeds {min(seeds)}-{max(seeds)}"
            where += f" ({data['skipped']} skipped: no route)" if data["skipped"] else ""
        return (f"{where} · {goal} · {p.fov:.0f}° / {p.view_range} cells · turn {p.t_rot:.2f} s · "
                f"move {p.t_move:.2f} / {p.t_diag:.2f} s · unknown {p.c_unknown:g} s")

    # Runs in a background thread so the window keeps responding | the button stops it
    def run_bench(self):
        if self.bench_button.cget("text") == "Stop":
            self._bench_cancel = True
            return
        names = [name for name, var in self.bench_vars.items() if var.get()]
        if not names:
            self.bench_status.configure(text="Select at least one planner.", text_color=FAIL_COLOR)
            return
        current = self.var_bench_maps.get() == BENCH_MAPS[0]
        if current and (not self.scenario.drones or not self.scenario.goals):
            self.bench_status.configure(text="The scenario needs one drone and one goal.", text_color=FAIL_COLOR)
            return
        scenario = self.scenario.copy() if current else None
        count = 1 if current else int(self.var_bench_maps.get())
        p = self.params()
        self._bench_params = p
        self._bench_progress, self._bench_result, self._bench_cancel = "Starting...", None, False
        self._bench_start = time.perf_counter()
        self.bench_button.configure(text="Stop", fg_color=FAIL_COLOR, hover_color=FAIL_COLOR)

        def progress(done, total, text):
            if self._bench_cancel:
                raise InterruptedError
            self._bench_progress = f"Running {text}   ({done}/{total} runs)"

        def work():
            try:
                self._bench_result = ("ok", benchmark.run_maps(p, names, count, scenario, progress))
            except InterruptedError:
                self._bench_result = ("stopped", None)
            except Exception:                                          # shown in the status line
                self._bench_result = ("error", traceback.format_exc())

        threading.Thread(target=work, daemon=True).start()
        self.after(100, self._bench_poll)

    def _bench_poll(self):
        if self._bench_result is None:
            self.bench_status.configure(text=self._bench_progress, text_color=MUTED)
            self.after(100, self._bench_poll)
            return
        self.bench_button.configure(text="Run benchmark", fg_color=ACCENT, hover_color=ACCENT_HOVER)
        kind, data = self._bench_result
        if kind == "stopped":
            self.bench_status.configure(text="Benchmark stopped.", text_color=MUTED)
            return
        if kind == "error":
            print(data)
            self.bench_status.configure(text="Benchmark error: " + data.strip().splitlines()[-1], text_color=FAIL_COLOR)
            return
        seconds = time.perf_counter() - self._bench_start
        self.bench_data = data
        self.bench_status.configure(text=f"{self._bench_setup(self._bench_params, data)} · {seconds:.1f} s",
                                    text_color=MUTED)
        self.bench_csv.configure(state="normal")
        self._bench_table(data["summary"])
        self._bench_charts(data)

    def export_bench_csv(self):
        if not self.bench_data:
            return
        path = filedialog.asksaveasfilename(defaultextension=".csv", initialdir=self._folder(),
                                            initialfile="benchmark.csv", filetypes=[("CSV", "*.csv")])
        if path:
            benchmark.save_csv(self.bench_data["runs"], path)

    @staticmethod
    def _bench_value(item, key):
        value = item[key]
        if key == "planner":
            return value
        if key == "success":
            if item["runs"] == 1:
                return item["status"]
            return f"{value}/{item['runs']}"
        if value is None:
            return "-"
        if key == "time":
            spread = f" ± {item['time_std']:.1f}" if item["runs"] > 1 else ""
            return f"{value:.1f}{spread} s"
        if key == "ratio":
            return f"{value:.2f}×"
        if key == "cpu_ms":
            return f"{value:.1f} ms"
        if key == "discovered":
            return f"{value:.0f} %"
        if item["runs"] == 1:
            return f"{value:.0f}"
        return f"{value:.1f}"

    def _bench_table(self, summary):
        table = self.bench_table
        for child in table.winfo_children():
            child.destroy()
        for j, (_, title) in enumerate(TABLE_COLUMNS):
            table.grid_columnconfigure(j, weight=1)
            ctk.CTkLabel(table, text=title, text_color=MUTED, font=font(11, True), height=20).grid(
                row=0, column=j, sticky="w", padx=10, pady=(6, 2))
        if not summary:
            ctk.CTkLabel(table, text="No results yet: choose the planners and the maps and press Run benchmark. "
                                     "With several maps every value is the mean over the maps where the goal "
                                     "was reached.",
                         text_color=MUTED, font=font(12), height=22).grid(
                row=1, column=0, columnspan=len(TABLE_COLUMNS), sticky="w", padx=10, pady=(0, 8))
            return
        times = [s["time"] for s in summary if s["time"] is not None]
        fastest = min(times) if times else None
        for i, item in enumerate(summary, start=1):
            for j, (key, _) in enumerate(TABLE_COLUMNS):
                color, bold = TEXT, False
                if key == "planner":
                    color, bold = PLANNER_COLORS.get(item["planner"], TEXT), True
                elif key == "success":
                    color = GOAL_COLOR if item["success"] == item["runs"] else FAIL_COLOR
                elif key == "time" and item["time"] is not None and item["time"] == fastest:
                    bold = True                                         # fastest flight
                ctk.CTkLabel(table, text=self._bench_value(item, key), text_color=color, font=font(12, bold),
                             height=20).grid(row=i, column=j, sticky="w", padx=10,
                                             pady=(0, 8 if i == len(summary) else 0))

    def _bench_style(self, ax, title, grid_axis="y"):
        ax.clear()
        ax.set_facecolor(CARD)
        ax.set_title(title, fontsize=9, color=TEXT, loc="left")
        ax.tick_params(labelsize=7, colors=MUTED)
        for spine in ax.spines.values():
            spine.set_color(BORDER)
        ax.grid(color=BORDER, alpha=0.6, linewidth=0.6, axis=grid_axis)
        ax.set_axisbelow(True)

    # Bars = mean over maps (error bar = standard deviation) | 4th chart: one map -> map discovered over time,
    # several maps -> distribution of the ratio against the optimum
    def _bench_charts(self, data):
        summary = data["summary"] if data else []
        several = bool(data) and data["maps"] > 1
        names = [s["planner"] for s in summary]
        colors = [PLANNER_COLORS.get(n, ACCENT) for n in names]
        mean = " (mean per map)" if several else ""
        for ax, (key, title) in zip(self.bench_axes, (("time", "Flight time (s)"), ("expanded", "Expanded nodes"),
                                                      ("cpu_ms", "CPU time (ms)"))):
            self._bench_style(ax, title + mean)
            values = [s[key] or 0.0 for s in summary]
            errors = [s[key + "_std"] for s in summary] if several else None
            bars = ax.bar(range(len(summary)), values, width=0.6, color=colors, yerr=errors,
                          error_kw={"ecolor": MUTED, "elinewidth": 1, "capsize": 3})
            for bar, item in zip(bars, summary):
                if item["success"] < item["runs"]:
                    bar.set_alpha(0.45)                                 # goal not always reached
            ax.set_xticks(range(len(summary)))
            ax.set_xticklabels(names, fontsize=7, color=MUTED)
            for i, (bar, value) in enumerate(zip(bars, values)):
                text = f"{value:.1f}" if key != "expanded" else f"{value:.0f}"
                top = value + (errors[i] if errors else 0.0)             # above the error bar
                ax.annotate(text, (bar.get_x() + bar.get_width() / 2, top), xytext=(0, 2),
                            textcoords="offset points", ha="center", va="bottom", fontsize=7, color=TEXT)
            ax.margins(y=0.15)
            if key == "time" and data and not several:
                best = data["runs"][0]["optimal"]
                if best not in (None, math.inf):
                    ax.axhline(best, color=MUTED, linestyle="--", linewidth=1)
                    ax.set_title(f"{title}   - - optimal {best:.1f} s", fontsize=9, color=TEXT, loc="left")

        ax = self.bench_axes[3]
        if several:
            self._bench_style(ax, "Ratio vs optimal per map (1 = as if the whole map were known)")
            ratios = [s["ratios"] or [math.nan] for s in summary]
            box = ax.boxplot(ratios, patch_artist=True, widths=0.5, showfliers=True,
                             medianprops={"color": TEXT, "linewidth": 1.2},
                             whiskerprops={"color": MUTED}, capprops={"color": MUTED},
                             flierprops={"marker": "o", "markersize": 3, "markerfacecolor": MUTED,
                                         "markeredgecolor": MUTED})
            for patch, color in zip(box["boxes"], colors):
                patch.set_facecolor(color)
                patch.set_edgecolor(color)
                patch.set_alpha(0.8)
            ax.axhline(1.0, color=MUTED, linestyle="--", linewidth=1)
            ax.set_xticks(range(1, len(summary) + 1))
            ax.set_xticklabels(names, fontsize=7, color=MUTED)
        else:
            self._bench_style(ax, "Map discovered (%) vs simulated time", grid_axis="both")
            for item, color in zip(summary, colors):
                t, pct = zip(*item["history"])
                ax.plot(t, pct, color=color, linewidth=1.6, label=item["planner"])
            ax.set_ylim(0, 100)
            ax.set_xlabel("simulated time (s)", fontsize=7, color=MUTED)
            if summary:
                ax.legend(fontsize=7, facecolor=CARD, edgecolor=BORDER, labelcolor=TEXT, loc="lower right")
        self.bench_chart.draw_idle()


def main():
    Dashboard().mainloop()
