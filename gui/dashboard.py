# Dashboard 2D | dark mode | parameters, scenario editing, step-by-step simulation
# UI library: CustomTkinter (https://github.com/TomSchimansky/CustomTkinter)
import math
import os
import tkinter as tk
import traceback
from tkinter import filedialog, messagebox

import customtkinter as ctk
from matplotlib.backends.backend_tkagg import FigureCanvasTkAgg
from matplotlib.figure import Figure

from drone.exploration import frontiers
from drone.export_webots import WORLDS_DIR, export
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
        ("t_rot", "45° turn time", 0.0, 3.0, 0.05, "{:.2f} s"),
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
        ctk.CTkLabel(tabs.add("Benchmark"), text_color=MUTED, font=font(13), justify="left",
                     text="Benchmark: pending (stage 4).\nA posteriori runs and comparison charts "
                          "between planners will go here.").pack(anchor="nw", padx=16, pady=16)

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

    # Export: .wbt + scenario JSON in webots/worlds | planner = the one selected in the toolbar
    def export_webots(self):
        path = filedialog.asksaveasfilename(defaultextension=".wbt", initialdir=WORLDS_DIR,
                                            initialfile="scenario.wbt", filetypes=[("Webots world", "*.wbt")])
        if not path:
            return
        try:
            export(self.scenario, self.params(), path, planner=self.var_planner.get())
        except (OSError, ValueError) as e:
            messagebox.showerror("Could not export", str(e))
            return
        messagebox.showinfo("Exported", f"World saved to:\n{path}\n\nOpen it in Webots and press Play. "
                                        f"Planner: {self.var_planner.get()}")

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
                    pts = [v for pr, pc in cone_outline(r, c, h, self.sim.p) for v in self._xy(pr, pc)]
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


def main():
    Dashboard().mainloop()
