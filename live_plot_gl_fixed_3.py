"""
Smooth live 3D scan viewer (GPU / OpenGL via PyQtGraph).

  python live_plot_gl.py --demo
  python live_plot_gl.py --port COM7 --baud 115200

Origin is explicitly at (0, 0, 0).
Single floor grid on the ground plane (Z = 0) spanning:
  X: -60 cm to +60 cm (left / right)
  Y:   0 cm to 100 cm (forward)
"""
import argparse, sys, time, os, struct, warnings, datetime
import numpy as np
import pyqtgraph as pg
import pyqtgraph.opengl as gl
from pyqtgraph.Qt import QtCore, QtWidgets, QtGui

ap = argparse.ArgumentParser()
ap.add_argument("--port")
ap.add_argument("--baud", type=int, default=115200)
ap.add_argument("--demo", action="store_true")
ap.add_argument("--rate", type=float, default=40, help="demo points per second")
ap.add_argument("--save", help="also write received raw lines to this CSV")
ap.add_argument("--min", type=float, default=20, help="min distance (cm); sensor is unreliable below ~20")
ap.add_argument("--max", type=float, default=150, help="max distance (cm)")
ap.add_argument("--zfloor", type=int, default=-60, help="hide points below this Z (cm); -60 = off")
ap.add_argument("--jump", type=float, default=8, help="max depth jump (cm) inside one mesh triangle")
ap.add_argument("--pan-step", type=float, default=None, help="pan step in degrees (default: inferred from data)")
ap.add_argument("--tilt-step", type=float, default=None, help="tilt step in degrees (default: inferred from data)")
ap.add_argument("--smooth", type=int, default=3, help="mesh smoothing passes (0 = raw)")
ap.add_argument("--normal-angle", type=float, default=75,
                help="surface normal check: reject triangles whose face normal deviates "
                     "more than this many degrees from the sensor view direction (0 = off)")
args = ap.parse_args()

if not args.demo and not args.port:
    ap.error("give --port COMx or --demo")

CAL_A, CAL_B = 60.374, -1.16              # generic fit - run calibrate.py and paste YOUR values here

def adc_to_cm(adc):
    v = max(adc, 1) / 1023 * 5.0
    return CAL_A * v ** CAL_B

# ---------- data source ----------
if args.demo:
    demo_lines = open("scan_data.csv").read().splitlines()[1:]
    demo_i, demo_t0 = 0, time.time()
    def read_lines():
        global demo_i
        due = int((time.time() - demo_t0) * args.rate)
        out = demo_lines[demo_i:due]
        demo_i = max(demo_i, min(due, len(demo_lines)))
        return out
else:
    import serial
    ser = serial.Serial(args.port, args.baud, timeout=0)
    time.sleep(2)
    ser.reset_input_buffer()
    buf = b""
    def read_lines():
        global buf
        try:
            buf += ser.read(ser.in_waiting or 1)
        except serial.SerialException as e:
            timer.stop()
            count_lbl.setText("Serial connection lost.\nCheck USB cable / power, then restart.")
            print("Serial connection lost:", e)
            return []
        *done, buf = buf.split(b"\n")
        return [l.decode(errors="ignore").strip() for l in done]

logf = open(args.save, "w") if args.save else None
if logf:
    logf.write("pan,tilt,adc\n")

# ---------- window layout ----------
app = QtWidgets.QApplication(sys.argv)

main_widget = QtWidgets.QWidget()
main_widget.setWindowTitle("Live 3D Scan")
main_widget.resize(1280, 750)

layout = QtWidgets.QHBoxLayout(main_widget)
layout.setContentsMargins(0, 0, 0, 0)
layout.setSpacing(0)

# 3D view
view = gl.GLViewWidget()
# Center camera on the scanning volume in front of origin
view.opts["center"] = pg.Vector(0, 50, 15)
view.setCameraPosition(distance=140, elevation=25, azimuth=-80)
layout.addWidget(view, stretch=1)

# ---- Right control panel (Scrollable) ----
scroll_area = QtWidgets.QScrollArea()
scroll_area.setFixedWidth(240)
scroll_area.setWidgetResizable(True)
scroll_area.setHorizontalScrollBarPolicy(QtCore.Qt.ScrollBarAlwaysOff)
scroll_area.setStyleSheet("QScrollArea { border: none; background: #1a1a2e; }")

panel = QtWidgets.QWidget()
panel.setStyleSheet("background:#1a1a2e; color:#e0e0e0;")
panel_layout = QtWidgets.QVBoxLayout(panel)
panel_layout.setContentsMargins(10, 16, 10, 16)
panel_layout.setSpacing(5)
scroll_area.setWidget(panel)
layout.addWidget(scroll_area)

def make_ui_label(text, bold=False):
    lbl = QtWidgets.QLabel(text)
    lbl.setStyleSheet(f"color:#c8c8e8; font-size:12px; {'font-weight:bold;' if bold else ''}")
    return lbl

def make_slider(mn, mx, val, step=1):
    s = QtWidgets.QSlider(QtCore.Qt.Horizontal)
    s.setRange(mn, mx)
    s.setValue(val)
    s.setSingleStep(step)
    s.setStyleSheet("QSlider::handle:horizontal{background:#7c83d1;border-radius:4px;width:14px;}")
    return s

panel_layout.addWidget(make_ui_label("3D RADAR CONTROLS", bold=True))
panel_layout.addWidget(QtWidgets.QFrame())

# Max distance
panel_layout.addWidget(make_ui_label("Max Distance (cm)"))
max_val_lbl = make_ui_label(f"{int(args.max)} cm")
max_slider = make_slider(5, 250, int(args.max), step=5)
def on_max_slider(v):
    max_val_lbl.setText(f"{v} cm")
    refresh_scatter()
    if mesh_built: build_mesh()
max_slider.valueChanged.connect(on_max_slider)
panel_layout.addWidget(max_slider)
panel_layout.addWidget(max_val_lbl)

# Min distance
panel_layout.addWidget(make_ui_label("Min Distance (cm)"))
min_val_lbl = make_ui_label(f"{int(args.min)} cm")
min_slider = make_slider(1, 100, int(args.min), step=1)
def on_min_slider(v):
    min_val_lbl.setText(f"{v} cm")
    refresh_scatter()
    if mesh_built: build_mesh()
min_slider.valueChanged.connect(on_min_slider)
panel_layout.addWidget(min_slider)
panel_layout.addWidget(min_val_lbl)

# ---- X AXIS CUTTERS (Left & Right) ----
panel_layout.addWidget(make_ui_label("--- X AXIS CUTTERS ---", bold=True))
# X Min (Left)
panel_layout.addWidget(make_ui_label("X Min (Left)"))
xmin_val_lbl = make_ui_label("off (-150 cm)")
xmin_slider = make_slider(-150, 150, -150, step=2)
def on_xmin_slider(v):
    xmin_val_lbl.setText("off (-150 cm)" if v <= -150 else f"{v} cm")
    update_x_cut_planes()
    refresh_scatter()
    if mesh_built: build_mesh()
xmin_slider.valueChanged.connect(on_xmin_slider)
panel_layout.addWidget(xmin_slider)
panel_layout.addWidget(xmin_val_lbl)

# X Max (Right)
panel_layout.addWidget(make_ui_label("X Max (Right)"))
xmax_val_lbl = make_ui_label("off (+150 cm)")
xmax_slider = make_slider(-150, 150, 150, step=2)
def on_xmax_slider(v):
    xmax_val_lbl.setText("off (+150 cm)" if v >= 150 else f"{v} cm")
    update_x_cut_planes()
    refresh_scatter()
    if mesh_built: build_mesh()
xmax_slider.valueChanged.connect(on_xmax_slider)
panel_layout.addWidget(xmax_slider)
panel_layout.addWidget(xmax_val_lbl)

# ---- Y AXIS CUTTERS (Front & Back) ----
panel_layout.addWidget(make_ui_label("--- Y AXIS CUTTERS ---", bold=True))
# Y Min (Near)
panel_layout.addWidget(make_ui_label("Y Min (Near)"))
ymin_val_lbl = make_ui_label("off (0 cm)")
ymin_slider = make_slider(0, 200, 0, step=2)
def on_ymin_slider(v):
    ymin_val_lbl.setText("off (0 cm)" if v <= 0 else f"{v} cm")
    update_y_cut_planes()
    refresh_scatter()
    if mesh_built: build_mesh()
ymin_slider.valueChanged.connect(on_ymin_slider)
panel_layout.addWidget(ymin_slider)
panel_layout.addWidget(ymin_val_lbl)

# Y Max (Far)
panel_layout.addWidget(make_ui_label("Y Max (Far)"))
ymax_val_lbl = make_ui_label("off (200 cm)")
ymax_slider = make_slider(0, 200, 200, step=2)
def on_ymax_slider(v):
    ymax_val_lbl.setText("off (200 cm)" if v >= 200 else f"{v} cm")
    update_y_cut_planes()
    refresh_scatter()
    if mesh_built: build_mesh()
ymax_slider.valueChanged.connect(on_ymax_slider)
panel_layout.addWidget(ymax_slider)
panel_layout.addWidget(ymax_val_lbl)

# ---- Z AXIS CUTTERS (Floor & Ceiling) ----
panel_layout.addWidget(make_ui_label("--- Z AXIS CUTTERS ---", bold=True))
# Z Min (Floor)
panel_layout.addWidget(make_ui_label("Z Min (Floor / Bottom)"))
zmin_val_lbl = make_ui_label(f"{args.zfloor} cm" if args.zfloor > -60 else "off (-60 cm)")
zmin_slider = make_slider(-60, 150, args.zfloor, step=1)
def on_zmin_slider(v):
    zmin_val_lbl.setText("off (-60 cm)" if v <= -60 else f"{v} cm")
    update_z_cut_planes()
    refresh_scatter()
    if mesh_built: build_mesh()
zmin_slider.valueChanged.connect(on_zmin_slider)
panel_layout.addWidget(zmin_slider)
panel_layout.addWidget(zmin_val_lbl)

# Z Max (Ceiling / Upper cutter)
panel_layout.addWidget(make_ui_label("Z Max (Ceiling / Top)"))
zmax_val_lbl = make_ui_label("off (150 cm)")
zmax_slider = make_slider(-60, 150, 150, step=1)
def on_zmax_slider(v):
    zmax_val_lbl.setText("off (150 cm)" if v >= 150 else f"{v} cm")
    update_z_cut_planes()
    refresh_scatter()
    if mesh_built: build_mesh()
zmax_slider.valueChanged.connect(on_zmax_slider)
panel_layout.addWidget(zmax_slider)
panel_layout.addWidget(zmax_val_lbl)

# Point size
panel_layout.addWidget(make_ui_label("Point Size"))
size_val_lbl = make_ui_label("6 px")
size_slider = make_slider(2, 20, 6)
def on_size_slider(v):
    size_val_lbl.setText(f"{v} px")
    refresh_scatter()
size_slider.valueChanged.connect(on_size_slider)
panel_layout.addWidget(size_slider)
panel_layout.addWidget(size_val_lbl)

# Color dropdown
panel_layout.addWidget(make_ui_label("Color By"))
color_combo = QtWidgets.QComboBox()
color_combo.addItems(["Distance (viridis)", "Distance (plasma)", "Distance (coolwarm)", "Flat cyan"])
color_combo.setStyleSheet("background:#2a2a4a; color:#e0e0e0; padding:4px;")
color_combo.currentIndexChanged.connect(lambda _: (refresh_scatter(), build_mesh() if mesh_built else None))
panel_layout.addWidget(color_combo)

# ---- Surface mesh controls ----
panel_layout.addWidget(make_ui_label("Display"))
mode_combo = QtWidgets.QComboBox()
mode_combo.addItems(["Points", "Mesh", "Points + Mesh"])
mode_combo.setStyleSheet("background:#2a2a4a; color:#e0e0e0; padding:4px;")
mode_combo.currentIndexChanged.connect(lambda _: apply_display_mode())
panel_layout.addWidget(mode_combo)

panel_layout.addWidget(make_ui_label("Max Depth Jump (cm)"))
jump_val_lbl = make_ui_label(f"{int(args.jump)} cm")
jump_slider = make_slider(1, 40, int(args.jump))
def on_jump_slider(v):
    jump_val_lbl.setText(f"{v} cm")
    if mesh_built: build_mesh()
jump_slider.valueChanged.connect(on_jump_slider)
panel_layout.addWidget(jump_slider)
panel_layout.addWidget(jump_val_lbl)

panel_layout.addWidget(make_ui_label("Mesh Smoothing (0 = raw)"))
smooth_val_lbl = make_ui_label(f"{args.smooth}")
smooth_slider = make_slider(0, 10, args.smooth)
def on_smooth_slider(v):
    smooth_val_lbl.setText(f"{v}")
    if mesh_built: build_mesh()
smooth_slider.valueChanged.connect(on_smooth_slider)
panel_layout.addWidget(smooth_slider)
panel_layout.addWidget(smooth_val_lbl)

# Surface normal angle threshold
panel_layout.addWidget(make_ui_label("Normal Check (°)  [0 = off]"))
normal_val_lbl = make_ui_label(f"{int(args.normal_angle)}°" if args.normal_angle > 0 else "off")
normal_slider = make_slider(0, 90, int(args.normal_angle), step=5)
def on_normal_slider(v):
    normal_val_lbl.setText(f"{v}°" if v > 0 else "off")
    if mesh_built: build_mesh()
normal_slider.valueChanged.connect(on_normal_slider)
panel_layout.addWidget(normal_slider)
panel_layout.addWidget(normal_val_lbl)

wire_btn = QtWidgets.QPushButton("Wireframe")
wire_btn.setCheckable(True)
wire_btn.setStyleSheet("""
    QPushButton         { background:#3a3a3a; color:white; padding:6px; border-radius:4px; font-size:12px; }
    QPushButton:checked { background:#5a5a9a; }
""")
wire_btn.toggled.connect(lambda _: build_mesh() if mesh_built else None)
panel_layout.addWidget(wire_btn)

build_btn = QtWidgets.QPushButton("Build Surface")
build_btn.setStyleSheet("background:#6a3a7a; color:white; padding:8px; border-radius:4px; font-size:13px;")
build_btn.clicked.connect(lambda: on_build_surface())
panel_layout.addWidget(build_btn)

stl_btn = QtWidgets.QPushButton("Save STL (Ctrl+S)")
stl_btn.setStyleSheet("background:#2a5a7a; color:white; padding:8px; border-radius:4px; font-size:13px;")
stl_btn.clicked.connect(lambda: save_stl())
panel_layout.addWidget(stl_btn)

panel_layout.addSpacing(10)

# Clear button
clear_btn = QtWidgets.QPushButton("Clear Points")
clear_btn.setStyleSheet("background:#3a3a6a; color:white; padding:8px; border-radius:4px; font-size:13px;")
panel_layout.addWidget(clear_btn)

# Restart button
restart_btn = QtWidgets.QPushButton("Restart Scan (Ctrl+R)")
restart_btn.setStyleSheet("background:#2a4a3a; color:white; padding:8px; border-radius:4px; font-size:13px;")
panel_layout.addWidget(restart_btn)

# Toggle grid button
grid_btn = QtWidgets.QPushButton("Hide Floor & Axes")
grid_btn.setCheckable(True)
grid_btn.setChecked(False)
grid_btn.setStyleSheet("""
    QPushButton           { background:#4a3a2a; color:white; padding:8px; border-radius:4px; font-size:13px; }
    QPushButton:checked   { background:#2a2a2a; color:#888;  padding:8px; border-radius:4px; font-size:13px; }
""")
panel_layout.addWidget(grid_btn)

panel_layout.addStretch()

# Status count
count_lbl = make_ui_label("Points: 0 / 0 collected")
count_lbl.setWordWrap(True)
panel_layout.addWidget(count_lbl)

# Export visible points as CSV
export_btn = QtWidgets.QPushButton("Export Visible CSV")
export_btn.setStyleSheet("background:#2a4a5a; color:white; padding:8px; border-radius:4px; font-size:13px;")
panel_layout.addWidget(export_btn)

# =========================================================================
# ---- 3D COORDINATES & SINGLE FLOOR GRID ----
# Origin is strictly (0, 0, 0)
# X: left (-60) to right (+60)
# Y: forward (0) to depth (+100)
# Z: up (0) to height (+50)
# =========================================================================
XR  = (-150, 150)
YR  = (0, 200)
ZR  = (0, 150)
STEP = 20

all_visual_items = []

# ONLY ONE FLOOR: Flat horizontal grid at Z = 0
floor_grid = gl.GLGridItem()
floor_grid.setSize(XR[1] - XR[0], YR[1] - YR[0])
floor_grid.setSpacing(STEP, STEP)
# Translate center of grid so it extends from X=-60..60 and Y=0..100 at Z=0
floor_grid.translate((XR[0] + XR[1]) / 2, (YR[0] + YR[1]) / 2, 0)
view.addItem(floor_grid)
all_visual_items.append(floor_grid)

# ---- Visual Cut Planes ----
# Z floor (min) and ceiling (max) cut planes (Red)
z_cut_min = gl.GLGridItem()
z_cut_max = gl.GLGridItem()
for zcp in (z_cut_min, z_cut_max):
    zcp.setSize(XR[1] - XR[0], YR[1] - YR[0])
    zcp.setSpacing(STEP * 2, STEP * 2)
    zcp.setColor((255, 80, 80, 90))
    view.addItem(zcp)
    all_visual_items.append(zcp)
    zcp.setVisible(False)

def update_z_cut_planes():
    vmin, vmax = zmin_slider.value(), zmax_slider.value()
    cx = (XR[0] + XR[1]) / 2
    cy = (YR[0] + YR[1]) / 2
    act_min = vmin > -60 and not grid_btn.isChecked()
    act_max = vmax < 150 and not grid_btn.isChecked()
    z_cut_min.setVisible(act_min)
    z_cut_max.setVisible(act_max)
    if act_min:
        z_cut_min.resetTransform()
        z_cut_min.translate(cx, cy, vmin)
    if act_max:
        z_cut_max.resetTransform()
        z_cut_max.translate(cx, cy, vmax)

update_z_cut_planes()

# X left (min) and right (max) cut planes (Green)
x_cut_min = gl.GLGridItem()
x_cut_max = gl.GLGridItem()
for xcp in (x_cut_min, x_cut_max):
    xcp.setSize(YR[1] - YR[0], ZR[1] - ZR[0])
    xcp.setSpacing(STEP * 2, STEP * 2)
    xcp.setColor((80, 255, 80, 90))
    xcp.rotate(90, 0, 1, 0)   # YZ plane
    view.addItem(xcp)
    all_visual_items.append(xcp)
    xcp.setVisible(False)

def update_x_cut_planes():
    vmin, vmax = xmin_slider.value(), xmax_slider.value()
    cy = (YR[0] + YR[1]) / 2
    cz = (ZR[0] + ZR[1]) / 2
    act_min = vmin > -150 and not grid_btn.isChecked()
    act_max = vmax < 150 and not grid_btn.isChecked()
    x_cut_min.setVisible(act_min)
    x_cut_max.setVisible(act_max)
    if act_min:
        x_cut_min.resetTransform()
        x_cut_min.rotate(90, 0, 1, 0)
        x_cut_min.translate(vmin, cy, cz)
    if act_max:
        x_cut_max.resetTransform()
        x_cut_max.rotate(90, 0, 1, 0)
        x_cut_max.translate(vmax, cy, cz)

update_x_cut_planes()

# Y near (min) and far (max) cut planes (Blue)
y_cut_min = gl.GLGridItem()
y_cut_max = gl.GLGridItem()
for ycp in (y_cut_min, y_cut_max):
    ycp.setSize(XR[1] - XR[0], ZR[1] - ZR[0])
    ycp.setSpacing(STEP * 2, STEP * 2)
    ycp.setColor((80, 150, 255, 90))
    ycp.rotate(90, 1, 0, 0)   # XZ plane
    view.addItem(ycp)
    all_visual_items.append(ycp)
    ycp.setVisible(False)

def update_y_cut_planes():
    vmin, vmax = ymin_slider.value(), ymax_slider.value()
    cx = (XR[0] + XR[1]) / 2
    cz = (ZR[0] + ZR[1]) / 2
    act_min = vmin > 0 and not grid_btn.isChecked()
    act_max = vmax < 200 and not grid_btn.isChecked()
    y_cut_min.setVisible(act_min)
    y_cut_max.setVisible(act_max)
    if act_min:
        y_cut_min.resetTransform()
        y_cut_min.rotate(90, 1, 0, 0)
        y_cut_min.translate(cx, vmin, cz)
    if act_max:
        y_cut_max.resetTransform()
        y_cut_max.rotate(90, 1, 0, 0)
        y_cut_max.translate(cx, vmax, cz)

update_y_cut_planes()

def add_axis_line(p0, p1, rgb):
    item = gl.GLLinePlotItem(pos=np.array([p0, p1], dtype=np.float32), color=rgb, width=2.5, antialias=True)
    view.addItem(item)
    all_visual_items.append(item)

def add_axis_label(p, text, rgb=(255, 255, 255, 255)):
    item = gl.GLTextItem(pos=np.array(p, dtype=np.float32), text=text, color=rgb)
    view.addItem(item)
    all_visual_items.append(item)

# All 3 axes start precisely from origin (0, 0, 0):
# X axis: Red line from -60 to +60 through (0,0,0)
add_axis_line((XR[0], 0, 0), (XR[1], 0, 0), (1, 0.3, 0.3, 1))
# Y axis: Green line starting at 0 forward to 100
add_axis_line((0, YR[0], 0), (0, YR[1], 0), (0.3, 1, 0.3, 1))
# Z axis: Blue line starting at 0 up to 50
add_axis_line((0, 0, ZR[0]), (0, 0, ZR[1]), (0.4, 0.6, 1, 1))

# Clear origin label
add_axis_label((-2, -3, -2), "(0,0,0)", (255, 255, 100, 255))

# X-axis ticks (Left / Right)
for x_val in range(XR[0], XR[1] + 1, STEP):
    if x_val != 0:
        add_axis_label((x_val, -3, 0), str(x_val))

# Y-axis ticks (Forward depth)
for y_val in range(YR[0], YR[1] + 1, STEP):
    if y_val != 0:
        add_axis_label((-3, y_val, 0), str(y_val))

# Z-axis ticks (Elevation up)
for z_val in range(ZR[0], ZR[1] + 1, STEP):
    if z_val != 0:
        add_axis_label((-3, -3, z_val), str(z_val))

# Descriptive axis title labels
add_axis_label((XR[1] + 3, -4, 0), "X (left/right)", (255, 120, 120, 255))
add_axis_label((-4, YR[1] + 4, 0), "Y (forward)", (120, 255, 120, 255))
add_axis_label((-4, -4, ZR[1] + 3), "Z (up)", (130, 170, 255, 255))

def on_grid_toggle(checked):
    for itm in all_visual_items:
        itm.setVisible(not checked)
    update_z_cut_planes()
    update_x_cut_planes()
    update_y_cut_planes()
    grid_btn.setText("Show Floor & Axes" if checked else "Hide Floor & Axes")

grid_btn.toggled.connect(on_grid_toggle)

# ---- Scatter plot points ----
N = 25000
pos  = np.zeros((N, 3), dtype=np.float32)
dist = np.zeros(N, dtype=np.float32)
pan_arr  = np.zeros(N, dtype=np.float32)   # real pan angle of each stored point
tilt_arr = np.zeros(N, dtype=np.float32)   # real tilt angle of each stored point
n = 0
scatter = gl.GLScatterPlotItem(pos=pos[:1], size=6, pxMode=True)
scatter.setGLOptions("opaque")
view.addItem(scatter)

def get_colors(distances):
    idx = color_combo.currentIndex()
    if idx == 3:  # Flat cyan
        c = np.ones((len(distances), 4), dtype=np.float32)
        c[:, 0] = 0.2; c[:, 1] = 0.9; c[:, 2] = 1.0
        return c
    cmap_name = ["viridis", "plasma", "CET-D1"][idx]
    try:
        cmap = pg.colormap.get(cmap_name)
    except Exception:
        cmap = pg.colormap.get("viridis")
    d_min, d_max = min_slider.value(), max_slider.value()
    norm = np.clip((distances - d_min) / max(d_max - d_min, 1), 0, 1)
    return cmap.map(norm, mode="float")

def visible_mask():
    """Points that pass the distance range, X (min/max), Y (min/max), and Z (min/max) cuts."""
    mask = (dist[:n] >= min_slider.value()) & (dist[:n] <= max_slider.value())
    # X cuts (left / right)
    if xmin_slider.value() > -150:
        mask &= pos[:n, 0] >= xmin_slider.value()
    if xmax_slider.value() < 150:
        mask &= pos[:n, 0] <= xmax_slider.value()
    # Y cuts (near / far)
    if ymin_slider.value() > 0:
        mask &= pos[:n, 1] >= ymin_slider.value()
    if ymax_slider.value() < 200:
        mask &= pos[:n, 1] <= ymax_slider.value()
    # Z cuts (floor / ceiling)
    if zmin_slider.value() > -60:
        mask &= pos[:n, 2] >= zmin_slider.value()
    if zmax_slider.value() < 150:
        mask &= pos[:n, 2] <= zmax_slider.value()
    return mask

def refresh_scatter():
    if n == 0:
        return
    d_min = min_slider.value()
    d_max = max_slider.value()
    sz    = size_slider.value()
    mask  = visible_mask()
    visible_pos  = pos[:n][mask]
    visible_dist = dist[:n][mask]
    if len(visible_pos) == 0:
        scatter.setData(pos=np.zeros((1, 3)))
        count_lbl.setText(f"Points: 0 visible\n{n} collected")
        return
    colors = get_colors(visible_dist)
    scatter.setData(pos=visible_pos, color=colors, size=sz)
    count_lbl.setText(f"Points: {len(visible_pos)} visible\n{n} collected")

# ---- Grid mesh (snake scan safe: grid cell comes from the pan/tilt VALUES, not arrival order) ----
mesh_item = None
mesh_built = False
last_mesh = None   # (vertices, faces) of the most recent mesh, used for STL export

def _step(vals, override):
    if override:
        return float(override)
    u = np.unique(np.round(vals, 3))
    return float(np.diff(u).min()) if len(u) > 1 else 1.0

def _shifts(a, r=1):
    """All (dy, dx, shifted copy) of a 2D array, NaN-padded."""
    H, W = a.shape
    pd = np.pad(a, r, constant_values=np.nan)
    return [(dy, dx, pd[r + dy:r + dy + H, r + dx:r + dx + W])
            for dy in range(-r, r + 1) for dx in range(-r, r + 1)]

def smooth_range(R, passes, sigma_r):
    """Edge-preserving smoothing of a range image (NaN = hole).
    1) 3x3 median kills single-sample spikes.
    2) `passes` bilateral passes average neighbours with similar range, so flat
       cardboard / curved bottles get smooth while real depth steps survive.
    Holes stay holes; only the range is changed (angles stay exact)."""
    if passes <= 0:
        return R
    valid = ~np.isnan(R)
    with np.errstate(all="ignore"), warnings.catch_warnings():
        warnings.simplefilter("ignore")
        out = np.where(valid, np.nanmedian(np.stack([sh for _, _, sh in _shifts(R)]), axis=0), np.nan)
        for _ in range(passes):
            num = np.zeros_like(out)
            den = np.zeros_like(out)
            for dy, dx, sh in _shifts(out):
                w = np.exp(-(dy * dy + dx * dx) / 2.0) * np.exp(-((sh - out) ** 2) / (2.0 * sigma_r ** 2))
                w = np.where(np.isnan(sh), 0.0, w)
                num += w * np.nan_to_num(sh)
                den += w
            out = np.where(valid, num / np.maximum(den, 1e-9), np.nan)
    return out

def write_stl(path, verts, faces, scale=10.0):
    """Binary STL. Input in cm, written in mm (scale=10). Triangles are oriented to face the sensor."""
    tri = verts[faces].astype(np.float64)                        # (F,3,3)
    nrm = np.cross(tri[:, 1] - tri[:, 0], tri[:, 2] - tri[:, 0])
    flip = (nrm * tri.mean(1)).sum(1) > 0                        # normal pointing away from sensor -> flip
    tri[flip] = tri[flip][:, [0, 2, 1], :]
    nrm = np.cross(tri[:, 1] - tri[:, 0], tri[:, 2] - tri[:, 0])
    ln = np.linalg.norm(nrm, axis=1)
    keep = ln > 1e-9                                             # drop degenerate triangles
    tri, nrm, ln = tri[keep] * scale, nrm[keep], ln[keep]
    rec = np.zeros(len(tri), dtype=[("n", "<f4", (3,)), ("v", "<f4", (3, 3)), ("a", "<u2")])
    rec["n"] = nrm / ln[:, None]
    rec["v"] = tri
    with open(path, "wb") as fh:
        fh.write(b"live_plot_gl 3D scan".ljust(80, b"\0"))
        fh.write(struct.pack("<I", len(rec)))
        fh.write(rec.tobytes())
    return len(rec)

def apply_display_mode():
    m = mode_combo.currentIndex()
    scatter.setVisible(m != 1 or mesh_item is None)
    if mesh_item is not None:
        mesh_item.setVisible(m != 0)

def clear_mesh():
    global mesh_item, mesh_built, last_mesh
    if mesh_item is not None:
        view.removeItem(mesh_item)
        mesh_item = None
    mesh_built = False
    apply_display_mode()

def build_mesh():
    global mesh_item, mesh_built, last_mesh
    if mesh_item is not None:
        view.removeItem(mesh_item)
        mesh_item = None
    mesh_built = False
    idx = np.nonzero(visible_mask())[0]
    if len(idx) < 3:
        apply_display_mode()
        return
    pans, tilts = pan_arr[idx], tilt_arr[idx]
    ps, ts = _step(pans, args.pan_step), _step(tilts, args.tilt_step)
    ci = np.round((pans - pans.min()) / ps).astype(int)
    ri = np.round((tilts - tilts.min()) / ts).astype(int)
    G = -np.ones((ri.max() + 1, ci.max() + 1), dtype=np.int64)   # grid of point indices, -1 = hole
    G[ri, ci] = np.arange(len(idx))
    A, B, C, D = G[:-1, :-1], G[:-1, 1:], G[1:, :-1], G[1:, 1:]
    jump = jump_slider.value()
    # smooth the range image (not the xyz), then re-project with the exact pan/tilt angles
    Rg = np.full(G.shape, np.nan)
    Rg[ri, ci] = dist[idx]
    Rs = smooth_range(Rg, smooth_slider.value(), max(jump / 2.0, 1.0))
    d = Rs[ri, ci]
    pr, tr = np.radians(pans), np.radians(tilts)
    verts = np.stack([-d * np.cos(tr) * np.sin(pr),
                       d * np.cos(tr) * np.cos(pr),
                       d * np.sin(tr)], axis=1)

    def tris(P, Q, R):
        ok = (P >= 0) & (Q >= 0) & (R >= 0)
        P, Q, R = P[ok], Q[ok], R[ok]
        dd = np.stack([d[P], d[Q], d[R]], 1)
        return np.stack([P, Q, R], 1)[(dd.max(1) - dd.min(1)) <= jump]

    faces = np.vstack([tris(A, B, C), tris(B, D, C)])
    if len(faces) == 0:
        count_lbl.setText(f"Points: {len(idx)} visible\nMesh: 0 triangles\n(try a larger depth jump)")
        apply_display_mode()
        return

    # ---- Surface normal consistency check ----
    # For each triangle, compute its face normal. If the angle between the
    # normal and the vector from the sensor to the triangle centre is greater
    # than the threshold, the triangle is facing away / nearly parallel to the
    # sensor view — typical of specular reflections or geometric outliers.
    angle_thresh = normal_slider.value()
    if angle_thresh > 0:
        tri_verts = verts[faces]                                     # (F, 3, 3)
        edge1 = tri_verts[:, 1] - tri_verts[:, 0]
        edge2 = tri_verts[:, 2] - tri_verts[:, 0]
        normals = np.cross(edge1, edge2)                             # (F, 3) unnormalised
        nlen = np.linalg.norm(normals, axis=1, keepdims=True)
        degenerate = (nlen[:, 0] < 1e-9)
        normals = normals / np.maximum(nlen, 1e-9)                   # unit normals
        # Sensor sits at origin (0, 0, 0); view direction = centroid of triangle
        centres = tri_verts.mean(axis=1)                             # (F, 3)
        clen = np.linalg.norm(centres, axis=1, keepdims=True)
        view_dirs = -centres / np.maximum(clen, 1e-9)               # points from tri toward sensor
        cos_angle = np.einsum("ij,ij->i", normals, view_dirs)        # dot product per triangle
        # Accept if normal faces sensor (cos > 0); flip if back-face but within threshold
        cos_thresh = np.cos(np.radians(angle_thresh))
        # Faces where |cos_angle| < cos_thresh are grazing / near-tangential — reject
        normal_ok = (np.abs(cos_angle) >= cos_thresh) & ~degenerate
        faces = faces[normal_ok]
        if len(faces) == 0:
            count_lbl.setText(f"Points: {len(idx)} visible\nMesh: 0 triangles\n(normal check too strict?)")
            apply_display_mode()
            return
    md = gl.MeshData(vertexes=verts.astype(np.float32), faces=faces.astype(np.uint32),
                     vertexColors=get_colors(d).astype(np.float32))
    mesh_item = gl.GLMeshItem(meshdata=md, smooth=False, shader=None,
                              drawEdges=wire_btn.isChecked(), edgeColor=(1, 1, 1, 0.35))
    mesh_item.setGLOptions("opaque")
    view.addItem(mesh_item)
    mesh_built = True
    last_mesh = (verts.astype(np.float32), faces.astype(np.int64))
    apply_display_mode()
    count_lbl.setText(f"Points: {len(idx)} visible\nMesh: {len(faces)} triangles")

def on_build_surface():
    build_mesh()
    if mesh_built and mode_combo.currentIndex() == 0:
        mode_combo.setCurrentIndex(2)   # show points + mesh

def save_stl():
    if not mesh_built:
        build_mesh()
    if not mesh_built or last_mesh is None:
        count_lbl.setText("Nothing to save yet.\nScan first, then Build Surface.")
        return
    folder = os.path.dirname(os.path.abspath(__file__))
    path = os.path.join(folder, "scan_" + datetime.datetime.now().strftime("%Y%m%d_%H%M%S") + ".stl")
    try:
        cnt = write_stl(path, *last_mesh)
    except OSError as e:
        count_lbl.setText(f"Could not save STL:\n{e}")
        return
    print("Saved", path)
    count_lbl.setText(f"Saved {cnt} triangles:\n{os.path.basename(path)}")

stl_shortcut = QtWidgets.QShortcut(QtGui.QKeySequence("Ctrl+S"), main_widget)
stl_shortcut.setContext(QtCore.Qt.WindowShortcut)
stl_shortcut.activated.connect(save_stl)

def export_csv():
    """Export currently visible (post-filter) points as X, Y, Z, distance CSV."""
    if n == 0:
        count_lbl.setText("No points to export yet.")
        return
    mask = visible_mask()
    vis_pos  = pos[:n][mask]
    vis_dist = dist[:n][mask]
    vis_pan  = pan_arr[:n][mask]
    vis_tilt = tilt_arr[:n][mask]
    if len(vis_pos) == 0:
        count_lbl.setText("No visible points to export\n(check filters).")
        return
    folder = os.path.dirname(os.path.abspath(__file__))
    path = os.path.join(folder, "export_" + datetime.datetime.now().strftime("%Y%m%d_%H%M%S") + ".csv")
    try:
        with open(path, "w") as fh:
            fh.write("x_cm,y_cm,z_cm,dist_cm,pan_deg,tilt_deg\n")
            for i in range(len(vis_pos)):
                fh.write(f"{vis_pos[i,0]:.3f},{vis_pos[i,1]:.3f},{vis_pos[i,2]:.3f},"
                         f"{vis_dist[i]:.3f},{vis_pan[i]:.2f},{vis_tilt[i]:.2f}\n")
    except OSError as e:
        count_lbl.setText(f"Export failed:\n{e}")
        return
    print("Exported", path)
    count_lbl.setText(f"Exported {len(vis_pos)} pts:\n{os.path.basename(path)}")

export_btn.clicked.connect(export_csv)

csv_shortcut = QtWidgets.QShortcut(QtGui.QKeySequence("Ctrl+E"), main_widget)
csv_shortcut.setContext(QtCore.Qt.WindowShortcut)
csv_shortcut.activated.connect(export_csv)

def clear_points():
    global n
    n = 0
    clear_mesh()
    scatter.setData(pos=np.zeros((1, 3)))
    count_lbl.setText("Points: 0 / 0 collected")

clear_btn.clicked.connect(clear_points)

def restart_scan():
    clear_points()
    if not args.demo:
        try:
            ser.reset_input_buffer()
            ser.write(b'1')
        except serial.SerialException as e:
            print("Could not send restart:", e)

restart_btn.clicked.connect(restart_scan)

shortcut = QtWidgets.QShortcut(QtGui.QKeySequence("Ctrl+R"), main_widget)
shortcut.setContext(QtCore.Qt.WindowShortcut)
shortcut.activated.connect(restart_scan)

# ---- Real-time tick ----
def tick():
    global n
    added = False
    for ln in read_lines():
        try:
            pan, tilt, adc = [float(s) for s in ln.split(",")]
        except ValueError:
            continue
        d = adc_to_cm(adc)
        if not args.min < d < args.max or n >= N:
            continue
        
        p, t = np.radians(pan), np.radians(tilt)
        # pan: + = LEFT, 0 = straight ahead.  tilt: elevation above horizontal.
        # Viewer axes: X = right (+), Y = forward, Z = up
        pan_arr[n], tilt_arr[n] = pan, tilt
        pos[n]  = (-d * np.cos(t) * np.sin(p),   # X (right); left pan gives negative X
                    d * np.cos(t) * np.cos(p),   # Y (forward)
                    d * np.sin(t))               # Z (up)
        dist[n] = d
        n += 1
        added = True
        if logf:
            logf.write(f"{pan:g},{tilt:g},{adc:g}\n")
            logf.flush()
    if added:
        refresh_scatter()

timer = QtCore.QTimer()
timer.timeout.connect(tick)
timer.start(15)

main_widget.show()
sys.exit(app.exec_() if hasattr(app, "exec_") else app.exec())
