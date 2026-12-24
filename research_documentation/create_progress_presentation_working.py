#!/usr/bin/env python3

"""Create the post-position-control research progress presentation."""

from pathlib import Path
import subprocess
import time

import matplotlib


matplotlib.use("Agg")

import matplotlib.pyplot as plt
import numpy as np
from PIL import Image
import uno
from com.sun.star.awt import Point, Size
from com.sun.star.beans import PropertyValue


ROOT = Path(__file__).resolve().parent
ASSETS = ROOT / "presentation_assets_working"
ODP_PATH = ROOT / "soft_limb_progress_update_working.odp"
PPTX_PATH = ROOT / "soft_limb_progress_update_working.pptx"
PDF_PATH = ROOT / "soft_limb_progress_update_working.pdf"

SLIDE_W = 33.867
SLIDE_H = 19.05
CM = 1000

MAROON = 0x500000
DARK = 0x17212B
MID = 0x44515E
LIGHT = 0xF4F2EF
WHITE = 0xFFFFFF
GOLD = 0xD6A84B
TEAL = 0x167D8D
RED = 0xB63A3A
GREEN = 0x3E8E62


def prop(name, value):
    item = PropertyValue()
    item.Name = name
    item.Value = value
    return item


def cm(value):
    return int(round(value * CM))


def connect_office():
    process = subprocess.Popen(
        [
            "soffice",
            "--headless",
            "--accept=socket,host=localhost,port=2083;urp;",
            "--norestore",
            "--nodefault",
            "--nofirststartwizard",
        ],
        stdout=subprocess.DEVNULL,
        stderr=subprocess.DEVNULL,
    )
    local_context = uno.getComponentContext()
    resolver = local_context.ServiceManager.createInstanceWithContext(
        "com.sun.star.bridge.UnoUrlResolver", local_context
    )
    deadline = time.monotonic() + 15.0
    while True:
        try:
            context = resolver.resolve(
                "uno:socket,host=localhost,port=2083;urp;"
                "StarOffice.ComponentContext"
            )
            return process, context
        except Exception:
            if time.monotonic() >= deadline:
                process.terminate()
                raise
            time.sleep(0.25)


def make_validation_figures():
    ASSETS.mkdir(parents=True, exist_ok=True)
    plt.rcParams.update({
        "font.size": 11,
        "axes.titlesize": 15,
        "axes.labelsize": 12,
    })

    requested = np.linspace(0.0, 1.5, 301)
    applied = np.minimum(requested, 1.0)
    bend = 180.0 * applied
    fig, axis = plt.subplots(figsize=(9.4, 5.2), dpi=180)
    axis.plot(requested, bend, color="#500000", linewidth=3)
    axis.scatter(
        [0.1, 0.5, 1.0, 1.5], [18, 90, 180, 180],
        color=["#167d8d", "#167d8d", "#167d8d", "#b63a3a"],
        zorder=3,
    )
    axis.axvline(1.0, color="#b63a3a", linestyle="--", linewidth=1.5)
    axis.axhline(180.0, color="#b63a3a", linestyle="--", linewidth=1.5)
    axis.annotate(
        "Active cap: 1.0 N·m / 180°",
        xy=(1.0, 180), xytext=(0.57, 137),
        arrowprops={"arrowstyle": "->", "color": "#b63a3a"},
        color="#7c2020", fontweight="bold",
    )
    axis.annotate(
        "1.5 N·m request\nclips to 1.0 N·m",
        xy=(1.5, 180), xytext=(1.17, 103),
        arrowprops={"arrowstyle": "->", "color": "#b63a3a"},
        color="#7c2020",
    )
    axis.set(xlabel="Requested torque command (N·m)", ylabel="Equilibrium bend φ (degrees)")
    axis.set_title("Calibrated torque-commanded admittance")
    axis.set_xlim(0, 1.55)
    axis.set_ylim(0, 195)
    axis.grid(True, alpha=0.25)
    fig.tight_layout()
    fig.savefig(ASSETS / "torque_mapping_180_cap_working.png", bbox_inches="tight")
    plt.close(fig)

    intervals = np.array([
        35.9999979440, 36.0000062590, 35.9999328403,
        35.9999862525, 35.9999818008,
    ])
    fig, axis = plt.subplots(figsize=(9.4, 5.2), dpi=180)
    bars = axis.bar(
        np.arange(1, 6), intervals, color="#167d8d", edgecolor="#0f5360"
    )
    axis.axhline(36.0, color="#500000", linestyle="--", linewidth=2,
                 label="Ideal 180° / 5 = 36°")
    axis.set_ylim(35.9998, 36.00015)
    axis.set_xticks(np.arange(1, 6))
    axis.set_xlabel("Physical disc interval")
    axis.set_ylabel("Measured local bend (degrees)")
    axis.set_title("Uniform-curvature distribution at the 180° endpoint")
    axis.legend(loc="upper right")
    axis.grid(axis="y", alpha=0.25)
    for bar, value in zip(bars, intervals):
        axis.text(
            bar.get_x() + bar.get_width() / 2, value + 0.000015,
            f"{value:.5f}", ha="center", va="bottom", fontsize=8,
        )
    fig.tight_layout()
    fig.savefig(ASSETS / "uniform_interval_validation_working.png", bbox_inches="tight")
    plt.close(fig)

    fig, axes = plt.subplots(1, 2, figsize=(9.4, 4.8), dpi=180,
                             subplot_kw={"projection": "polar"})
    rings = [
        (axes[0], [0, 120, 240], "Ring 1: one-third length", "#167d8d"),
        (axes[1], [180, 300, 60], "Ring 2: two-thirds length\n(180° set offset)", "#d6a84b"),
    ]
    for axis, angles, title, color in rings:
        radians = np.deg2rad(angles)
        axis.scatter(radians, np.ones(3), s=180, color=color, edgecolor="#17212b")
        for index, (angle, radian) in enumerate(zip(angles, radians), start=1):
            axis.text(radian, 1.25, f"G{index}\n{angle}°", ha="center", va="center")
        theta = np.linspace(0, 2 * np.pi, 300)
        axis.plot(theta, np.ones_like(theta), color="#44515e", linewidth=2)
        axis.set_ylim(0, 1.45)
        axis.set_yticklabels([])
        axis.set_xticklabels([])
        axis.grid(False)
        axis.set_title(title, pad=18, fontweight="bold")
    fig.suptitle("Six virtual strain gauges around the limb circumference", fontsize=16)
    fig.tight_layout()
    fig.savefig(ASSETS / "sensor_ring_layout_working.png", bbox_inches="tight")
    plt.close(fig)


class Deck:
    def __init__(self, document, context):
        self.document = document
        self.context = context
        self.pages = document.getDrawPages()
        self.graphic_provider = context.ServiceManager.createInstanceWithContext(
            "com.sun.star.graphic.GraphicProvider", context
        )
        self.slide_number = 0

    def new_slide(self, title, section=None):
        if self.slide_number == 0:
            page = self.pages.getByIndex(0)
        else:
            page = self.pages.insertNewByIndex(self.pages.getCount())
        page.Width = cm(SLIDE_W)
        page.Height = cm(SLIDE_H)
        self.rectangle(page, 0, 0, SLIDE_W, SLIDE_H, LIGHT, LIGHT)
        self.rectangle(page, 0, 0, 0.35, SLIDE_H, MAROON, MAROON)
        self.text(page, title, 1.15, 0.65, 30.7, 1.15, 24, MAROON, True)
        self.line(page, 1.15, 1.95, 32.2, 1.95, GOLD, 0.04)
        if section:
            self.text(page, section.upper(), 25.0, 0.25, 7.0, 0.35, 8, MID, True,
                      align=2)
        self.slide_number += 1
        self.text(page, f"Soft continuum limb research progress  •  {self.slide_number:02d}",
                  1.15, 18.45, 21, 0.28, 7.5, MID)
        self.text(page, "ETID / MSET research", 25.0, 18.45, 7.1, 0.28, 7.5, MID,
                  align=2)
        return page

    def text(self, page, content, x, y, w, h, size=18, color=DARK,
             bold=False, align=0, fill=None, margin=0.12):
        shape = self.document.createInstance("com.sun.star.drawing.TextShape")
        shape.Position = Point(cm(x), cm(y))
        shape.Size = Size(cm(w), cm(h))
        page.add(shape)
        shape.String = content
        shape.CharHeight = float(size)
        shape.CharColor = color
        shape.CharWeight = 150.0 if bold else 100.0
        shape.ParaAdjust = align
        shape.TextLeftDistance = cm(margin)
        shape.TextRightDistance = cm(margin)
        shape.TextUpperDistance = cm(margin)
        shape.TextLowerDistance = cm(margin)
        shape.LineStyle = 0
        if fill is not None:
            shape.FillStyle = 1
            shape.FillColor = fill
        else:
            shape.FillStyle = 0
        return shape

    def rectangle(self, page, x, y, w, h, fill, line=MID, radius=False):
        service = (
            "com.sun.star.drawing.RectangleShape"
            if not radius else "com.sun.star.drawing.RectangleShape"
        )
        shape = self.document.createInstance(service)
        shape.Position = Point(cm(x), cm(y))
        shape.Size = Size(cm(w), cm(h))
        shape.FillStyle = 1
        shape.FillColor = fill
        shape.LineColor = line
        shape.LineWidth = cm(0.02)
        if radius:
            shape.CornerRadius = cm(0.18)
        page.add(shape)
        return shape

    def line(self, page, x1, y1, x2, y2, color=MID, width=0.03):
        shape = self.document.createInstance("com.sun.star.drawing.LineShape")
        shape.Position = Point(cm(x1), cm(y1))
        shape.Size = Size(cm(x2 - x1), cm(y2 - y1))
        shape.LineColor = color
        shape.LineWidth = cm(width)
        page.add(shape)
        return shape

    def image(self, page, path, x, y, w, h, contain=True):
        path = Path(path)
        if contain:
            width_px, height_px = Image.open(path).size
            source_ratio = width_px / height_px
            target_ratio = w / h
            if source_ratio > target_ratio:
                fitted_h = w / source_ratio
                y += (h - fitted_h) / 2
                h = fitted_h
            else:
                fitted_w = h * source_ratio
                x += (w - fitted_w) / 2
                w = fitted_w
        shape = self.document.createInstance(
            "com.sun.star.drawing.GraphicObjectShape"
        )
        shape.Position = Point(cm(x), cm(y))
        shape.Size = Size(cm(w), cm(h))
        graphic = self.graphic_provider.queryGraphic((
            prop("URL", uno.systemPathToFileUrl(str(path.resolve()))),
        ))
        shape.Graphic = graphic
        shape.LineStyle = 0
        page.add(shape)
        return shape

    def bullet_list(self, page, bullets, x, y, w, line_height=1.0,
                    size=16, color=DARK):
        for index, bullet in enumerate(bullets):
            yy = y + index * line_height
            self.text(page, "●", x, yy + 0.04, 0.5, 0.45, size - 2, TEAL, True)
            self.text(page, bullet, x + 0.55, yy, w - 0.55, line_height,
                      size, color)

    def metric(self, page, value, label, x, y, w, accent=TEAL):
        self.rectangle(page, x, y, w, 2.25, WHITE, 0xD7D2CC, True)
        self.rectangle(page, x, y, 0.16, 2.25, accent, accent)
        self.text(page, value, x + 0.45, y + 0.28, w - 0.65, 0.75,
                  23, accent, True)
        self.text(page, label, x + 0.45, y + 1.18, w - 0.65, 0.65,
                  10.5, MID)


def build_deck(document, context):
    deck = Deck(document, context)

    page = deck.new_slide("Soft Continuum Limb: Research Progress Update", "overview")
    deck.text(page, "Progress after successful single-module position control",
              1.35, 3.0, 19.0, 1.35, 27, DARK, True)
    deck.text(page,
              "Six-disc constant-curvature simulation • hybrid torque control • "
              "virtual strain sensing • Wheatstone-bridge output • RViz reconstruction",
              1.35, 4.65, 18.5, 2.2, 17, MID)
    deck.image(page, ASSETS / "isaac_180deg_torque_working.png",
               20.2, 2.55, 12.3, 12.7)
    deck.rectangle(page, 1.35, 13.1, 17.9, 2.3, MAROON, MAROON, True)
    deck.text(page, "Current verified endpoint", 1.85, 13.45, 7.0, 0.45,
              11, WHITE, True)
    deck.text(page, "1.0 N·m  →  179.9999°", 1.85, 14.05, 12.0, 0.65,
              24, WHITE, True)
    deck.text(page, "September 2026", 1.35, 16.35, 8.0, 0.6, 13, MID)

    page = deck.new_slide("Starting Point and Scope of This Update", "milestone")
    deck.metric(page, "✓", "Single-module position control established", 1.2, 2.7, 9.2, GREEN)
    deck.metric(page, "6 discs", "Current reduced-order limb architecture", 11.1, 2.7, 9.2, TEAL)
    deck.metric(page, "180°", "Active maximum bend in both interfaces", 21.0, 2.7, 10.9, MAROON)
    deck.text(page, "Work completed after the baseline milestone", 1.25, 5.75,
              17.0, 0.7, 18, DARK, True)
    deck.bullet_list(page, [
        "Converted the twelve-disc normalization logic to a six-disc, five-interval model.",
        "Synchronized all physical intervals so the limb assumes one curve during motion.",
        "Added torque-commanded admittance while preserving position-control operation.",
        "Added two rings of three pose-derived virtual strain gauges and bridge voltages.",
        "Published robot_description and joint states for sensor-driven RViz visualization.",
        "Added reproducible regression tests and a continuously updated research record.",
    ], 1.3, 6.75, 30.2, 1.35, 15.5)

    page = deck.new_slide("Current Six-Disc Working Architecture", "simulation")
    deck.image(page, ASSETS / "isaac_straight_working.png", 1.15, 2.4, 17.4, 14.8)
    deck.text(page, "Working configuration", 19.2, 2.7, 11.5, 0.6, 18, MAROON, True)
    deck.bullet_list(page, [
        "Six physical discs: Disk_00 through Disk_05",
        "Five physical bending intervals",
        "Hanging base with active gravity compensation",
        "Direct runtime D6 joint per interval",
        "240 Hz physics and 60 Hz rendering",
        "Overdamped position drives: stiffness 6400, damping 240",
        "Twist locked; bend direction controlled by θ",
    ], 19.1, 3.8, 12.3, 1.45, 14.5)
    deck.text(page, "Captured from the current Isaac Sim working launch.",
              19.2, 15.3, 11.5, 0.8, 10.5, MID)

    page = deck.new_slide("From Position Control to Hybrid Torque Control", "control")
    deck.image(page, ASSETS / "torque_mapping_180_cap_working.png",
               1.0, 2.45, 19.2, 12.8)
    deck.text(page, "Implemented control law", 21.0, 2.75, 10.5, 0.6,
              17, MAROON, True)
    deck.text(page, "φeq = 180° · τc / 1.0 N·m", 21.0, 3.6, 10.5, 0.85,
              20, DARK, True, align=1, fill=WHITE)
    deck.bullet_list(page, [
        "0.1 N·m → 18°",
        "0.5 N·m → 90°",
        "1.0 N·m → 180°",
        "Commands beyond ±1.0 N·m are clipped",
        "2.0 N·m/s command slew limit",
        "Position commands are ignored while nonzero torque is active",
    ], 21.0, 5.0, 10.6, 1.45, 14.5)
    deck.text(page,
              "This is calibrated torque-commanded admittance—not raw open-loop torque "
              "and not a physical moment–curvature calibration.",
              21.0, 14.15, 10.5, 1.55, 11, RED, True)

    page = deck.new_slide("Constant-Curvature Motion Is Enforced Across the Limb", "validation")
    deck.image(page, ASSETS / "isaac_180deg_torque_working.png",
               1.05, 2.4, 15.0, 13.7)
    deck.image(page, ASSETS / "uniform_interval_validation_working.png",
               16.6, 2.45, 15.4, 10.1)
    deck.metric(page, "≈36° each", "Five local rotations at the 180° endpoint",
                17.1, 13.0, 7.0, TEAL)
    deck.metric(page, "0.0001°", "Measured torque-mapping tracking error",
                24.7, 13.0, 7.0, MAROON)
    deck.text(page,
              "The controller distributes one total bend uniformly; synchronized target "
              "slew prevents the former segment-by-segment transient.",
              16.8, 15.7, 14.8, 1.3, 12.5, MID)

    page = deck.new_slide("Six Virtual Strain Gauges", "sensing")
    deck.image(page, ASSETS / "sensor_ring_layout_working.png",
               1.0, 2.45, 16.9, 11.1)
    deck.text(page, "Placement", 18.7, 2.6, 6.0, 0.6, 17, MAROON, True)
    deck.bullet_list(page, [
        "Ring 1 at one-third length: 0°, 120°, 240°",
        "Ring 2 at two-thirds length: 180°, 300°, 60°",
        "Second ring uses the requested 180° set offset",
        "Readings derive from live disc poses—even during manual dragging",
    ], 18.7, 3.55, 13.0, 1.4, 14.5)
    deck.text(page, "Implemented surface-strain model", 18.7, 9.7, 10.5, 0.55,
              16, MAROON, True)
    deck.text(page, "ε(α) = r [−κx sin(α) + κy cos(α)]",
              18.7, 10.55, 12.3, 0.85, 18, DARK, True, align=1, fill=WHITE)
    deck.text(page,
              "The readings are kinematic, pose-derived estimates. Physical gauge bonding, "
              "material hysteresis, temperature drift, and calibration remain future work.",
              18.7, 12.25, 12.5, 2.1, 11.5, RED, True)

    page = deck.new_slide("Live Six-Channel Strain Response", "results")
    deck.image(page, ASSETS / "strain_six_channel_working.png",
               1.0, 2.35, 24.0, 13.9)
    deck.text(page, "Acquisition", 25.7, 2.8, 6.0, 0.5, 16, MAROON, True)
    deck.bullet_list(page, [
        "Captured from live ROS topics",
        "Torque stepped through 0, 0.5, and 1.0 N·m",
        "Two stations × three circumferential gauges",
        "Opposing signs distinguish tension and compression",
        "Signals remain available without a control command",
    ], 25.5, 3.7, 6.6, 1.65, 12.5)
    deck.text(page, "Simulated, pose-derived strain; not yet hardware validated.",
              25.6, 13.5, 6.2, 1.5, 10.5, RED, True)

    page = deck.new_slide("Wheatstone-Bridge Voltage Layer", "instrumentation")
    deck.image(page, ASSETS / "bridge_voltage_six_channel_working.png",
               1.0, 2.35, 24.0, 13.9)
    deck.text(page, "Nominal bridge model", 25.6, 2.65, 6.1, 0.8,
              14, MAROON, True)
    deck.bullet_list(page, [
        "350 Ω foil gauge",
        "Gauge factor GF = 2.0",
        "Quarter-bridge topology",
        "Excitation Vexc = 2.5 V",
        "Validity flags on separate ROS topics",
        "Non-finite model regions displayed at a marked 1.25 V boundary",
    ], 25.5, 3.75, 6.6, 1.45, 12.5)
    deck.text(page,
              "The voltage layer supports DAQ planning; it does not establish a purchased "
              "sensor’s survivability or experimental accuracy.",
              25.6, 13.2, 6.2, 2.0, 10.5, RED, True)

    page = deck.new_slide("ROS 2 and RViz Visualization Pipeline", "integration")
    boxes = [
        (1.3, "Isaac Sim\nsix-disc limb", MAROON),
        (7.9, "Live disc poses\nand commands", TEAL),
        (14.5, "Six strain +\nbridge channels", GOLD),
        (21.1, "Shape\nreconstruction", TEAL),
        (27.7, "RViz RobotModel\nand TF", MAROON),
    ]
    for x, label, color in boxes:
        deck.rectangle(page, x, 6.2, 4.8, 3.1, WHITE, color, True)
        deck.text(page, label, x + 0.2, 6.8, 4.4, 1.7, 15, color, True, align=1)
    for x in [6.25, 12.85, 19.45, 26.05]:
        deck.text(page, "→", x, 7.0, 1.3, 1.0, 28, MID, True, align=1)
    deck.bullet_list(page, [
        "robot_description is published at simulator launch.",
        "Joint states reconstruct the sensed limb rather than displaying a second physical Isaac limb.",
        "A static map → soft_limb_disk_00 transform supplies the RViz fixed frame.",
    ], 3.0, 11.2, 27.5, 1.45, 14.5)

    page = deck.new_slide("Verification Summary", "evidence")
    deck.metric(page, "179.9999°", "1.0 N·m endpoint", 1.2, 2.7, 7.2, MAROON)
    deck.metric(page, "PASS", "1.5 N·m request clipped to 1.0 N·m", 8.95, 2.7, 7.2, GREEN)
    deck.metric(page, "≈36°", "Every physical interval", 16.7, 2.7, 7.2, TEAL)
    deck.metric(page, "0.0001°", "Torque mapping error", 24.45, 2.7, 7.2, GOLD)
    deck.text(page, "Additional verified behavior", 1.3, 6.0, 11.5, 0.6,
              18, MAROON, True)
    deck.bullet_list(page, [
        "Position control still reaches the 180° endpoint.",
        "First-step X/Y targets are identical across all five physical intervals.",
        "The sixth disc is treated as the final disc—not as a midpoint from the old twelve-disc model.",
        "Syntax, topology, bridge-model, ROS build, Isaac regression, and LaTeX builds pass.",
    ], 1.3, 7.0, 19.0, 1.65, 14.5)
    deck.rectangle(page, 21.4, 6.0, 10.3, 8.3, WHITE, 0xD7D2CC, True)
    deck.text(page, "Research interpretation", 22.0, 6.55, 9.0, 0.6,
              17, MAROON, True)
    deck.text(page,
              "These results validate the implemented software mapping in unloaded, "
              "single-axis simulation. They do not yet validate material behavior, "
              "payload response, physical torque requirements, or real strain gauges.",
              22.0, 7.65, 9.0, 4.7, 14, DARK)

    page = deck.new_slide("What Changed in the Latest Iteration", "latest update")
    deck.text(page, "Previous development state", 1.4, 3.0, 13.5, 0.7,
              19, MID, True)
    deck.rectangle(page, 1.3, 4.0, 14.6, 8.8, WHITE, 0xD7D2CC, True)
    deck.bullet_list(page, [
        "Torque range temporarily extended to 1.5 N·m",
        "Accumulated bend measurement demonstrated 270°",
        "Useful as historical topology evidence",
        "Outside the intended active research range",
    ], 2.0, 4.8, 13.0, 1.65, 15)
    deck.text(page, "Current active working state", 17.5, 3.0, 13.5, 0.7,
              19, MAROON, True)
    deck.rectangle(page, 17.4, 4.0, 14.6, 8.8, WHITE, MAROON, True)
    deck.bullet_list(page, [
        "Maximum bend restored to ±180°",
        "Torque command capped at ±1.0 N·m",
        "Over-limit commands clamp safely and visibly",
        "Verifier checks requested vs. applied torque",
        "README, validation log, and research document synchronized",
    ], 18.1, 4.8, 13.0, 1.52, 15)
    deck.text(page,
              "Decision: retain the 270° result only as historical pre-cap evidence; "
              "use 180° as the active experimental boundary.",
              4.0, 14.25, 26.0, 1.45, 16, WHITE, True, align=1, fill=MAROON)

    page = deck.new_slide("Third Objective: Three Modules in Series", "soft_3_working")
    deck.image(page, ASSETS / "soft_3_working_snake_pose.png",
               1.1, 2.35, 13.7, 13.7)
    deck.text(page, "soft_3_working architecture", 15.7, 2.55, 14.8, 0.7,
              19, MAROON, True)
    deck.bullet_list(page, [
        "Three serial six-disc modules: 18 physical discs",
        "Five actuated intervals per module: 15 total",
        "Two fixed connectors transmit pose between modules",
        "The first disc is fixed in air; the chain hangs under gravity",
        "Three independent φ-torque commands",
        "Three independent θ bending directions",
        "Same synchronized constant-curvature target inside every module",
        "Source, launch, control, plotting, verification, and USD files use the soft_3_working name",
    ], 15.7, 3.55, 15.8, 1.30, 13.2)
    deck.text(page,
              "Live Isaac Sim capture using the Grey Studio light rig; overlapping "
              "discs reflect the commanded compound three-dimensional pose.",
              15.8, 14.2, 15.2, 1.5, 11, MID)

    page = deck.new_slide("Independent Three-Module Control: Verified", "validation")
    deck.metric(page, "90.0047°", "Module 1: 0.50 N·m, θ = 0°",
                1.2, 2.7, 9.8, MAROON)
    deck.metric(page, "134.9999°", "Module 2: 0.75 N·m, θ = 90°",
                11.7, 2.7, 9.8, TEAL)
    deck.metric(page, "179.9999°", "Module 3: 1.00 N·m, θ = −90°",
                22.2, 2.7, 9.8, GOLD)
    deck.text(page, "12-second headless regression", 1.4, 6.05, 13.0, 0.7,
              18, MAROON, True)
    deck.bullet_list(page, [
        "All five first-step interval targets matched within each module.",
        "Final-second ranges: 0.0001642°, 0.0000568°, 0.0000713°.",
        "Connector residual bends: 0.0000672° and 0.0000394°.",
        "Detected all 18 gauge publishers.",
        "Overall verifier result: PASS.",
    ], 1.4, 7.15, 20.0, 1.55, 14.5)
    deck.rectangle(page, 22.4, 6.1, 9.5, 8.2, WHITE, 0xD7D2CC, True)
    deck.text(page, "Research boundary", 23.0, 6.7, 8.2, 0.6,
              17, MAROON, True)
    deck.text(page,
              "This validates independent software commands, synchronized interval "
              "targets, connector rigidity, and numerical stability. It does not "
              "calibrate physical torque, material response, or payload capacity.",
              23.0, 7.8, 8.1, 4.8, 13.2, DARK)

    page = deck.new_slide("Minimum-Energy Horizontal Tip Circle", "Linked branch")
    deck.metric(page, "212.34 mm", "measured mean radius",
                1.2, 2.7, 9.8, MAROON)
    deck.metric(page, "0.71 mm", "height peak-to-peak",
                11.7, 2.7, 9.8, TEAL)
    deck.metric(page, "0.1254 N·m", "maximum module command",
                22.2, 2.7, 9.8, GOLD)
    deck.text(page, "Constrained constant-curvature solution", 1.4, 6.1,
              15.0, 0.7, 18, MAROON, True)
    deck.bullet_list(page, [
        "Minimizes 0.5 Σ wᵢτᵢ² subject to requested tip radius and height.",
        "All 15 bending intervals and both rigid connector spans are modeled.",
        "Optimized torques stay constant while the common bending plane rotates.",
        "Default radius: 212.5 mm = half of the 425 mm modeled limb length.",
        "Path height is 0.40 m; the 54 s period preserves the prior tip speed.",
        "Full revolution passed: 0.76 mm radial and 0.71 mm height variation.",
    ], 1.4, 7.15, 20.0, 1.4, 13.6)
    deck.rectangle(page, 22.4, 6.1, 9.5, 8.2, WHITE, 0xD7D2CC, True)
    deck.text(page, "Research boundary", 23.0, 6.7, 8.2, 0.6,
              17, MAROON, True)
    deck.text(page,
              "Energy is a normalized squared-command/elastic proxy. It is not "
              "electrical consumption, actuator work, or calibrated mechanical "
              "energy in joules.",
              23.0, 7.8, 8.1, 4.8, 13.2, DARK)

    page = deck.new_slide("Eighteen-Channel Bridge-Voltage Instrumentation", "sensing")
    deck.image(page, ASSETS / "soft_3_working_18_voltage.png",
               0.9, 2.25, 24.9, 14.25)
    deck.text(page, "Repeated sensing layout", 26.25, 2.55, 5.8, 0.75,
              15.5, MAROON, True)
    deck.bullet_list(page, [
        "Six gauges per module",
        "Two axial stations",
        "Three gauges per ring",
        "18 bridge-voltage channels",
        "18 validity flags",
        "Quarter bridge: 350 Ω, GF 2.0, 2.5 V excitation",
        "All 18 voltage graphs open automatically with the simulation launch",
        "Pose-derived readings remain available without a command",
    ], 26.1, 3.6, 6.0, 1.34, 11.5)
    deck.text(page,
              "Live voltage graph captured from /soft_snake/module_N/sensors/... topics.",
              26.2, 14.8, 5.8, 1.2, 10.5, MID)

    page = deck.new_slide("Twelve-Disc Quadruped: Hybrid Control", "integration")
    deck.metric(page, "5", "12-disc robot members", 1.2, 2.7, 9.8, MAROON)
    deck.metric(page, "11", "physical intervals per member",
                11.7, 2.7, 9.8, TEAL)
    deck.metric(page, "1 N·m → 180°", "command-admittance scale",
                22.2, 2.7, 9.8, GOLD)
    deck.text(page, "Stable original assembly with a new control interface", 1.4, 6.05,
              19.5, 0.7, 18, MAROON, True)
    deck.bullet_list(page, [
        "Working simulator regenerated directly from the old grounded quadruped.",
        "USD, height, positions, ±90° placement, attachments, and camera are retained.",
        "Left legs: net 180° axial rotation; right legs: net 360° after an additional 180°.",
        "Joint limits, friction, solver settings, and body lock are unchanged.",
        "Phi is a bounded torque-admittance command; theta remains held position.",
        "The base gets 1/11 of total bend; each later A/B joint gets 1/22.",
        "Torque is limited to ±1.0 N·m and slewed at 10.0 N·m/s.",
        "Immense-stiffness gains: roll 20M/42k; yaw 30M/51k.",
        "Rigid-body damping is 5.0 linear / 25.0 angular; neutral theta is 0°.",
        "The downward-bending standing posture uses positive torque on all four legs.",
        "Disc-orientation PI feedback compensates load: Kp 1.2, Ki 4.0/s.",
        "At <= 0.40 N·m, an unloaded leg clears PI memory and tracks direct equilibrium.",
        "Responsive playback: 120 Hz physics, render every 2 steps (60 Hz), 24/6 solver.",
        "+0.50 N·m: 5 s near target; 10 s final bends 89.34° to 89.95°.",
    ], 1.4, 7.1, 21.0, 1.15, 12.8)
    deck.rectangle(page, 23.3, 6.1, 8.6, 8.2, WHITE, 0xD7D2CC, True)
    deck.text(page, "Validation boundary", 23.9, 6.7, 7.4, 0.6,
              17, MAROON, True)
    deck.text(page,
              "The 1 N·m → 180° law is a simulated command mapping, not raw or "
              "calibrated physical torque. Leg-angle tracking is simulation-only; "
              "hardware validation and broad contact stability remain future tests. "
              "The next slide reports only a bounded quasi-static crawl.",
              23.9, 7.8, 7.2, 4.8, 13.0, DARK)

    page = deck.new_slide("COG-Aware Quasi-Static Crawl", "integration")
    deck.metric(page, "0.020 N·m/s", "hard walking torque-rate limit",
                1.2, 2.7, 9.8, MAROON)
    deck.metric(page, "30 Hz", "bend + foot feedback",
                11.7, 2.7, 9.8, TEAL)
    deck.metric(page, "15 samples", "required physical acknowledgement",
                22.2, 2.7, 9.8, GOLD)
    deck.text(page, "Measured support geometry gates every leg lift", 1.4, 6.05,
              19.5, 0.7, 18, MAROON, True)
    deck.bullet_list(page, [
        "30 Hz COG, distal-foot, and bend feedback evaluates each support triangle.",
        "Lift requires +20 mm margin; +5 mm in motion triggers recovery.",
        "Measured bend, foot motion, and COG speed confirm every phase.",
        "Godage et al. (IROS 2012) informed the static COG/foot-path structure.",
        "Their inverse dynamics were not copied; this model uses bounded local control.",
        "Slow commands use 20/6/20 s lift/swing/place S-curve ramps.",
        "A hard 0.020 N·m/s torque and 0.20°/s theta limit prevents command jumps.",
        "High-friction Disk_11 feet use μs/μd = 3.0/2.5 with max combine.",
        "Lift uses 0.30 N·m, 0.5° theta, and a 3 mm baby step.",
        "15 samples and COG speed <= 0.015 m/s are required.",
        "Final 8,000-step run: 11.4 mm reserve; lift safely refused.",
    ], 1.4, 7.1, 21.0, 1.2, 12.8)
    deck.rectangle(page, 23.3, 6.1, 8.6, 8.2, WHITE, 0xD7D2CC, True)
    deck.text(page, "Interpretation boundary", 23.9, 6.7, 7.4, 0.6,
              17, MAROON, True)
    deck.text(page,
              "The earlier walking claim was rejected after GUI collapse. The active "
              "controller prevents unsafe lift or recovers before the COG leaves the "
              "support triangle. This validates fail-safe gating, not repeatable walking; "
              "reliable stance/COG control remains open research.",
              23.9, 7.8, 7.2, 5.4, 12.6, DARK)

    page = deck.new_slide("Experimental Diagonal Trot", "integration")
    deck.bullet_list(page, [
        "Front-left + rear-right alternate with front-right + rear-left.",
        "Four-foot transfer holds separate diagonal motions.",
        "10 s lift/place, 6 s sweep; existing command rate limits remain.",
        "0.40 N m unload and 0.5 degree sweep are initial trial commands.",
        "COG-to-diagonal distance gates entry and recovery.",
        "Two point contacts do not provide a positive-area static support polygon.",
        "Foot height is a contact proxy; recovery returns to stance and latches.",
        "Stable dynamic trotting and forward locomotion remain unvalidated.",
    ], 1.4, 3.1, 29.0, 1.5, 16)

    page = deck.new_slide("Video reference crawl", "kinematics")
    deck.bullet_list(page, [
        "Godage et al. (2012), Figs. 6 and 8 inspired the standing and walking sequence.",
        "After a two-second rise, weight shifts blend across three-second swings.",
        "Rear left, front left, rear right and front right each advance 32 mm.",
        "The selected 18 mm lift and 12 s cycle are design settings.",
        "Variable-length circular arcs prescribe all disc poses in Isaac Sim.",
        "Contact stability and torque feasibility remain open questions.",
    ], 1.4, 3.1, 29.0, 1.5, 16)

    page = deck.new_slide("Dynamic crawl experiment", "integration")
    deck.bullet_list(page, [
        "PhysX integrates the existing 12-disc legs, body, gravity and ground contact.",
        "Opposing moments supplement the bend servos after initial settling.",
        "A 90 degree stance command adds 0.050 N m per interval.",
        "Measured center of gravity and foot forces govern the step sequence.",
        "An early trial tipped from 74 to 24 mm center-of-gravity height.",
        "Forward displacement during collapse is excluded from gait results.",
        "Repeatable locomotion remains unverified.",
    ], 1.4, 3.1, 29.0, 1.5, 16)

    page = deck.new_slide("Tracking the video reference in PhysX", "integration")
    deck.bullet_list(page, [
        "A standalone runner assembles the existing 12-disc limbs.",
        "The reference supplies a 32 mm advance and 18 mm lift target.",
        "Gravity and ground contact determine the actual disc positions.",
        "Torque-limited joint drives and opposing moments bend the legs.",
        "Contact force and foot height must both confirm clearance.",
        "Rear-left forward travel between contact transitions measured 29.9 mm.",
        "Pre-lift drift was 153 mm forward and 146 mm lateral.",
        "The front-left attempt did not complete. A full crawl remains unverified.",
    ], 1.4, 3.1, 29.0, 1.5, 16)

    page = deck.new_slide("Standing vibration in the dynamic crawl", "integration")
    deck.bullet_list(page, [
        "480 Hz physics, 32 position iterations and one velocity iteration.",
        "Linear damping 20 and angular damping 70 apply to the standalone runner.",
        "At 7–8 s, maximum disc center range along one axis was 1.34 mm.",
        "Sampling the same motion at 60 Hz gave a 0.11 mm range.",
        "Standing COG height decreased from 131.7 to 83.3 mm at 6 s.",
        "The headless test shows residual vibration above display frequency.",
    ], 1.4, 3.1, 29.0, 1.5, 16)

    page = deck.new_slide("Load-bearing stance", "integration")
    deck.bullet_list(page, [
        "Tripling the torque cap left the six-second baseline unchanged.",
        "The stand-only controller increases bend commands under load.",
        "Mean body height reached 153.1 mm at 12 seconds.",
        "All four feet carried load, ranging from 2.43 to 2.94 N.",
        "Measured bends of 95.9–101.8 degrees exceed the 90 degree goal.",
        "Maximum disc range during the last second was 1.35 mm at physics rate.",
    ], 1.4, 3.1, 29.0, 1.5, 16)

    page = deck.new_slide("Four-foot weight transfer", "integration")
    deck.bullet_list(page, [
        "Front-left, rear-left and rear-right feet define the target triangle.",
        "The front-right foot stays loaded throughout the trial.",
        "Reference body travel was 25.04 mm. COG travel reached 25.28 mm at 45 s.",
        "Hold continued from 19.07 to 45 s. Final margin was +19.02 mm.",
        "The cyan triangle follows three distal disc centers in 3D at 60 Hz.",
        "Front-right drift reached 19.56 mm at 45 s under a 20 mm limit.",
        "The next trial adds one front-right step after the transfer.",
    ], 1.4, 3.1, 29.0, 1.5, 16)

    page = deck.new_slide("One front-right step and rebalance", "integration")
    deck.bullet_list(page, [
        "Lift began at 19.07 s. Swing required low contact load and 8 mm of rise.",
        "The foot advanced 14.95 mm from swing onset to confirmed reloading.",
        "Final displacement from lift onset was 24.7 mm forward and 25.3 mm inward.",
        "After landing, all four feet defined the support polygon.",
        "At 37.03 s, clearance was 134.26 mm. Each foot carried 19.7–29.9%.",
        "The projected COG settled 12.6 mm from its original position.",
        "One 45 s headless trial. Lateral drift remains a limitation.",
    ], 1.4, 3.1, 29.0, 1.5, 16)

    page = deck.new_slide("Free-base torque-controlled crawl", "physics")
    deck.bullet_list(page, [
        "Four 12-disc chains use 44 torque-controlled hinges and four steering drives.",
        "PhysX integrates the free trunk under gravity and ground contact.",
        "Spherical pads gave 95.3 mm of travel in three cycles against a 96 mm plan.",
        "Net lateral drift measured 3.2 mm over the 36 s walking interval.",
        "All 12 mid-swing samples showed zero load and 9.4–12.6 mm clearance.",
        "Peak commanded bending torque was 0.895 N m per hinge.",
        "A separate four-step test with hemispherical pads advanced 30.3 mm.",
    ], 1.4, 3.1, 29.0, 1.5, 16)

    page = deck.new_slide("Continuous torque-controlled walking", "physics")
    deck.bullet_list(page, [
        "Baseline weight shifts continue through each three-second foot swing.",
        "The robot advanced 95.8 mm in 12 steps with 1.5 mm net lateral drift.",
        "The selected foot carried zero load at all 12 mid-swing samples.",
        "Trunk height range fell from 16.8 to 1.7 mm over seconds 8–17.",
        "Both trials used hemispherical pads. Sampling at 4 Hz can miss vibration.",
        "One-second steps raised average speed from 2.66 to 7.91 mm/s in simulation.",
        "The faster trial covered 94.9 mm in 12 steps with 3.0 mm lateral drift.",
    ], 1.4, 3.1, 29.0, 1.5, 16)

    page = deck.new_slide("Walking with 10 g discs", "physics")
    deck.bullet_list(page, [
        "Twelve discs give the rigid trunk and each leg a mass of 120 g.",
        "PhysX reported 600 g total. Nominal weight is 5.886 N.",
        "Trunk inertia accounts for disc spacing. Gait timing and gains are unchanged.",
        "The robot advanced 100.6 mm in 12 s, exceeding the plan by 4.6 mm.",
        "Lateral drift was 2.9 mm. Peak hinge torque command was 0.879 N m.",
        "All twelve swing midpoints showed zero load on the selected foot.",
    ], 1.4, 3.1, 29.0, 1.5, 16)

    page = deck.new_slide("Live center of gravity and support", "physics")
    deck.bullet_list(page, [
        "Green marks the mass center of all 49 links. Gold shows its projection.",
        "The cyan outline follows loaded pad centers at 60 Hz.",
        "Each of 12 mid-swing samples excluded the correct foot.",
        "The smallest sampled three-foot margin was 8.35 mm at 4 Hz logging.",
        "At 17 s the COG was 131.86 mm high and the trunk was 177.1 mm high.",
        "The gait runs independently of this geometric display.",
    ], 1.4, 3.1, 29.0, 1.5, 16)

    page = deck.new_slide("Pressure-assisted walking", "physics")
    deck.image(page, ROOT / "cog_path_working.png", 1., 2.5, 22., 12.)
    deck.bullet_list(page, [
        "Three pressures per leg generate a bending moment.",
        "Shape feedback and gravity compensation remain active.",
        "Three cycles moved the COG 100.2 mm forward.",
        "Removing mean travel reveals a figure eight.",
        "Hardware calibration is pending.",
    ], 23.6, 3., 8.7, 2.55, 14)

    page = deck.new_slide("Next Research Steps", "forward plan")
    steps = [
        ("01", "Physical gauge selection", "Choose a commercial gauge, substrate, adhesive, and temperature compensation strategy."),
        ("02", "Bench calibration", "Measure real strain and bridge voltage against known curvature and loading."),
        ("03", "Independent shape validation", "Compare reconstructed curvature with motion capture or vision—not the same pose source."),
        ("04", "Loaded and directional trials", "Repeat across θ, negative torque, payloads, disturbances, and repeated cycles."),
        ("05", "Uncertainty and statistics", "Report repeatability, hysteresis, drift, confidence intervals, and failure limits."),
    ]
    for index, (number, title, detail) in enumerate(steps):
        y = 2.65 + index * 2.75
        deck.rectangle(page, 1.3, y, 2.0, 1.75, MAROON, MAROON, True)
        deck.text(page, number, 1.35, y + 0.38, 1.9, 0.7, 21, WHITE, True, align=1)
        deck.text(page, title, 3.8, y + 0.12, 7.2, 1.25,
                  14.5, MAROON, True)
        deck.text(page, detail, 11.4, y + 0.12, 19.9, 1.3,
                  12.0, DARK)

    page = deck.new_slide("Current Outcome", "conclusion")
    deck.text(page, "A reproducible six-disc research platform now connects",
              2.0, 3.1, 29.5, 0.9, 25, MAROON, True, align=1)
    outcomes = [
        ("CONTROL", "Position + torque admittance + minimum-energy circle"),
        ("SHAPE", "Synchronized five-interval constant-curvature target"),
        ("SENSING", "Six pose-derived strain channels + bridge voltages"),
        ("INTEGRATION", "Five-member quadruped + bounded COG-aware crawl"),
        ("EVIDENCE", "Automated tests and research documentation"),
    ]
    for index, (heading, detail) in enumerate(outcomes):
        y = 5.0 + index * 2.05
        deck.text(page, heading, 4.0, y, 6.0, 0.55, 12, TEAL, True)
        deck.text(page, detail, 10.2, y - 0.08, 19.0, 0.7, 17, DARK)
        if index < len(outcomes) - 1:
            deck.line(page, 4.0, y + 1.05, 29.2, y + 1.05, 0xD7D2CC, 0.02)
    deck.text(page,
              "Active boundary: ±1.0 N·m and ±180°  •  Next milestone: physical sensor calibration",
              3.0, 16.3, 27.5, 1.0, 16, WHITE, True, align=1, fill=MAROON)


def main():
    required = [
        ASSETS / "isaac_straight_working.png",
        ASSETS / "isaac_180deg_torque_working.png",
        ASSETS / "strain_six_channel_working.png",
        ASSETS / "bridge_voltage_six_channel_working.png",
        ASSETS / "soft_3_working_snake_pose.png",
        ASSETS / "soft_3_working_18_voltage.png",
    ]
    missing = [str(path) for path in required if not path.exists()]
    if missing:
        raise FileNotFoundError("Missing captured assets: " + ", ".join(missing))

    make_validation_figures()
    process, context = connect_office()
    document = None
    try:
        desktop = context.ServiceManager.createInstanceWithContext(
            "com.sun.star.frame.Desktop", context
        )
        document = desktop.loadComponentFromURL(
            "private:factory/simpress", "_blank", 0, ()
        )
        build_deck(document, context)
        document.storeAsURL(
            uno.systemPathToFileUrl(str(ODP_PATH.resolve())),
            (prop("FilterName", "impress8"),),
        )
        document.storeToURL(
            uno.systemPathToFileUrl(str(PPTX_PATH.resolve())),
            (prop("FilterName", "Impress Office Open XML"),),
        )
        document.storeToURL(
            uno.systemPathToFileUrl(str(PDF_PATH.resolve())),
            (prop("FilterName", "impress_pdf_Export"),),
        )
        print(f"Created {PPTX_PATH}")
        print(f"Created {ODP_PATH}")
        print(f"Created {PDF_PATH}")
    finally:
        if document is not None:
            document.close(True)
        process.terminate()
        try:
            process.wait(timeout=5)
        except subprocess.TimeoutExpired:
            process.kill()


if __name__ == "__main__":
    main()
