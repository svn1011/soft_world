from docx import Document
from docx.enum.section import WD_SECTION
from docx.enum.table import WD_CELL_VERTICAL_ALIGNMENT, WD_TABLE_ALIGNMENT
from docx.enum.text import WD_ALIGN_PARAGRAPH
from docx.oxml import OxmlElement
from docx.oxml.ns import qn
from docx.shared import Inches, Pt, RGBColor


OUTPUT = "research_documentation/Savin_Seneviratne_Quadruped_IsaacSim_Progress_Report.docx"
NAVY = "17365D"
BLUE = "2F75B5"
LIGHT_BLUE = "D9EAF7"
LIGHT_GRAY = "F2F2F2"
MID_GRAY = "D9E1F2"


def set_cell_shading(cell, fill):
    tc_pr = cell._tc.get_or_add_tcPr()
    shd = tc_pr.find(qn("w:shd"))
    if shd is None:
        shd = OxmlElement("w:shd")
        tc_pr.append(shd)
    shd.set(qn("w:fill"), fill)


def set_cell_margins(cell, top=90, start=110, bottom=90, end=110):
    tc = cell._tc
    tc_pr = tc.get_or_add_tcPr()
    tc_mar = tc_pr.first_child_found_in("w:tcMar")
    if tc_mar is None:
        tc_mar = OxmlElement("w:tcMar")
        tc_pr.append(tc_mar)
    for tag, value in (("top", top), ("start", start), ("bottom", bottom), ("end", end)):
        node = tc_mar.find(qn("w:" + tag))
        if node is None:
            node = OxmlElement("w:" + tag)
            tc_mar.append(node)
        node.set(qn("w:w"), str(value))
        node.set(qn("w:type"), "dxa")


def set_repeat_table_header(row):
    tr_pr = row._tr.get_or_add_trPr()
    tbl_header = OxmlElement("w:tblHeader")
    tbl_header.set(qn("w:val"), "true")
    tr_pr.append(tbl_header)


def prevent_row_split(row):
    tr_pr = row._tr.get_or_add_trPr()
    cant_split = OxmlElement("w:cantSplit")
    tr_pr.append(cant_split)


def add_page_number(paragraph):
    paragraph.alignment = WD_ALIGN_PARAGRAPH.LEFT
    paragraph.add_run("Soft Quadruped Progress Report")
    tab = OxmlElement("w:ptab")
    for attr, val in (("alignment", "right"), ("relativeTo", "margin"), ("leader", "none")):
        tab.set(qn("w:" + attr), val)
    paragraph.add_run()._r.append(tab)
    field = OxmlElement("w:fldSimple")
    field.set(qn("w:instr"), "PAGE")
    paragraph._p.append(field)


def add_bullet(doc, text, level=0):
    p = doc.add_paragraph(style="List Bullet" if level == 0 else "List Bullet 2")
    p.add_run(text)
    return p


def add_numbered(doc, text):
    p = doc.add_paragraph(style="List Number")
    p.add_run(text)
    return p


def add_table(doc, headers, rows, widths=None):
    table = doc.add_table(rows=1, cols=len(headers))
    table.alignment = WD_TABLE_ALIGNMENT.CENTER
    table.style = "Table Grid"
    hdr = table.rows[0]
    set_repeat_table_header(hdr)
    prevent_row_split(hdr)
    for i, header in enumerate(headers):
        cell = hdr.cells[i]
        set_cell_shading(cell, NAVY)
        set_cell_margins(cell)
        cell.vertical_alignment = WD_CELL_VERTICAL_ALIGNMENT.CENTER
        p = cell.paragraphs[0]
        p.paragraph_format.space_after = Pt(0)
        r = p.add_run(header)
        r.bold = True
        r.font.color.rgb = RGBColor(255, 255, 255)
        if widths:
            cell.width = Inches(widths[i])
    for r_idx, values in enumerate(rows):
        row = table.add_row()
        prevent_row_split(row)
        for i, value in enumerate(values):
            cell = row.cells[i]
            set_cell_margins(cell)
            cell.vertical_alignment = WD_CELL_VERTICAL_ALIGNMENT.TOP
            if r_idx % 2 == 1:
                set_cell_shading(cell, LIGHT_GRAY)
            p = cell.paragraphs[0]
            p.paragraph_format.space_after = Pt(0)
            p.add_run(str(value))
            if widths:
                cell.width = Inches(widths[i])
    doc.add_paragraph().paragraph_format.space_after = Pt(0)
    return table


doc = Document()
section = doc.sections[0]
section.top_margin = Inches(0.75)
section.bottom_margin = Inches(0.7)
section.left_margin = Inches(0.85)
section.right_margin = Inches(0.85)

styles = doc.styles
styles["Normal"].font.name = "Times New Roman"
styles["Normal"].font.size = Pt(11)
styles["Normal"].paragraph_format.line_spacing = 1.08
styles["Normal"].paragraph_format.space_after = Pt(5)
for name in ("Title", "Heading 1", "Heading 2", "List Bullet", "List Bullet 2", "List Number"):
    styles[name].font.name = "Times New Roman"
styles["Title"].font.size = Pt(20)
styles["Title"].font.bold = True
styles["Title"].font.color.rgb = RGBColor.from_string(NAVY)
for border in styles["Title"].element.xpath("./w:pPr/w:pBdr/w:bottom"):
    border.set(qn("w:val"), "nil")
styles["Heading 1"].font.size = Pt(15)
styles["Heading 1"].font.bold = True
styles["Heading 1"].font.color.rgb = RGBColor.from_string(NAVY)
styles["Heading 1"].paragraph_format.space_before = Pt(10)
styles["Heading 1"].paragraph_format.space_after = Pt(4)
styles["Heading 1"].paragraph_format.keep_with_next = True
styles["Heading 2"].font.size = Pt(12)
styles["Heading 2"].font.bold = True
styles["Heading 2"].font.color.rgb = RGBColor.from_string(BLUE)
styles["Heading 2"].paragraph_format.space_before = Pt(7)
styles["Heading 2"].paragraph_format.space_after = Pt(3)
styles["Heading 2"].paragraph_format.keep_with_next = True

footer = section.footer.paragraphs[0]
footer.style = styles["Footer"]
footer.runs.clear()
add_page_number(footer)
for run in footer.runs:
    run.font.name = "Times New Roman"
    run.font.size = Pt(9)
    run.font.color.rgb = RGBColor(89, 89, 89)

title = doc.add_paragraph(style="Title")
title.alignment = WD_ALIGN_PARAGRAPH.CENTER
title.add_run("Student Progress Report\n")
sub = title.add_run("Soft Quadruped Robot in NVIDIA Isaac Sim")
sub.font.size = Pt(17)
sub.font.color.rgb = RGBColor.from_string(BLUE)

meta = add_table(
    doc,
    ["Report detail", "Information"],
    [
        ("Student", "Savin Seneviratne"),
        ("Principal Investigator", "Dr. Isuru Godage"),
        ("Status date", "December 13, 2026"),
        ("Platform", "ROS 2 Humble, NVIDIA Isaac Sim 4.5.0, SoftWorld package"),
        ("Scope", "Simulation, control, feedback, and early quasi-static locomotion of a soft quadruped"),
    ],
    [1.7, 5.0],
)

doc.add_heading("1. Executive summary", level=1)
doc.add_paragraph(
    "I have progressed the Isaac Sim model from a commandable soft-quadruped assembly to a feedback-instrumented platform that can hold a regulated standing bend and execute guarded, sequential leg actions. The active robot uses a locked soft body and four 12-disc continuum limbs, hybrid torque-to-bend commands, measured bend feedback, whole-robot center-of-gravity (COG) estimation, foot-position feedback, and a COG-aware crawl controller."
)
doc.add_paragraph(
    "The strongest completed result is stable bounded simulation of all four legs near a 90-degree standing target: the recorded maximum final error was 1.80 degrees in a 10-second trial, and later tuning retained sub-degree steady-state error in the tested state. Locomotion work has also demonstrated feedback-confirmed lift, swing, place, and reload for individual legs without timer-only phase advancement. The latest single-publisher trial completed one full front-left leg sequence and began the front-right lift before normal shutdown."
)
doc.add_paragraph(
    "The current evidence supports controlled quasi-static leg sequencing in simulation. It does not yet establish a repeatable four-leg gait, dynamic stability, terrain robustness, hardware performance, or physical torque calibration. My next priority is therefore a controlled, repeatable four-leg crawl experiment with synchronized logs and quantitative stability metrics."
)

doc.add_heading("2. Research objective and current system", level=1)
doc.add_paragraph(
    "The project objective is to develop and evaluate a soft quadruped in Isaac Sim whose continuum limbs can be commanded, measured, and coordinated for stable locomotion. The present work focuses on a simulation architecture that is sufficiently observable and reproducible to support later controller development and hardware-informed validation."
)
add_table(
    doc,
    ["Subsystem", "Current implementation", "Research purpose"],
    [
        ("Robot model", "Locked soft body with four 12-disc, 11-interval continuum legs", "Retains the established grounded quadruped geometry and compliant limb topology."),
        ("Actuation interface", "Phi torque mapped to a slewed equilibrium bend; theta held as a direction command", "Provides a practical hybrid command interface while retaining explicit direction control."),
        ("Standing regulation", "Filtered measured bend with bounded PI compensation", "Rejects gravity/contact bias and tracks the commanded standing curvature."),
        ("State feedback", "Leg bends, four distal foot centers, leg-base poses, and mass-weighted COG at 30 Hz", "Enables phase confirmation and support-region checks from measured simulation state."),
        ("Locomotion controller", "Adaptive support selection with shift, lift, swing, place, reload, and recovery states", "Prevents open-loop timer progression and gates motion using stability and foot-motion evidence."),
        ("Simulation rate", "120 Hz physics and 60 Hz rendering", "Reduces GUI workload while preserving bounded headless verification behavior."),
    ],
    [1.25, 2.75, 2.7],
)

doc.add_heading("3. Progress completed", level=1)
doc.add_heading("3.1 Quadruped integration and command path", level=2)
add_bullet(doc, "Integrated the active five-member, 12-disc quadruped into a dedicated Isaac Sim launch, simulator, and controller workflow while preserving the established geometry and attachment topology.")
add_bullet(doc, "Implemented independent commands for the body and four legs, with torque commands clipped to ±1.0 N·m and mapped by the simulation admittance law so that 1.0 N·m requests 180 degrees of total bend.")
add_bullet(doc, "Aligned the limb mounting and command conventions so that positive torque on all four legs produces the intended downward-bending standing posture with neutral theta equal to zero.")
add_bullet(doc, "Reduced the simulation from 240 Hz physics to 120 Hz and scheduled rendering at 60 Hz to improve interactive responsiveness.")

doc.add_heading("3.2 Closed-loop standing control", level=2)
add_bullet(doc, "Added measured total bend for each leg by accumulating relative rotations across the 12 disc orientations.")
add_bullet(doc, "Implemented a filtered, bounded PI outer loop that adjusts the internal equilibrium target while preserving the external torque-to-bend command convention.")
add_bullet(doc, "Introduced high-stiffness, high-damping drive tuning for a fast, pressure-like simulated response. These gains are a control approximation and are not identified pneumatic or elastomeric material parameters.")

doc.add_heading("3.3 Feedback-aware quasi-static crawl", level=2)
add_bullet(doc, "Published mass-weighted COG, ordered foot centers, measured leg bends, and measured leg-base poses for controller feedback.")
add_bullet(doc, "Implemented adaptive three-foot support evaluation and selected-leg sequencing through shift, lift, swing, place, reload, and recovery phases.")
add_bullet(doc, "Replaced timer-only phase completion with feedback confirmation. A phase advances only after repeated samples confirm the requested bend, foot displacement, foot height, and a sufficiently quiet COG.")
add_bullet(doc, "Added zero-slope command ramps and hard rate limits of 0.020 N·m/s for torque and 0.20 degrees/s for theta to avoid abrupt equilibrium changes in the compliant limbs.")
add_bullet(doc, "Added a measured continuum-foot trajectory, bounded 12 mm COG shift, local stance corrections, and a 20-field diagnostic state message containing desired foot position, Cartesian error, and active COG shift.")
add_bullet(doc, "Identified and removed a stale second walking-controller process that had been publishing conflicting obsolete commands. The pre-run procedure now requires verifying that only one walking controller is active.")

doc.add_heading("4. Verification results", level=1)
doc.add_paragraph(
    "The following results come from the retained validation record and bounded Isaac Sim runs. They are software/simulation results, not hardware measurements."
)
add_table(
    doc,
    ["Test", "Recorded result", "Interpretation"],
    [
        ("Topology and command integration", "Headless startup and live-command runs completed without missing prims/joints, ROS publisher failures, Python exceptions, or segmentation faults.", "The quadruped model and command path are integrated and executable."),
        ("All-leg 90-degree standing bend", "Final bends: 90.85°, 90.64°, 91.80°, and 91.61°; maximum absolute final error 1.80° in the recorded 10 s trial.", "Closed-loop compensation regulates all four limbs near the requested standing curvature."),
        ("Pressure-like tuning", "Recorded final errors below 0.43° in the tested bounded run, with small final-second angle ranges.", "The accepted high-gain tuning held the tested equilibrium without numerical instability."),
        ("COG-gated crawl integration", "20 s at 120 Hz; five lift/swing/place/reload cycles; zero forced support-gate bypasses; final bends 89.30°, 88.46°, 90.33°, 90.21°.", "The controller can coordinate bounded quasi-static actions while retaining support checks."),
        ("Slow feedback-confirmed sequence", "60 s at 120 Hz; one complete front-right sequence; front-left lift and swing confirmed; no timer-only advance; normal Isaac exit.", "Rate limiting and measured phase confirmation work in headless simulation."),
        ("Latest single-publisher validation", "12,000 simulation steps; front-left lift/swing/place/reload completed; front-right selected and lift entered; normal shutdown; build and compilation checks passed.", "One full leg action is validated without conflicting publishers; a full four-leg cycle remains open."),
    ],
    [1.45, 2.65, 2.6],
)

doc.add_heading("5. Problems identified and engineering decisions", level=1)
add_table(
    doc,
    ["Observed problem", "Decision or correction"],
    [
        ("Support-leg phi torque was initially treated like direct vertical force.", "Rejected this interpretation because phi torque commands curvature equilibrium, not normal contact force; retained standing torque and used a small bounded theta/COG shift."),
        ("Timer-driven labels could advance before visible leg motion completed.", "Made time values minimum observation periods only and required consecutive measured confirmations."),
        ("Placement oscillated between low- and high-bend states.", "Reset bend-loop integral memory when the requested equilibrium changes by more than one degree."),
        ("Analytical absolute IK produced large lateral divergence under mounted load.", "Replaced it with calibrated loaded-pose geometry and bounded local corrections."),
        ("The unloaded leg bounced when weight-bearing PI compensation remained active.", "Separated loaded and unloaded regimes and cleared the airborne-leg integrator."),
        ("A stale walking controller published conflicting commands.", "Terminated only the stale process and added a mandatory single-publisher pre-run check."),
    ],
    [2.55, 4.15],
)

doc.add_heading("6. Current limitations", level=1)
add_bullet(doc, "A complete, repeatable four-leg gait cycle has not yet been demonstrated under the active controller.")
add_bullet(doc, "The reported crawl is quasi-static and bounded; dynamic gait stability and recovery from significant disturbances are unverified.")
add_bullet(doc, "The present support-margin tolerances are permissive for a compliant discretized model and must not be interpreted as conventional rigid-body stability margins.")
add_bullet(doc, "The torque-to-bend interface is a calibrated simulation admittance, not raw physical torque control or a hardware actuator calibration.")
add_bullet(doc, "The high stiffness and damping values approximate a pressurized response but do not represent a validated pneumatic, hyperelastic, or fluid-dynamic model.")
add_bullet(doc, "Terrain variation, payloads, repeated-trial statistics, energy consumption, and sim-to-real transfer have not yet been established.")

doc.add_heading("7. Proposed next work", level=1)
add_numbered(doc, "Demonstrate at least three complete four-leg crawl cycles using one verified controller process and a fixed gait configuration.")
add_numbered(doc, "Record synchronized ROS data for COG, support margin, foot trajectories, leg bends, commands, phase state, and simulation time; preserve the exact Git revision and USD hashes.")
add_numbered(doc, "Define quantitative success criteria before testing: phase-completion rate, minimum support margin, foot-placement error, COG speed, bend error, cycle time, and trial-to-trial variation.")
add_numbered(doc, "Run repeated trials across initial pose, contact friction, payload, and small disturbances to separate controller repeatability from a single favorable run.")
add_numbered(doc, "Tighten support thresholds gradually and compare the measured support polygon with the compliant contact behavior observed in Isaac Sim.")
add_numbered(doc, "After repeatable simulation results, identify a hardware-relevant actuator/material model and design a limited sim-to-real validation plan.")

doc.add_heading("8. Guidance requested from the PI", level=1)
doc.add_paragraph(
    "I would appreciate guidance on whether the immediate research emphasis should be (1) completing and statistically validating the four-leg quasi-static crawl, (2) improving the physical fidelity of the soft-limb actuation model, or (3) beginning a reduced hardware-validation study. My recommendation is to first complete the repeatable four-leg simulation dataset, because it will provide a defensible baseline for either modeling or hardware work."
)

evidence_heading = doc.add_heading("9. Evidence and reproducibility record", level=1)
evidence_heading.paragraph_format.page_break_before = True
add_table(
    doc,
    ["Repository item", "Role in this report"],
    [
        ("README.md, Soft quadruped and COG-aware static crawl sections", "Current operating architecture, commands, active parameters, and stated limits."),
        ("research_documentation/validation_record_working.txt", "Dated development decisions and retained bounded-test results."),
        ("research_documentation/soft_world_research_working.tex", "Research narrative, limitations, references, and active-file map."),
        ("scripts/soft_quadraped_grounded_working.py", "Isaac Sim model, hybrid drive behavior, feedback publication, and COG/foot measurements."),
        ("scripts/control_quadraped_working.py", "Manual standing and independent limb-command interface."),
        ("scripts/control_quadraped_walk_working.py", "Adaptive, COG-aware, feedback-gated crawl controller."),
        ("launch/soft_quadraped_working.launch.py", "Active ROS 2/Isaac Sim launch definition."),
    ],
    [3.25, 3.45],
)
doc.add_paragraph(
    "Note: The report intentionally distinguishes completed simulation evidence from planned experiments. Numerical results should be reproduced from a clean single-controller run before publication or comparison with hardware."
)

props = doc.core_properties
props.title = "Student Progress Report: Soft Quadruped Robot in NVIDIA Isaac Sim"
props.subject = "Research progress report submitted to Dr. Isuru Godage"
props.author = "Savin Seneviratne"
props.keywords = "Isaac Sim, soft quadruped, continuum robot, COG, quasi-static crawl"
doc.save(OUTPUT)
print(OUTPUT)
