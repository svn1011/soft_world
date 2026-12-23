# SoftWorld walking study

[Read the report](soft_world_research_working.pdf) or edit the
[LaTeX source](soft_world_research_working.tex). The report covers the
free-base quadruped, its 44 torque-controlled bend joints and four
position-controlled steering joints, and the one- and three-second gait trials.
The current 600 g model is recorded in `disc10_walk_trial_working.csv`.
The earlier cadence comparison used a 1.216 kg robot.

## Build the report

From the repository root, run

```bash
cd research_documentation
latexmk -pdf -interaction=nonstopmode -halt-on-error soft_world_research_working.tex
```

For Overleaf, import `walking_overleaf_working.zip` or upload the source and seven figure PDFs together
at the project root. Select soft_world_research_working.tex as the main
document and compile with pdfLaTeX. The bibliography is embedded.

- geometry_working.pdf
- gait_plan_working.pdf
- trunk_motion_working.pdf
- foot_loads_working.pdf
- disc10_trunk_working.pdf
- disc10_pads_working.pdf
- support_margin_working.pdf

## Verify the analysis

Run these commands from the repository root with Python, NumPy and Matplotlib.

```bash
python3 -m unittest discover -s test -p 'test_torque_gait_working.py'
python3 research_documentation/walking_figures_working.py
```

The figure script reads the current planner and three continuous trial
CSVs. It checks the recorded time grid, swing order and midpoint loads.
Figure 3 compares the two original 1.216 kg trials. Figures 4–6 show
foot loads, trunk motion and foot heights for the 600 g trial.
Figure 7 combines the measured COG and margins in support_trial_working.csv
with the verified matching trunk trajectory.
The CSVs contain rounded observations recorded at 4 Hz. Keep them unchanged
and save new trials under distinct names. See validation_record_working.txt
for the peak torque and historical tests.

The [previous report](archive_working/soft_world_research_working.pdf)
and its LaTeX source retain the hanging-limb, virtual strain sensing,
three-module trajectory and earlier quadruped studies.
