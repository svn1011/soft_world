# Final Data course project analysis

This folder contains a reproducible statistical analysis of the SoftWorld
`Final Data.xlsx` workbook. It covers descriptive statistics, linear
regression, paired t-tests, factorial ANCOVA, a blocked ANOVA of absolute
tracking error, regression diagnostics, bridge-voltage validity, and a
constant-curvature comparison between the two sensor rings.

Run from the repository root:

```bash
python3 analysis/final_data_course_project/analyze_final_data.py
```

The script searches for `research_data_working/Final Data.xlsx`. When that
file is absent from the current checkout, it reads the same workbook directly
from the local `Data-Collection` Git branch. The source workbook is never
modified.

Generated material is written under `results/`:

- `final_report.md`: course-project report with methods, results, conclusion,
  and limitations;
- CSV files: cleaned cases and every statistical result table;
- `figures/`: publication-ready plots used by the report.

Additional final deliverables are:

- `SoftWorld_Final_Data_Analysis.xlsx`: one consolidated workbook with 22
  worksheets containing the original data, cleaned data, statistical analyses,
  literature metadata, conclusions, and six dedicated graph tabs;
- `report/softworld_data_analysis_report.tex`: professional LaTeX report;
- `report/references.bib`: peer-reviewed references cited in the report; and
- `report/softworld_data_analysis_report.pdf`: compiled 14-page report.

Rebuild the consolidated workbook after regenerating the analysis:

```bash
python3 analysis/final_data_course_project/build_consolidated_workbook.py
```

The workbook builder uses LibreOffice in headless mode to embed the figures.
To rebuild the PDF:

```bash
cd analysis/final_data_course_project/report
pdflatex -interaction=nonstopmode -halt-on-error softworld_data_analysis_report.tex
bibtex softworld_data_analysis_report
pdflatex -interaction=nonstopmode -halt-on-error softworld_data_analysis_report.tex
pdflatex -interaction=nonstopmode -halt-on-error softworld_data_analysis_report.tex
```

Required Python packages are NumPy, SciPy, and Matplotlib. No Excel, pandas,
openpyxl, or statsmodels installation is required.
