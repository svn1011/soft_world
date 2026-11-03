#!/usr/bin/env python3

"""Build one formatted XLSX workbook containing data, analyses, and graphs."""

from __future__ import annotations

import argparse
import math
import os
from pathlib import Path
import shutil
import socket
import subprocess
import tempfile
import time

import uno
from com.sun.star.awt import Point, Size
from com.sun.star.beans import PropertyValue

from analyze_final_data import (
    DEFAULT_DATASET,
    active_records,
    additive_anova,
    ancova_analysis,
    curvature_records,
    descriptive_tables,
    diagnostics,
    dictionaries,
    paired_tests,
    read_xlsx,
    regression_table,
    voltage_validity,
    workbook_bytes,
)


def property_value(name, value):
    item = PropertyValue()
    item.Name = name
    item.Value = value
    return item


def rows_from_dicts(rows):
    if not rows:
        return []
    headers = list(rows[0].keys())
    return [headers] + [[row.get(header) for header in headers] for row in rows]


def normalized_cell(value):
    if value is None:
        return ""
    if isinstance(value, bool):
        return "TRUE" if value else "FALSE"
    if isinstance(value, (int, float)):
        number = float(value)
        return number if math.isfinite(number) else ""
    return str(value)


def rectangular(rows):
    if not rows:
        return [[""]]
    width = max(len(row) for row in rows)
    return [
        [normalized_cell(value) for value in row] + [""] * (width - len(row))
        for row in rows
    ]


def available_port():
    with socket.socket(socket.AF_INET, socket.SOCK_STREAM) as stream:
        stream.bind(("127.0.0.1", 0))
        return stream.getsockname()[1]


def connect_office(port, profile):
    command = [
        "libreoffice", "--headless", "--nologo", "--nodefault",
        "--nofirststartwizard", "--norestore",
        f"-env:UserInstallation={uno.systemPathToFileUrl(str(profile))}",
        f"--accept=socket,host=127.0.0.1,port={port};urp;StarOffice.ServiceManager",
    ]
    process = subprocess.Popen(
        command, stdout=subprocess.DEVNULL, stderr=subprocess.PIPE,
    )
    local_context = uno.getComponentContext()
    local_manager = local_context.ServiceManager
    resolver = local_manager.createInstanceWithContext(
        "com.sun.star.bridge.UnoUrlResolver", local_context
    )
    deadline = time.monotonic() + 30.0
    last_error = None
    while time.monotonic() < deadline:
        if process.poll() is not None:
            error = process.stderr.read().decode("utf-8", errors="replace")
            raise RuntimeError(f"LibreOffice exited before connection: {error}")
        try:
            context = resolver.resolve(
                f"uno:socket,host=127.0.0.1,port={port};urp;StarOffice.ComponentContext"
            )
            return process, context
        except Exception as error:  # UNO raises implementation-specific exceptions.
            last_error = error
            time.sleep(0.2)
    process.terminate()
    raise RuntimeError(f"Timed out connecting to LibreOffice: {last_error}")


def write_sheet(document, sheet, rows):
    data = rectangular(rows)
    height = len(data)
    width = len(data[0])
    target = sheet.getCellRangeByPosition(0, 0, width - 1, height - 1)
    target.setDataArray(tuple(tuple(row) for row in data))

    header = sheet.getCellRangeByPosition(0, 0, width - 1, 0)
    header.CharWeight = 150.0
    header.CharColor = 0xFFFFFF
    header.CellBackColor = 0x500000
    header.IsTextWrapped = True
    header.VertJustify = 2
    header.HoriJustify = 2
    header.Rows.Height = 1000

    for column in range(width):
        maximum = max(len(str(row[column])) for row in data[: min(height, 250)])
        sheet.getColumns().getByIndex(column).Width = min(
            8000, max(1400, 350 + 205 * maximum)
        )
    sheet.getCellRangeByPosition(0, 0, width - 1, height - 1).VertJustify = 2


def insert_graph(document, manager, context, sheet, image_path):
    provider = manager.createInstanceWithContext(
        "com.sun.star.graphic.GraphicProvider", context
    )
    graphic = provider.queryGraphic((
        property_value("URL", uno.systemPathToFileUrl(str(image_path.resolve()))),
    ))
    shape = document.createInstance("com.sun.star.drawing.GraphicObjectShape")
    shape.Graphic = graphic
    shape.Position = Point(500, 500)
    shape.Size = Size(27000, 16500)
    sheet.DrawPage.add(shape)


def build_workbook(input_path: Path, results: Path, output: Path):
    payload, source = workbook_bytes(input_path)
    original = read_xlsx(payload)
    samples = dictionaries(original["Samples"])
    records = active_records(samples)
    regressions = regression_table(records)
    ancova_fit, ancova_x, ancova_tests = ancova_analysis(records)
    anova_tests = additive_anova(records)
    curvature = curvature_records(samples)
    validity = voltage_validity(samples)
    paired = paired_tests(records, curvature)
    diagnostic = diagnostics(ancova_fit, ancova_x)
    module_torque, direction = descriptive_tables(records)

    conclusions = [
        ["Finding", "Result", "Interpretation"],
        ["Torque-bend linearity", "All module R-squared values exceed 0.997",
         "Torque is an excellent predictor of simulated bend."],
        ["Nominal slope", "Module slopes range from 178.645 to 180.526 deg/Nm",
         "Slopes are close to the implemented 180 deg/Nm law."],
        ["Module comparison", "M1 vs M3 paired t p=0.0016; Wilcoxon p<0.001",
         "Module 1 has larger matched absolute tracking error."],
        ["Direction comparison", "-90 vs +90 paired t p=0.0118; Wilcoxon p=0.0024",
         "Tracking is directionally asymmetric."],
        ["Constant curvature", "Mean ring difference 0.049 deg; MAE 0.125 deg",
         "Approximate practical equivalence, not exact equality."],
        ["Sensor validity", "313/360 active readings outside stated range; 3 missing",
         "Voltage results are simulation-model values, not hardware validation."],
        ["Experimental limitation", "One snapshot per exact condition",
         "No run-to-run repeatability or dynamic response inference."],
        ["Workbook source", source, "Original workbook remained unchanged."],
    ]
    literature = [
        ["Key", "Article", "Use in analysis", "DOI or persistent link"],
        ["Webster2010", "Webster and Jones (2010), Design and Kinematic Modeling of Constant Curvature Continuum Robots",
         "Constant-curvature kinematic framework", "10.1177/0278364910368147"],
        ["Rucker2011", "Rucker and Webster (2011), Statics and Dynamics of Continuum Robots With General Tendon Routing and External Loading",
         "Cosserat mechanics and external-load limitations", "10.1109/TRO.2011.2160469"],
        ["Russo2023", "Russo et al. (2023), Continuum Robots: An Overview",
         "PCC use and limitations in real robots", "10.1002/aisy.202200367"],
        ["Ferguson2024", "Ferguson, Rucker, and Webster (2024), Unified Shape and External Load State Estimation for Continuum Robots",
         "Sparse strain/pose sensing and uncertainty", "10.1109/TRO.2024.3360950"],
        ["Yang2022", "Yang and Wu (2022), A review: Machine learning for strain sensor-integrated soft robots",
         "Sensor linear range and data-processing context", "10.3389/femat.2022.1000781"],
        ["Shapiro1965", "Shapiro and Wilk (1965), An Analysis of Variance Test for Normality",
         "Residual-normality diagnostic", "10.1093/biomet/52.3-4.591"],
        ["Breusch1979", "Breusch and Pagan (1979), A Simple Test for Heteroscedasticity and Random Coefficient Variation",
         "Regression variance diagnostic", "10.2307/1911963"],
        ["Wilcoxon1945", "Wilcoxon (1945), Individual Comparisons by Ranking Methods",
         "Nonparametric paired sensitivity tests", "10.2307/3001968"],
        ["Holm1979", "Holm (1979), A Simple Sequentially Rejective Multiple Test Procedure",
         "Family-wise p-value adjustment", "10.2307/4615733"],
        ["Lakens2017", "Lakens (2017), Equivalence Tests: A Practical Primer",
         "Practical-equivalence interpretation", "10.1177/1948550617697177"],
    ]

    table_sheets = [
        ("Conclusions", conclusions),
        ("Literature", literature),
        ("Scenario Info", original["Scenario Information"]),
        ("Sensor Map", original["Sensor Map"]),
        ("Original Samples", original["Samples"]),
        ("Original Sensor Data", original["Final Sensor Data"]),
        ("Clean Active Cases", rows_from_dicts(records)),
        ("Desc Module Torque", rows_from_dicts(module_torque)),
        ("Desc Direction", rows_from_dicts(direction)),
        ("Linear Regression", rows_from_dicts(regressions)),
        ("ANCOVA", rows_from_dicts(ancova_tests)),
        ("Blocked ANOVA", rows_from_dicts(anova_tests)),
        ("Paired Tests", rows_from_dicts(paired)),
        ("Constant Curvature", rows_from_dicts(curvature)),
        ("Voltage Validity", rows_from_dicts(validity)),
        ("Diagnostics", rows_from_dicts([diagnostic])),
    ]
    graph_sheets = [
        ("Graph Regression", results / "figures/01_torque_bend_regression.png"),
        ("Graph Direction Error", results / "figures/02_error_by_direction.png"),
        ("Graph Error Heatmap", results / "figures/03_module_direction_error_heatmap.png"),
        ("Graph Curvature", results / "figures/04_constant_curvature_comparison.png"),
        ("Graph Diagnostics", results / "figures/05_ancova_residual_diagnostics.png"),
        ("Graph Validity", results / "figures/06_voltage_validity.png"),
    ]

    output.parent.mkdir(parents=True, exist_ok=True)
    profile = Path(tempfile.mkdtemp(prefix="softworld_lo_profile_", dir="/tmp"))
    port = available_port()
    process = None
    document = None
    try:
        process, context = connect_office(port, profile)
        manager = context.ServiceManager
        desktop = manager.createInstanceWithContext(
            "com.sun.star.frame.Desktop", context
        )
        document = desktop.loadComponentFromURL(
            "private:factory/scalc", "_blank", 0,
            (property_value("Hidden", True),),
        )
        collection = document.Sheets
        first_name = collection.ElementNames[0]
        collection.getByName(first_name).Name = table_sheets[0][0]
        for name, _ in table_sheets[1:] + graph_sheets:
            collection.insertNewByName(name[:31], collection.Count)

        for name, rows in table_sheets:
            sheet = collection.getByName(name[:31])
            write_sheet(document, sheet, rows)
        for name, image_path in graph_sheets:
            if not image_path.exists():
                raise FileNotFoundError(f"Missing graph: {image_path}")
            sheet = collection.getByName(name[:31])
            sheet.getCellByPosition(0, 0).String = name
            sheet.getCellByPosition(0, 0).CharWeight = 150.0
            insert_graph(document, manager, context, sheet, image_path)

        document.CurrentController.setActiveSheet(collection.getByName("Conclusions"))
        destination = uno.systemPathToFileUrl(str(output.resolve()))
        document.storeAsURL(destination, (
            property_value("FilterName", "Calc MS Excel 2007 XML"),
            property_value("Overwrite", True),
        ))
    finally:
        if document is not None:
            document.close(True)
        if process is not None:
            process.terminate()
            try:
                process.wait(timeout=10)
            except subprocess.TimeoutExpired:
                process.kill()
        shutil.rmtree(profile, ignore_errors=True)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--input", type=Path, default=DEFAULT_DATASET)
    parser.add_argument(
        "--results", type=Path,
        default=Path("analysis/final_data_course_project/results"),
    )
    parser.add_argument(
        "--output", type=Path,
        default=Path("analysis/final_data_course_project/SoftWorld_Final_Data_Analysis.xlsx"),
    )
    args = parser.parse_args()
    build_workbook(args.input, args.results, args.output)
    print(f"Wrote consolidated workbook to {args.output.resolve()}")


if __name__ == "__main__":
    main()
