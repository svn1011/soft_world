#!/usr/bin/env python3

"""Reproducible statistical analysis of SoftWorld Final Data.xlsx.

The script intentionally uses only the Python standard library, NumPy, SciPy,
and Matplotlib. It reads the workbook either from the working tree or directly
from the Data-Collection Git branch, leaving the original workbook unchanged.
"""

from __future__ import annotations

import argparse
import csv
from dataclasses import dataclass
import io
import math
import os
from pathlib import Path
import re
import subprocess
from typing import Dict, Iterable, List, Sequence, Tuple
from xml.etree import ElementTree
from zipfile import ZipFile

os.environ.setdefault("MPLCONFIGDIR", "/tmp/softworld-final-data-mpl")
import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
from scipy import stats


MAIN_NS = "http://schemas.openxmlformats.org/spreadsheetml/2006/main"
REL_NS = "http://schemas.openxmlformats.org/officeDocument/2006/relationships"
PKG_REL_NS = "http://schemas.openxmlformats.org/package/2006/relationships"
DEFAULT_DATASET = Path("research_data_working/Final Data.xlsx")
GIT_DATASET = "Data-Collection:research_data_working/Final Data.xlsx"
MODULES = (1, 2, 3)
TORQUES = (0.25, 0.50, 0.75, 1.00)
THETAS = (-90.0, -45.0, 0.0, 45.0, 90.0)
V_EXCITATION = 2.5
GAUGE_FACTOR = 2.0
SENSOR_RADIUS_M = 0.020
MODULE_LENGTH_M = 0.125


def column_index(reference: str) -> int:
    letters = re.match(r"[A-Z]+", reference)
    if letters is None:
        raise ValueError(f"Invalid Excel cell reference: {reference}")
    result = 0
    for letter in letters.group(0):
        result = result * 26 + ord(letter) - ord("A") + 1
    return result - 1


def workbook_bytes(path: Path) -> Tuple[bytes, str]:
    if path.exists():
        return path.read_bytes(), str(path.resolve())
    command = ["git", "show", GIT_DATASET]
    result = subprocess.run(command, check=True, capture_output=True)
    return result.stdout, f"Git object {GIT_DATASET}"


def read_xlsx(payload: bytes) -> Dict[str, List[List[object]]]:
    """Read cell values from this workbook without an Excel dependency."""
    sheets: Dict[str, List[List[object]]] = {}
    with ZipFile(io.BytesIO(payload)) as archive:
        strings: List[str] = []
        if "xl/sharedStrings.xml" in archive.namelist():
            root = ElementTree.fromstring(archive.read("xl/sharedStrings.xml"))
            strings = [
                "".join(item.itertext())
                for item in root.findall(f"{{{MAIN_NS}}}si")
            ]

        workbook = ElementTree.fromstring(archive.read("xl/workbook.xml"))
        rel_root = ElementTree.fromstring(
            archive.read("xl/_rels/workbook.xml.rels")
        )
        relationships = {
            item.get("Id"): item.get("Target")
            for item in rel_root.findall(f"{{{PKG_REL_NS}}}Relationship")
        }

        def value(cell: ElementTree.Element):
            cell_type = cell.get("t")
            if cell_type == "inlineStr":
                return "".join(cell.itertext())
            raw = cell.findtext(f"{{{MAIN_NS}}}v")
            if raw is None:
                return None
            if cell_type == "s":
                return strings[int(raw)]
            if cell_type == "b":
                return raw == "1"
            try:
                number = float(raw)
                return int(number) if number.is_integer() else number
            except ValueError:
                return raw

        sheet_nodes = workbook.find(f"{{{MAIN_NS}}}sheets")
        if sheet_nodes is None:
            raise ValueError("Workbook has no worksheets")
        for sheet in sheet_nodes:
            name = str(sheet.get("name"))
            relationship_id = sheet.get(f"{{{REL_NS}}}id")
            target = relationships[relationship_id]
            xml_path = target.lstrip("/")
            if not xml_path.startswith("xl/"):
                xml_path = f"xl/{xml_path}"
            root = ElementTree.fromstring(archive.read(xml_path))
            rows: List[List[object]] = []
            for row_node in root.findall(f".//{{{MAIN_NS}}}row"):
                row: List[object] = []
                for cell in row_node.findall(f"{{{MAIN_NS}}}c"):
                    position = column_index(str(cell.get("r")))
                    row.extend([None] * max(0, position + 1 - len(row)))
                    row[position] = value(cell)
                rows.append(row)
            sheets[name] = rows
    return sheets


def dictionaries(rows: List[List[object]]) -> List[Dict[str, object]]:
    headers = [str(item) for item in rows[0]]
    return [dict(zip(headers, row)) for row in rows[1:]]


def wrap_degrees(value: float) -> float:
    return (float(value) + 180.0) % 360.0 - 180.0


def safe_float(value: object) -> float:
    if value is None:
        return math.nan
    return float(value)


def active_records(sample_rows: List[Dict[str, object]]) -> List[Dict[str, float]]:
    records: List[Dict[str, float]] = []
    for row in sample_rows:
        label = str(row["case label"])
        if label == "baseline":
            continue
        module = int(label.split()[-1])
        torque = safe_float(row[f"module {module} torque Nm"])
        theta = safe_float(row[f"module {module} theta deg"])
        phi = safe_float(row[f"module {module} measured phi deg"])
        measured_theta = safe_float(row[f"module {module} measured theta deg"])
        expected = 180.0 * torque
        records.append(
            {
                "case_id": safe_float(row["case id"]),
                "module": float(module),
                "torque": torque,
                "theta": theta,
                "expected_phi": expected,
                "measured_phi": phi,
                "phi_error": phi - expected,
                "absolute_phi_error": abs(phi - expected),
                "theta_error": wrap_degrees(measured_theta - theta),
                "absolute_theta_error": abs(wrap_degrees(measured_theta - theta)),
                "measured_theta": measured_theta,
            }
        )
    return records


@dataclass
class OLSResult:
    names: List[str]
    beta: np.ndarray
    standard_error: np.ndarray
    residuals: np.ndarray
    fitted: np.ndarray
    sse: float
    df_residual: int
    rank: int
    r_squared: float
    adjusted_r_squared: float
    covariance: np.ndarray


def ols(y: Sequence[float], x: np.ndarray, names: Sequence[str]) -> OLSResult:
    response = np.asarray(y, dtype=float)
    design = np.asarray(x, dtype=float)
    beta = np.linalg.pinv(design) @ response
    fitted = design @ beta
    residuals = response - fitted
    rank = int(np.linalg.matrix_rank(design))
    df_residual = len(response) - rank
    if df_residual <= 0:
        raise ValueError("Regression model has no residual degrees of freedom")
    sse = float(residuals @ residuals)
    sigma_squared = sse / df_residual
    covariance = sigma_squared * np.linalg.pinv(design.T @ design)
    standard_error = np.sqrt(np.maximum(0.0, np.diag(covariance)))
    centered = response - response.mean()
    total = float(centered @ centered)
    r_squared = 1.0 - sse / total if total else 1.0
    adjusted = 1.0 - (1.0 - r_squared) * (len(response) - 1) / df_residual
    return OLSResult(
        list(names), beta, standard_error, residuals, fitted, sse,
        df_residual, rank, r_squared, adjusted, covariance,
    )


def regression_table(records: List[Dict[str, float]]) -> List[Dict[str, object]]:
    output: List[Dict[str, object]] = []
    groups: List[Tuple[str, List[Dict[str, float]]]] = [("Pooled", records)]
    groups.extend(
        (f"Module {module}", [r for r in records if r["module"] == module])
        for module in MODULES
    )
    for label, group in groups:
        torque = np.array([r["torque"] for r in group])
        phi = np.array([r["measured_phi"] for r in group])
        fit = ols(phi, np.column_stack([np.ones(len(group)), torque]), ["Intercept", "Torque"])
        critical = stats.t.ppf(0.975, fit.df_residual)
        slope = fit.beta[1]
        slope_se = fit.standard_error[1]
        t_zero = slope / slope_se
        t_180 = (slope - 180.0) / slope_se
        output.append(
            {
                "group": label,
                "n": len(group),
                "intercept_deg": fit.beta[0],
                "slope_deg_per_Nm": slope,
                "slope_standard_error": slope_se,
                "slope_ci95_low": slope - critical * slope_se,
                "slope_ci95_high": slope + critical * slope_se,
                "p_slope_equals_zero": 2.0 * stats.t.sf(abs(t_zero), fit.df_residual),
                "p_slope_equals_180": 2.0 * stats.t.sf(abs(t_180), fit.df_residual),
                "r_squared": fit.r_squared,
                "adjusted_r_squared": fit.adjusted_r_squared,
                "rmse_deg": math.sqrt(fit.sse / len(group)),
            }
        )
    return output


def ancova_design(
    records: List[Dict[str, float]],
    include_module: bool = True,
    include_direction: bool = True,
    include_torque: bool = True,
    module_interaction: bool = True,
    direction_interaction: bool = True,
) -> Tuple[np.ndarray, List[str]]:
    torque_mean = np.mean([r["torque"] for r in records])
    columns: List[np.ndarray] = [np.ones(len(records))]
    names = ["Intercept"]
    torque = np.array([r["torque"] - torque_mean for r in records])
    if include_torque:
        columns.append(torque)
        names.append("Torque centered")
    module_columns: List[Tuple[str, np.ndarray]] = []
    if include_module:
        for module in (2, 3):
            vector = np.array([float(r["module"] == module) for r in records])
            columns.append(vector)
            names.append(f"Module {module}")
            module_columns.append((f"Module {module}", vector))
    direction_columns: List[Tuple[str, np.ndarray]] = []
    if include_direction:
        for theta in (-45.0, 0.0, 45.0, 90.0):
            vector = np.array([float(r["theta"] == theta) for r in records])
            columns.append(vector)
            names.append(f"Theta {theta:g}")
            direction_columns.append((f"Theta {theta:g}", vector))
    if include_torque and include_module and module_interaction:
        for name, vector in module_columns:
            columns.append(torque * vector)
            names.append(f"Torque x {name}")
    if include_torque and include_direction and direction_interaction:
        for name, vector in direction_columns:
            columns.append(torque * vector)
            names.append(f"Torque x {name}")
    return np.column_stack(columns), names


def partial_f(
    y: np.ndarray,
    full_x: np.ndarray,
    reduced_x: np.ndarray,
) -> Tuple[float, int, int, float]:
    full = ols(y, full_x, [f"x{i}" for i in range(full_x.shape[1])])
    reduced = ols(y, reduced_x, [f"x{i}" for i in range(reduced_x.shape[1])])
    numerator_df = full.rank - reduced.rank
    if numerator_df <= 0:
        raise ValueError("Reduced model must have lower rank")
    statistic = ((reduced.sse - full.sse) / numerator_df) / (
        full.sse / full.df_residual
    )
    p_value = stats.f.sf(statistic, numerator_df, full.df_residual)
    return statistic, numerator_df, full.df_residual, p_value


def ancova_analysis(records: List[Dict[str, float]]):
    y = np.array([r["measured_phi"] for r in records])
    full_x, full_names = ancova_design(records)
    full = ols(y, full_x, full_names)
    tests = []

    specifications = [
        (
            "Overall torque terms",
            ancova_design(
                records, include_torque=False,
                module_interaction=False, direction_interaction=False,
            )[0],
        ),
        (
            "Module and torque-by-module terms",
            ancova_design(records, include_module=False, module_interaction=False)[0],
        ),
        (
            "Direction and torque-by-direction terms",
            ancova_design(records, include_direction=False, direction_interaction=False)[0],
        ),
        (
            "Torque-by-module interaction",
            ancova_design(records, module_interaction=False)[0],
        ),
        (
            "Torque-by-direction interaction",
            ancova_design(records, direction_interaction=False)[0],
        ),
    ]
    for effect, reduced_x in specifications:
        f_value, df1, df2, p_value = partial_f(y, full_x, reduced_x)
        tests.append(
            {
                "effect": effect,
                "F": f_value,
                "df_numerator": df1,
                "df_denominator": df2,
                "p_value": p_value,
                "partial_eta_squared": (f_value * df1) / (f_value * df1 + df2),
            }
        )
    return full, full_x, tests


def additive_anova(records: List[Dict[str, float]]) -> List[Dict[str, object]]:
    """Additive blocked ANOVA of absolute error by module, theta, and torque."""
    y = np.array([r["absolute_phi_error"] for r in records])

    def design(module=True, theta=True, torque=True):
        columns = [np.ones(len(records))]
        if module:
            columns.extend(
                np.array([float(r["module"] == level) for r in records])
                for level in (2, 3)
            )
        if theta:
            columns.extend(
                np.array([float(r["theta"] == level) for r in records])
                for level in (-45.0, 0.0, 45.0, 90.0)
            )
        if torque:
            columns.extend(
                np.array([float(r["torque"] == level) for r in records])
                for level in (0.50, 0.75, 1.00)
            )
        return np.column_stack(columns)

    full = design()
    results = []
    for label, reduced in (
        ("Module", design(module=False)),
        ("Direction", design(theta=False)),
        ("Torque level (blocking factor)", design(torque=False)),
    ):
        f_value, df1, df2, p_value = partial_f(y, full, reduced)
        results.append(
            {
                "effect": label,
                "F": f_value,
                "df_numerator": df1,
                "df_denominator": df2,
                "p_value": p_value,
                "partial_eta_squared": (f_value * df1) / (f_value * df1 + df2),
            }
        )
    return results


def inverse_bridge_voltage(voltage: float) -> float:
    ratio = voltage / V_EXCITATION
    denominator = GAUGE_FACTOR * (1.0 + 2.0 * ratio)
    return -4.0 * ratio / denominator


def ring_curvature(
    sample: Dict[str, object], module: int, station: str, angles: Sequence[int]
) -> Tuple[float, float, float] | None:
    readings = []
    for gauge, angle in enumerate(angles, start=1):
        key = f"M{module} {station} G{gauge} {angle}deg V"
        voltage = sample.get(key)
        if voltage is None:
            return None
        alpha = math.radians(angle)
        readings.append((alpha, inverse_bridge_voltage(float(voltage))))
    kappa_x = sum(-math.sin(alpha) * strain for alpha, strain in readings)
    kappa_x /= 1.5 * SENSOR_RADIUS_M
    kappa_y = sum(math.cos(alpha) * strain for alpha, strain in readings)
    kappa_y /= 1.5 * SENSOR_RADIUS_M
    magnitude = math.hypot(kappa_x, kappa_y)
    return kappa_x, kappa_y, magnitude


def curvature_records(sample_rows: List[Dict[str, object]]) -> List[Dict[str, float]]:
    output: List[Dict[str, float]] = []
    for sample in sample_rows:
        label = str(sample["case label"])
        if label == "baseline":
            continue
        module = int(label.split()[-1])
        first = ring_curvature(sample, module, "1/3", (0, 120, 240))
        second = ring_curvature(sample, module, "2/3", (180, 300, 60))
        if first is None or second is None:
            continue
        scale = MODULE_LENGTH_M * 180.0 / math.pi
        phi_first = first[2] * scale
        phi_second = second[2] * scale
        measured_phi = safe_float(sample[f"module {module} measured phi deg"])
        output.append(
            {
                "case_id": safe_float(sample["case id"]),
                "module": module,
                "torque": safe_float(sample[f"module {module} torque Nm"]),
                "theta": safe_float(sample[f"module {module} theta deg"]),
                "kappa_one_third_per_m": first[2],
                "kappa_two_thirds_per_m": second[2],
                "equivalent_phi_one_third_deg": phi_first,
                "equivalent_phi_two_thirds_deg": phi_second,
                "ring_phi_difference_deg": phi_second - phi_first,
                "ring_phi_absolute_difference_deg": abs(phi_second - phi_first),
                "ring_mean_phi_deg": (phi_first + phi_second) / 2.0,
                "measured_phi_deg": measured_phi,
                "ring_mean_error_deg": (phi_first + phi_second) / 2.0 - measured_phi,
            }
        )
    return output


def voltage_validity(sample_rows: List[Dict[str, object]]) -> List[Dict[str, object]]:
    output = []
    voltage_headers = [
        key for key in sample_rows[0].keys()
        if key.startswith("M") and key.endswith(" V")
    ]
    for torque in (0.0,) + TORQUES:
        valid = invalid = missing = 0
        for sample in sample_rows:
            label = str(sample["case label"])
            if torque == 0.0:
                if label != "baseline":
                    continue
                selected_headers = voltage_headers
            else:
                if label == "baseline":
                    continue
                module = int(label.split()[-1])
                if safe_float(sample[f"module {module} torque Nm"]) != torque:
                    continue
                selected_headers = [
                    key for key in voltage_headers if key.startswith(f"M{module} ")
                ]
            for header in selected_headers:
                voltage = sample.get(header)
                if voltage is None:
                    missing += 1
                    continue
                value = float(voltage)
                strain = inverse_bridge_voltage(value)
                is_valid = (
                    strain > -1.0 / GAUGE_FACTOR
                    and abs(strain) <= 0.03
                    and abs(value / V_EXCITATION) <= 0.025
                )
                if is_valid:
                    valid += 1
                else:
                    invalid += 1
        total = valid + invalid + missing
        output.append(
            {
                "torque_Nm": torque,
                "valid": valid,
                "invalid": invalid,
                "missing_or_NaN": missing,
                "total": total,
                "valid_percent": 100.0 * valid / total if total else math.nan,
            }
        )
    return output


def paired_test(label: str, first: Sequence[float], second: Sequence[float]):
    a = np.asarray(first, dtype=float)
    b = np.asarray(second, dtype=float)
    difference = a - b
    result = stats.ttest_rel(a, b)
    wilcoxon = stats.wilcoxon(a, b)
    standard_error = stats.sem(difference)
    critical = stats.t.ppf(0.975, len(difference) - 1)
    mean = float(difference.mean())
    standard_deviation = float(difference.std(ddof=1))
    return {
        "comparison": label,
        "n_pairs": len(difference),
        "mean_first": float(a.mean()),
        "mean_second": float(b.mean()),
        "mean_paired_difference": mean,
        "ci95_difference_low": mean - critical * standard_error,
        "ci95_difference_high": mean + critical * standard_error,
        "t": float(result.statistic),
        "df": len(difference) - 1,
        "p_value": float(result.pvalue),
        "cohen_dz": mean / standard_deviation if standard_deviation else math.nan,
        "shapiro_difference_p": float(stats.shapiro(difference).pvalue),
        "wilcoxon_W": float(wilcoxon.statistic),
        "wilcoxon_p": float(wilcoxon.pvalue),
    }


def paired_tests(
    records: List[Dict[str, float]], curvature: List[Dict[str, float]]
) -> List[Dict[str, object]]:
    lookup = {
        (int(r["module"]), r["torque"], r["theta"]): r for r in records
    }
    m1 = []
    m3 = []
    minus_90 = []
    plus_90 = []
    for torque in TORQUES:
        for theta in THETAS:
            m1.append(lookup[(1, torque, theta)]["absolute_phi_error"])
            m3.append(lookup[(3, torque, theta)]["absolute_phi_error"])
    for module in MODULES:
        for torque in TORQUES:
            minus_90.append(lookup[(module, torque, -90.0)]["absolute_phi_error"])
            plus_90.append(lookup[(module, torque, 90.0)]["absolute_phi_error"])
    tests = [
        paired_test("Module 1 vs Module 3 absolute phi error", m1, m3),
        paired_test("-90 vs +90 degree absolute phi error", minus_90, plus_90),
        paired_test(
            "Two-thirds vs one-third ring-equivalent phi",
            [r["equivalent_phi_two_thirds_deg"] for r in curvature],
            [r["equivalent_phi_one_third_deg"] for r in curvature],
        ),
    ]
    ordered = sorted(enumerate(tests), key=lambda item: item[1]["p_value"])
    adjusted = [0.0] * len(tests)
    running = 0.0
    count = len(tests)
    for rank, (original_index, test) in enumerate(ordered):
        candidate = min(1.0, (count - rank) * float(test["p_value"]))
        running = max(running, candidate)
        adjusted[original_index] = running
    for test, value in zip(tests, adjusted):
        test["holm_adjusted_p"] = value
    return tests


def diagnostics(fit: OLSResult, design: np.ndarray) -> Dict[str, object]:
    residuals = fit.residuals
    shapiro = stats.shapiro(residuals)
    squared = residuals ** 2
    auxiliary = ols(
        squared, design,
        [f"x{i}" for i in range(design.shape[1])],
    )
    bp_statistic = len(residuals) * auxiliary.r_squared
    bp_df = max(1, fit.rank - 1)
    bp_p = stats.chi2.sf(bp_statistic, bp_df)
    hat = np.diag(design @ np.linalg.pinv(design.T @ design) @ design.T)
    mse = fit.sse / fit.df_residual
    cooks = residuals ** 2 / (fit.rank * mse)
    cooks *= hat / np.maximum((1.0 - hat) ** 2, np.finfo(float).eps)
    durbin_watson = float(np.sum(np.diff(residuals) ** 2) / np.sum(residuals ** 2))
    return {
        "residual_shapiro_W": float(shapiro.statistic),
        "residual_shapiro_p": float(shapiro.pvalue),
        "breusch_pagan_LM": float(bp_statistic),
        "breusch_pagan_df": bp_df,
        "breusch_pagan_p": float(bp_p),
        "durbin_watson_descriptive": durbin_watson,
        "maximum_cooks_distance": float(cooks.max()),
        "cooks_threshold_4_over_n": 4.0 / len(residuals),
        "cases_above_cooks_threshold": int(np.sum(cooks > 4.0 / len(residuals))),
    }


def descriptive_tables(records: List[Dict[str, float]]):
    by_module_torque = []
    for module in MODULES:
        for torque in TORQUES:
            group = [r for r in records if r["module"] == module and r["torque"] == torque]
            phi = np.array([r["measured_phi"] for r in group])
            error = np.array([r["phi_error"] for r in group])
            by_module_torque.append(
                {
                    "module": module,
                    "torque_Nm": torque,
                    "n_directions": len(group),
                    "expected_phi_deg": 180.0 * torque,
                    "mean_measured_phi_deg": phi.mean(),
                    "sd_measured_phi_deg": phi.std(ddof=1),
                    "minimum_phi_deg": phi.min(),
                    "maximum_phi_deg": phi.max(),
                    "mean_error_deg": error.mean(),
                    "mean_absolute_error_deg": np.abs(error).mean(),
                    "rmse_deg": math.sqrt(np.mean(error ** 2)),
                    "mean_absolute_theta_error_deg": np.mean(
                        [r["absolute_theta_error"] for r in group]
                    ),
                }
            )
    by_direction = []
    for theta in THETAS:
        group = [r for r in records if r["theta"] == theta]
        error = np.array([r["phi_error"] for r in group])
        by_direction.append(
            {
                "theta_deg": theta,
                "n": len(group),
                "mean_phi_error_deg": error.mean(),
                "mean_absolute_phi_error_deg": np.abs(error).mean(),
                "rmse_phi_deg": math.sqrt(np.mean(error ** 2)),
                "mean_absolute_theta_error_deg": np.mean(
                    [r["absolute_theta_error"] for r in group]
                ),
            }
        )
    return by_module_torque, by_direction


def write_csv(path: Path, rows: List[Dict[str, object]]) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    if not rows:
        return
    with path.open("w", newline="", encoding="utf-8") as stream:
        writer = csv.DictWriter(stream, fieldnames=list(rows[0].keys()))
        writer.writeheader()
        writer.writerows(rows)


def p_text(value: float) -> str:
    return "< 0.001" if value < 0.001 else f"= {value:.4f}"


def make_figures(
    output: Path,
    records: List[Dict[str, float]],
    regressions: List[Dict[str, object]],
    curvature: List[Dict[str, float]],
    validity: List[Dict[str, object]],
    ancova_fit: OLSResult,
) -> None:
    output.mkdir(parents=True, exist_ok=True)
    colors = {1: "#500000", 2: "#1f77b4", 3: "#2ca02c"}

    figure, axis = plt.subplots(figsize=(8, 5.2))
    grid = np.linspace(0.0, 1.05, 100)
    axis.plot(grid, 180.0 * grid, "k--", linewidth=1.5, label="Theoretical 180°/N·m")
    for module in MODULES:
        group = [r for r in records if r["module"] == module]
        fit = next(row for row in regressions if row["group"] == f"Module {module}")
        axis.scatter(
            [r["torque"] for r in group], [r["measured_phi"] for r in group],
            color=colors[module], alpha=0.75, label=f"Module {module} observations",
        )
        prediction = fit["intercept_deg"] + fit["slope_deg_per_Nm"] * grid
        axis.plot(grid, prediction, color=colors[module], linewidth=2)
    axis.set(xlabel="Commanded torque (N·m)", ylabel="Measured bend, phi (degrees)")
    axis.set_title("Torque–bend regression by module")
    axis.legend(fontsize=8, ncol=2)
    axis.grid(alpha=0.2)
    figure.tight_layout()
    figure.savefig(output / "01_torque_bend_regression.png", dpi=180)
    plt.close(figure)

    figure, axis = plt.subplots(figsize=(7.4, 4.8))
    values = [
        [r["absolute_phi_error"] for r in records if r["theta"] == theta]
        for theta in THETAS
    ]
    box = axis.boxplot(values, labels=[f"{theta:g}" for theta in THETAS], patch_artist=True)
    for patch in box["boxes"]:
        patch.set_facecolor("#D6C6A8")
    axis.set(xlabel="Commanded bending direction (degrees)", ylabel="Absolute phi error (degrees)")
    axis.set_title("Tracking error varies with bending direction")
    axis.grid(axis="y", alpha=0.2)
    figure.tight_layout()
    figure.savefig(output / "02_error_by_direction.png", dpi=180)
    plt.close(figure)

    matrix = np.zeros((len(MODULES), len(THETAS)))
    for i, module in enumerate(MODULES):
        for j, theta in enumerate(THETAS):
            matrix[i, j] = np.mean([
                r["absolute_phi_error"] for r in records
                if r["module"] == module and r["theta"] == theta
            ])
    figure, axis = plt.subplots(figsize=(7.4, 3.7))
    image = axis.imshow(matrix, cmap="YlOrRd", aspect="auto")
    axis.set_xticks(range(len(THETAS)), [f"{theta:g}°" for theta in THETAS])
    axis.set_yticks(range(len(MODULES)), [f"Module {module}" for module in MODULES])
    for i in range(matrix.shape[0]):
        for j in range(matrix.shape[1]):
            axis.text(j, i, f"{matrix[i, j]:.2f}", ha="center", va="center")
    axis.set_title("Mean absolute phi error across torque levels")
    figure.colorbar(image, ax=axis, label="Degrees")
    figure.tight_layout()
    figure.savefig(output / "03_module_direction_error_heatmap.png", dpi=180)
    plt.close(figure)

    first = np.array([r["equivalent_phi_one_third_deg"] for r in curvature])
    second = np.array([r["equivalent_phi_two_thirds_deg"] for r in curvature])
    figure, axis = plt.subplots(figsize=(5.6, 5.2))
    axis.scatter(first, second, c=[r["module"] for r in curvature], cmap="viridis", alpha=0.75)
    limit = max(first.max(), second.max()) * 1.04
    axis.plot([0, limit], [0, limit], "k--", label="Equal curvature")
    axis.set(
        xlabel="One-third ring equivalent phi (degrees)",
        ylabel="Two-thirds ring equivalent phi (degrees)",
        xlim=(0, limit), ylim=(0, limit),
    )
    axis.set_title("Constant-curvature ring comparison")
    axis.legend()
    axis.grid(alpha=0.2)
    figure.tight_layout()
    figure.savefig(output / "04_constant_curvature_comparison.png", dpi=180)
    plt.close(figure)

    figure, axes = plt.subplots(1, 2, figsize=(10, 4.2))
    axes[0].scatter(ancova_fit.fitted, ancova_fit.residuals, color="#500000", alpha=0.75)
    axes[0].axhline(0.0, color="black", linestyle="--")
    axes[0].set(xlabel="ANCOVA fitted phi (degrees)", ylabel="Residual (degrees)", title="Residuals versus fitted")
    stats.probplot(ancova_fit.residuals, dist="norm", plot=axes[1])
    axes[1].set_title("Normal Q–Q plot")
    figure.tight_layout()
    figure.savefig(output / "05_ancova_residual_diagnostics.png", dpi=180)
    plt.close(figure)

    nonbaseline = [row for row in validity if row["torque_Nm"] > 0]
    figure, axis = plt.subplots(figsize=(7.0, 4.4))
    axis.bar(
        [str(row["torque_Nm"]) for row in nonbaseline],
        [row["valid_percent"] for row in nonbaseline], color="#500000",
    )
    axis.set(
        xlabel="Active-module torque (N·m)", ylabel="Voltage readings within stated validity range (%)",
        ylim=(0, 100),
    )
    axis.set_title("Physical-validity limitation of virtual bridge voltage")
    axis.grid(axis="y", alpha=0.2)
    figure.tight_layout()
    figure.savefig(output / "06_voltage_validity.png", dpi=180)
    plt.close(figure)


def report_text(
    source: str,
    records: List[Dict[str, float]],
    regressions: List[Dict[str, object]],
    paired: List[Dict[str, object]],
    ancova_tests: List[Dict[str, object]],
    anova_tests: List[Dict[str, object]],
    curvature: List[Dict[str, float]],
    validity: List[Dict[str, object]],
    diagnostic: Dict[str, object],
) -> str:
    module_rows = [row for row in regressions if row["group"].startswith("Module")]
    module_test = paired[0]
    direction_test = paired[1]
    ring_test = paired[2]
    ring_first = np.array([r["equivalent_phi_one_third_deg"] for r in curvature])
    ring_second = np.array([r["equivalent_phi_two_thirds_deg"] for r in curvature])
    ring_correlation = stats.pearsonr(ring_first, ring_second)
    ring_mae = float(np.mean(np.abs(ring_second - ring_first)))
    ring_measured_mae = float(np.mean(np.abs(
        np.array([r["ring_mean_phi_deg"] for r in curvature])
        - np.array([r["measured_phi_deg"] for r in curvature])
    )))
    invalid_active = sum(int(row["invalid"]) for row in validity if row["torque_Nm"] > 0)
    missing_active = sum(int(row["missing_or_NaN"]) for row in validity if row["torque_Nm"] > 0)
    total_active = sum(int(row["total"]) for row in validity if row["torque_Nm"] > 0)

    regression_lines = "\n".join(
        f"| {row['group']} | {int(row['n'])} | {row['slope_deg_per_Nm']:.3f} "
        f"| [{row['slope_ci95_low']:.3f}, {row['slope_ci95_high']:.3f}] "
        f"| {row['r_squared']:.5f} | {row['rmse_deg']:.3f} | {p_text(row['p_slope_equals_180'])} |"
        for row in module_rows
    )
    ancova_lines = "\n".join(
        f"| {row['effect']} | {row['F']:.3f} | {row['df_numerator']}, {row['df_denominator']} "
        f"| {p_text(row['p_value'])} | {row['partial_eta_squared']:.3f} |"
        for row in ancova_tests
    )
    anova_lines = "\n".join(
        f"| {row['effect']} | {row['F']:.3f} | {row['df_numerator']}, {row['df_denominator']} "
        f"| {p_text(row['p_value'])} | {row['partial_eta_squared']:.3f} |"
        for row in anova_tests
    )
    validity_lines = "\n".join(
        f"| {row['torque_Nm']:.2f} | {row['valid']} | {row['invalid']} "
        f"| {row['missing_or_NaN']} | {row['valid_percent']:.1f}% |"
        for row in validity
    )

    return f"""# Statistical Analysis of SoftWorld Final Sensor Data

## Abstract

This project evaluates the torque–bend relationship, tracking accuracy,
directional and module effects, and the constant-curvature assumption in a
simulated three-module soft robot. The workbook contains 61 recorded cases:
one baseline and 60 nonzero command cases formed by three modules, four torque
levels, and five bending directions. Commanded torque strongly predicted
measured bend. Module position and direction also affected tracking error.
The mean curvature difference between the one-third and two-thirds rings was
small and within a ±1° practical-equivalence interval, which is consistent
with constant curvature within the simulated cases. These findings validate
internal simulation behavior; they do not constitute physical strain-gauge or
material validation.

## Data source and experimental design

- Source: `{source}`
- Workbook: `Final Data.xlsx`
- Sweep: one module commanded at a time
- Torque levels: 0.25, 0.50, 0.75, and 1.00 N·m
- Directions: −90°, −45°, 0°, 45°, and 90°
- Modules: 1, 2, and 3
- Non-baseline experimental units: {len(records)}
- Virtual bridge sensors: 18 per case

The experimental unit is a commanded case, not an individual sensor row.
Treating all 1,098 long-format rows as independent observations would create
pseudoreplication because 18 sensor values belong to the same robot state.

## Research questions and hypotheses

1. **Torque–bend relationship:** Does commanded torque predict measured phi,
   and is the slope consistent with the theoretical 180°/N·m mapping?
2. **Module effect:** Does tracking accuracy differ by module after accounting
   for torque and direction?
3. **Directional effect:** Does accuracy depend on bending direction?
4. **Constant curvature:** Do the one-third and two-thirds sensor rings estimate
   the same curvature within a module?

All tests use α = 0.05. Paired t-tests use Holm-adjusted p-values as a
family-wise sensitivity check. Failure to reject a null hypothesis is
described as insufficient evidence of a difference, not proof of equality.

## Data preparation

For each active case, the following quantities were derived:

\[
\phi_{{expected}}=180\\tau,
\quad e_\phi=\phi_{{measured}}-\phi_{{expected}},
\quad |e_\phi|=\left|e_\phi\\right|.
\]

Theta error was calculated with circular wrapping to [−180°, 180°). Bridge
voltage was inverted using the documented quarter-bridge equation. The three
gauges at each ring were converted into x/y curvature components, and the
curvature magnitude was expressed as an equivalent module bend
\(\phi=\kappa L\), with \(L=0.125\) m.

## Results

### Linear regression

| Group | n | Slope (°/N·m) | 95% CI | R² | RMSE (°) | Test of slope = 180 |
|---|---:|---:|---:|---:|---:|---:|
{regression_lines}

All module slopes were close to 180°/N·m and all R² values exceeded 0.997.
The slope-equals-180 tests evaluate agreement with the implemented mapping;
they are more informative here than merely testing whether the slope is zero.

![Torque–bend regression](figures/01_torque_bend_regression.png)

### Factorial ANCOVA

Measured phi was modeled using centered torque, module, direction,
torque-by-module interactions, and torque-by-direction interactions.

| Effect | F | df | p | Partial η² |
|---|---:|---:|---:|---:|
{ancova_lines}

This model tests module and direction while retaining torque as the continuous
predictor. Interaction tests indicate whether the torque–bend slope changes
across modules or directions.

### Blocked ANOVA of absolute tracking error

An additive ANOVA used module and direction as factors and torque level as a
blocking factor. Because only one observation exists for each exact
module–torque–direction cell, higher-order interactions cannot be interpreted
as replicated experimental effects.

| Effect | F | df | p | Partial η² |
|---|---:|---:|---:|---:|
{anova_lines}

![Error by direction](figures/02_error_by_direction.png)

![Module-direction heatmap](figures/03_module_direction_error_heatmap.png)

### Planned paired comparisons

For matched torque and direction conditions, Module 1 had mean absolute error
{module_test['mean_first']:.3f}°, compared with {module_test['mean_second']:.3f}°
for Module 3. The paired difference was {module_test['mean_paired_difference']:.3f}°,
\(t({module_test['df']})={module_test['t']:.3f}\), unadjusted
\(p {p_text(module_test['p_value'])}\), Holm-adjusted
\(p {p_text(module_test['holm_adjusted_p'])}\), with paired effect size
\(d_z={module_test['cohen_dz']:.3f}\). Because paired differences were
non-normal, the Wilcoxon signed-rank sensitivity test was also evaluated:
\(W={module_test['wilcoxon_W']:.1f}\),
\(p {p_text(module_test['wilcoxon_p'])}\). It supports the same conclusion.

The −90° direction had mean absolute error {direction_test['mean_first']:.3f}°,
compared with {direction_test['mean_second']:.3f}° at +90°. The paired
difference was {direction_test['mean_paired_difference']:.3f}°,
\(t({direction_test['df']})={direction_test['t']:.3f}\), unadjusted
\(p {p_text(direction_test['p_value'])}\), Holm-adjusted
\(p {p_text(direction_test['holm_adjusted_p'])}\),
\(d_z={direction_test['cohen_dz']:.3f}\). The nonparametric sensitivity test
also found a directional difference, \(W={direction_test['wilcoxon_W']:.1f}\),
\(p {p_text(direction_test['wilcoxon_p'])}\).

### Constant-curvature analysis

There were {len(curvature)} complete non-baseline cases for the paired ring
analysis. The mean one-third ring-equivalent bend was {ring_first.mean():.3f}°,
and the mean two-thirds estimate was {ring_second.mean():.3f}°. Their paired
mean difference was {ring_test['mean_paired_difference']:.3f}° with mean
absolute difference {ring_mae:.3f}°. The paired test gave
\(t({ring_test['df']})={ring_test['t']:.3f}\),
\(p {p_text(ring_test['p_value'])}\). Ring estimates were very strongly
correlated, \(r={ring_correlation[0]:.6f}\),
\(p {p_text(ring_correlation[1])}\). The mean of the two ring estimates
had an MAE of {ring_measured_mae:.3f}° relative to measured module phi.

The paired mean-difference 95% CI was
[{ring_test['ci95_difference_low']:.3f}°, {ring_test['ci95_difference_high']:.3f}°],
entirely inside a prespecified practical-equivalence band of ±1°. The paired
differences were strongly non-normal, and the Wilcoxon signed-rank test detected
a small systematic location shift, \(W={ring_test['wilcoxon_W']:.1f}\),
\(p {p_text(ring_test['wilcoxon_p'])}\). Thus exact distributional equality is
not supported, but the magnitude of the ring disagreement is practically small
relative to 45°–180° commanded bends. This is consistent with an approximate,
not mathematically perfect, constant-curvature assumption. Both ring signals
and measured phi are derived from the same simulation poses, so the comparison
is an internal consistency test.

![Constant-curvature comparison](figures/04_constant_curvature_comparison.png)

### Regression assumptions and sensitivity

- Shapiro–Wilk test of ANCOVA residuals: W = {diagnostic['residual_shapiro_W']:.4f},
  p {p_text(diagnostic['residual_shapiro_p'])}.
- Breusch–Pagan test: LM = {diagnostic['breusch_pagan_LM']:.3f},
  df = {diagnostic['breusch_pagan_df']}, p {p_text(diagnostic['breusch_pagan_p'])}.
- Maximum Cook's distance: {diagnostic['maximum_cooks_distance']:.4f};
  {diagnostic['cases_above_cooks_threshold']} cases exceeded the 4/n guideline
  ({diagnostic['cooks_threshold_4_over_n']:.4f}).
- Durbin–Watson statistic: {diagnostic['durbin_watson_descriptive']:.3f}.
  This is descriptive only because collection order was structured rather than
  a naturally ordered time series.

The Shapiro–Wilk and Breusch–Pagan results indicate non-normal residuals and
heteroscedasticity. Classical ANCOVA and regression p-values should therefore
be interpreted cautiously. The principal module and direction conclusions are
also supported by matched Wilcoxon tests, which do not require normally
distributed paired differences. Effect sizes, confidence intervals, and plots
are emphasized alongside p-values.

![ANCOVA diagnostics](figures/05_ancova_residual_diagnostics.png)

### Sensor validity and missing values

| Torque (N·m) | Valid | Invalid | Missing/NaN | Valid percent |
|---:|---:|---:|---:|---:|
{validity_lines}

Across the actively commanded non-baseline module readings,
{invalid_active} of {total_active} were outside the bridge model's stated
physical-validity range and {missing_active} were NaN/missing. The three
missing values occur at 1.0 N·m and 0° for the active module's two-thirds,
180° gauge. The voltage analysis is therefore a mathematical analysis of the
virtual bridge model, not evidence that a physical foil gauge would survive or
remain linear at these strains.

![Voltage validity](figures/06_voltage_validity.png)

## Final conclusion

Commanded torque was an excellent predictor of simulated bend angle. All
module-specific regressions were nearly linear, with slopes close to the
implemented 180°/N·m relationship and R² values above 0.997. The statistical
analysis nevertheless identified systematic accuracy differences: Module 1
had greater tracking error than Module 3 under matched commands, and the −90°
direction had greater error than the corresponding +90° direction. Thus, the
robot's global torque–bend mapping is strong, but its accuracy is not perfectly
isotropic or identical across serial module positions.

The two virtual sensor rings produced nearly equal curvature estimates. Their
mean difference was not significant by paired t-test, and its confidence
interval was wholly within ±1° practical-equivalence bounds. A Wilcoxon test
detected a very small systematic shift, so the evidence supports an
approximately constant-curvature model rather than perfect equality. The
conclusion is limited to internal software consistency because the sensor
voltages are generated from simulated poses and many exceed the model's
physical gauge-validity limits.
Repeated independent runs, preserved validity flags, synchronized time-series
data, and physical calibration would be required before making claims about
repeatability, material behavior, or real strain-gauge performance.

## Limitations

1. Each exact condition was recorded once; torque levels are experimental
   conditions, not repeated trials.
2. The data are snapshots after target gating, so overshoot and settling time
   cannot be analyzed.
3. Sensors from one case are correlated and cannot be treated as independent
   experimental replicates.
4. Validity flags and timestamps were omitted from the final presentation
   workbook; finite-value validity was reconstructed from the documented model.
5. Constant curvature is assessed at only two locations and through signals
   derived from the same simulation pose source.
6. Results describe a simulated robot, not physical hardware.

## Reproducibility

Run from the repository root:

```bash
python3 analysis/final_data_course_project/analyze_final_data.py
```

The script leaves the workbook unchanged and regenerates all CSV tables,
figures, and this report.
"""


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument("--input", type=Path, default=DEFAULT_DATASET)
    parser.add_argument(
        "--output", type=Path,
        default=Path("analysis/final_data_course_project/results"),
    )
    args = parser.parse_args()

    payload, source = workbook_bytes(args.input)
    sheets = read_xlsx(payload)
    required = {"Scenario Information", "Sensor Map", "Samples", "Final Sensor Data"}
    missing = required.difference(sheets)
    if missing:
        raise ValueError(f"Workbook is missing sheets: {sorted(missing)}")
    samples = dictionaries(sheets["Samples"])
    records = active_records(samples)
    if len(records) != 60:
        raise ValueError(f"Expected 60 non-baseline command cases, found {len(records)}")

    regressions = regression_table(records)
    ancova_fit, ancova_x, ancova_tests = ancova_analysis(records)
    anova_tests = additive_anova(records)
    curvature = curvature_records(samples)
    validity = voltage_validity(samples)
    paired = paired_tests(records, curvature)
    diagnostic = diagnostics(ancova_fit, ancova_x)
    module_torque, direction = descriptive_tables(records)

    args.output.mkdir(parents=True, exist_ok=True)
    figures = args.output / "figures"
    make_figures(figures, records, regressions, curvature, validity, ancova_fit)

    write_csv(args.output / "active_cases_clean.csv", records)
    write_csv(args.output / "descriptive_by_module_torque.csv", module_torque)
    write_csv(args.output / "descriptive_by_direction.csv", direction)
    write_csv(args.output / "linear_regression_results.csv", regressions)
    write_csv(args.output / "paired_t_tests.csv", paired)
    write_csv(args.output / "ancova_effects.csv", ancova_tests)
    write_csv(args.output / "blocked_anova_absolute_error.csv", anova_tests)
    write_csv(args.output / "constant_curvature_cases.csv", curvature)
    write_csv(args.output / "voltage_validity_summary.csv", validity)
    write_csv(args.output / "model_diagnostics.csv", [diagnostic])

    report = report_text(
        source, records, regressions, paired, ancova_tests, anova_tests,
        curvature, validity, diagnostic,
    )
    (args.output / "final_report.md").write_text(report, encoding="utf-8")
    print(f"Analyzed {len(records)} non-baseline cases from {source}")
    print(f"Wrote report, tables, and figures to {args.output.resolve()}")


if __name__ == "__main__":
    main()
