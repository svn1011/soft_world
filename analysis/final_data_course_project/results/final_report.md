# Statistical Analysis of SoftWorld Final Sensor Data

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

- Source: `Git object Data-Collection:research_data_working/Final Data.xlsx`
- Workbook: `Final Data.xlsx`
- Sweep: one module commanded at a time
- Torque levels: 0.25, 0.50, 0.75, and 1.00 N·m
- Directions: −90°, −45°, 0°, 45°, and 90°
- Modules: 1, 2, and 3
- Non-baseline experimental units: 60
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
\phi_{expected}=180\tau,
\quad e_\phi=\phi_{measured}-\phi_{expected},
\quad |e_\phi|=\left|e_\phi\right|.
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
| Module 1 | 20 | 179.183 | [174.742, 183.623] | 0.99750 | 2.506 | = 0.7035 |
| Module 2 | 20 | 180.526 | [177.313, 183.739] | 0.99871 | 1.814 | = 0.7349 |
| Module 3 | 20 | 178.645 | [177.167, 180.122] | 0.99972 | 0.834 | = 0.0699 |

All module slopes were close to 180°/N·m and all R² values exceeded 0.997.
The slope-equals-180 tests evaluate agreement with the implemented mapping;
they are more informative here than merely testing whether the slope is zero.

![Torque–bend regression](figures/01_torque_bend_regression.png)

### Factorial ANCOVA

Measured phi was modeled using centered torque, module, direction,
torque-by-module interactions, and torque-by-direction interactions.

| Effect | F | df | p | Partial η² |
|---|---:|---:|---:|---:|
| Overall torque terms | 9528.693 | 7, 46 | < 0.001 | 0.999 |
| Module and torque-by-module terms | 3.434 | 4, 46 | = 0.0154 | 0.230 |
| Direction and torque-by-direction terms | 5.590 | 8, 46 | < 0.001 | 0.493 |
| Torque-by-module interaction | 0.648 | 2, 46 | = 0.5277 | 0.027 |
| Torque-by-direction interaction | 3.806 | 4, 46 | = 0.0094 | 0.249 |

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
| Module | 8.504 | 2, 50 | < 0.001 | 0.254 |
| Direction | 6.308 | 4, 50 | < 0.001 | 0.335 |
| Torque level (blocking factor) | 0.607 | 3, 50 | = 0.6136 | 0.035 |

![Error by direction](figures/02_error_by_direction.png)

![Module-direction heatmap](figures/03_module_direction_error_heatmap.png)

### Planned paired comparisons

For matched torque and direction conditions, Module 1 had mean absolute error
2.416°, compared with 0.512°
for Module 3. The paired difference was 1.905°,
\(t(19)=3.691\), unadjusted
\(p = 0.0016\), Holm-adjusted
\(p = 0.0047\), with paired effect size
\(d_z=0.825\). Because paired differences were
non-normal, the Wilcoxon signed-rank sensitivity test was also evaluated:
\(W=15.0\),
\(p < 0.001\). It supports the same conclusion.

The −90° direction had mean absolute error 2.864°,
compared with 0.327° at +90°. The paired
difference was 2.538°,
\(t(11)=3.011\), unadjusted
\(p = 0.0118\), Holm-adjusted
\(p = 0.0237\),
\(d_z=0.869\). The nonparametric sensitivity test
also found a directional difference, \(W=3.0\),
\(p = 0.0024\).

### Constant-curvature analysis

There were 57 complete non-baseline cases for the paired ring
analysis. The mean one-third ring-equivalent bend was 107.551°,
and the mean two-thirds estimate was 107.600°. Their paired
mean difference was 0.049° with mean
absolute difference 0.125°. The paired test gave
\(t(56)=1.476\),
\(p = 0.1455\). Ring estimates were very strongly
correlated, \(r=0.999987\),
\(p < 0.001\). The mean of the two ring estimates
had an MAE of 0.184° relative to measured module phi.

The paired mean-difference 95% CI was
[-0.018°, 0.116°],
entirely inside a prespecified practical-equivalence band of ±1°. The paired
differences were strongly non-normal, and the Wilcoxon signed-rank test detected
a small systematic location shift, \(W=452.0\),
\(p = 0.0029\). Thus exact distributional equality is
not supported, but the magnitude of the ring disagreement is practically small
relative to 45°–180° commanded bends. This is consistent with an approximate,
not mathematically perfect, constant-curvature assumption. Both ring signals
and measured phi are derived from the same simulation poses, so the comparison
is an internal consistency test.

![Constant-curvature comparison](figures/04_constant_curvature_comparison.png)

### Regression assumptions and sensitivity

- Shapiro–Wilk test of ANCOVA residuals: W = 0.9445,
  p = 0.0087.
- Breusch–Pagan test: LM = 35.854,
  df = 13, p < 0.001.
- Maximum Cook's distance: 0.2861;
  4 cases exceeded the 4/n guideline
  (0.0667).
- Durbin–Watson statistic: 2.411.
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
| 0.00 | 18 | 0 | 0 | 100.0% |
| 0.25 | 10 | 80 | 0 | 11.1% |
| 0.50 | 10 | 80 | 0 | 11.1% |
| 0.75 | 12 | 78 | 0 | 13.3% |
| 1.00 | 12 | 75 | 3 | 13.3% |

Across the actively commanded non-baseline module readings,
313 of 360 were outside the bridge model's stated
physical-validity range and 3 were NaN/missing. The three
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
