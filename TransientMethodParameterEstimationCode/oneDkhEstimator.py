#!/usr/bin/env python3
"""
oneDkhEstimator.py -- modernized 1-D transient convection parameter estimator.

This is a cleaned-up version of the original 2021 script for the model in

    https://doi.org/10.1016/j.applthermaleng.2020.116362

Major fixes/changes in this version
-----------------------------------
1. Fixes the undefined ``plotname`` bug.
2. Uses pathlib consistently for paths.
3. Writes PDF plots by default to FIGS/.
4. Writes tabular results to CSV and, when openpyxl is available, XLSX.
5. Adds a command-line interface for material/test/file selection.
6. Discovers matching CSV files in the data directory by default and reports
   only the number selected, not a list of expected-but-missing files.
7. Replaces the old xlwt dependency with openpyxl fallback logic.
8. Uses residual RMS and a safer covariance calculation based on the Jacobian.
9. Keeps the original three-stage estimation logic:
      a. finite-difference boundary fit,
      b. steady-state fit for initial k guess,
      c. transient h, k, Pss fit.
10. Vectorizes the Fourier-series transient model over the retained modes.
11. Processes independent data files in parallel; automatic worker selection is
   capped by the number of files so 9 files do not spawn 16 workers.
12. Reads data robustly after arbitrary metadata/header preamble lines.
13. Requires at least 8 numeric columns but safely ignores extra acquisition columns.
14. (v2.4.0) Rewrites the transient model so the removable singularities at
   alpha == nu and alpha == beta^2 + nu stay finite instead of returning NaN.
15. (v2.4.0) Transient h/k/Pss 95% intervals use a Newey-West (HAC) sandwich
   covariance, because the residuals are strongly autocorrelated in time and
   across thermocouples. The old i.i.d. intervals are kept as *_95_iid.
   Set the lag with --hac-lag (default: automatic from the residual ACF).
16. (v2.5.0) Adds the root-mean-square error of the transient fit to the
   results files: transient_rmse = sqrt(mean((model - data)^2)) over all six
   thermocouples (deg C), and rmse_TC1 ... rmse_TC6 for each thermocouple.
   (transient_rms is the older sqrt(RSS/dof) value, nearly identical.)
17. (v2.6.0) Subtracts each thermocouple's pre-heat mean (first
   --baseline-samples samples, default 3, i.e. 0-0.4 s at 5 Hz) before any
   fitting, because the TCs read up to ~1 K below zero before heating starts.
   Use --baseline-samples 0 to turn this off.
18. (v2.6.0) The heater-input time constants alpha and tau are refit together
   with h, k and Pss in the transient fit (--fit-input, the default). The
   boundary-gradient values are used only as the starting guess. Use
   --no-fit-input for the old behaviour (alpha, tau fixed from the gradient).
19. (v2.6.0) Any thermocouple can be excluded from all fits with --ex-TC#
   (e.g. --ex-TC2) or --exclude-tc 2 [5 ...]. The boundary gradient then uses
   the first three remaining TCs, and the steady-state and transient fits use
   only the remaining TCs. rmse_TC# is still reported for every TC (excluded
   ones are prediction errors, not fitted), and transient_rmse is over the
   fitted TCs only.

Examples
--------
Run all matching aluminum temperature files found in DATA_DIR:

    python oneDkhEstimator.py

Run all available temperature files for Al, Cu, and SS:

    python oneDkhEstimator.py --material all --test temp --data-dir data

Run the built-in legacy expected file list instead of directory discovery:

    python oneDkhEstimator.py --material al --test temp --expected-list

Leave TC2 out of every fit (boundary gradient, steady state and transient):

    python oneDkhEstimator.py --ex-TC2

Reproduce the v2.5.0 behaviour (no baseline subtraction, alpha/tau fixed):

    python oneDkhEstimator.py --baseline-samples 0 --no-fit-input

Run just one file with fewer Fourier terms for a fast smoke test:

    python oneDkhEstimator.py --material al --files 50al1 --N 25 --no-show

Notes
-----
The CSV input file is expected to contain at least eight columns:

    time, TC1, TC2, TC3, TC4, TC5, TC6, duty_cycle [, extra columns ...]

Files may include arbitrary metadata/header preamble lines before the numeric
data begin. Numeric data rows are detected by finding rows with at least eight
numeric columns. If future acquisition files contain up to 21 columns, this
script uses the first eight columns above and safely ignores the trailing
columns unless/until they are explicitly mapped. The six thermocouple channels
are assumed to be temperature rises relative to the ambient/reference value.
The ambient Tinf is used only for plotting absolute temperatures.
"""

from __future__ import annotations

import argparse
import csv
import math
import os
import sys
import time
from concurrent.futures import ProcessPoolExecutor, as_completed
from dataclasses import dataclass
from pathlib import Path
from typing import Iterable, Sequence

import matplotlib
import matplotlib.pyplot as plt
import numpy as np
from scipy.optimize import least_squares


PROGRAM_NAME = "oneDkhEstimator"
VERSION = "2.6.0"


@dataclass(frozen=True)
class MaterialCase:
    key: str
    label: str
    x_tc: tuple[float, float, float, float, float, float]  # thermocouple locations, m
    rho: float                                             # density, kg/m^3
    diameter: float                                        # rod diameter, m
    length: float                                          # rod length, m
    c_p: float                                             # specific heat, J/(kg K)
    plot_time: float                                       # plot x-limit, s
    temp_files: tuple[str, ...]
    temp_v_guess: tuple[float, ...]
    temp_ymax: tuple[float, ...]
    temp_tinf: float
    wind_files: tuple[str, ...]
    wind_v_guess: tuple[float, ...]
    wind_ymax: tuple[float, ...]
    wind_tinf: float


MATERIALS: dict[str, MaterialCase] = {
    "cu": MaterialCase(
        key="cu",
        label="Copper",
        x_tc=(0.000, 0.015, 0.030, 0.045, 0.060, 0.075),
        rho=8912.93,
        diameter=0.003175,
        length=0.150,
        c_p=384.93,
        plot_time=300.0,
        temp_files=("65cu1", "75cu1", "85cu1"),
        temp_v_guess=(6.0, 6.0, 6.0),
        temp_ymax=(90.0, 100.0, 110.0),
        temp_tinf=22.0,
        wind_files=("cu1", "cu2", "cu3", "cu4", "cu5", "cu6", "cu7", "cu8", "cu9", "cu10"),
        wind_v_guess=(1.0, 2.0, 3.0, 4.0, 5.0, 6.0, 7.0, 8.0, 9.0, 10.0),
        wind_ymax=(90.0,) * 10,
        wind_tinf=22.0,
    ),
    "al": MaterialCase(
        key="al",
        label="Aluminum",
        #x_tc=(0.000, 0.010, 0.020, 0.030, 0.040, 0.050),
        x_tc=(0.000, 0.01975, 0.0304, 0.04058, 0.05052, 0.06018),
        rho=2767.99,
        diameter=0.003175,
        length=0.150,
        c_p=896.0,
        plot_time=300.0,
        temp_files=("65al1", "65al2", "65al3", "75al1", "75al2", "75al3", "85al1", "85al2", "85al3"),
        temp_v_guess=(6.0,) * 9,
        temp_ymax=(90.0, 90.0, 90.0, 100.0, 100.0, 100.0, 110.0, 110.0, 110.0),
        temp_tinf=22.0,
        wind_files=("al1", "al2", "al3", "al4", "al5", "al6", "al7", "al8", "al9", "al10"),
        wind_v_guess=(1.0, 2.0, 3.0, 4.0, 5.0, 6.0, 7.0, 8.0, 9.0, 10.0),
        wind_ymax=(90.0,) * 10,
        wind_tinf=20.6,
    ),
    "ss": MaterialCase(
        key="ss",
        label="Stainless steel",
        x_tc=(0.000, 0.007, 0.014, 0.021, 0.028, 0.035),
        rho=8030.0,
        diameter=0.003175,
        length=0.150,
        c_p=502.0,
        plot_time=800.0,
        temp_files=("65ss1", "65ss2", "65ss3", "75ss1", "75ss2", "75ss3", "85ss1", "85ss2", "85ss3"),
        temp_v_guess=(6.0,) * 9,
        temp_ymax=(90.0, 90.0, 90.0, 100.0, 100.0, 100.0, 110.0, 110.0, 110.0),
        temp_tinf=22.0,
        wind_files=("ss1", "ss2", "ss3", "ss4", "ss5", "ss6", "ss7", "ss8", "ss9", "ss10"),
        wind_v_guess=(1.0, 2.0, 3.0, 4.0, 5.0, 6.0, 7.0, 8.0, 9.0, 10.0),
        wind_ymax=(90.0,) * 10,
        wind_tinf=21.2,
    ),
}


RESULT_COLUMNS = [
    "version",
    "run_timestamp",
    "material",
    "test",
    "filename",
    "n_rows",
    "n_columns_detected",
    "skipped_preamble_rows",
    "N_terms",
    "optimizer_method",
    "success_boundary",
    "success_steady",
    "success_transient",
    "excluded_TCs",
    "fitted_TCs",
    "baseline_samples",
    "baseline_TC1",
    "baseline_TC2",
    "baseline_TC3",
    "baseline_TC4",
    "baseline_TC5",
    "baseline_TC6",
    "fit_input",
    "boundary_temp_grad",
    "boundary_alpha",
    "boundary_tau",
    "boundary_rms",
    "boundary_temp_grad_95",
    "boundary_alpha_95",
    "boundary_tau_95",
    "steady_temp_grad",
    "steady_h_over_k",
    "steady_rms",
    "steady_temp_grad_95",
    "steady_h_over_k_95",
    "h_initial",
    "k_initial",
    "Pss_initial",
    "h",
    "k",
    "Pss",
    "transient_alpha",
    "transient_tau",
    "transient_rms",
    "transient_rmse",
    "rmse_TC1",
    "rmse_TC2",
    "rmse_TC3",
    "rmse_TC4",
    "rmse_TC5",
    "rmse_TC6",
    "h_95",
    "k_95",
    "Pss_95",
    "h_95_iid",
    "k_95_iid",
    "Pss_95_iid",
    "transient_hac_lag",
    "duty_cycle_initial",
    "duty_cycle_final",
    "duty_cycle_mean",
    "plot_file",
    "error_message",
]


def natural_convection_h_guess(v: float, diameter: float) -> float:
    """Initial h guess from the Churchill-Bernstein-style cylinder correlation used in the original script."""
    rho_air = 1.23
    mu_air = 1.789e-5
    pr = 0.71
    k_air = 0.02602

    re = rho_air * v * diameter / mu_air
    return k_air / diameter * (
        0.3
        + 0.62 * re**0.5 * pr ** (1.0 / 3.0)
        / (1.0 + (0.4 / pr) ** (2.0 / 3.0)) ** 0.25
        * (1.0 + (re / 282000.0) ** (5.0 / 8.0)) ** (-4.0 / 5.0)
    )


@dataclass(frozen=True)
class LoadedData:
    """Parsed acquisition data used by the estimator."""

    t: np.ndarray
    tc: np.ndarray
    duty_cycle: np.ndarray
    n_columns_detected: int
    skipped_preamble_rows: int


def _parse_numeric_row(row: Sequence[str], min_cols: int = 8) -> tuple[list[float], int] | None:
    """Return all numeric values from a data row if the first min_cols are numeric.

    Only the first eight columns are currently used by the estimator, but the
    parser accepts and counts additional numeric acquisition channels so files
    with 21 columns do not fail just because they contain extra data.
    """
    if len(row) < min_cols:
        return None

    stripped = [str(cell).strip() for cell in row]
    try:
        first = [float(cell) for cell in stripped[:min_cols]]
    except ValueError:
        return None

    # Count additional numeric columns for bookkeeping. Stop at the first
    # nonnumeric trailing value because some loggers may append comments.
    values = first
    for cell in stripped[min_cols:]:
        if cell == "":
            break
        try:
            values.append(float(cell))
        except ValueError:
            break
    return values, len(values)


def load_six_tc_csv(path: Path) -> LoadedData:
    """Return parsed time, TC, duty-cycle, and file-format bookkeeping.

    The acquisition files may contain metadata lines such as program name,
    acquisition code version, firmware version, date/time stamp, operator notes,
    or a column-name header before the tabular data. This reader scans until it
    finds rows whose first eight columns are numeric:

        time, TC1, TC2, TC3, TC4, TC5, TC6, duty_cycle

    Extra numeric columns are accepted and ignored by the current estimator.
    """
    rows: list[list[float]] = []
    skipped_preamble = 0
    max_columns_detected = 0

    with path.open("r", newline="", errors="ignore") as fp:
        reader = csv.reader(fp)
        for row in reader:
            if not row or all(not str(cell).strip() for cell in row):
                skipped_preamble += 1
                continue

            parsed = _parse_numeric_row(row, 8)
            if parsed is None:
                skipped_preamble += 1
                continue

            values, n_cols = parsed
            max_columns_detected = max(max_columns_detected, n_cols)
            rows.append(values[:8])

    if not rows:
        raise ValueError(
            f"{path.name} has no numeric data rows. Expected at least eight numeric columns: "
            "time, TC1, TC2, TC3, TC4, TC5, TC6, duty_cycle"
        )

    data = np.asarray(rows, dtype=float)

    t = np.asarray(data[:, 0], dtype=float)
    tt = np.asarray(data[:, 1:7], dtype=float).T
    duty_cycle = np.asarray(data[:, 7], dtype=float)

    good = np.isfinite(t) & np.isfinite(duty_cycle)
    for row in tt:
        good &= np.isfinite(row)

    t = t[good]
    tt = tt[:, good]
    duty_cycle = duty_cycle[good]

    if t.size < 10:
        raise ValueError(f"{path.name} has too few valid rows after parsing")

    return LoadedData(
        t=t,
        tc=tt,
        duty_cycle=duty_cycle,
        n_columns_detected=max_columns_detected,
        skipped_preamble_rows=skipped_preamble,
    )


def rms_and_covariance(residuals: np.ndarray, jacobian: np.ndarray, n_params: int) -> tuple[float, np.ndarray]:
    """
    Return residual RMS estimate and 95% parameter half-widths.

    The old script used sqrt(sum(abs(residual))/(dof)), which is not the usual
    least-squares variance estimate. Here we use sqrt(RSS/dof) and the diagonal
    of inv(J'J). A pseudo-inverse is used if J'J is singular or nearly singular.
    """
    residuals = np.asarray(residuals, dtype=float)
    jacobian = np.asarray(jacobian, dtype=float)
    dof = max(residuals.size - n_params, 1)
    sigma = float(np.sqrt(np.sum(residuals**2) / dof))

    jtj = jacobian.T @ jacobian
    try:
        cov = np.linalg.inv(jtj)
    except np.linalg.LinAlgError:
        cov = np.linalg.pinv(jtj)

    diag = np.diag(cov)
    half_widths = 1.96 * sigma * np.sqrt(np.where(diag >= 0.0, diag, np.nan))
    return sigma, half_widths


def auto_hac_lag(residuals: np.ndarray, n_series: int) -> int:
    """Pick a Newey-West lag from where the residual autocorrelation dies out.

    The residuals are split into ``n_series`` equal-length time series (one per
    thermocouple, in the stacked TC-block order). The pooled autocorrelation is
    computed over all series and the lag is the first one at which it falls
    below 1/e, capped at a quarter of the series length.
    """
    r = np.asarray(residuals, dtype=float).reshape(n_series, -1)
    n_time = r.shape[1]
    max_lag = max(1, n_time // 4)
    x = r - r.mean(axis=1, keepdims=True)
    denom = float(np.sum(x * x))
    if n_time < 3 or denom <= 0.0:
        return 1
    for lag in range(1, max_lag + 1):
        if np.sum(x[:, :-lag] * x[:, lag:]) / denom < 1.0 / math.e:
            return lag
    return max_lag


def hac_half_widths(
    residuals: np.ndarray,
    jacobian: np.ndarray,
    n_series: int = 1,
    lag: int | None = None,
) -> tuple[np.ndarray, int]:
    """Return 95% half-widths from a Newey-West (HAC) sandwich covariance.

    The fitted residuals are strongly autocorrelated in time (they are mostly
    model misfit, not white noise), so the i.i.d. formula in
    rms_and_covariance treats ~9000 correlated samples as independent and gives
    intervals that are far too narrow. Here the per-sample scores J_i * r_i are
    summed across the ``n_series`` thermocouples at each time step, so
    correlation between thermocouples is included, and then combined over time
    with Bartlett weights up to ``lag``:

        cov = (J'J)^-1  S  (J'J)^-1,
        S   = G0 + sum_{l=1..L} (1 - l/(L+1)) (G_l + G_l')

    ``lag=None`` picks the lag automatically with auto_hac_lag.
    """
    residuals = np.asarray(residuals, dtype=float)
    jacobian = np.asarray(jacobian, dtype=float)
    n_params = jacobian.shape[1]

    if lag is None or lag < 0:
        lag = auto_hac_lag(residuals, n_series)
    scores = (jacobian * residuals[:, None]).reshape(n_series, -1, n_params).sum(axis=0)
    n_time = scores.shape[0]
    lag = int(min(max(lag, 0), n_time - 1))

    s = scores.T @ scores
    for l in range(1, lag + 1):
        w = 1.0 - l / (lag + 1.0)
        g = scores[l:].T @ scores[:-l]
        s += w * (g + g.T)

    jtj = jacobian.T @ jacobian
    try:
        bread = np.linalg.inv(jtj)
    except np.linalg.LinAlgError:
        bread = np.linalg.pinv(jtj)
    cov = bread @ s @ bread

    diag = np.diag(cov)
    half_widths = 1.96 * np.sqrt(np.where(diag >= 0.0, diag, np.nan))
    return half_widths, lag


def fit_least_squares(fun, x0: Sequence[float], method: str, bounds=None, max_nfev: int | None = None):
    kwargs = dict(method=method, max_nfev=max_nfev, x_scale="jac")
    if method != "lm" and bounds is not None:
        kwargs["bounds"] = bounds
    return least_squares(fun, x0, **kwargs)


def fit_boundary_model(
    t: np.ndarray,
    tc: np.ndarray,
    x_tc: Sequence[float],
    method: str,
    max_nfev: int | None,
    tc_index: Sequence[int] = (0, 1, 2),
):
    # One-sided three-point estimate of -dT/dx at x = x_tc[i0], valid for uneven
    # spacing (x0, x0 + a, x0 + b). Reduces to (3T0 - 4T1 + T2)/(2a) when b = 2a.
    # tc_index picks the three thermocouples used (default TC1, TC2, TC3).
    i0, i1, i2 = (int(i) for i in tc_index)
    a = float(x_tc[i1]) - float(x_tc[i0])
    b = float(x_tc[i2]) - float(x_tc[i0])
    boundary_gradient = (
        (a + b) / (a * b) * tc[i0]
        - b / (a * (b - a)) * tc[i1]
        + a / (b * (b - a)) * tc[i2]
    )

    def residual(v_scaled: np.ndarray) -> np.ndarray:
        temp_grad = v_scaled[0]
        alpha = v_scaled[1] / 10000.0
        tau = v_scaled[2] / 10.0
        pred = temp_grad * (1.0 - np.exp(-alpha * (t + tau)))
        if not np.all(np.isfinite(pred)):
            return np.full_like(t, 1.0e12)
        return pred - boundary_gradient

    x0 = np.array([3000.0, 700.0, 30.0], dtype=float)
    # temp_grad >= 0, alpha >= 0, tau may be slightly negative due to trigger/timing offset.
    bounds = ([0.0, 1.0e-12, -1.0e5], [np.inf, np.inf, 1.0e5])
    out = fit_least_squares(residual, x0, method=method, bounds=bounds, max_nfev=max_nfev)

    rms, hw_scaled = rms_and_covariance(out.fun, out.jac, 3)
    values = np.array([out.x[0], out.x[1] / 10000.0, out.x[2] / 10.0], dtype=float)
    half_widths = np.array([hw_scaled[0], hw_scaled[1] / 10000.0, hw_scaled[2] / 10.0], dtype=float)
    return out, values, rms, half_widths, boundary_gradient


def fit_steady_state_model(tc: np.ndarray, x_tc_repeated: np.ndarray, material: MaterialCase, method: str, max_nfev: int | None):
    n_tail = min(20, tc.shape[1])
    tss = tc[:, -n_tail:].reshape(-1)
    xss = x_tc_repeated[:, -n_tail:].reshape(-1)
    diameter = material.diameter
    length = material.length

    def residual(v: np.ndarray) -> np.ndarray:
        if v[1] <= 0:
            return np.full_like(tss, 1.0e12)
        m = np.sqrt(4.0 * v[1] / diameter)
        pred = v[0] / m * np.cosh(m * (length - xss)) / np.sinh(m * length)
        if not np.all(np.isfinite(pred)):
            return np.full_like(tss, 1.0e12)
        return pred - tss

    x0 = np.array([50.0, 1.0], dtype=float)
    bounds = ([0.0, 1.0e-12], [np.inf, np.inf])
    out = fit_least_squares(residual, x0, method=method, bounds=bounds, max_nfev=max_nfev)
    rms, hw = rms_and_covariance(out.fun, out.jac, 2)
    return out, out.x.copy(), rms, hw


def _relaxation_response(alpha: float, tau: float, b, t) -> np.ndarray:
    """Return e^(-alpha tau) (e^(-alpha t) - e^(-b t))/(alpha - b) - expm1(-b t)/b.

    This is the single-mode response to the boundary heat input
    1 - e^(-alpha (t + tau)) for a mode that decays at rate b > 0. The
    alpha == b case is a removable 0/0: the divided difference
    (e^(-alpha t) - e^(-b t))/(alpha - b) -> -t e^(-b t). Whenever
    |(alpha - b) t| < 1e-3 it is evaluated as
    -t e^(-b t) (1 + x/2 + x^2/6 + x^3/24), x = -(alpha - b) t,
    which is accurate to ~1e-14 and never divides by a near-zero number.
    """
    b = np.asarray(b, dtype=float)
    t = np.asarray(t, dtype=float)
    d = alpha - b
    x = -d * t
    small = np.abs(x) < 1.0e-3
    safe_d = np.where(small, 1.0, d)
    exp_bt = np.exp(-b * t)
    series = -t * exp_bt * (1.0 + x / 2.0 + x * x / 6.0 + x * x * x / 24.0)
    direct = (np.exp(-alpha * t) - exp_bt) / safe_d
    divided_diff = np.where(small, series, direct)
    return np.exp(-alpha * tau) * divided_diff - np.expm1(-b * t) / b


class TransientModel:
    """Fourier-series transient model for one material/file."""

    def __init__(
        self,
        material: MaterialCase,
        n_terms: int,
        alpha: float,
        tau: float,
        t_vec: np.ndarray,
        x_vec: np.ndarray,
    ) -> None:
        self.material = material
        self.n_terms = int(n_terms)
        self.alpha = float(alpha)
        self.tau = float(tau)
        self.t = np.asarray(t_vec, dtype=float)
        self.x = np.asarray(x_vec, dtype=float)

        self.area = math.pi * material.diameter**2 / 4.0
        self.perimeter = math.pi * material.diameter
        self.n = np.arange(1, self.n_terms + 1, dtype=float)[:, None]
        self.lambda2 = (self.n * math.pi / material.length) ** 2  # shape (N, 1)
        self.cos_basis = np.cos((self.n * math.pi / material.length) * self.x[None, :])

    def predict(self, params: Sequence[float]) -> np.ndarray:
        h, k, pss = [float(v) for v in params]
        if h <= 0.0 or k <= 0.0 or not np.isfinite(h + k + pss):
            return np.full_like(self.t, np.nan, dtype=float)

        mat = self.material
        a = self.area
        s = self.perimeter
        rho = mat.rho
        c = mat.c_p
        alpha = self.alpha
        tau = self.tau

        nu = h * s / (rho * a * c)
        kappa = k / (rho * c)  # thermal diffusivity K in the original script
        beta2 = kappa * self.lambda2

        t = self.t[None, :]

        # Same model as the original expression, rewritten so the removable
        # singularities at alpha == nu (base term) and alpha == beta^2 + nu
        # (modal terms) stay finite. Each mode with decay rate B = beta^2 + nu
        # (B = nu for the n = 0 base term) contributes
        #     e^(-alpha tau - B t) (e^(-(alpha-B) t) - 1)/(alpha - B) + (1 - e^(-B t))/B,
        # which equals the original numerator / ((alpha - B) B) exactly.
        # kappa / k = 1 / (rho c).
        scale = pss / (rho * c * mat.length * a)
        with np.errstate(over="ignore", invalid="ignore"):
            modal = _relaxation_response(alpha, tau, beta2 + nu, t)
            modal_sum = np.sum(2.0 * scale * modal * self.cos_basis, axis=0)
            base = scale * _relaxation_response(alpha, tau, nu, self.t)
            pred = base + modal_sum

        return pred

    def residual(self, params: Sequence[float], observed: np.ndarray) -> np.ndarray:
        pred = self.predict(params)
        if not np.all(np.isfinite(pred)):
            return np.full_like(observed, 1.0e12, dtype=float)
        return pred - observed


def fit_transient_model(
    model: TransientModel,
    observed: np.ndarray,
    h0: float,
    k0: float,
    pguess: float,
    method: str,
    max_nfev: int | None,
    hac_lag: int | None = None,
    n_series: int = 6,
    fit_input: bool = False,
):
    """Fit h, k, Pss (and, with fit_input, the heater-input alpha and tau).

    Returns (out, [h, k, Pss], rms, hw, hw_iid, lag, alpha, tau). The 95%
    half-widths are for h, k, Pss only; with fit_input they come from the
    full 5-parameter covariance, so they include the alpha/tau uncertainty.
    The model's alpha and tau are left at the fitted values.
    """
    x0 = np.array([h0, k0, pguess], dtype=float)
    x0 = np.where(np.isfinite(x0), x0, np.array([10.0, 10.0, 1.0]))
    x0 = np.maximum(x0, np.array([1.0e-9, 1.0e-9, 1.0e-12]))

    if fit_input:
        # alpha is scaled by 1e-2 so all five parameters are O(1-100).
        x0 = np.concatenate([x0, [max(model.alpha, 1.0e-4) * 100.0, model.tau]])

        def residual(v: np.ndarray) -> np.ndarray:
            model.alpha = float(v[3]) / 100.0
            model.tau = float(v[4])
            return model.residual(v[:3], observed)

        bounds = ([1.0e-12, 1.0e-12, 1.0e-12, 1.0e-2, -1.0e3], [np.inf, np.inf, np.inf, 1.0e3, 1.0e3])
    else:
        def residual(v: np.ndarray) -> np.ndarray:
            return model.residual(v, observed)

        bounds = ([1.0e-12, 1.0e-12, 1.0e-12], [np.inf, np.inf, np.inf])

    out = fit_least_squares(residual, x0, method=method, bounds=bounds, max_nfev=max_nfev)
    if fit_input:
        model.alpha = float(out.x[3]) / 100.0
        model.tau = float(out.x[4])
    n_params = out.x.size
    rms, hw_iid = rms_and_covariance(out.fun, out.jac, n_params)
    # Residuals are stacked as n_series thermocouple blocks of equal length.
    hw, lag = hac_half_widths(out.fun, out.jac, n_series=n_series, lag=hac_lag)
    return out, out.x[:3].copy(), rms, hw[:3], hw_iid[:3], lag, model.alpha, model.tau


def select_files(material: MaterialCase, test: str, explicit_files: Sequence[str] | None):
    if explicit_files:
        # Accept names with or without .csv.
        # Keep the names as given so real paths and extensions survive;
        # build_run_tasks resolves each one to the actual file.
        files = tuple(explicit_files)
        v_guess = (6.0,) * len(files)
        ymax = (120.0,) * len(files)
        tinf = material.temp_tinf if test == "temp" else material.wind_tinf
        return files, v_guess, ymax, tinf

    if test == "temp":
        return material.temp_files, material.temp_v_guess, material.temp_ymax, material.temp_tinf
    return material.wind_files, material.wind_v_guess, material.wind_ymax, material.wind_tinf


def is_csv_path(path: Path) -> bool:
    """True for regular files with a .csv extension in any letter case (.csv, .CSV, .Csv)."""
    return path.suffix.lower() == ".csv" and path.is_file()


def resolve_csv_path(name: str, data_dir: Path) -> Path | None:
    """Find the real CSV file for a --files / expected-list entry.

    Accepts a basename with or without extension ("65al2", "65al2.CSV") or a
    path. A path that exists is used as given. Otherwise the stem is matched
    against DATA_DIR case-insensitively on the extension, so "65al2" finds
    "65al2.CSV". Returns None when nothing matches.
    """
    given = Path(name)
    if given.suffix.lower() == ".csv" and given.is_file():
        return given
    candidate = data_dir / given.name
    if is_csv_path(candidate):
        return candidate
    stem = given.stem if given.suffix.lower() == ".csv" else given.name
    if data_dir.is_dir():
        matches = sorted(p for p in data_dir.iterdir() if p.stem == stem and is_csv_path(p))
        if matches:
            return matches[0]
    return None


def infer_material_key_from_filename(stem: str) -> str | None:
    """Infer material from a filename stem such as 50al1, 75cu1, or 100ss1."""
    lower = stem.lower()
    # Check ss before the single-letter-ish cases to avoid accidental matches.
    if "ss" in lower:
        return "ss"
    if "cu" in lower:
        return "cu"
    if "al" in lower:
        return "al"
    return None


def default_ymax_for_file(stem: str, test: str, material: MaterialCase) -> float:
    lower = stem.lower()
    if test == "temp":
        if lower.startswith("65"):
            return 90.0
        if lower.startswith("75"):
            return 100.0
        if lower.startswith("85"):
            return 110.0
    if test == "wind":
        return 90.0
    return 120.0


def build_run_tasks(args: argparse.Namespace, data_dir: Path, plots_dir: Path) -> tuple[list[dict[str, object]], list[Path]]:
    """Build independent per-file work items for serial or parallel execution.

    Default behavior is directory discovery: scan DATA_DIR for CSV files whose
    names identify one of the known materials. This avoids noisy reports about
    files in the historical built-in lists that are not present in a particular
    working directory.

    Use --expected-list to reproduce the old behavior of selecting from the
    built-in temperature/wind filename lists. Use --files to force specific
    basenames or CSV paths.
    """
    material_keys = tuple(MATERIALS.keys()) if args.material == "all" else (args.material,)
    tasks: list[dict[str, object]] = []
    missing: list[Path] = []

    if args.files and args.expected_list:
        raise ValueError("Use either --files or --expected-list, not both.")

    # Discovery is the default. The --discover flag is retained as a harmless
    # compatibility alias for scripts written against v2.2.x.
    discovery_mode = bool(args.discover) or (not args.expected_list and not args.files)

    if discovery_mode:
        # Match the extension case-insensitively so .CSV files are not skipped.
        csv_paths = sorted(p for p in data_dir.iterdir() if is_csv_path(p))
        for path in csv_paths:
            stem = path.stem
            inferred_key = infer_material_key_from_filename(stem)
            if inferred_key is None:
                # Unknown CSVs are ignored silently in discovery mode. To run an
                # unlabeled file, provide it explicitly with --material ... --files ...
                continue
            if inferred_key not in material_keys:
                continue

            mat = MATERIALS[inferred_key]
            tinf = mat.temp_tinf if args.test == "temp" else mat.wind_tinf
            tasks.append(dict(
                task_index=len(tasks),
                material=mat,
                test=args.test,
                filename=stem,
                in_path=path,
                v_guess=6.0,
                y_max=default_ymax_for_file(stem, args.test, mat),
                tinf=tinf,
                data_dir=data_dir,
                plots_dir=plots_dir,
                n_terms=args.N,
                method=args.method,
                max_nfev=args.max_nfev,
                hac_lag=args.hac_lag,
                excluded_tcs=tuple(args.excluded_tcs),
                baseline_samples=args.baseline_samples,
                fit_input=args.fit_input,
                show=args.show,
                dpi=args.dpi,
                include_title=args.title,
            ))
        return tasks, missing

    for key in material_keys:
        mat = MATERIALS[key]
        files, v_guesses, y_maxes, tinf = select_files(mat, args.test, args.files)

        for idx, filename in enumerate(files):
            stem = Path(filename).stem
            in_path = resolve_csv_path(filename, data_dir)
            if in_path is None:
                in_path = data_dir / f"{stem}.csv"
                missing.append(in_path)
                if args.strict:
                    raise FileNotFoundError(f"[missing] {in_path}")
                # Keep default output quiet. Missing expected-list files can be
                # reported at the end with --report-missing.
                continue

            tasks.append(dict(
                task_index=len(tasks),
                material=mat,
                test=args.test,
                filename=stem,
                in_path=in_path,
                v_guess=v_guesses[min(idx, len(v_guesses) - 1)],
                y_max=y_maxes[min(idx, len(y_maxes) - 1)],
                tinf=tinf,
                data_dir=data_dir,
                plots_dir=plots_dir,
                n_terms=args.N,
                method=args.method,
                max_nfev=args.max_nfev,
                hac_lag=args.hac_lag,
                excluded_tcs=tuple(args.excluded_tcs),
                baseline_samples=args.baseline_samples,
                fit_input=args.fit_input,
                show=args.show,
                dpi=args.dpi,
                include_title=args.title,
            ))

    return tasks, missing

def _run_one_file_from_task(task: dict[str, object]) -> dict[str, object]:
    """Small top-level wrapper so ProcessPoolExecutor can pickle the work item."""
    task = dict(task)
    task.pop("task_index", None)
    return run_one_file(**task)


def run_tasks(tasks: list[dict[str, object]], *, jobs: int, strict: bool) -> list[dict[str, object]]:
    """Run per-file tasks serially or in parallel, preserving input order in results."""
    if not tasks:
        return []

    rows_by_index: dict[int, dict[str, object]] = {}

    if jobs <= 1 or len(tasks) == 1:
        for task in tasks:
            idx = int(task["task_index"])
            mat = task["material"]
            print(f"\nProcessing {mat.label} / {task['test']} / {task['in_path'].name}")
            try:
                row = _run_one_file_from_task(task)
            except Exception as exc:
                if strict:
                    raise
                print(f"  [failed] {task['in_path'].name}: {exc}")
                row = {
                    "version": VERSION,
                    "run_timestamp": time.strftime("%Y-%m-%d %H:%M:%S"),
                    "material": mat.key,
                    "test": task["test"],
                    "filename": task["filename"],
                    "error_message": str(exc),
                }
            rows_by_index[idx] = row
            if not row.get("error_message"):
                print("  h={h:.6g}, k={k:.6g}, Pss={Pss:.6g}, RMSE={rms:.4g} C".format(
                    h=row["h"], k=row["k"], Pss=row["Pss"], rms=row["transient_rmse"]
                ))
        return [rows_by_index[i] for i in sorted(rows_by_index)]

    print(f"\nRunning {len(tasks)} file(s) with {jobs} worker process(es).")
    with ProcessPoolExecutor(max_workers=jobs) as executor:
        future_to_task = {executor.submit(_run_one_file_from_task, task): task for task in tasks}
        for future in as_completed(future_to_task):
            task = future_to_task[future]
            idx = int(task["task_index"])
            mat = task["material"]
            try:
                row = future.result()
            except Exception as exc:
                if strict:
                    raise
                print(f"  [failed] {mat.label} / {task['in_path'].name}: {exc}")
                row = {
                    "version": VERSION,
                    "run_timestamp": time.strftime("%Y-%m-%d %H:%M:%S"),
                    "material": mat.key,
                    "test": task["test"],
                    "filename": task["filename"],
                    "error_message": str(exc),
                }
            rows_by_index[idx] = row
            if not row.get("error_message"):
                print("  [done] {label} / {file}: h={h:.6g}, k={k:.6g}, Pss={Pss:.6g}, RMSE={rms:.4g} C".format(
                    label=mat.label, file=task["in_path"].name, h=row["h"], k=row["k"], Pss=row["Pss"], rms=row["transient_rmse"]
                ))

    return [rows_by_index[i] for i in sorted(rows_by_index)]



def make_x_tc_matrix(x_tc: Sequence[float], n: int) -> np.ndarray:
    return np.tile(np.asarray(x_tc, dtype=float)[:, None], (1, n))


def plot_fit(
    path: Path,
    t: np.ndarray,
    tc: np.ndarray,
    material: MaterialCase,
    tinf: float,
    y_max: float,
    ptime: float,
    model: TransientModel,
    params: Sequence[float],
    title: str | None,
    show: bool,
    dpi: int,
    excluded: Sequence[int] = (),
) -> None:
    try:
        plt.rcParams.update({"font.family": "serif", "font.serif": ["Times New Roman", "Times", "DejaVu Serif"]})
    except Exception:
        pass

    fig, ax = plt.subplots(figsize=(8.0, 5.0))

    for i in range(6):
        xrow = np.full_like(t, material.x_tc[i], dtype=float)
        local_model = TransientModel(material, model.n_terms, model.alpha, model.tau, t, xrow)
        pred = local_model.predict(params)

        is_excluded = i in excluded
        label_data = "Experimental data" if i == 0 else None
        label_model = "Model" if i == 0 else None
        ax.plot(t, tc[i] + tinf, ".", color="0.65" if is_excluded else "k", markersize=3,
                label="Excluded TC (not fitted)" if is_excluded and i == min(excluded) else label_data)
        ax.plot(t, pred + tinf, "--" if is_excluded else "-", color="r", linewidth=1.5 if is_excluded else 2, label=label_model)

        label_x = min(float(ptime), float(np.nanmax(t)))
        y_last = float(tc[i, -1] + tinf - 4.0)
        tc_label = f"TC {i + 1} (excluded)" if is_excluded else f"TC {i + 1}"
        ax.text(label_x, y_last, tc_label, va="bottom", ha="right", fontsize=11)

    ax.set_xlim(0.0, ptime)
    ax.set_ylim(20.0, y_max)
    ax.set_xlabel("Time (s)")
    ax.set_ylabel(r"Temperature ($^\circ$C)")
    if title:
        ax.set_title(title)
    ax.grid(False)
    ax.legend(loc="upper left", frameon=False)
    fig.tight_layout()
    path.parent.mkdir(parents=True, exist_ok=True)
    fig.savefig(path, format="pdf", dpi=dpi)

    if show:
        plt.show()
    else:
        plt.close(fig)


def write_results_csv(path: Path, rows: list[dict[str, object]]) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    with path.open("w", newline="") as fp:
        writer = csv.DictWriter(fp, fieldnames=RESULT_COLUMNS, extrasaction="ignore")
        writer.writeheader()
        for row in rows:
            writer.writerow(row)


def write_results_xlsx(path: Path, rows: list[dict[str, object]]) -> bool:
    try:
        from openpyxl import Workbook
        from openpyxl.utils import get_column_letter
    except ImportError:
        return False

    wb = Workbook()
    ws = wb.active
    ws.title = "results"
    ws.append(RESULT_COLUMNS)
    for row in rows:
        ws.append([row.get(col, "") for col in RESULT_COLUMNS])

    for col_idx, name in enumerate(RESULT_COLUMNS, start=1):
        width = min(max(len(name) + 2, 12), 28)
        ws.column_dimensions[get_column_letter(col_idx)].width = width

    path.parent.mkdir(parents=True, exist_ok=True)
    wb.save(path)
    return True


def run_one_file(
    *,
    material: MaterialCase,
    test: str,
    filename: str,
    in_path: Path,
    v_guess: float,
    y_max: float,
    tinf: float,
    data_dir: Path,
    plots_dir: Path,
    n_terms: int,
    method: str,
    max_nfev: int | None,
    show: bool,
    dpi: int,
    include_title: bool,
    hac_lag: int | None = None,
    excluded_tcs: Sequence[int] = (),
    baseline_samples: int = 3,
    fit_input: bool = True,
) -> dict[str, object]:
    loaded = load_six_tc_csv(in_path)
    t = loaded.t
    tc = loaded.tc.copy()
    duty_cycle = loaded.duty_cycle

    # Thermocouples used in the fits (0-based), in TC order.
    excluded = sorted({int(i) - 1 for i in excluded_tcs})
    used = [i for i in range(6) if i not in excluded]
    if len(used) < 3:
        raise ValueError("at least three thermocouples must remain after --ex-TC/--exclude-tc")

    # Pre-heat baseline: subtract each TC's mean over the first samples so every
    # channel starts at zero rise, as the model assumes.
    n_base = int(max(0, min(baseline_samples, t.size)))
    baseline = tc[:, :n_base].mean(axis=1) if n_base > 0 else np.zeros(6)
    tc -= baseline[:, None]

    x_used = np.asarray(material.x_tc, dtype=float)[used]
    tc_used = tc[used]
    x_tc_matrix = make_x_tc_matrix(x_used, t.size)

    # Flatten in TC-block order: all times of the first used TC, then the next, ...
    t_stacked = np.tile(t, len(used))
    x_stacked = x_tc_matrix.reshape(-1)
    temp_stacked = tc_used.reshape(-1)

    # Boundary gradient from the first three fitted TCs (TC1, TC2, TC3 by default).
    boundary_out, boundary_vals, boundary_rms, boundary_hw, _boundary_gradient = fit_boundary_model(
        t, tc, material.x_tc, method, max_nfev, tc_index=used[:3]
    )
    alpha = float(boundary_vals[1])
    tau = float(boundary_vals[2])

    steady_out, steady_vals, steady_rms, steady_hw = fit_steady_state_model(
        tc_used, x_tc_matrix, material, method, max_nfev
    )

    h0 = natural_convection_h_guess(v_guess, material.diameter)
    h_over_k = float(steady_vals[1])
    k0 = h0 / h_over_k if h_over_k > 0.0 else np.nan
    pguess = float(steady_vals[0]) * k0 * (math.pi * material.diameter**2 / 4.0)

    transient_model = TransientModel(material, n_terms, alpha, tau, t_stacked, x_stacked)
    (transient_out, transient_vals, transient_rms, transient_hw, transient_hw_iid, transient_lag,
     alpha, tau) = fit_transient_model(
        transient_model, temp_stacked, h0, k0, pguess, method, max_nfev, hac_lag,
        n_series=len(used), fit_input=fit_input,
    )

    # RMSE (deg C). transient_rmse is over the fitted TCs; rmse_TC# is given for
    # all six, using the fitted model at each TC position (for an excluded TC it
    # is a prediction error, not a fit residual).
    fitted_resid = np.asarray(transient_out.fun, dtype=float)
    transient_rmse = float(np.sqrt(np.mean(fitted_resid**2)))
    all_model = TransientModel(
        material, n_terms, alpha, tau, np.tile(t, 6), make_x_tc_matrix(material.x_tc, t.size).reshape(-1)
    )
    tc_resid = (all_model.predict(transient_vals) - tc.reshape(-1)).reshape(6, -1)
    rmse_tc = np.sqrt(np.mean(tc_resid**2, axis=1))

    plot_path = plots_dir / f"{filename}_fit.pdf"
    title = f"{material.label} {filename}: h={transient_vals[0]:.4g}, k={transient_vals[1]:.4g} W/(m K)" if include_title else None
    plot_fit(
        plot_path,
        t,
        tc,
        material,
        tinf,
        y_max,
        material.plot_time,
        TransientModel(material, n_terms, alpha, tau, t, np.zeros_like(t)),
        transient_vals,
        title,
        show,
        dpi,
        excluded=excluded,
    )

    return {
        "version": VERSION,
        "run_timestamp": time.strftime("%Y-%m-%d %H:%M:%S"),
        "material": material.key,
        "test": test,
        "filename": filename,
        "n_rows": int(t.size),
        "n_columns_detected": int(loaded.n_columns_detected),
        "skipped_preamble_rows": int(loaded.skipped_preamble_rows),
        "N_terms": int(n_terms),
        "optimizer_method": method,
        "success_boundary": bool(boundary_out.success),
        "success_steady": bool(steady_out.success),
        "success_transient": bool(transient_out.success),
        "excluded_TCs": " ".join(f"TC{i + 1}" for i in excluded),
        "fitted_TCs": " ".join(f"TC{i + 1}" for i in used),
        "baseline_samples": n_base,
        **{f"baseline_TC{i + 1}": float(baseline[i]) for i in range(6)},
        "fit_input": bool(fit_input),
        "boundary_temp_grad": boundary_vals[0],
        "boundary_alpha": boundary_vals[1],
        "boundary_tau": boundary_vals[2],
        "boundary_rms": boundary_rms,
        "boundary_temp_grad_95": boundary_hw[0],
        "boundary_alpha_95": boundary_hw[1],
        "boundary_tau_95": boundary_hw[2],
        "steady_temp_grad": steady_vals[0],
        "steady_h_over_k": steady_vals[1],
        "steady_rms": steady_rms,
        "steady_temp_grad_95": steady_hw[0],
        "steady_h_over_k_95": steady_hw[1],
        "h_initial": h0,
        "k_initial": k0,
        "Pss_initial": pguess,
        "h": transient_vals[0],
        "k": transient_vals[1],
        "Pss": transient_vals[2],
        "transient_alpha": float(alpha),
        "transient_tau": float(tau),
        "transient_rms": transient_rms,
        "transient_rmse": transient_rmse,
        **{f"rmse_TC{i + 1}": float(rmse_tc[i]) for i in range(6)},
        "h_95": transient_hw[0],
        "k_95": transient_hw[1],
        "Pss_95": transient_hw[2],
        "h_95_iid": transient_hw_iid[0],
        "k_95_iid": transient_hw_iid[1],
        "Pss_95_iid": transient_hw_iid[2],
        "transient_hac_lag": int(transient_lag),
        "duty_cycle_initial": float(duty_cycle[0]),
        "duty_cycle_final": float(duty_cycle[-1]),
        "duty_cycle_mean": float(np.mean(duty_cycle)),
        "plot_file": str(plot_path),
        "error_message": "",
    }


def existing_data_dir_near_script() -> Path:
    script_dir = Path(__file__).resolve().parent
    candidate = script_dir / "data"
    return candidate if candidate.exists() else script_dir


def parse_args(argv: Sequence[str] | None = None) -> argparse.Namespace:
    parser = argparse.ArgumentParser(
        description="Estimate h, k, and steady power for 1-D transient convection data.",
        formatter_class=argparse.ArgumentDefaultsHelpFormatter,
    )
    
    parser.add_argument(
        "--version",
        action="version",
        version=f"{PROGRAM_NAME} version {VERSION}",
        help="show program version and exit",
    )
    
    parser.add_argument("--material", choices=("al", "cu", "ss", "all"), default="al", help="material case to run")
    parser.add_argument("--test", choices=("temp", "wind"), default="temp", help="test set to run")
    parser.add_argument("--files", nargs="+", help="specific CSV basenames or filenames to process")
    parser.add_argument("--discover", action="store_true", help="scan DATA_DIR for CSV files and infer material from filenames; this is already the default unless --files or --expected-list is used")
    parser.add_argument("--expected-list", action="store_true", help="use the built-in historical file lists for the selected material/test instead of scanning DATA_DIR")
    parser.add_argument("--report-missing", action="store_true", help="when using --expected-list, print the expected CSV files that were not found")
    parser.add_argument("--data-dir", type=Path, default=existing_data_dir_near_script(), help="directory containing CSV data")
    parser.add_argument("--output-dir", type=Path, default=Path(__file__).resolve().parent, help="directory for result files")
    parser.add_argument("--plots-dir", type=Path, help="directory for PDF plots; default is OUTPUT_DIR/FIGS")
    parser.add_argument("--results-name", default="oneDkh_results", help="base filename for CSV/XLSX results")
    parser.add_argument("--N", type=int, default=100, help="number of Fourier terms")
    parser.add_argument("--method", choices=("trf", "lm"), default="trf", help="least_squares method")
    parser.add_argument("--max-nfev", type=int, default=None, help="maximum least-squares function evaluations")
    parser.add_argument("--hac-lag", type=int, default=None, help="Newey-West lag (in samples) for the transient h/k/Pss confidence intervals; default picks it from where the residual autocorrelation drops below 1/e")
    parser.add_argument("--baseline-samples", type=int, default=3, help="subtract each TC's mean over this many initial (pre-heat) samples before fitting; 0 turns it off (default 3 = 0-0.4 s at 5 Hz)")
    parser.add_argument("--fit-input", action=argparse.BooleanOptionalAction, default=True, help="refit the heater-input alpha and tau together with h, k, Pss in the transient fit (default); --no-fit-input keeps them fixed at the boundary-gradient values as in v2.5.0")
    parser.add_argument("--exclude-tc", type=int, nargs="+", default=[], metavar="N", help="thermocouple number(s) 1-6 to leave out of all fits, e.g. --exclude-tc 2 5")
    for i in range(1, 7):
        parser.add_argument(f"--ex-TC{i}", dest=f"ex_tc{i}", action="store_true", help=f"leave TC{i} out of all fits (same as --exclude-tc {i})")
    parser.add_argument("--strict", action="store_true", help="fail if any selected CSV file is missing")
    parser.add_argument("--show", action="store_true", help="show plots interactively")
    parser.add_argument("--dpi", type=int, default=150, help="plot DPI")
    parser.add_argument("--title", action="store_true", help="include fitted parameter summary in plot title")
    parser.add_argument("--jobs", type=int, default=0, help="parallel worker processes; 0 means all available CPU cores, 1 means serial")
    args = parser.parse_args(argv)
    excluded = set(args.exclude_tc) | {i for i in range(1, 7) if getattr(args, f"ex_tc{i}")}
    bad = sorted(i for i in excluded if i < 1 or i > 6)
    if bad:
        parser.error(f"thermocouple numbers must be 1-6, got {bad}")
    if len(excluded) > 3:
        parser.error("at least three thermocouples must remain; exclude at most three")
    args.excluded_tcs = sorted(excluded)
    return args


def main(argv: Sequence[str] | None = None) -> int:
    args = parse_args(argv)

    data_dir = args.data_dir.expanduser().resolve()
    output_dir = args.output_dir.expanduser().resolve()
    plots_dir = (args.plots_dir.expanduser().resolve() if args.plots_dir else output_dir / "FIGS")
    output_dir.mkdir(parents=True, exist_ok=True)
    plots_dir.mkdir(parents=True, exist_ok=True)

    rows: list[dict[str, object]] = []

    if args.N < 1:
        raise ValueError("--N must be at least 1")

    tasks, missing = build_run_tasks(args, data_dir, plots_dir)

    cpu_count = os.cpu_count() or 1
    requested_jobs = cpu_count if args.jobs == 0 else max(1, args.jobs)
    jobs = min(requested_jobs, max(1, len(tasks)))
    if args.show and jobs > 1:
        print("--show requested; forcing --jobs 1 because interactive plotting and multiprocessing do not mix well.")
        jobs = 1

    selection_mode = "explicit file list" if args.files else ("built-in expected list" if args.expected_list else "data-directory discovery")

    print(f"oneDkhEstimator.py v{VERSION}")
    print(f"Data directory:   {data_dir}")
    print(f"Output directory: {output_dir}")
    print(f"Plots directory:  {plots_dir}")
    print(f"Selected files:   {len(tasks)} CSV file(s) ({selection_mode})")
    print(f"Worker processes: {jobs}")
    print(f"Excluded TCs:     {', '.join(f'TC{i}' for i in args.excluded_tcs) or 'none'}")
    print(f"Pre-heat baseline: {'first ' + str(args.baseline_samples) + ' samples subtracted' if args.baseline_samples > 0 else 'off'}")
    print(f"Heater alpha/tau: {'refit in transient fit' if args.fit_input else 'fixed from boundary gradient'}")
    if requested_jobs > jobs and len(tasks) > 0:
        print(f"Worker cap:       requested {requested_jobs}, capped at {jobs} because only {len(tasks)} file(s) are selected")

    rows = run_tasks(tasks, jobs=jobs, strict=args.strict)

    if not rows:
        print("\nNo files were processed.")
        if missing:
            print("Missing files:")
            for path in missing:
                print(f"  {path}")
        return 1

    csv_path = output_dir / f"{args.results_name}.csv"
    xlsx_path = output_dir / f"{args.results_name}.xlsx"
    write_results_csv(csv_path, rows)
    wrote_xlsx = write_results_xlsx(xlsx_path, rows)

    print(f"\nProcessed {len(rows)} file(s).")
    print(f"Wrote CSV:  {csv_path}")
    if wrote_xlsx:
        print(f"Wrote XLSX: {xlsx_path}")
    else:
        print("openpyxl is not installed; skipped XLSX output.")

    if missing and args.report_missing and not args.strict:
        print("\nExpected-list files not found:")
        for path in missing:
            print(f"  {path}")

    return 0


if __name__ == "__main__":
    raise SystemExit(main())
