"""Generate publication-ready PDF figures (and PNG previews) for the
SEMTM0043/42 Individual Technical Report.

Outputs (saved under SEMTM0043_42_IndividualTechReport/figures/):
  - fig1_pwm_speed_fit.{pdf,png}:
      No-load single-wheel steady PWM-speed calibration (PWM 40-180, n=3),
      per-wheel linear fits, hold-out validation points (PWM 50, 110, 170, n=3),
      and the default digital twin baseline (v = 1.25 * PWM).
  - fig2_ground_straight_ab.{pdf,png}:
      Ground two-wheel straight-line validation of model-inverted PWM (62, 58)
      (target 200 mm/s, 1.0 s powered + 1.0 s coasting, 10 ms raw counts, n=5):
      (a) Wheel speeds vs. 200 mm/s no-load target showing start lag, left load
          drop (-16 mm/s), and asymmetric coasting;
      (b) Cumulative encoder heading drift (+ = left) vs. 0 deg ideal straight
          target, showing powered drift (+15.7 deg) and coasting pullback (-4.6 deg).
"""

from __future__ import annotations

import argparse
import csv
import math
import os
from collections import defaultdict
from pathlib import Path
from statistics import mean, stdev

os.environ.setdefault("MPLCONFIGDIR", "/tmp/report-figs-matplotlib")
os.environ.setdefault("XDG_CACHE_HOME", "/tmp/report-figs-fontcache")

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

SCRIPT_DIR = Path(__file__).resolve().parent
ROOT_DIR = SCRIPT_DIR if (SCRIPT_DIR / "logs").is_dir() else SCRIPT_DIR.parent
FIG_DIR = SCRIPT_DIR / "figures"
CSV_DIR = ROOT_DIR / "output" / "motor_csv_2026-11-17"
LOG_DIR = ROOT_DIR / "logs"

VALIDATION_LOGS = {
    "L": [
        "device-monitor-261117-154254.log",
        "device-monitor-261117-154406.log",
        "device-monitor-261117-154908.log",
    ],
    "R": [
        "device-monitor-261117-153945.log",
        "device-monitor-261117-154510.log",
        "device-monitor-261117-154808.log",
    ],
}

STEP_CAL_LOG = LOG_DIR / "step_response_62_58.csv"

WHEEL_RADIUS_MM = 16.0
COUNTS_PER_REV = 358.3
WHEELBASE_MM = 90.0
MM_PER_COUNT = (2.0 * math.pi * WHEEL_RADIUS_MM) / COUNTS_PER_REV

# Match cw2026-report.sty single-column width (~87 mm) and max height (48 mm).
MM_TO_INCH = 1.0 / 25.4
FIG_W_IN = 87.0 * MM_TO_INCH
FIG_H_IN = 47.0 * MM_TO_INCH

COLOR_L = "#1764a0"
COLOR_R = "#c75e19"
COLOR_TWIN = "#6b7280"
COLOR_CAL = "#0f766e"
COLOR_GRID = "#e5e7eb"


def configure_style() -> None:
    plt.rcParams.update(
        {
            "font.family": "sans-serif",
            "font.sans-serif": ["Helvetica", "Arial", "DejaVu Sans"],
            "font.size": 7.5,
            "axes.titlesize": 7.6,
            "axes.labelsize": 7.4,
            "xtick.labelsize": 6.7,
            "ytick.labelsize": 6.7,
            "legend.fontsize": 6.3,
            "axes.linewidth": 0.65,
            "xtick.major.width": 0.6,
            "ytick.major.width": 0.6,
            "xtick.major.size": 2.5,
            "ytick.major.size": 2.5,
            "pdf.fonttype": 42,
            "ps.fonttype": 42,
            "savefig.bbox": "tight",
            "savefig.pad_inches": 0.02,
        }
    )


def load_noload_calibration() -> dict[str, dict[str, np.ndarray | float]]:
    """Load PWM 40-180 calibration trial means and compute per-wheel linear fits."""
    files = {"L": CSV_DIR / "left_wheel_samples.csv", "R": CSV_DIR / "right_wheel_samples.csv"}
    out: dict[str, dict[str, np.ndarray | float]] = {}

    for wheel, path in files.items():
        trial_samples: dict[tuple[int, str, int], list[float]] = defaultdict(list)
        with path.open(newline="", encoding="utf-8") as f:
            for row in csv.DictReader(f):
                if row["phase"] == "MEASURE":
                    key = (int(row["pwm"]), row["source_file"], int(row["trial"]))
                    trial_samples[key].append(float(row["speed_mm_s"]))

        by_pwm: dict[int, list[float]] = defaultdict(list)
        for (pwm, _, _), vals in trial_samples.items():
            by_pwm[pwm].append(mean(vals))

        pwms = np.array(sorted(by_pwm), dtype=float)
        means = np.array([mean(by_pwm[int(p)]) for p in pwms], dtype=float)
        sds = np.array([stdev(by_pwm[int(p)]) for p in pwms], dtype=float)
        gain, intercept = np.polyfit(pwms, means, 1)
        pred = gain * pwms + intercept
        r2 = 1.0 - np.sum((means - pred) ** 2) / np.sum((means - means.mean()) ** 2)
        rmse = float(np.sqrt(np.mean((means - pred) ** 2)))

        out[wheel] = {
            "pwm": pwms,
            "mean": means,
            "sd": sds,
            "gain": float(gain),
            "intercept": float(intercept),
            "r2": float(r2),
            "rmse": rmse,
        }
    return out


def load_noload_validation() -> dict[str, dict[str, np.ndarray]]:
    """Load hold-out validation logs (PWM 50, 110, 170) per wheel."""
    out: dict[str, dict[str, np.ndarray]] = {}
    for wheel, filenames in VALIDATION_LOGS.items():
        trial_samples: dict[tuple[int, str, int], list[float]] = defaultdict(list)
        for fname in filenames:
            with (LOG_DIR / fname).open(encoding="utf-8") as f:
                for line in f:
                    parts = [p.strip() for p in line.split(",")]
                    if len(parts) != 6 or parts[0] != wheel or parts[3] != "MEASURE":
                        continue
                    pwm = int(parts[1])
                    trial = int(parts[2])
                    speed = float(parts[5])
                    trial_samples[(pwm, fname, trial)].append(speed)

        by_pwm: dict[int, list[float]] = defaultdict(list)
        for (pwm, _, _), vals in trial_samples.items():
            by_pwm[pwm].append(mean(vals))

        pwms = np.array(sorted(by_pwm), dtype=float)
        means = np.array([mean(by_pwm[int(p)]) for p in pwms], dtype=float)
        sds = np.array([stdev(by_pwm[int(p)]) for p in pwms], dtype=float)
        out[wheel] = {"pwm": pwms, "mean": means, "sd": sds}
    return out


def _central_speed(t_ms: np.ndarray, counts: np.ndarray, half_win: int = 2) -> np.ndarray:
    n = len(t_ms)
    v = np.zeros(n, dtype=float)
    for i in range(n):
        i0 = max(0, i - half_win)
        i1 = min(n - 1, i + half_win)
        dt = t_ms[i1] - t_ms[i0]
        if dt > 0:
            v[i] = (counts[i1] - counts[i0]) * MM_PER_COUNT * 1000.0 / dt
    return v


def load_step_response(path: Path) -> dict[str, np.ndarray | float]:
    """Load 10 ms step-up & coasting log for model-inverted (62, 58) (n=5).

    Masks isolated Wi-Fi TCP timestamp stalls (>25 ms) with NaN during velocity
    interpolation so shaded SD bands reflect only gap-free samples.
    """
    trials: dict[int, dict[str, list[tuple[float, float, float]]]] = defaultdict(
        lambda: {"UP": [], "COAST": []}
    )
    with path.open(encoding="utf-8") as f:
        for line in f:
            parts = [p.strip() for p in line.split(",")]
            if len(parts) != 8 or parts[0] != "STEP":
                continue
            tid = int(parts[1])
            phase = parts[2]
            if phase in ("UP", "COAST"):
                trials[tid][phase].append((float(parts[3]), float(parts[6]), float(parts[7])))

    t_grid = np.arange(0.0, 1410.0, 10.0)
    vl_rows, vr_rows, th_rows = [], [], []
    t_stops = []

    for tid in sorted(trials):
        up = trials[tid]["UP"]
        co = trials[tid]["COAST"]
        t_up = np.array([r[0] for r in up], dtype=float)
        cl_up = np.array([r[1] for r in up], dtype=float)
        cr_up = np.array([r[2] for r in up], dtype=float)
        t_co = np.array([r[0] for r in co], dtype=float)
        cl_co = np.array([r[1] for r in co], dtype=float)
        cr_co = np.array([r[2] for r in co], dtype=float)

        t_stop = float(t_up[-1])
        t_stops.append(t_stop)
        t_all = np.concatenate([t_up, t_stop + t_co[1:]])
        cl_all = np.concatenate([cl_up, cl_co[1:]])
        cr_all = np.concatenate([cr_up, cr_co[1:]])

        vl = _central_speed(t_all, cl_all, half_win=2)
        vr = _central_speed(t_all, cr_all, half_win=2)
        th = np.degrees(((cr_all - cr_all[0]) - (cl_all - cl_all[0])) * MM_PER_COUNT / WHEELBASE_MM)

        vl_g = np.interp(t_grid, t_all, vl)
        vr_g = np.interp(t_grid, t_all, vr)
        th_g = np.interp(t_grid, t_all, th)

        dt = np.diff(t_all)
        for idx in np.where(dt > 25.0)[0]:
            t0 = t_all[max(0, idx - 2)]
            t1 = t_all[min(len(t_all) - 1, idx + 3)]
            gap_mask = (t_grid >= t0) & (t_grid <= t1)
            vl_g[gap_mask] = np.nan
            vr_g[gap_mask] = np.nan
            th_g[(t_grid > t_all[idx]) & (t_grid < t_all[idx + 1])] = np.nan

        vl_rows.append(vl_g)
        vr_rows.append(vr_g)
        th_rows.append(th_g)

    vl_mat = np.array(vl_rows)
    vr_mat = np.array(vr_rows)
    th_mat = np.array(th_rows)

    return {
        "t": t_grid,
        "t_stop_mean": float(mean(t_stops)),
        "vl_mean": np.nanmean(vl_mat, axis=0),
        "vl_sd": np.nanstd(vl_mat, axis=0, ddof=1),
        "vr_mean": np.nanmean(vr_mat, axis=0),
        "vr_sd": np.nanstd(vr_mat, axis=0, ddof=1),
        "theta_mean": np.nanmean(th_mat, axis=0),
        "theta_sd": np.nanstd(th_mat, axis=0, ddof=1),
    }


def make_figure1(cal: dict, val: dict) -> None:
    fig, ax = plt.subplots(figsize=(FIG_W_IN, FIG_H_IN))

    pwm_line = np.linspace(40.0, 180.0, 141)
    pwm_twin = np.linspace(35.0, 185.0, 151)
    ax.plot(pwm_twin, 1.25 * pwm_twin, color=COLOR_TWIN, linestyle="--", linewidth=1.0, zorder=1)
    ax.text(182.0, 244.0, r"Default twin ($v = 1.25u$)", color="#4b5563", fontsize=6.3, ha="right", va="bottom")

    r_fit = cal["R"]["gain"] * pwm_line + cal["R"]["intercept"]
    ax.plot(pwm_line, r_fit, color=COLOR_R, linewidth=1.15, zorder=2)
    h_r = ax.errorbar(
        cal["R"]["pwm"], cal["R"]["mean"], yerr=cal["R"]["sd"],
        fmt="s", color=COLOR_R, markersize=3.4, elinewidth=0.7, capsize=1.5, zorder=3,
        label=f"Right wheel ($\\hat{{v}}_R = {cal['R']['gain']:.2f}u {cal['R']['intercept']:+.1f}$)",
    )
    h_val = ax.scatter(
        val["R"]["pwm"], val["R"]["mean"],
        marker="^", s=19, facecolors="white", edgecolors=COLOR_R, linewidths=0.95, zorder=5,
        label="Unseen checks (50, 110, 170; <0.55%)",
    )

    l_fit = cal["L"]["gain"] * pwm_line + cal["L"]["intercept"]
    ax.plot(pwm_line, l_fit, color=COLOR_L, linewidth=1.15, zorder=2)
    h_l = ax.errorbar(
        cal["L"]["pwm"], cal["L"]["mean"], yerr=cal["L"]["sd"],
        fmt="o", color=COLOR_L, markersize=3.5, elinewidth=0.7, capsize=1.5, zorder=3,
        label=f"Left wheel ($\\hat{{v}}_L = {cal['L']['gain']:.2f}u {cal['L']['intercept']:+.1f}$)",
    )
    ax.scatter(
        val["L"]["pwm"], val["L"]["mean"],
        marker="^", s=19, facecolors="white", edgecolors=COLOR_L, linewidths=0.95, zorder=5,
    )

    v_l180 = float(cal["L"]["mean"][-1])
    v_r180 = float(cal["R"]["mean"][-1])
    diff_180 = v_r180 - v_l180
    bx = 185.0
    ax.plot([bx, bx], [v_l180, v_r180], color="#374151", linewidth=0.85, zorder=4)
    ax.plot([bx - 1.8, bx], [v_l180, v_l180], color="#374151", linewidth=0.85, zorder=4)
    ax.plot([bx - 1.8, bx], [v_r180, v_r180], color="#374151", linewidth=0.85, zorder=4)
    ax.annotate(
        f"$\\Delta v = +{diff_180:.1f}$ mm/s\n(+5.9% at $u=180$)",
        xy=(bx, 0.5 * (v_l180 + v_r180)), xytext=(182.0, 495.0),
        fontsize=6.0, color="#374151", ha="right", va="top",
        arrowprops={"arrowstyle": "->", "color": "#4b5563", "lw": 0.65, "connectionstyle": "arc3,rad=0.18"},
    )

    ax.set_xlim(32, 191)
    ax.set_ylim(0, 730)
    ax.set_xticks([40, 60, 80, 100, 120, 140, 160, 180])
    ax.set_yticks([0, 200, 400, 600])
    ax.set_xlabel("Requested PWM command, $u$ (dimensionless)")
    ax.set_ylabel("Steady wheel speed, $v$ (mm/s)")
    ax.grid(True, color=COLOR_GRID, linewidth=0.5)
    ax.set_axisbelow(True)
    ax.spines["top"].set_visible(False)
    ax.spines["right"].set_visible(False)
    ax.legend(
        handles=[h_r, h_l, h_val], loc="upper left", frameon=True,
        facecolor="white", framealpha=0.92, edgecolor="none",
        handlelength=1.4, handletextpad=0.45, borderpad=0.25, labelspacing=0.28,
    )

    fig.subplots_adjust(left=0.15, right=0.985, bottom=0.21, top=0.97)
    for ext in ("pdf", "png"):
        fig.savefig(FIG_DIR / f"fig1_pwm_speed_fit.{ext}", dpi=300)
    plt.close(fig)


def make_figure2(step: dict) -> None:
    fig, (ax1, ax2) = plt.subplots(
        1, 2, figsize=(FIG_W_IN, FIG_H_IN), gridspec_kw={"wspace": 0.36}
    )

    t = step["t"]
    t_stop = float(step["t_stop_mean"])

    # Panel (a): 10 ms step-up & coasting wheel speeds for model-inverted (62, 58)
    ax1.axvspan(t_stop, 1400, color="#fff3e6", zorder=0)
    ax1.axvline(t_stop, color="#9ca3af", linestyle=":", linewidth=0.75, zorder=1)
    ax1.axhline(200.0, color=COLOR_TWIN, linestyle="--", linewidth=0.8, zorder=1)
    ax1.text(975, 206, "No-load target", fontsize=5.5, color="#4b5563", ha="right", va="bottom")
    ax1.text(1200, 224, "Coast", fontsize=5.6, color="#9a3412", ha="center", va="top")

    ax1.fill_between(
        t, step["vr_mean"] - step["vr_sd"], step["vr_mean"] + step["vr_sd"],
        color=COLOR_R, alpha=0.20, linewidth=0, zorder=2
    )
    ax1.plot(t, step["vr_mean"], color=COLOR_R, linewidth=1.1, zorder=3, label="Right (PWM 58)")

    ax1.fill_between(
        t, step["vl_mean"] - step["vl_sd"], step["vl_mean"] + step["vl_sd"],
        color=COLOR_L, alpha=0.20, linewidth=0, zorder=2
    )
    ax1.plot(t, step["vl_mean"], color=COLOR_L, linewidth=1.1, zorder=3, label="Left (PWM 62)")

    ax1.annotate(
        "-16 mm/s\nload drop",
        xy=(680, 183),
        xytext=(680, 142),
        fontsize=5.4,
        color=COLOR_L,
        ha="center",
        va="top",
        arrowprops={"arrowstyle": "->", "color": COLOR_L, "lw": 0.65, "shrinkA": 1, "shrinkB": 1},
    )

    ax1.set_title("(a) Wheel speeds (62, 58)", pad=3.0)
    ax1.set_xlim(0, 1400)
    ax1.set_ylim(0, 232)
    ax1.set_xticks([0, 500, 1000])
    ax1.set_yticks([0, 100, 200])
    ax1.set_xlabel("Time (ms)")
    ax1.set_ylabel("Wheel speed (mm/s)")
    ax1.grid(True, color=COLOR_GRID, linewidth=0.45)
    ax1.set_axisbelow(True)
    ax1.spines["top"].set_visible(False)
    ax1.spines["right"].set_visible(False)
    ax1.legend(
        loc="lower left",
        bbox_to_anchor=(0.20, 0.02),
        frameon=True,
        facecolor="white",
        framealpha=0.92,
        edgecolor="none",
        handlelength=1.05,
        handletextpad=0.32,
        borderpad=0.18,
        labelspacing=0.18,
        fontsize=5.5,
    )

    # Panel (b): Heading drift vs. ideal straight (0 deg) through powered & coasting phases
    ax2.axvspan(t_stop, 1400, color="#fff3e6", zorder=0)
    ax2.axvline(t_stop, color="#9ca3af", linestyle=":", linewidth=0.75, zorder=1)
    ax2.axhline(0.0, color=COLOR_TWIN, linestyle="--", linewidth=0.8, zorder=1)
    ax2.text(970, 0.65, "Ideal straight (0°)", fontsize=5.3, color="#4b5563", ha="right", va="bottom")
    ax2.text(1200, 18.8, "Coast", fontsize=5.6, color="#9a3412", ha="center", va="top")

    ax2.fill_between(
        t,
        step["theta_mean"] - step["theta_sd"],
        step["theta_mean"] + step["theta_sd"],
        color=COLOR_CAL,
        alpha=0.20,
        linewidth=0,
        zorder=2,
    )
    ax2.plot(t, step["theta_mean"], color=COLOR_CAL, linestyle="-", linewidth=1.2, zorder=3)

    ax2.text(975, 16.5, "+15.7°", fontsize=5.8, fontweight="bold", color=COLOR_CAL, ha="right", va="bottom")
    ax2.text(1392, 12.2, "+11.1°", fontsize=5.6, fontweight="bold", color=COLOR_CAL, ha="right", va="bottom")
    ax2.annotate(
        "-4.6°",
        xy=(1135, 12.2),
        xytext=(1245, 5.8),
        fontsize=5.5,
        color="#9a3412",
        ha="center",
        va="top",
        arrowprops={"arrowstyle": "->", "color": "#9a3412", "lw": 0.65, "shrinkA": 1, "shrinkB": 1},
    )

    ax2.set_title("(b) Heading drift (+ = left)", pad=3.0)
    ax2.set_xlim(0, 1400)
    ax2.set_ylim(-1.2, 19.6)
    ax2.set_xticks([0, 500, 1000])
    ax2.set_yticks([0, 5, 10, 15])
    ax2.set_xlabel("Time (ms)")
    ax2.set_ylabel("Heading $\\theta$ (deg)")
    ax2.grid(True, color=COLOR_GRID, linewidth=0.45)
    ax2.set_axisbelow(True)
    ax2.spines["top"].set_visible(False)
    ax2.spines["right"].set_visible(False)

    fig.subplots_adjust(left=0.145, right=0.985, bottom=0.21, top=0.88, wspace=0.37)
    for ext in ("pdf", "png"):
        fig.savefig(FIG_DIR / f"fig2_ground_straight_ab.{ext}", dpi=300)
    plt.close(fig)


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument("--fig2-only", action="store_true", help="Regenerate Figure 2 only.")
    parser.add_argument("--step-csv", type=Path, default=STEP_CAL_LOG, help="Path to step_response_62_58.csv.")
    args = parser.parse_args()

    FIG_DIR.mkdir(parents=True, exist_ok=True)
    configure_style()

    if not args.fig2_only:
        cal = load_noload_calibration()
        val = load_noload_validation()
        make_figure1(cal, val)

    step = load_step_response(args.step_csv)
    make_figure2(step)
    print(f"Saved report figures in {FIG_DIR}")


if __name__ == "__main__":
    main()
