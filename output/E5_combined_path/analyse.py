"""Three-way analysis (simulation / real_odometry / external_pose) and
publication-ready figures for the E5 5-segment combined path (Scheme A, Gen 3).

Reads:
  - logs/E5_B85.8_r16.36_step_external.csv (5 runs x 5 segments)
  - logs/E5_B85.8_r16.36_step_run1..5.csv  (50 ms Wi-Fi TCP telemetry)

Writes (under output/E5_combined_path/):
  - results.json
  - report.md
  - fig_e5_trajectories.{pdf,png}
  - fig_e5_error_evolution.{pdf,png}
"""

from __future__ import annotations

import csv
import json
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

ROOT = Path(__file__).resolve().parents[2]
OUT_DIR = Path(__file__).resolve().parent
EXT_CSV = ROOT / "logs" / "E5_B85.8_r16.36_step_external.csv"

# Calibrated E0 geometry (frozen on main)
R_EFF_MM = 16.36
B_EFF_MM = 85.8
CPR = 358.3
MM_PER_COUNT = (2.0 * math.pi * R_EFF_MM) / CPR

# Frozen steady-state motor fits (counts/s = k * (|PWM| - p0))
FWD_FIT = {"L": (13.8064, 11.43), "R": (13.9665, 10.96)}
REV_FIT = {"L": (13.8813, 11.99), "R": (13.9134, 10.34)}

# Pooled shared-car FOPDT step-response dynamics (ms) from output/step_response_shared
FOPDT = {
    "L": {"td": 91.55, "tau_up": 97.35, "tau_coast": 114.88},
    "R": {"td": 48.65, "tau_up": 88.65, "tau_coast": 74.51},
}

# Scheme A Gen 3 segment definitions (matching main:StampC3_Template/Controller.cpp)
SEGMENTS = [
    {"name": "S1", "label": "S1\nL-arc",   "pl":  50, "pr":  70, "dur_ms": 1660, "target": (200.0, 200.0,   90.0)},
    {"name": "S2", "label": "S2\nR-180",   "pl":  40, "pr": -39, "dur_ms": 1240, "target": (200.0, 200.0,  -90.0)},
    {"name": "S3", "label": "S3\nR-arc",   "pl":  71, "pr":  49, "dur_ms": 1690, "target": (  0.0,   0.0, -180.0)},
    {"name": "S4", "label": "S4\nL-180",   "pl": -41, "pr":  40, "dur_ms": 1220, "target": (  0.0,   0.0,    0.0)},
    {"name": "S5", "label": "S5\nStr 200", "pl":  57, "pr":  56, "dur_ms": 1170, "target": (200.0,   0.0,    0.0)},
]
PAUSE_MS = 3000
FINAL_SETTLE_MS = 2000


def wrap_deg(angle_deg: float, ref_deg: float) -> float:
    return ref_deg + ((angle_deg - ref_deg + 180.0) % 360.0 - 180.0)


def angle_diff_deg(a_deg: float, b_deg: float) -> float:
    return (a_deg - b_deg + 180.0) % 360.0 - 180.0


def pwm_to_mm_s(side: str, pwm: float) -> float:
    if abs(pwm) < 1e-6:
        return 0.0
    k, p0 = FWD_FIT[side] if pwm > 0 else REV_FIT[side]
    mag = max(0.0, k * (abs(pwm) - p0))
    return math.copysign(mag * MM_PER_COUNT, pwm)


def simulate_e5(use_fopdt: bool = False, dt_ms: int = 10) -> dict:
    """10 ms Euler simulation of Scheme A Gen 3 with either steady or FOPDT motors."""
    x, y, th = 0.0, 0.0, 0.0
    vl, vr = 0.0, 0.0
    traj_x, traj_y, traj_th = [0.0], [0.0], [0.0]
    seg_endpoints = {}

    dt_s = dt_ms / 1000.0
    for idx, seg in enumerate(SEGMENTS):
        v_cmd_l = pwm_to_mm_s("L", seg["pl"])
        v_cmd_r = pwm_to_mm_s("R", seg["pr"])
        pause_after = PAUSE_MS if idx < len(SEGMENTS) - 1 else FINAL_SETTLE_MS

        # Active phase
        n_active = seg["dur_ms"] // dt_ms
        for step in range(n_active):
            t_in_seg = (step + 0.5) * dt_ms
            if not use_fopdt:
                vl, vr = v_cmd_l, v_cmd_r
            else:
                if t_in_seg < FOPDT["L"]["td"]:
                    vl = 0.0
                else:
                    vl = v_cmd_l * (1.0 - math.exp(-(t_in_seg - FOPDT["L"]["td"]) / FOPDT["L"]["tau_up"]))
                if t_in_seg < FOPDT["R"]["td"]:
                    vr = 0.0
                else:
                    vr = v_cmd_r * (1.0 - math.exp(-(t_in_seg - FOPDT["R"]["td"]) / FOPDT["R"]["tau_up"]))

            ds = 0.5 * (vl + vr) * dt_s
            dth = ((vr - vl) / B_EFF_MM) * dt_s
            th_mid = th + 0.5 * dth
            x += ds * math.cos(th_mid)
            y += ds * math.sin(th_mid)
            th += dth
            traj_x.append(x)
            traj_y.append(y)
            traj_th.append(math.degrees(th))

        # Coasting / pause phase
        vl_stop, vr_stop = vl, vr
        n_pause = pause_after // dt_ms
        for step in range(n_pause):
            t_coast = (step + 0.5) * dt_ms
            if not use_fopdt:
                vl, vr = 0.0, 0.0
            else:
                vl = vl_stop * math.exp(-t_coast / FOPDT["L"]["tau_coast"])
                vr = vr_stop * math.exp(-t_coast / FOPDT["R"]["tau_coast"])
                if abs(vl) < 0.2:
                    vl = 0.0
                if abs(vr) < 0.2:
                    vr = 0.0
            ds = 0.5 * (vl + vr) * dt_s
            dth = ((vr - vl) / B_EFF_MM) * dt_s
            th_mid = th + 0.5 * dth
            x += ds * math.cos(th_mid)
            y += ds * math.sin(th_mid)
            th += dth
            if ds != 0.0 or dth != 0.0:
                traj_x.append(x)
                traj_y.append(y)
                traj_th.append(math.degrees(th))

        seg_endpoints[seg["name"]] = {
            "x": x,
            "y": y,
            "theta_deg": wrap_deg(math.degrees(th), seg["target"][2]),
        }

    return {
        "endpoints": seg_endpoints,
        "traj_x": traj_x,
        "traj_y": traj_y,
        "traj_th_deg": traj_th,
    }


def parse_telemetry_run(csv_path: Path) -> dict:
    """Parse one 14-column telemetry CSV, locate all 5 active PWM segments,
    and extract settled on-board odometry (+1500 ms post-stop) and trajectory."""
    rows = []
    with csv_path.open(encoding="utf-8") as f:
        for line in f:
            p = [s.strip() for s in line.split(",")]
            if len(p) != 14:
                continue
            try:
                rows.append(
                    {
                        "t_ms": int(p[0]),
                        "x": float(p[1]),
                        "y": float(p[2]),
                        "theta_rad": float(p[3]),
                        "pl": int(float(p[4])),
                        "pr": int(float(p[5])),
                        "cl": int(p[6]),
                        "cr": int(p[7]),
                        "signal": int(p[13]),
                    }
                )
            except ValueError:
                continue

    # Detect the 5 non-zero PWM blocks
    blocks = []
    cur = None
    for idx, r in enumerate(rows):
        if (r["pl"], r["pr"]) != (0, 0):
            if cur is None or (cur["pl"], cur["pr"]) != (r["pl"], r["pr"]):
                if cur is not None:
                    blocks.append(cur)
                cur = {"pl": r["pl"], "pr": r["pr"], "start_idx": idx, "end_idx": idx}
            else:
                cur["end_idx"] = idx
        else:
            if cur is not None:
                blocks.append(cur)
                cur = None
    if cur is not None:
        blocks.append(cur)

    assert len(blocks) == 5, f"Expected 5 segments in {csv_path}, found {len(blocks)}"

    # Baseline right before S1 starts (transform on-board pose into exact (0,0,0) frame)
    base_idx = max(0, blocks[0]["start_idx"] - 1)
    x0, y0, th0 = rows[base_idx]["x"], rows[base_idx]["y"], rows[base_idx]["theta_rad"]
    c0, s0 = math.cos(-th0), math.sin(-th0)

    def to_local(r: dict) -> tuple[float, float, float]:
        dx, dy = r["x"] - x0, r["y"] - y0
        xl = dx * c0 - dy * s0
        yl = dx * s0 + dy * c0
        thl = math.degrees(r["theta_rad"] - th0)
        return xl, yl, thl

    # Trajectory from start of S1 to +1500 ms after S5 ends
    t_end_s5 = rows[blocks[4]["end_idx"]]["t_ms"] + 1500
    traj_x, traj_y = [], []
    for r in rows[base_idx:]:
        if r["t_ms"] > t_end_s5:
            break
        xl, yl, _ = to_local(r)
        traj_x.append(xl)
        traj_y.append(yl)

    endpoints = {}
    for seg_i, blk in enumerate(blocks):
        seg = SEGMENTS[seg_i]
        t_stop = rows[blk["end_idx"]]["t_ms"]
        t_target = t_stop + 1500
        # Find row closest to t_stop + 1500 ms before next segment starts
        limit_idx = blocks[seg_i + 1]["start_idx"] - 1 if seg_i < 4 else len(rows) - 1
        pick_idx = blk["end_idx"]
        for k in range(blk["end_idx"], limit_idx + 1):
            pick_idx = k
            if rows[k]["t_ms"] >= t_target:
                break
        xl, yl, thl = to_local(rows[pick_idx])
        endpoints[seg["name"]] = {
            "x": xl,
            "y": yl,
            "theta_deg": wrap_deg(thl, seg["target"][2]),
            "t_settled_ms": rows[pick_idx]["t_ms"] - t_stop,
        }

    return {"endpoints": endpoints, "traj_x": traj_x, "traj_y": traj_y}


def load_external_csv(path: Path) -> dict[str, dict[str, dict]]:
    out: dict[str, dict[str, dict]] = defaultdict(dict)
    with path.open(newline="", encoding="utf-8") as f:
        for row in csv.DictReader(f):
            rid = row["run_id"]
            seg = row["segment"]
            xf, yf = float(row["xf"]), float(row["yf"])
            xb, yb = float(row["xb"]), float(row["yb"])
            t_deg = next(s["target"][2] for s in SEGMENTS if s["name"] == seg)
            out[rid][seg] = {
                "csv_path": row["csv_path"],
                "xf": xf,
                "yf": yf,
                "xb": xb,
                "yb": yb,
                "x": 0.5 * (xf + xb),
                "y": 0.5 * (yf + yb),
                "theta_deg": wrap_deg(math.degrees(math.atan2(yf - yb, xf - xb)), t_deg),
                "marker_dist_mm": math.hypot(xf - xb, yf - yb),
            }
    return dict(sorted(out.items()))


def ideal_path_xy() -> tuple[list[float], list[float]]:
    xs, ys = [], []
    # S1: left arc (0,0) -> (200,200), center (0,200)
    for phi in np.linspace(-math.pi / 2, 0.0, 60):
        xs.append(200.0 * math.cos(phi))
        ys.append(200.0 + 200.0 * math.sin(phi))
    # S3: return right arc (200,200) -> (0,0)
    for phi in np.linspace(0.0, -math.pi / 2, 60):
        xs.append(200.0 * math.cos(phi))
        ys.append(200.0 + 200.0 * math.sin(phi))
    # S5: straight (0,0) -> (200,0)
    xs.extend([0.0, 200.0])
    ys.extend([0.0, 0.0])
    return xs, ys


def make_figures(sim_steady: dict, sim_fopdt: dict, runs_odom: dict, runs_ext: dict, summary: dict) -> None:
    plt.rcParams.update(
        {
            "font.family": "sans-serif",
            "font.sans-serif": ["Helvetica", "Arial", "DejaVu Sans"],
            "font.size": 7.5,
            "axes.titlesize": 7.8,
            "axes.labelsize": 7.4,
            "xtick.labelsize": 6.7,
            "ytick.labelsize": 6.7,
            "legend.fontsize": 6.0,
            "axes.linewidth": 0.65,
            "pdf.fonttype": 42,
            "ps.fonttype": 42,
            "savefig.bbox": "tight",
            "savefig.pad_inches": 0.02,
        }
    )

    mm_to_in = 1.0 / 25.4
    fig_w = 84.5 * mm_to_in

    # --- Figure A: 2D Trajectory & Segment Endpoints (84.5 x 66 mm) ---
    fig, ax = plt.subplots(figsize=(fig_w, 66.0 * mm_to_in))
    ix, iy = ideal_path_xy()
    ax.plot(ix, iy, color="#9ca3af", linestyle=":", linewidth=1.1, label="Ideal target", zorder=1)
    ax.plot(sim_steady["traj_x"], sim_steady["traj_y"], color="#d97706", linestyle="--", linewidth=1.0,
            label="Sim (steady)", zorder=2)
    ax.plot(sim_fopdt["traj_x"], sim_fopdt["traj_y"], color="#7c3aed", linestyle="-", linewidth=1.1,
            label="Sim (FOPDT)", zorder=3)

    for i, (rid, odom) in enumerate(runs_odom.items()):
        ax.plot(odom["traj_x"], odom["traj_y"], color="#1d4ed8", alpha=0.28, linewidth=0.75,
                label="Real odometry (n=5)" if i == 0 else None, zorder=2)

    # Plot all 5 external endpoints + mean per segment
    for seg_i, seg in enumerate(SEGMENTS):
        sname = seg["name"]
        ex_x = [runs_ext[rid][sname]["x"] for rid in runs_ext]
        ex_y = [runs_ext[rid][sname]["y"] for rid in runs_ext]
        ax.scatter(ex_x, ex_y, s=11, facecolors="none", edgecolors="#dc2626", linewidths=0.7, alpha=0.7,
                   label="External runs (n=5)" if seg_i == 0 else None, zorder=5)
        ax.scatter([mean(ex_x)], [mean(ex_y)], s=26, color="#dc2626", marker="D", edgecolors="white",
                   linewidths=0.4, label="External mean" if seg_i == 0 else None, zorder=6)

    # Target markers + clean segment annotations
    ax.scatter([0, 200, 200], [0, 200, 0], s=22, color="#111827", marker="+", linewidths=0.9, zorder=7)
    ax.text(172, 222, "S1/S2\n(200,200)", fontsize=5.8, color="#374151", ha="center", va="bottom")
    ax.text(-24, -22, "S3/S4\n(0,0)", fontsize=5.8, color="#374151", ha="center", va="top")
    ax.text(200, -28, "S5 end\n(200,0)", fontsize=5.8, color="#374151", ha="center", va="top")

    ax.set_aspect("equal", adjustable="box")
    ax.set_xlim(-45, 245)
    ax.set_ylim(-55, 250)
    ax.set_xlabel("$x$ (mm)")
    ax.set_ylabel("$y$ (mm)")
    ax.set_title("E5 5-segment path: simulation, odometry & external truth", pad=3.5)
    ax.grid(True, color="#e5e7eb", linewidth=0.45)
    ax.set_axisbelow(True)
    ax.spines["top"].set_visible(False)
    ax.spines["right"].set_visible(False)
    ax.legend(loc="upper left", frameon=True, facecolor="white", framealpha=0.92, edgecolor="none",
              handlelength=1.4, labelspacing=0.22, borderpad=0.25)
    fig.subplots_adjust(left=0.16, right=0.98, bottom=0.14, top=0.91)
    for ext in ("pdf", "png"):
        fig.savefig(OUT_DIR / f"fig_e5_trajectories.{ext}", dpi=300)
    plt.close(fig)

    # --- Figure B: Segment-by-Segment Error Evolution (84.5 x 66 mm) ---
    fig, (ax1, ax2) = plt.subplots(2, 1, figsize=(fig_w, 66.0 * mm_to_in), sharex=True,
                                   gridspec_kw={"hspace": 0.16})
    x_pos = np.arange(len(SEGMENTS))
    labels = [s["label"] for s in SEGMENTS]

    # Top panel: Position error e_p (mm)
    series_ep = [
        ("ext_vs_ideal", "Ext vs. ideal", "#dc2626", "o", "-"),
        ("ext_vs_sim_fopdt", "Ext vs. FOPDT", "#7c3aed", "s", "-"),
        ("ext_vs_odom", "Ext vs. odom", "#1d4ed8", "^", "--"),
    ]
    for key, lbl, col, mk, ls in series_ep:
        m = [summary[s["name"]][key]["ep_mean"] for s in SEGMENTS]
        sd = [summary[s["name"]][key]["ep_sd"] for s in SEGMENTS]
        ax1.errorbar(x_pos, m, yerr=sd, color=col, marker=mk, linestyle=ls,
                     markersize=3.6, linewidth=1.1, capsize=2.0, elinewidth=0.75, label=lbl)

    ax1.set_ylabel("Position error $e_p$ (mm)")
    ax1.set_ylim(0, 31)
    ax1.set_yticks([0, 10, 20, 30])
    ax1.grid(True, color="#e5e7eb", linewidth=0.45)
    ax1.set_axisbelow(True)
    ax1.spines["top"].set_visible(False)
    ax1.spines["right"].set_visible(False)
    ax1.legend(loc="upper left", ncol=3, frameon=True, facecolor="white", framealpha=0.94,
               edgecolor="none", handlelength=1.1, columnspacing=0.65, handletextpad=0.3,
               borderpad=0.18, fontsize=5.6)
    ax1.set_title("E5 segment-by-segment error propagation (n = 5, mean ± SD)", pad=3.5)

    # Bottom panel: Heading error e_theta (deg)
    ax2.axhline(0.0, color="#9ca3af", linestyle=":", linewidth=0.8)
    for key, lbl, col, mk, ls in series_ep:
        m = [summary[s["name"]][key]["dth_mean"] for s in SEGMENTS]
        sd = [summary[s["name"]][key]["dth_sd"] for s in SEGMENTS]
        ax2.errorbar(x_pos, m, yerr=sd, color=col, marker=mk, linestyle=ls,
                     markersize=3.6, linewidth=1.1, capsize=2.0, elinewidth=0.75)

    ax2.set_xticks(x_pos)
    ax2.set_xticklabels(labels)
    ax2.set_ylabel("Heading error $e_\\theta$ (deg)")
    ax2.set_ylim(-6.5, 9.5)
    ax2.set_yticks([-5, 0, 5])
    ax2.grid(True, color="#e5e7eb", linewidth=0.45)
    ax2.set_axisbelow(True)
    ax2.spines["top"].set_visible(False)
    ax2.spines["right"].set_visible(False)

    fig.subplots_adjust(left=0.16, right=0.98, bottom=0.15, top=0.91, hspace=0.16)
    for ext in ("pdf", "png"):
        fig.savefig(OUT_DIR / f"fig_e5_error_evolution.{ext}", dpi=300)
    plt.close(fig)


def main() -> None:
    OUT_DIR.mkdir(parents=True, exist_ok=True)
    sim_steady = simulate_e5(use_fopdt=False)
    sim_fopdt = simulate_e5(use_fopdt=True)
    runs_ext = load_external_csv(EXT_CSV)

    runs_odom = {}
    for rid, segs in runs_ext.items():
        csv_rel = next(iter(segs.values()))["csv_path"]
        runs_odom[rid] = parse_telemetry_run(ROOT / csv_rel)

    summary = {}
    for seg in SEGMENTS:
        sname = seg["name"]
        tx, ty, tth = seg["target"]
        ss = sim_steady["endpoints"][sname]
        sf = sim_fopdt["endpoints"][sname]

        ext_xs = [runs_ext[r][sname]["x"] for r in runs_ext]
        ext_ys = [runs_ext[r][sname]["y"] for r in runs_ext]
        ext_ths = [runs_ext[r][sname]["theta_deg"] for r in runs_ext]
        odom_xs = [runs_odom[r]["endpoints"][sname]["x"] for r in runs_ext]
        odom_ys = [runs_odom[r]["endpoints"][sname]["y"] for r in runs_ext]
        odom_ths = [runs_odom[r]["endpoints"][sname]["theta_deg"] for r in runs_ext]

        def pair_stats(ax_l, ay_l, ath_l, bx_l, by_l, bth_l):
            eps = [math.hypot(ax - bx, ay - by) for ax, ay, bx, by in zip(ax_l, ay_l, bx_l, by_l)]
            dths = [angle_diff_deg(ath, bth) for ath, bth in zip(ath_l, bth_l)]
            return {
                "ep_mean": mean(eps),
                "ep_sd": stdev(eps),
                "dth_mean": mean(dths),
                "dth_sd": stdev(dths),
            }

        n = len(runs_ext)
        summary[sname] = {
            "target": {"x": tx, "y": ty, "theta_deg": tth},
            "sim_steady": ss,
            "sim_fopdt": sf,
            "real_odometry": {
                "x_mean": mean(odom_xs), "x_sd": stdev(odom_xs),
                "y_mean": mean(odom_ys), "y_sd": stdev(odom_ys),
                "theta_mean": mean(odom_ths), "theta_sd": stdev(odom_ths),
            },
            "external_pose": {
                "x_mean": mean(ext_xs), "x_sd": stdev(ext_xs),
                "y_mean": mean(ext_ys), "y_sd": stdev(ext_ys),
                "theta_mean": mean(ext_ths), "theta_sd": stdev(ext_ths),
                "marker_dist_mean": mean([runs_ext[r][sname]["marker_dist_mm"] for r in runs_ext]),
            },
            "ext_vs_ideal": pair_stats(ext_xs, ext_ys, ext_ths, [tx] * n, [ty] * n, [tth] * n),
            "ext_vs_odom": pair_stats(ext_xs, ext_ys, ext_ths, odom_xs, odom_ys, odom_ths),
            "ext_vs_sim_steady": pair_stats(ext_xs, ext_ys, ext_ths, [ss["x"]] * n, [ss["y"]] * n, [ss["theta_deg"]] * n),
            "ext_vs_sim_fopdt": pair_stats(ext_xs, ext_ys, ext_ths, [sf["x"]] * n, [sf["y"]] * n, [sf["theta_deg"]] * n),
            "odom_vs_sim_fopdt": pair_stats(odom_xs, odom_ys, odom_ths, [sf["x"]] * n, [sf["y"]] * n, [sf["theta_deg"]] * n),
        }

    with (OUT_DIR / "results.json").open("w", encoding="utf-8") as f:
        json.dump(summary, f, indent=2)

    # Write Markdown report
    lines = [
        "# E5 五段组合路径（方案 A，Gen 3）三方对比分析报告",
        "",
        "原始数据：`logs/E5_B85.8_r16.36_step_run1..5.csv`、`logs/E5_B85.8_r16.36_step_external.csv`（$n=5$，已修正 Run 1/4 S2 百位笔误）。",
        "几何参数：$r_{\\text{eff}} = 16.36\\text{ mm}$，$B_{\\text{eff}} = 85.8\\text{ mm}$；电机稳态与 FOPDT 动态均来自 E0 独立标定。",
        "",
        "## 1. 逐段三方终点位姿汇总（均值 ± SD，$n = 5$）",
        "",
        "| 段 | 理想目标 | Sim (steady) | Sim (FOPDT) | Real odometry | External pose |",
        "|---|---|---|---|---|---|",
    ]
    for seg in SEGMENTS:
        s = summary[seg["name"]]
        t = s["target"]
        ss, sf, od, ex = s["sim_steady"], s["sim_fopdt"], s["real_odometry"], s["external_pose"]
        lines.append(
            f"| **{seg['name']}** | `({t['x']:.0f}, {t['y']:.0f}, {t['theta_deg']:+.0f}°)` "
            f"| `({ss['x']:.1f}, {ss['y']:.1f}, {ss['theta_deg']:+.1f}°)` "
            f"| `({sf['x']:.1f}, {sf['y']:.1f}, {sf['theta_deg']:+.1f}°)` "
            f"| `({od['x_mean']:.1f}±{od['x_sd']:.1f}, {od['y_mean']:.1f}±{od['y_sd']:.1f}, {od['theta_mean']:+.1f}±{od['theta_sd']:.1f}°)` "
            f"| **`({ex['x_mean']:.1f}±{ex['x_sd']:.1f}, {ex['y_mean']:.1f}±{ex['y_sd']:.1f}, {ex['theta_mean']:+.1f}±{ex['theta_sd']:.1f}°)`** |"
        )

    lines += [
        "",
        "## 2. 逐段三方误差分解（均值 ± SD，$n = 5$）",
        "",
        "| 段 | `ext − ideal` ($e_p$, $e_\\theta$) | `ext − odom` ($e_p$, $e_\\theta$) | `ext − sim_FOPDT` ($e_p$, $e_\\theta$) | `ext − sim_steady` ($e_p$, $e_\\theta$) |",
        "|---|---|---|---|---|",
    ]
    for seg in SEGMENTS:
        s = summary[seg["name"]]
        def fmt(d):
            return f"`{d['ep_mean']:.1f}±{d['ep_sd']:.1f} mm`, `{d['dth_mean']:+.2f}±{d['dth_sd']:.2f}°`"
        lines.append(
            f"| **{seg['name']}** | {fmt(s['ext_vs_ideal'])} | {fmt(s['ext_vs_odom'])} "
            f"| {fmt(s['ext_vs_sim_fopdt'])} | {fmt(s['ext_vs_sim_steady'])} |"
        )

    lines += [
        "",
        "![E5 轨迹三方对比](fig_e5_trajectories.png)",
        "",
        "![E5 逐段误差演化](fig_e5_error_evolution.png)",
    ]
    (OUT_DIR / "report.md").write_text("\n".join(lines) + "\n", encoding="utf-8")

    make_figures(sim_steady, sim_fopdt, runs_odom, runs_ext, summary)

    print("=== E5 Three-Way Summary (n = 5) ===")
    for seg in SEGMENTS:
        s = summary[seg["name"]]
        print(
            f"{seg['name']}: "
            f"sim_FOPDT=({s['sim_fopdt']['x']:.1f},{s['sim_fopdt']['y']:.1f},{s['sim_fopdt']['theta_deg']:+.1f}°) | "
            f"odom=({s['real_odometry']['x_mean']:.1f},{s['real_odometry']['y_mean']:.1f},{s['real_odometry']['theta_mean']:+.1f}°) | "
            f"ext=({s['external_pose']['x_mean']:.1f},{s['external_pose']['y_mean']:.1f},{s['external_pose']['theta_mean']:+.1f}°) | "
            f"ext-odom={s['ext_vs_odom']['ep_mean']:.1f}mm/{s['ext_vs_odom']['dth_mean']:+.2f}° | "
            f"ext-FOPDT={s['ext_vs_sim_fopdt']['ep_mean']:.1f}mm/{s['ext_vs_sim_fopdt']['dth_mean']:+.2f}°"
        )
    print(f"Saved E5 report & figures to {OUT_DIR}")


if __name__ == "__main__":
    main()
