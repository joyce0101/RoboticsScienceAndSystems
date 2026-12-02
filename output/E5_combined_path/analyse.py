"""Three-way analysis (simulation / real_odometry / external_pose) and
publication-ready figures for the E5 5-segment combined path (Scheme A):
comparing Gen 1 (nominal B=90, r=16) vs Gen 3 (calibrated B=85.8, r=16.36 + step comp).

Reads:
  - logs/E5_B90_r16_external.csv & logs/E5_run1..5.csv (Gen 1, n=5)
  - logs/E5_B85.8_r16.36_step_external.csv & logs/E5_B85.8_r16.36_step_run1..5.csv (Gen 3, n=5)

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

CPR = 358.3
PAUSE_MS = 3000
FINAL_SETTLE_MS = 2000

# Frozen steady-state motor fits (counts/s = k * (|PWM| - p0))
FWD_FIT = {"L": (13.8064, 11.43), "R": (13.9665, 10.96)}
REV_FIT = {"L": (13.8813, 11.99), "R": (13.9134, 10.34)}

# Pooled shared-car FOPDT step-response dynamics (ms) from output/step_response_shared
FOPDT = {
    "L": {"td": 91.55, "tau_up": 97.35, "tau_coast": 114.88},
    "R": {"td": 48.65, "tau_up": 88.65, "tau_coast": 74.51},
}

TARGETS = [
    {"name": "S1", "label": "S1\nL-arc",   "target": (200.0, 200.0,   90.0)},
    {"name": "S2", "label": "S2\nR-180",   "target": (200.0, 200.0,  -90.0)},
    {"name": "S3", "label": "S3\nR-arc",   "target": (  0.0,   0.0, -180.0)},
    {"name": "S4", "label": "S4\nL-180",   "target": (  0.0,   0.0,    0.0)},
    {"name": "S5", "label": "S5\nStr 200", "target": (200.0,   0.0,    0.0)},
]

CONFIGS = {
    "gen1_nominal": {
        "label": "Gen 1 (nominal: B=90.0, r=16.0)",
        "ext_csv": ROOT / "logs" / "E5_B90_r16_external.csv",
        "r_mm": 16.0,
        "B_mm": 90.0,
        "segments": [
            {"name": "S1", "pl":  48, "pr":  68, "dur_ms": 1730},
            {"name": "S2", "pl":  40, "pr": -39, "dur_ms": 1270},
            {"name": "S3", "pl":  69, "pr":  47, "dur_ms": 1730},
            {"name": "S4", "pl": -41, "pr":  40, "dur_ms": 1250},
            {"name": "S5", "pl":  58, "pr":  57, "dur_ms": 1110},
        ],
    },
    "gen3_step": {
        "label": "Gen 3 (calib.+step: B=85.8, r=16.36)",
        "ext_csv": ROOT / "logs" / "E5_B85.8_r16.36_step_external.csv",
        "r_mm": 16.36,
        "B_mm": 85.8,
        "segments": [
            {"name": "S1", "pl":  50, "pr":  70, "dur_ms": 1660},
            {"name": "S2", "pl":  40, "pr": -39, "dur_ms": 1240},
            {"name": "S3", "pl":  71, "pr":  49, "dur_ms": 1690},
            {"name": "S4", "pl": -41, "pr":  40, "dur_ms": 1220},
            {"name": "S5", "pl":  57, "pr":  56, "dur_ms": 1170},
        ],
    },
}


def wrap_deg(angle_deg: float, ref_deg: float) -> float:
    return ref_deg + ((angle_deg - ref_deg + 180.0) % 360.0 - 180.0)


def angle_diff_deg(a_deg: float, b_deg: float) -> float:
    return (a_deg - b_deg + 180.0) % 360.0 - 180.0


def welch_t(a: list[float], b: list[float]) -> float:
    na, nb = len(a), len(b)
    ma, mb = mean(a), mean(b)
    va = sum((x - ma) ** 2 for x in a) / (na - 1)
    vb = sum((x - mb) ** 2 for x in b) / (nb - 1)
    se = math.sqrt(va / na + vb / nb)
    return (ma - mb) / se if se > 0 else 0.0


def pwm_to_mm_s(side: str, pwm: float, r_mm: float) -> float:
    if abs(pwm) < 1e-6:
        return 0.0
    k, p0 = FWD_FIT[side] if pwm > 0 else REV_FIT[side]
    mag = max(0.0, k * (abs(pwm) - p0))
    mm_per_count = (2.0 * math.pi * r_mm) / CPR
    return math.copysign(mag * mm_per_count, pwm)


def simulate_e5(segments: list[dict], r_mm: float, B_mm: float, use_fopdt: bool = False, dt_ms: int = 10) -> dict:
    """10 ms midpoint simulation of Scheme A with either steady or FOPDT motors."""
    x, y, th = 0.0, 0.0, 0.0
    vl, vr = 0.0, 0.0
    traj_x, traj_y, traj_th = [0.0], [0.0], [0.0]
    seg_endpoints = {}

    dt_s = dt_ms / 1000.0
    for idx, seg in enumerate(segments):
        t_deg = TARGETS[idx]["target"][2]
        v_cmd_l = pwm_to_mm_s("L", seg["pl"], r_mm)
        v_cmd_r = pwm_to_mm_s("R", seg["pr"], r_mm)
        pause_after = PAUSE_MS if idx < len(segments) - 1 else FINAL_SETTLE_MS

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
            dth = ((vr - vl) / B_mm) * dt_s
            th_mid = th + 0.5 * dth
            x += ds * math.cos(th_mid)
            y += ds * math.sin(th_mid)
            th += dth
            traj_x.append(x)
            traj_y.append(y)
            traj_th.append(math.degrees(th))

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
            dth = ((vr - vl) / B_mm) * dt_s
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
            "theta_deg": wrap_deg(math.degrees(th), t_deg),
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

    base_idx = max(0, blocks[0]["start_idx"] - 1)
    x0, y0, th0 = rows[base_idx]["x"], rows[base_idx]["y"], rows[base_idx]["theta_rad"]
    c0, s0 = math.cos(-th0), math.sin(-th0)

    def to_local(r: dict) -> tuple[float, float, float]:
        dx, dy = r["x"] - x0, r["y"] - y0
        xl = dx * c0 - dy * s0
        yl = dx * s0 + dy * c0
        thl = math.degrees(r["theta_rad"] - th0)
        return xl, yl, thl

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
        tinfo = TARGETS[seg_i]
        t_stop = rows[blk["end_idx"]]["t_ms"]
        t_target = t_stop + 1500
        limit_idx = blocks[seg_i + 1]["start_idx"] - 1 if seg_i < 4 else len(rows) - 1
        pick_idx = blk["end_idx"]
        for k in range(blk["end_idx"], limit_idx + 1):
            pick_idx = k
            if rows[k]["t_ms"] >= t_target:
                break
        xl, yl, thl = to_local(rows[pick_idx])
        endpoints[tinfo["name"]] = {
            "x": xl,
            "y": yl,
            "theta_deg": wrap_deg(thl, tinfo["target"][2]),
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
            t_deg = next(s["target"][2] for s in TARGETS if s["name"] == seg)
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


def analyse_batch(cfg_key: str) -> dict:
    cfg = CONFIGS[cfg_key]
    sim_steady = simulate_e5(cfg["segments"], cfg["r_mm"], cfg["B_mm"], use_fopdt=False)
    sim_fopdt = simulate_e5(cfg["segments"], cfg["r_mm"], cfg["B_mm"], use_fopdt=True)
    runs_ext = load_external_csv(cfg["ext_csv"])

    runs_odom = {}
    for rid, segs in runs_ext.items():
        csv_rel = next(iter(segs.values()))["csv_path"]
        runs_odom[rid] = parse_telemetry_run(ROOT / csv_rel)

    summary = {}
    per_run_metrics = {}
    for tinfo in TARGETS:
        sname = tinfo["name"]
        tx, ty, tth = tinfo["target"]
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
            return (
                {
                    "ep_mean": mean(eps),
                    "ep_sd": stdev(eps),
                    "dth_mean": mean(dths),
                    "dth_sd": stdev(dths),
                },
                eps,
                dths,
            )

        n = len(runs_ext)
        s_ideal, ep_ideal, dth_ideal = pair_stats(ext_xs, ext_ys, ext_ths, [tx] * n, [ty] * n, [tth] * n)
        s_odom, ep_odom, dth_odom = pair_stats(ext_xs, ext_ys, ext_ths, odom_xs, odom_ys, odom_ths)
        s_steady, ep_steady, _ = pair_stats(ext_xs, ext_ys, ext_ths, [ss["x"]] * n, [ss["y"]] * n, [ss["theta_deg"]] * n)
        s_fopdt, ep_fopdt, _ = pair_stats(ext_xs, ext_ys, ext_ths, [sf["x"]] * n, [sf["y"]] * n, [sf["theta_deg"]] * n)
        s_od_fopdt, _, _ = pair_stats(odom_xs, odom_ys, odom_ths, [sf["x"]] * n, [sf["y"]] * n, [sf["theta_deg"]] * n)

        per_run_metrics[sname] = {
            "ep_ideal": ep_ideal,
            "ep_odom": ep_odom,
            "ep_steady": ep_steady,
            "ep_fopdt": ep_fopdt,
            "dth_ideal": dth_ideal,
            "dth_odom": dth_odom,
        }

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
                "marker_dist_sd": stdev([runs_ext[r][sname]["marker_dist_mm"] for r in runs_ext]),
            },
            "ext_vs_ideal": s_ideal,
            "ext_vs_odom": s_odom,
            "ext_vs_sim_steady": s_steady,
            "ext_vs_sim_fopdt": s_fopdt,
            "odom_vs_sim_fopdt": s_od_fopdt,
        }

    return {
        "sim_steady": sim_steady,
        "sim_fopdt": sim_fopdt,
        "runs_odom": runs_odom,
        "runs_ext": runs_ext,
        "summary": summary,
        "per_run": per_run_metrics,
    }


def ideal_path_xy() -> tuple[list[float], list[float]]:
    xs, ys = [], []
    for phi in np.linspace(-math.pi / 2, 0.0, 60):
        xs.append(200.0 * math.cos(phi))
        ys.append(200.0 + 200.0 * math.sin(phi))
    for phi in np.linspace(0.0, -math.pi / 2, 60):
        xs.append(200.0 * math.cos(phi))
        ys.append(200.0 + 200.0 * math.sin(phi))
    xs.extend([0.0, 200.0])
    ys.extend([0.0, 0.0])
    return xs, ys


def mean_odom_trajectory(runs_odom: dict, n_pts: int = 250) -> tuple[np.ndarray, np.ndarray]:
    """Resample all 5 odometry traces by arc-length progress and return their mean (x, y)."""
    xs_all, ys_all = [], []
    u_grid = np.linspace(0.0, 1.0, n_pts)
    for odom in runs_odom.values():
        tx = np.asarray(odom["traj_x"], dtype=float)
        ty = np.asarray(odom["traj_y"], dtype=float)
        ds = np.hypot(np.diff(tx), np.diff(ty))
        s = np.concatenate([[0.0], np.cumsum(ds)])
        if s[-1] <= 0:
            continue
        u = s / s[-1]
        xs_all.append(np.interp(u_grid, u, tx))
        ys_all.append(np.interp(u_grid, u, ty))
    return np.mean(xs_all, axis=0), np.mean(ys_all, axis=0)


def make_figures(g1: dict, g3: dict) -> None:
    plt.rcParams.update(
        {
            "font.family": "sans-serif",
            "font.sans-serif": ["Helvetica", "Arial", "DejaVu Sans"],
            "font.size": 7.5,
            "axes.titlesize": 7.6,
            "axes.labelsize": 7.3,
            "xtick.labelsize": 6.6,
            "ytick.labelsize": 6.6,
            "legend.fontsize": 5.8,
            "axes.linewidth": 0.65,
            "pdf.fonttype": 42,
            "ps.fonttype": 42,
            "savefig.bbox": "tight",
            "savefig.pad_inches": 0.02,
        }
    )

    mm_to_in = 1.0 / 25.4
    fig_w = 84.5 * mm_to_in

    # --- Figure 4: Clean 2D Trajectory Comparison (G1 vs G3, 84.5 x 56 mm) ---
    fig, ax = plt.subplots(figsize=(fig_w, 56.0 * mm_to_in))
    ix, iy = ideal_path_xy()
    ax.plot(ix, iy, color="#6b7280", linestyle=":", linewidth=1.2, label="Ideal target", zorder=1)

    # Single mean odometry trace for G1 (cleanly shows ~73 mm drift without spaghetti)
    g1_ox, g1_oy = mean_odom_trajectory(g1["runs_odom"])
    ax.plot(g1_ox, g1_oy, color="#0d9488", linestyle="--", linewidth=1.15,
            label="G1 odom (mean)", zorder=2)

    # G3 FOPDT simulation (1 clean curve)
    ax.plot(g3["sim_fopdt"]["traj_x"], g3["sim_fopdt"]["traj_y"], color="#7c3aed", linestyle="-",
            linewidth=1.15, label="G3 sim (FOPDT)", zorder=3)

    # Plot only the 3 distinct spatial stops: S1, S3, S5 (S2/S4 are in-place turns at S1/S3)
    for seg_i, sname in enumerate(("S1", "S3", "S5")):
        # G1 external (amber squares)
        g1_x = [g1["runs_ext"][rid][sname]["x"] for rid in g1["runs_ext"]]
        g1_y = [g1["runs_ext"][rid][sname]["y"] for rid in g1["runs_ext"]]
        if sname == "S5":
            ax.scatter(g1_x, g1_y, s=9, facecolors="none", edgecolors="#d97706", marker="s",
                       linewidths=0.65, alpha=0.6, zorder=4)
        ax.scatter([mean(g1_x)], [mean(g1_y)], s=26, color="#d97706", marker="s", edgecolors="white",
                   linewidths=0.45, label="G1 ext (n=5)" if seg_i == 0 else None, zorder=5)

        # G3 external (red diamonds; show individual runs at S5 to reveal Run 1 yaw outlier)
        g3_x = [g3["runs_ext"][rid][sname]["x"] for rid in g3["runs_ext"]]
        g3_y = [g3["runs_ext"][rid][sname]["y"] for rid in g3["runs_ext"]]
        if sname == "S5":
            ax.scatter(g3_x, g3_y, s=10, facecolors="none", edgecolors="#dc2626", marker="o",
                       linewidths=0.65, alpha=0.65, zorder=5)
        ax.scatter([mean(g3_x)], [mean(g3_y)], s=30, color="#dc2626", marker="D", edgecolors="white",
                   linewidths=0.45, label="G3 ext (n=5)" if seg_i == 0 else None, zorder=6)

    # Ideal waypoint crosses + clean labels
    ax.scatter([0, 200, 200], [0, 200, 0], s=26, color="#111827", marker="+", linewidths=1.05, zorder=7)
    ax.text(176, 218, "S1/S2\n(200,200)", fontsize=5.7, color="#374151", ha="center", va="bottom")
    ax.text(-20, -18, "S3/S4\n(0,0)", fontsize=5.7, color="#374151", ha="center", va="top")
    ax.text(206, 12, "S5\n(200,0)", fontsize=5.7, color="#374151", ha="left", va="bottom")
    ax.annotate("G1 odom\ndrift (~73 mm)", xy=(216, -28), xytext=(105, -49),
                fontsize=5.5, color="#0f766e", ha="center", va="center",
                arrowprops=dict(arrowstyle="->", color="#0f766e", lw=0.75))

    ax.set_aspect("equal", adjustable="box")
    ax.set_xlim(-45, 250)
    ax.set_ylim(-64, 248)
    ax.set_xlabel("$x$ (mm)")
    ax.set_ylabel("$y$ (mm)")
    ax.set_title("E5 5-segment path: G1 nominal vs G3 calibrated", pad=3.0)
    ax.grid(True, color="#e5e7eb", linewidth=0.45)
    ax.set_axisbelow(True)
    ax.spines["top"].set_visible(False)
    ax.spines["right"].set_visible(False)
    ax.legend(loc="upper left", frameon=True, facecolor="white", framealpha=0.92, edgecolor="none",
              handlelength=1.45, labelspacing=0.24, borderpad=0.22)
    fig.subplots_adjust(left=0.16, right=0.98, bottom=0.15, top=0.91)
    for ext in ("pdf", "png"):
        fig.savefig(OUT_DIR / f"fig_e5_trajectories.{ext}", dpi=300)
    plt.close(fig)

    # --- Figure 5: Segment-by-Segment Error Evolution (G1 vs G3, 84.5 x 50 mm) ---
    fig, (ax1, ax2) = plt.subplots(2, 1, figsize=(fig_w, 50.0 * mm_to_in), sharex=True,
                                   gridspec_kw={"hspace": 0.14})
    x_pos = np.arange(len(TARGETS))
    labels = [t["label"] for t in TARGETS]

    # Top panel: Position error e_p (mm) - G1 vs G3 (ext vs ideal & ext vs odom)
    series_top = [
        (g1["summary"], "ext_vs_odom",  "G1 ext-odom",  "#0d9488", "^", "--", -0.06, "white"),
        (g1["summary"], "ext_vs_ideal", "G1 ext-ideal", "#d97706", "s", "--", -0.02, "white"),
        (g3["summary"], "ext_vs_odom",  "G3 ext-odom",  "#1d4ed8", "^", "-",  +0.02, "#1d4ed8"),
        (g3["summary"], "ext_vs_ideal", "G3 ext-ideal", "#dc2626", "o", "-",  +0.06, "#dc2626"),
    ]
    for summ, key, lbl, col, mk, ls, dx, mfc in series_top:
        m = [summ[t["name"]][key]["ep_mean"] for t in TARGETS]
        sd = [summ[t["name"]][key]["ep_sd"] for t in TARGETS]
        ax1.errorbar(x_pos + dx, m, yerr=sd, color=col, marker=mk, mfc=mfc, mec=col,
                     linestyle=ls, markersize=3.3, linewidth=1.0, capsize=1.6, elinewidth=0.7, label=lbl)

    ax1.set_ylabel("$e_p$ (mm)")
    ax1.set_ylim(0, 84)
    ax1.set_yticks([0, 40, 80])
    ax1.grid(True, color="#e5e7eb", linewidth=0.45)
    ax1.set_axisbelow(True)
    ax1.spines["top"].set_visible(False)
    ax1.spines["right"].set_visible(False)
    ax1.legend(loc="lower center", bbox_to_anchor=(0.5, 1.02), ncol=2, frameon=False,
               handlelength=1.3, columnspacing=0.9, handletextpad=0.35,
               borderpad=0.05, fontsize=5.8)
    fig.suptitle("E5 error propagation: G1 vs G3 (n = 5, mean ± SD)",
                 fontsize=7.4, y=0.99)

    # Bottom panel: Heading error e_theta (deg)
    ax2.axhline(0.0, color="#9ca3af", linestyle=":", linewidth=0.8)
    series_bot = [
        (g1["summary"], "ext_vs_odom",      "G1 ext-odom",  "#0d9488", "^", "--", -0.06, "white"),
        (g1["summary"], "ext_vs_ideal",     "G1 ext-ideal", "#d97706", "s", "--", -0.02, "white"),
        (g3["summary"], "ext_vs_odom",      "G3 ext-odom",  "#1d4ed8", "^", "-",  +0.02, "#1d4ed8"),
        (g3["summary"], "ext_vs_ideal",     "G3 ext-ideal", "#dc2626", "o", "-",  +0.06, "#dc2626"),
    ]
    for summ, key, lbl, col, mk, ls, dx, mfc in series_bot:
        m = [summ[t["name"]][key]["dth_mean"] for t in TARGETS]
        sd = [summ[t["name"]][key]["dth_sd"] for t in TARGETS]
        ax2.errorbar(x_pos + dx, m, yerr=sd, color=col, marker=mk, mfc=mfc, mec=col,
                     linestyle=ls, markersize=3.3, linewidth=1.0, capsize=1.6, elinewidth=0.7)

    ax2.set_xticks(x_pos)
    ax2.set_xticklabels(labels)
    ax2.set_ylabel("$e_\\theta$ (deg)")
    ax2.set_ylim(-19.5, 11.5)
    ax2.set_yticks([-15, -5, 0, 5, 10])
    ax2.grid(True, color="#e5e7eb", linewidth=0.45)
    ax2.set_axisbelow(True)
    ax2.spines["top"].set_visible(False)
    ax2.spines["right"].set_visible(False)

    fig.subplots_adjust(left=0.16, right=0.98, bottom=0.16, top=0.77, hspace=0.14)
    for ext in ("pdf", "png"):
        fig.savefig(OUT_DIR / f"fig_e5_error_evolution.{ext}", dpi=300)
    plt.close(fig)


def main() -> None:
    OUT_DIR.mkdir(parents=True, exist_ok=True)
    g1 = analyse_batch("gen1_nominal")
    g3 = analyse_batch("gen3_step")

    # Welch t-tests Gen 1 vs Gen 3 per segment
    tests = {}
    for tinfo in TARGETS:
        sname = tinfo["name"]
        tests[sname] = {
            "ext_vs_ideal_ep_diff_mm": g1["summary"][sname]["ext_vs_ideal"]["ep_mean"] - g3["summary"][sname]["ext_vs_ideal"]["ep_mean"],
            "ext_vs_ideal_ep_welch_t": welch_t(g1["per_run"][sname]["ep_ideal"], g3["per_run"][sname]["ep_ideal"]),
            "ext_vs_odom_ep_diff_mm": g1["summary"][sname]["ext_vs_odom"]["ep_mean"] - g3["summary"][sname]["ext_vs_odom"]["ep_mean"],
            "ext_vs_odom_ep_welch_t": welch_t(g1["per_run"][sname]["ep_odom"], g3["per_run"][sname]["ep_odom"]),
        }

    # Save JSON (keep top-level S1..S5 for backward compatibility + full gen1/gen3/tests blocks)
    payload = dict(g3["summary"])
    payload["gen1_nominal"] = g1["summary"]
    payload["gen3_step"] = g3["summary"]
    payload["gen1_vs_gen3_tests"] = tests
    with (OUT_DIR / "results.json").open("w", encoding="utf-8") as f:
        json.dump(payload, f, indent=2)

    # Write Markdown report
    lines = [
        "# E5 五段组合路径（方案 A：Gen 1 名义值 vs Gen 3 校准+阶跃）三方对比分析报告",
        "",
        "- **Gen 1（名义参数 `B=90.0, r=16.0`）**：`logs/E5_run1..5.csv`、`logs/E5_B90_r16_external.csv`（$n=5$，已修正 Run 3 S1 百位笔误 `278 → 178`）。",
        "- **Gen 3（E0 校准 `B=85.8, r=16.36` + 阶跃补偿）**：`logs/E5_B85.8_r16.36_step_run1..5.csv`、`logs/E5_B85.8_r16.36_step_external.csv`（$n=5$，已修正 Run 1/4 S2 百位笔误）。",
        "",
        "## 1. Gen 1 vs Gen 3 逐段核心对比（均值 ± SD，$n = 5$）",
        "",
        "| 段 | 理想目标 | Gen 1 `external` | Gen 3 `external` | `ext − ideal` (G1 → G3, Welch $t$) | `ext − odom` (G1 → G3, Welch $t$) |",
        "|---|---|---|---|---|---|",
    ]
    for tinfo in TARGETS:
        sn = tinfo["name"]
        tx, ty, tth = tinfo["target"]
        e1, e3 = g1["summary"][sn]["external_pose"], g3["summary"][sn]["external_pose"]
        i1, i3 = g1["summary"][sn]["ext_vs_ideal"], g3["summary"][sn]["ext_vs_ideal"]
        o1, o3 = g1["summary"][sn]["ext_vs_odom"], g3["summary"][sn]["ext_vs_odom"]
        tt = tests[sn]
        lines.append(
            f"| **{sn}** | `({tx:.0f},{ty:.0f},{tth:+.0f}°)` "
            f"| `({e1['x_mean']:.1f}±{e1['x_sd']:.1f}, {e1['y_mean']:.1f}±{e1['y_sd']:.1f}, {e1['theta_mean']:+.1f}°)` "
            f"| `({e3['x_mean']:.1f}±{e3['x_sd']:.1f}, {e3['y_mean']:.1f}±{e3['y_sd']:.1f}, {e3['theta_mean']:+.1f}°)` "
            f"| `{i1['ep_mean']:.1f}±{i1['ep_sd']:.1f}` → **`{i3['ep_mean']:.1f}±{i3['ep_sd']:.1f} mm`** ($t={tt['ext_vs_ideal_ep_welch_t']:.1f}$) "
            f"| `{o1['ep_mean']:.1f}±{o1['ep_sd']:.1f}` → **`{o3['ep_mean']:.1f}±{o3['ep_sd']:.1f} mm`** ($t={tt['ext_vs_odom_ep_welch_t']:.1f}$) |"
        )

    for title, data in [("2. Gen 1（名义值）逐段三方误差分解", g1["summary"]),
                        ("3. Gen 3（校准+阶跃）逐段三方误差分解", g3["summary"])]:
        lines += [
            "",
            f"## {title}",
            "",
            "| 段 | `ext − ideal` ($e_p$, $e_\\theta$) | `ext − odom` ($e_p$, $e_\\theta$) | `ext − sim_FOPDT` ($e_p$, $e_\\theta$) | `ext − sim_steady` ($e_p$, $e_\\theta$) |",
            "|---|---|---|---|---|",
        ]
        for tinfo in TARGETS:
            s = data[tinfo["name"]]
            def fmt(d):
                return f"`{d['ep_mean']:.1f}±{d['ep_sd']:.1f} mm`, `{d['dth_mean']:+.2f}±{d['dth_sd']:.2f}°`"
            lines.append(
                f"| **{tinfo['name']}** | {fmt(s['ext_vs_ideal'])} | {fmt(s['ext_vs_odom'])} "
                f"| {fmt(s['ext_vs_sim_fopdt'])} | {fmt(s['ext_vs_sim_steady'])} |"
            )

    lines += [
        "",
        "![E5 轨迹对比](fig_e5_trajectories.png)",
        "",
        "![E5 逐段误差演化](fig_e5_error_evolution.png)",
    ]
    (OUT_DIR / "report.md").write_text("\n".join(lines) + "\n", encoding="utf-8")

    make_figures(g1, g3)

    print("=== E5 Gen 1 vs Gen 3 Summary (n = 5) ===")
    for tinfo in TARGETS:
        sn = tinfo["name"]
        s1, s3 = g1["summary"][sn], g3["summary"][sn]
        tt = tests[sn]
        print(
            f"{sn}: ext-ideal G1={s1['ext_vs_ideal']['ep_mean']:.1f}+/-{s1['ext_vs_ideal']['ep_sd']:.1f}mm ({s1['ext_vs_ideal']['dth_mean']:+.2f}°) "
            f"-> G3={s3['ext_vs_ideal']['ep_mean']:.1f}+/-{s3['ext_vs_ideal']['ep_sd']:.1f}mm ({s3['ext_vs_ideal']['dth_mean']:+.2f}°) [t={tt['ext_vs_ideal_ep_welch_t']:.2f}] | "
            f"ext-odom G1={s1['ext_vs_odom']['ep_mean']:.1f}+/-{s1['ext_vs_odom']['ep_sd']:.1f}mm ({s1['ext_vs_odom']['dth_mean']:+.2f}°) "
            f"-> G3={s3['ext_vs_odom']['ep_mean']:.1f}+/-{s3['ext_vs_odom']['ep_sd']:.1f}mm ({s3['ext_vs_odom']['dth_mean']:+.2f}°) [t={tt['ext_vs_odom_ep_welch_t']:.2f}]"
        )
    print(f"Saved updated E5 report & figures to {OUT_DIR}")


if __name__ == "__main__":
    main()
