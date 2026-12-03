#!/usr/bin/env python3
"""Generate Figure 3 (single-primitive Gen 1 -> Gen 2 -> Gen 3 summary) for Assessment 2.

Reads directly from:
  - output/E1_straight_350/results.json
  - output/E2_turn_180/results.json
  - output/E3_arc_200mm_90/results.json

Outputs:
  - SEMTM0043_42_Groupwork_ScientificReport/figures/fig3_primitives_gen123.pdf
  - SEMTM0043_42_Groupwork_ScientificReport/figures/fig3_primitives_gen123.png
"""
from __future__ import annotations

import json
from pathlib import Path

import matplotlib as mpl
import matplotlib.pyplot as plt
import numpy as np

REPO = Path(__file__).resolve().parent.parent
OUT_DIR = REPO / "SEMTM0043_42_Groupwork_ScientificReport" / "figures"

MM_TO_IN = 1.0 / 25.4
FIG_W_IN = 84.5 * MM_TO_IN
FIG_H_IN = 72.0 * MM_TO_IN

C_EXT = "#DC2626"   # red: external ground truth
C_ODOM = "#1D4ED8"  # blue: real odometry
C_SIM = "#D97706"   # amber: steady-state simulation
C_ZERO = "#64748B"


def main() -> None:
    with (REPO / "output/E1_straight_350/results.json").open() as f:
        e1 = json.load(f)
    with (REPO / "output/E2_turn_180/results.json").open() as f:
        e2 = json.load(f)
    with (REPO / "output/E3_arc_200mm_90/results.json").open() as f:
        e3 = json.load(f)

    mpl.rcParams.update({
        "font.family": "sans-serif",
        "font.sans-serif": ["Helvetica", "Arial", "DejaVu Sans"],
        "font.size": 7.5,
        "axes.labelsize": 7.5,
        "axes.titlesize": 7.5,
        "xtick.labelsize": 7.0,
        "ytick.labelsize": 7.0,
        "legend.fontsize": 6.4,
        "axes.linewidth": 0.75,
        "lines.linewidth": 1.15,
        "pdf.fonttype": 42,
        "ps.fonttype": 42,
    })

    fig, axes = plt.subplots(
        3, 1, figsize=(FIG_W_IN, FIG_H_IN), sharex=True,
        gridspec_kw={"height_ratios": [1.0, 1.05, 1.0], "hspace": 0.22},
    )

    xs = np.array([0.0, 1.0, 2.0])

    # ------------------------------------------------------------------
    # Panel (a): E1 straight 350 mm
    # ------------------------------------------------------------------
    ax = axes[0]
    ax.axhline(0.0, color=C_ZERO, ls=":", lw=0.85, zorder=1)
    e1_keys = ["G1_baseline", "G2_geom", "G3_step"]
    e1_table = {row["key"]: row for row in e1["comparison"]["table"]}

    sim_e1 = [e1_table[k]["sim_design"] - 350.0 for k in e1_keys]
    odom_m1 = [e1_table[k]["odom"][0] - 350.0 for k in e1_keys]
    odom_s1 = [e1_table[k]["odom"][1] for k in e1_keys]
    ext_m1 = [e1_table[k]["ext"][0] - 350.0 for k in e1_keys]
    ext_s1 = [e1_table[k]["ext"][1] for k in e1_keys]

    # Individual external runs (small jitter)
    jitter = np.linspace(-0.06, 0.06, 5)
    for i, k in enumerate(e1_keys):
        vals = [r["external"][0] - 350.0 for r in e1["groups"][k]["runs"]]
        ax.scatter(
            xs[i] + 0.14 + jitter, vals,
            s=9, color=C_EXT, alpha=0.35, linewidths=0, zorder=2,
        )

    ax.plot(xs - 0.14, sim_e1, color=C_SIM, ls="--", lw=1.0, marker="D", ms=4.0,
            mfc="white", mew=1.0, label="Sim (steady)", zorder=3)
    ax.errorbar(xs, odom_m1, yerr=odom_s1, color=C_ODOM, ls="-.", lw=1.0,
                marker="s", ms=3.8, capsize=2.0, elinewidth=0.8,
                label="Odometry", zorder=4)
    ax.errorbar(xs + 0.14, ext_m1, yerr=ext_s1, color=C_EXT, ls="-", lw=1.2,
                marker="o", ms=4.3, capsize=2.0, elinewidth=0.9,
                label="External (n=5)", zorder=5)

    ax.set_ylabel(r"$x - 350$ (mm)")
    ax.set_ylim(-19, 22)
    ax.set_yticks([-15, 0, 15])
    ax.text(0.015, 0.93, "(a) E1: 350 mm straight", transform=ax.transAxes,
            ha="left", va="top", fontsize=7.2, fontweight="bold")
    ax.legend(loc="upper left", bbox_to_anchor=(0.0, 1.38), ncol=3,
              frameon=False, handlelength=1.8, columnspacing=0.9, handletextpad=0.4)

    # ------------------------------------------------------------------
    # Panel (b): E2 +/-180 deg in-place turn (Left filled, Right open)
    # ------------------------------------------------------------------
    ax = axes[1]
    ax.axhline(0.0, color=C_ZERO, ls=":", lw=0.85, zorder=1)
    e2_sum = {(s["group"], s["direction"]): s for s in e2["summary"]}
    e2_grp = {(g["group"], g["direction"]): g for g in e2["groups"]}

    for direction, off, mfc_map in [
        ("left", -0.07, {"sim": C_SIM, "odom": C_ODOM, "ext": C_EXT}),
        ("right", +0.07, {"sim": "white", "odom": "white", "ext": "white"}),
    ]:
        sim_v = [e2_sum[(g, direction)]["sim_deg"] - 180.0 for g in (1, 2, 3)]
        odo_m = [e2_sum[(g, direction)]["odom_mean"] - 180.0 for g in (1, 2, 3)]
        odo_s = [e2_sum[(g, direction)]["odom_sd"] for g in (1, 2, 3)]
        ext_m = [e2_sum[(g, direction)]["paper_mean"] - 180.0 for g in (1, 2, 3)]
        ext_s = [e2_sum[(g, direction)]["paper_sd"] for g in (1, 2, 3)]

        ls_dir = "-" if direction == "left" else "--"
        for i, g in enumerate((1, 2, 3)):
            pts = [r["paper_deg"] - 180.0 for r in e2_grp[(g, direction)]["runs"]]
            ax.scatter(
                xs[i] + off + np.linspace(-0.025, 0.025, len(pts)), pts,
                s=7, color=C_EXT, alpha=0.28, linewidths=0, zorder=2,
            )

        ax.plot(xs + off, sim_v, color=C_SIM, ls=":" if direction == "right" else "--",
                lw=0.95, marker="D", ms=3.5, mfc=mfc_map["sim"], mec=C_SIM, mew=0.9, zorder=3)
        ax.errorbar(xs + off, odo_m, yerr=odo_s, color=C_ODOM, ls=ls_dir, lw=0.95,
                    marker="s", ms=3.4, mfc=mfc_map["odom"], mec=C_ODOM, mew=0.9,
                    capsize=1.8, elinewidth=0.75, zorder=4)
        ax.errorbar(xs + off, ext_m, yerr=ext_s, color=C_EXT, ls=ls_dir, lw=1.15,
                    marker="o", ms=3.9, mfc=mfc_map["ext"], mec=C_EXT, mew=1.0,
                    capsize=1.8, elinewidth=0.85, zorder=5)

    ax.set_ylabel(r"$|\theta| - 180^\circ$ ($^\circ$)")
    ax.set_ylim(-29, 18)
    ax.set_yticks([-25, -15, -5, 0, 10])
    ax.text(0.015, 0.95, "(b) E2: \u00b1180\u00b0 turn (filled L, open R)",
            transform=ax.transAxes, ha="left", va="top", fontsize=7.2, fontweight="bold")

    # ------------------------------------------------------------------
    # Panel (c): E3 R=200 mm, +/-90 deg arc (Ext vs ideal & Ext vs odom)
    # ------------------------------------------------------------------
    ax = axes[2]
    for direction, off, filled in [("left", -0.07, True), ("right", +0.07, False)]:
        keys = [f"{direction}_nominal", f"{direction}_calibrated", f"{direction}_step_comp"]
        id_m = [e3["batches"][k]["summary"]["ext_minus_ideal"]["e_p_mm"]["mean"] for k in keys]
        id_s = [e3["batches"][k]["summary"]["ext_minus_ideal"]["e_p_mm"]["sd"] for k in keys]
        od_m = [e3["batches"][k]["summary"]["ext_minus_odom"]["e_p_mm"]["mean"] for k in keys]
        od_s = [e3["batches"][k]["summary"]["ext_minus_odom"]["e_p_mm"]["sd"] for k in keys]

        ls_dir = "-" if filled else "--"
        for i, k in enumerate(keys):
            pts = [r["ext_minus_ideal"]["ep"] for r in e3["batches"][k]["runs"]]
            ax.scatter(
                xs[i] + off + np.linspace(-0.025, 0.025, len(pts)), pts,
                s=7, color=C_EXT, alpha=0.25, linewidths=0, zorder=2,
            )

        ax.errorbar(
            xs + off, od_m, yerr=od_s, color=C_ODOM, ls=ls_dir, lw=1.0,
            marker="^", ms=3.8, mfc=C_ODOM if filled else "white", mec=C_ODOM, mew=0.9,
            capsize=1.8, elinewidth=0.75,
            label="Ext vs odom" if filled else None, zorder=4,
        )
        ax.errorbar(
            xs + off, id_m, yerr=id_s, color=C_EXT, ls=ls_dir, lw=1.15,
            marker="o", ms=3.9, mfc=C_EXT if filled else "white", mec=C_EXT, mew=1.0,
            capsize=1.8, elinewidth=0.85,
            label="Ext vs ideal" if filled else None, zorder=5,
        )

    ax.set_ylabel(r"Error $e_p$ (mm)")
    ax.set_ylim(0, 28)
    ax.set_yticks([0, 10, 20])
    ax.text(0.015, 0.95, "(c) E3: R = 200 mm, \u00b190\u00b0 arc (L/R)",
            transform=ax.transAxes, ha="left", va="top", fontsize=7.2, fontweight="bold")
    ax.legend(loc="upper right", frameon=False, handlelength=1.6,
              columnspacing=0.8, handletextpad=0.35, ncol=1, borderpad=0.1)

    for ax in axes:
        ax.spines["top"].set_visible(False)
        ax.spines["right"].set_visible(False)
        ax.grid(axis="y", color="#E2E8F0", lw=0.5, zorder=0)
        ax.set_xlim(-0.42, 2.42)

    axes[2].set_xticks(xs)
    axes[2].set_xticklabels([
        "G1\nNominal",
        "G2\nCalib. B, r",
        "G3\n+Step comp.",
    ])

    fig.subplots_adjust(left=0.175, right=0.98, top=0.91, bottom=0.115)

    OUT_DIR.mkdir(parents=True, exist_ok=True)
    fig.savefig(OUT_DIR / "fig3_primitives_gen123.pdf")
    fig.savefig(OUT_DIR / "fig3_primitives_gen123.png", dpi=300)
    plt.close(fig)
    print("Saved fig3_primitives_gen123.{pdf,png}")


if __name__ == "__main__":
    main()
