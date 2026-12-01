#!/usr/bin/env python3
"""E1 直行 350 mm 三组对比：simulation / real_odometry / external_pose。

三组输入（PWM 固定 72/71，约 240 mm/s，直接起步、直接停车），只改时长：
  1 名义参数       B=90,   r=16      1490 ms
  2 只改 B、r      B=85.8, r=16.36   1460 ms
  3 2 + 阶跃补偿   B=85.8, r=16.36   1520 ms（+63 ms，见 calc_motion_params.py --step-comp）

数据（仓库根目录 logs/）：
  遥测 E1_straight_350_run<N>.csv（第1组）、E1_straight_350_B85.8_r16.36_run<N>.csv（第2组）、
       E1_straight_350_B85.8_r16.36_step_run<N>.csv（第3组）；14 列，50 ms 一行
  坐标纸 见 GROUPS 中的 external（run_id,csv_path,xf,yf,xb,yb）

坐标纸读数：车头、车尾标记，起点车头 (50, 0)、车尾 (-50, 0)；中心 = 两点平均，θ = atan2(yf - yb, xf - xb)。
里程计：固件 OdometryModel（r=16.36 mm, B=85.8 mm, 358.3 counts/rev，三组相同），按键 signal=1 时清零。
仿真：fit.json 稳态 counts/s-PWM 拟合，10 ms 欧拉积分，和 DigitalTwin / calc_motion_params.py 一致；
  只有稳态模型，没有起步和停车过程。
有效轮径 r_eff = 16.36 × 坐标纸距离 / 里程计距离，只取决于编码器计数和直尺，与起停过程无关。

用法（仓库根目录）：python3 output/E1_straight_350/analyse.py
输出：本目录 results.json、report.md、fig_final_distance.png、fig_distance_traces.png
"""
import csv, json, math, statistics as st, sys
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt

HERE = Path(__file__).resolve().parent
REPO = HERE.parent.parent
sys.path.insert(0, str(REPO / "src"))
import calc_motion_params as cmp  # noqa: E402

R_MM, B_MM, CPR = 16.36, 85.8, 358.3          # firmware odometry parameters (all groups)
MM_PER_COUNT = 2 * math.pi * R_MM / CPR

TARGET_MM = 350.0
R_E0_CORRECTED = 16.04                         # E0 前进 + 本实验，修正日志截断后（见 output/2026-11-26_*.md）
PREDICTION_G2_MM = 337.0                       # 第2组跑前预测（第1组结果 × 1460/1490，扣除启停损失）

# 颜色与 E2 相同：图 1 按测量来源，图 2 按组
BLUE, ORANGE, AQUA = "#257de0", "#f47230", "#00b894"
TEXT, TEXT2, GRID = "#191919", "#666666", "#e6e6e6"
SHORT = {"G1_baseline": "1 Nominal", "G2_geom": "2 Calib. B, r", "G3_step": "3 + step comp."}

# Experiment groups (same PWM 72/71, only duration differs)
GROUPS = [
    {"key": "G1_baseline", "label": "第1组 B=90 r=16（基线）", "external": "logs/E1_straight_350_baseline_external.csv",
     "pwm": (72, 71), "duration_ms": 1490, "design_r": 16.0, "design_B": 90.0},
    {"key": "G2_geom", "label": "第2组 B=85.8 r=16.36", "external": "logs/E1_straight_350_B85.8_r16.36_external.csv",
     "pwm": (72, 71), "duration_ms": 1460, "design_r": 16.36, "design_B": 85.8},
    {"key": "G3_step", "label": "第3组 B=85.8 r=16.36 +阶跃响应", "external": "logs/E1_straight_350_runs_external.csv",
     "pwm": (72, 71), "duration_ms": 1520, "design_r": 16.36, "design_B": 85.8},
]


def ms(v):  # mean, sd
    return (st.mean(v), st.stdev(v) if len(v) > 1 else 0.0)


def load_log(path):
    rows = []
    for line in open(path):
        p = line.strip().split(",")
        if len(p) == 14:
            rows.append([float(x) for x in p])
    return rows


def analyse_run(row):
    log = load_log(REPO / row["csv_path"])
    i0 = next(i for i, r in enumerate(log) if r[13] == 1)
    seg = log[i0:]
    t = [r[0] for r in seg]
    L = [r[6] - seg[0][6] for r in seg]; R = [r[7] - seg[0][7] for r in seg]
    on = [i for i, r in enumerate(seg) if r[4] != 0 or r[5] != 0]
    i_on, i_off = on[0], on[-1] + 1                       # first row with PWM, first row after PWM
    t_cmd_on, t_cmd_off = t[i_on] - 50, t[i_off] - 50     # command edges lie within the previous 50 ms
    # steady window: middle of the PWM-on period (skip 500 ms after start)
    a = next(i for i in range(i_on, i_off) if t[i] >= t[i_on] + 500); b = i_off - 1
    vL = (L[b] - L[a]) / ((t[b] - t[a]) / 1000); vR = (R[b] - R[a]) / ((t[b] - t[a]) / 1000)
    # first encoder change after the PWM command (small count jitter while pressing the button is ignored)
    mvL = next(i for i in range(i_on, len(L)) if L[i] != L[i_on - 1]); mvR = next(i for i in range(i_on, len(R)) if R[i] != R[i_on - 1])
    pre_motion_counts = (L[i_on - 1], R[i_on - 1])
    stopL = max(i for i in range(1, len(L)) if L[i] != L[i - 1]); stopR = max(i for i in range(1, len(R)) if R[i] != R[i - 1])
    last = seg[-1]
    xf, yf, xb, yb = (float(row[k]) for k in ("xf", "yf", "xb", "yb"))
    ext = ((xf + xb) / 2, (yf + yb) / 2, math.degrees(math.atan2(yf - yb, xf - xb)))
    odo = (last[1], last[2], math.degrees(last[3]))
    dL, dR = L[-1] * MM_PER_COUNT, R[-1] * MM_PER_COUNT
    return {
        "run": row["run_id"],
        "external": ext, "mark_spacing_mm": math.dist((xf, yf), (xb, yb)),
        "odometry": odo,
        "wheel_counts": (L[-1], R[-1]), "wheel_mm_r16.36": (dL, dR),
        "odo_heading_from_counts_deg": math.degrees((dR - dL) / B_MM),
        "steady_counts_s": (vL, vR),
        "pwm_on_ms": t[i_off] - t[i_on],
        "first_motion_after_cmd_ms": (t[mvL] - t_cmd_on, t[mvR] - t_cmd_on),
        "last_motion_after_off_ms": (t[stopL] - t_cmd_off, t[stopR] - t_cmd_off),
        "coast_counts_after_off": (L[-1] - L[i_off - 1], R[-1] - R[i_off - 1]),
        "move_time_s": (max(t[stopL], t[stopR]) - t_cmd_on) / 1000,
        "counts_before_cmd": pre_motion_counts,
        "trace": [(round(t[i] - t_cmd_on), round(seg[i][1], 2)) for i in range(len(seg))],
    }


def summarise(runs):
    summ = {}
    for key, idx, lab in (("external", 0, "x"), ("external", 1, "y"), ("external", 2, "theta"),
                          ("odometry", 0, "x"), ("odometry", 1, "y"), ("odometry", 2, "theta")):
        summ[f"{key}_{lab}"] = ms([r[key][idx] for r in runs])
    for lab, f in (("ext_minus_odo_x", lambda r: r["external"][0] - r["odometry"][0]),
                   ("ext_minus_odo_y", lambda r: r["external"][1] - r["odometry"][1]),
                   ("ext_minus_odo_theta", lambda r: r["external"][2] - r["odometry"][2]),
                   ("real_over_odo_dist", lambda r: math.hypot(*r["external"][:2]) / math.hypot(*r["odometry"][:2])),
                   ("steady_L_cps", lambda r: r["steady_counts_s"][0]), ("steady_R_cps", lambda r: r["steady_counts_s"][1]),
                   ("counts_L", lambda r: r["wheel_counts"][0]), ("counts_R", lambda r: r["wheel_counts"][1]),
                   ("first_motion_L_ms", lambda r: r["first_motion_after_cmd_ms"][0]), ("first_motion_R_ms", lambda r: r["first_motion_after_cmd_ms"][1]),
                   ("stop_L_ms", lambda r: r["last_motion_after_off_ms"][0]), ("stop_R_ms", lambda r: r["last_motion_after_off_ms"][1]),
                   ("coast_L_counts", lambda r: r["coast_counts_after_off"][0]), ("coast_R_counts", lambda r: r["coast_counts_after_off"][1]),
                   ("move_time_s", lambda r: r["move_time_s"]), ("spacing", lambda r: r["mark_spacing_mm"])):
        summ[lab] = ms([f(r) for r in runs])
    summ["r_eff_from_ext_mm"] = (R_MM * summ["real_over_odo_dist"][0], R_MM * summ["real_over_odo_dist"][1])
    return summ


def welch_t(a, b):
    va, vb = st.variance(a) / len(a), st.variance(b) / len(b)
    return (st.mean(a) - st.mean(b)) / math.sqrt(va + vb)


def style(ax):
    for side in ("top", "right"):
        ax.spines[side].set_visible(False)
    for side in ("left", "bottom"):
        ax.spines[side].set_color(TEXT2)
    ax.tick_params(colors=TEXT2, labelsize=9)
    ax.grid(axis="y", color=GRID, linewidth=0.8)
    ax.set_axisbelow(True)


def plot_final_distance(out, path):
    fig, axes = plt.subplots(1, 2, figsize=(10, 4.2))
    ax = axes[0]; style(ax)
    ax.axhline(TARGET_MM, color=TEXT2, linewidth=1, linestyle="--")
    ax.text(1.55, TARGET_MM + 0.6, "target 350 mm", color=TEXT2, fontsize=8, ha="center")
    for i, (key, g) in enumerate(out["groups"].items()):
        ax.plot(i - 0.22, g["simulation"]["design"][0], marker="D", color=AQUA, markersize=8, linestyle="none",
                label="Simulation (steady model, design B, r)" if i == 0 else None)
        for k, (label, src, color) in enumerate((("Odometry (firmware r=16.36)", "odometry", ORANGE),
                                                 ("External (paper)", "external", BLUE))):
            x = i + k * 0.22
            vals = [r[src][0] for r in g["runs"]]
            m, sd = ms(vals)
            ax.scatter([x] * len(vals), vals, s=18, color=color, alpha=0.45, linewidths=0)
            ax.errorbar(x, m, yerr=sd, fmt="o", color=color, markersize=8, capsize=4, elinewidth=2,
                        label=label if i == 0 else None)
            if src == "external":
                ax.text(x + 0.09, m, f"{m:.1f}", color=TEXT, fontsize=8, va="center")
    ax.set_xticks([0, 1, 2]); ax.set_xticklabels([SHORT[k] for k in out["groups"]], color=TEXT, fontsize=9)
    ax.set_xlim(-0.5, 2.6); ax.set_ylim(330, 370)
    ax.set_ylabel("Final x (mm)", color=TEXT)
    ax.set_title("Final distance", color=TEXT, fontsize=11)

    ax = axes[1]; style(ax)
    ax.axhline(R_MM, color=ORANGE, linewidth=1, linestyle="--")
    ax.text(2.45, R_MM + 0.01, "E0 calibration 16.36", color=ORANGE, fontsize=8, ha="right", va="bottom")
    ax.axhline(R_E0_CORRECTED, color=TEXT2, linewidth=1, linestyle=":")
    ax.text(0.5, R_E0_CORRECTED - 0.012, "E0 corrected 16.04", color=TEXT2, fontsize=8, ha="center", va="top")
    for i, (key, g) in enumerate(out["groups"].items()):
        vals = [R_MM * math.hypot(*r["external"][:2]) / math.hypot(*r["odometry"][:2]) for r in g["runs"]]
        m, sd = ms(vals)
        ax.scatter([i] * len(vals), vals, s=18, color=BLUE, alpha=0.45, linewidths=0)
        ax.errorbar(i, m, yerr=sd, fmt="o", color=BLUE, markersize=8, capsize=4, elinewidth=2)
        ax.text(i + 0.09, m, f"{m:.2f}", color=TEXT, fontsize=8, va="center")
    ax.set_xticks([0, 1, 2]); ax.set_xticklabels([SHORT[k] for k in out["groups"]], color=TEXT, fontsize=9)
    ax.set_xlim(-0.5, 2.6); ax.set_ylim(15.8, 16.45)
    ax.set_ylabel("Effective wheel radius r_eff (mm)", color=TEXT)
    ax.set_title("r_eff = 16.36 × external / odometry distance", color=TEXT, fontsize=11)
    handles, labels = axes[0].get_legend_handles_labels()
    fig.legend(handles, labels, loc="upper center", ncol=3, frameon=False, fontsize=9)
    fig.tight_layout(rect=(0, 0, 1, 0.92))
    fig.savefig(path, dpi=200)
    plt.close(fig)


def interp(ts, vs, t):
    if t <= ts[0]:
        return vs[0]
    if t >= ts[-1]:
        return vs[-1]
    for i in range(1, len(ts)):
        if ts[i] >= t:
            a = (t - ts[i - 1]) / (ts[i] - ts[i - 1])
            return vs[i - 1] + a * (vs[i] - vs[i - 1])
    return vs[-1]


def plot_distance_traces(out, path):
    fig, axes = plt.subplots(1, 2, figsize=(10, 4.2), gridspec_kw={"width_ratios": [1.6, 1]})
    colors = {"G1_baseline": BLUE, "G2_geom": ORANGE, "G3_step": AQUA}
    grid = list(range(-200, 2201, 10))
    for ax, (x0, x1, y0, y1) in zip(axes, ((-200, 2200, -10, 380), (1300, 2000, 300, 370))):
        style(ax); ax.grid(axis="x", color=GRID, linewidth=0.8)
        for key, g in out["groups"].items():
            c = colors[key]
            curves = []
            for r in g["runs"]:
                ts = [p[0] for p in r["trace"]]; xs = [p[1] for p in r["trace"]]
                curves.append([interp(ts, xs, t) for t in grid])
            mean_curve = [st.mean(cv[i] for cv in curves) for i in range(len(grid))]
            ax.plot(grid, mean_curve, color=c, linewidth=2, label=f"{SHORT[key]} odometry")
            T = g["config"]["duration_ms"]; xe = g["simulation"]["twin_16.36_85.8"][0]
            ax.plot([0, T, x1], [0, xe, xe], color=c, linewidth=1.2, linestyle="--")
            ax.axvline(T, color=c, linewidth=0.8, linestyle=":")
        ax.set_xlim(x0, x1); ax.set_ylim(y0, y1)
        ax.set_xlabel("Time from PWM command (ms)", color=TEXT)
    axes[0].set_ylabel("x in odometry frame (mm)", color=TEXT)
    axes[0].set_title("Odometry vs steady model (same input, r=16.36)", color=TEXT, fontsize=11)
    axes[1].set_title("Zoom: end of run", color=TEXT, fontsize=11)
    axes[0].text(-150, 370, "dashed: steady model, same input\ndotted: PWM set to 0", color=TEXT2, fontsize=8, va="top")
    handles, labels = axes[0].get_legend_handles_labels()
    fig.legend(handles, labels, loc="upper center", ncol=3, frameon=False, fontsize=9)
    fig.tight_layout(rect=(0, 0, 1, 0.92))
    fig.savefig(path, dpi=200)
    plt.close(fig)


def build_tables(out):
    table, dyn = [], []
    for key, g in out["groups"].items():
        s, runs = g["summary"], g["runs"]
        cfg = g["config"]
        steady = (s["steady_L_cps"][0] + s["steady_R_cps"][0]) / 2
        counts = (s["counts_L"][0] + s["counts_R"][0]) / 2
        expected = steady * cfg["duration_ms"] / 1000
        table.append({
            "key": key, "label": cfg["label"], "duration_ms": cfg["duration_ms"],
            "sim_design": g["simulation"]["design"][0],
            "odom": s["odometry_x"], "ext": s["external_x"], "ext_y": s["external_y"], "ext_theta": s["external_theta"],
            "ext_error": s["external_x"][0] - TARGET_MM,
            "ext_over_odom": s["real_over_odo_dist"][0],
            "odom_over_steady": s["odometry_x"][0] / g["simulation"]["twin_16.36_85.8"][0],
            "r_eff": s["r_eff_from_ext_mm"],
        })
        dyn.append({
            "key": key, "duration_ms": cfg["duration_ms"],
            "steady_cps": steady, "map_cps": sum(g["map_steady_counts_s"]) / 2,
            "counts": counts, "steady_x_T": expected, "loss_counts": expected - counts,
            "loss_ms": (expected - counts) / steady * 1000,
            "first_motion_ms": (s["first_motion_L_ms"][0] + s["first_motion_R_ms"][0]) / 2,
            "stop_ms": (s["stop_L_ms"][0] + s["stop_R_ms"][0]) / 2,
            "move_time_s": s["move_time_s"],
        })
    keys = list(out["groups"])
    ext = {k: [r["external"][0] for r in out["groups"][k]["runs"]] for k in keys}
    tests = [{"groups": f"{a[1]} vs {b[1]}", "diff_mm": st.mean(ext[a]) - st.mean(ext[b]), "welch_t": welch_t(ext[a], ext[b])}
             for a, b in ((keys[0], keys[1]), (keys[1], keys[2]), (keys[0], keys[2]))]
    reff_all = [R_MM * math.hypot(*r["external"][:2]) / math.hypot(*r["odometry"][:2])
                for g in out["groups"].values() for r in g["runs"]]
    return table, dyn, tests, ms(reff_all), len(reff_all)


def write_report(table, dyn, tests, reff, n_all):
    by = {r["key"]: r for r in table}
    L = [
        "# E1 直行 350 mm 三组对比（simulation / real_odometry / external_pose）",
        "",
        "PWM 固定 72/71（约 240 mm/s，直接起步、直接停车），只改时长。每组 5 次，顺序为第3组 → 第1组 → 第2组。"
        "原始数据见 `logs/E1_straight_350*_run*.csv` 与 `logs/E1_straight_350*_external.csv`，"
        "分析脚本 [analyse.py](analyse.py)，逐次数值 [results.json](results.json)。",
        "",
        "| 组 | 参数 | 时长 |",
        "|---|---|---:|",
        "| 1 | B=90, r=16（名义） | 1490 ms |",
        "| 2 | B=85.8, r=16.36（只改 B、r） | 1460 ms |",
        "| 3 | 2 + 阶跃补偿 +63 ms（`calc_motion_params.py --step-comp`） | 1520 ms |",
        "",
        "## 1. 终点位置（均值 ± 样本标准差，n = 5）",
        "",
        "| 组 | 仿真 x (mm) | 里程计 x (mm) | 坐标纸 x (mm) | 坐标纸 − 350 (mm) | 坐标纸 y (mm) | 坐标纸 θ (°) | 坐标纸 / 里程计 | 里程计 / 稳态模型 | r_eff (mm) |",
        "|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|",
    ]
    for i, r in enumerate(table, 1):
        L.append(f"| {i} | {r['sim_design']:.1f} | {r['odom'][0]:.1f} ± {r['odom'][1]:.1f} | {r['ext'][0]:.1f} ± {r['ext'][1]:.1f} | "
                 f"{r['ext_error']:+.1f} | {r['ext_y'][0]:+.1f} ± {r['ext_y'][1]:.1f} | {r['ext_theta'][0]:+.1f} ± {r['ext_theta'][1]:.1f} | "
                 f"{r['ext_over_odom']:.3f} | {r['odom_over_steady']:.3f} | {r['r_eff'][0]:.2f} ± {r['r_eff'][1]:.2f} |")
    L += [
        "",
        "- 仿真：fit.json 稳态模型，10 ms 欧拉积分，用本组的 B、r；没有起步和停车过程。",
        "- 里程计：固件输出（r=16.36、B=85.8，三组相同）。",
        "- 里程计 / 稳态模型：同一输入在里程计坐标（r=16.36）下，实测与稳态模型之比，反映起停过程少走的比例。",
        f"- r_eff：三组 {n_all} 次合并 **{reff[0]:.2f} ± {reff[1]:.2f} mm**，三组之间没有系统差异。E0 标定值 16.36 偏大约 "
        f"{(R_MM / reff[0] - 1) * 100:.1f}%；修正 E0 日志截断后为 {R_E0_CORRECTED:.2f} mm。",
        "- 第3组仿真约 365 mm：时长补了 63 ms，而仿真没有起停过程，稳态模型按全速多算了这 63 ms。",
        "",
        "## 2. 组间差异（坐标纸 x）",
        "",
        "| 比较 | 差 (mm) | Welch t |",
        "|---|---:|---:|",
    ]
    for t in tests:
        L.append(f"| {t['groups']} | {t['diff_mm']:+.1f} | {t['welch_t']:+.1f} |")
    L += [
        "",
        "## 3. 起停过程（编码器，两轮平均）",
        "",
        "| 组 | 时长 (ms) | 匀速轮速 (counts/s) | 拟合预测 (counts/s) | 实际总计数 | 匀速轮速 × 时长 | 少走的计数 | 折合时间 (ms) | 起转延迟 (ms) | 断电后停稳 (ms) | 从命令到停稳 (s) |",
        "|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|",
    ]
    for i, d in enumerate(dyn, 1):
        L.append(f"| {i} | {d['duration_ms']} | {d['steady_cps']:.1f} | {d['map_cps']:.1f} | {d['counts']:.1f} | {d['steady_x_T']:.1f} | "
                 f"{d['loss_counts']:.1f} | {d['loss_ms']:.0f} | {d['first_motion_ms']:.0f} | {d['stop_ms']:.0f} | "
                 f"{d['move_time_s'][0]:.2f} ± {d['move_time_s'][1]:.2f} |")
    L += [
        "",
        "- 三组的匀速轮速相同，比拟合曲线快约 0.8%；组间差异全部来自时长。",
        "- 起停净损失三组都约 40 ms，与时长无关；阶跃补偿用的是 63 ms（在 PWM 51–58 测得），比本速度下的实际损失多约 20 ms。",
        "- 起转延迟、停稳时间受 50 ms 采样限制，分辨率约 ±50 ms。",
        "",
        "## 4. 图",
        "",
        "![终点距离与有效轮径](fig_final_distance.png)",
        "",
        "![里程计距离随时间](fig_distance_traces.png)",
        "",
        "## 5. 跑前预测与结果",
        "",
        "| 组 | 跑前预测（坐标纸） | 实测 |",
        "|---|---|---|",
        f"| 2 | 约 {PREDICTION_G2_MM:.0f} mm（r=16.36 偏大，时长偏短） | {by['G2_geom']['ext'][0]:.1f} mm |",
        "",
        "## 6. 解读",
        "",
        "- **r = 16.36 偏大约 2%**：三组里程计都比坐标纸多 1.7–2.2%；r_eff 只取决于计数和直尺，三组时长不同而 r_eff 一致，说明它反映的是几何轮径。",
        "- **第3组落点准是两个误差抵消**：阶跃补偿多补了约 20 ms（≈ +1.9% 计数），正好抵消 r 偏大造成的时长不足。用 r = 16.04 加实测 40 ms 补偿，350 mm 约需 1510 ms。",
        "- **第1组**：r = 16 接近真实轮径，短 5.8 mm 主要来自没有补偿起停损失。",
        "- 转角只取决于 B/r，P1（85.8/16.36 = 5.245）与圆弧实测一致，所以 E2、E3 的转角结论不受影响；直线距离与圆弧半径整体偏大约 2%。",
        "",
        "## 7. 局限",
        "",
        "- 只在前进、单一速度（240 mm/s）、单一距离（350 mm）下验证；倒车方向 r 修正后仍为 16.27 mm，原因未明。",
        "- 第2组 y 的分散（±7 mm）明显大于第1组，而里程计 θ 只有 ±0.6°，更可能来自放置或打滑。",
        "- 只测终点；直尺读数约 ±1–2 mm，标记点间距读数 93–95 mm（见 results.json 的 spacing）。",
        "- 另有 10 次第3组条件的试验只有坐标、没有日志（`logs/E1_straight_350_noodom_external.csv`），未计入 r_eff。",
        "",
    ]
    (HERE / "report.md").write_text("\n".join(L), encoding="utf-8")


def main():
    out = {"odometry_params": {"r_mm": R_MM, "B_mm": B_MM}, "groups": {}}
    for g in GROUPS:
        rows = list(csv.DictReader(open(REPO / g["external"])))
        runs = [analyse_run(r) for r in rows]
        pl, pr = g["pwm"]
        sims = {}
        for name, r_mm, b_mm in (("design", g["design_r"], g["design_B"]), ("baseline_16_90", 16.0, 90.0), ("twin_16.36_85.8", 16.36, 85.8)):
            m = cmp.load_model(cmp.DEFAULT_FWD_FIT, cmp.DEFAULT_REV_FIT, r_mm, r_mm, b_mm, CPR, 10)
            sims[name] = cmp.simulate_timed_pwm(m, pl, pr, g["duration_ms"])[:3]
        m16 = cmp.load_model(cmp.DEFAULT_FWD_FIT, cmp.DEFAULT_REV_FIT, R_MM, R_MM, B_MM, CPR, 10)
        pred = (m16.pwm_to_counts_per_sec("left", pl), m16.pwm_to_counts_per_sec("right", pr))
        summ = summarise(runs)
        print(f"\n=== {g['label']}：PWM {pl}/{pr}，{g['duration_ms']} ms，n = {len(runs)} ===")
        print(f"{'run':40s} {'external (x,y,θ)':>24s} {'odometry (x,y,θ)':>24s} {'ext-odo dx,dy,dθ':>20s} {'spacing':>7s}")
        for r in runs:
            e, o = r["external"], r["odometry"]
            print(f"{r['run']:40s} ({e[0]:6.1f},{e[1]:5.1f},{e[2]:+5.2f}) ({o[0]:6.1f},{o[1]:5.1f},{o[2]:+5.2f})"
                  f" ({e[0]-o[0]:+5.1f},{e[1]-o[1]:+5.1f},{e[2]-o[2]:+5.2f}) {r['mark_spacing_mm']:7.1f}")
        for k, (mval, sd) in summ.items():
            print(f"  {k:24s} {mval:9.2f} ± {sd:.2f}")
        for k, v in sims.items():
            print(f"  sim {k:20s} ({v[0]:.1f}, {v[1]:.1f}, {v[2]:+.2f}°)")
        print(f"  map steady counts/s: L {pred[0]:.1f}, R {pred[1]:.1f}")
        out["groups"][g["key"]] = {"config": g, "runs": runs, "summary": summ, "simulation": sims, "map_steady_counts_s": pred}
    table, dyn, tests, reff, n_all = build_tables(out)
    out["comparison"] = {"table": table, "dynamics": dyn, "tests": tests, "r_eff_all": {"mean": reff[0], "sd": reff[1], "n": n_all}}
    plot_final_distance(out, HERE / "fig_final_distance.png")
    plot_distance_traces(out, HERE / "fig_distance_traces.png")
    write_report(table, dyn, tests, reff, n_all)
    json.dump(out, open(HERE / "results.json", "w"), indent=2, ensure_ascii=False)


if __name__ == "__main__":
    main()
