"""Optional. Run python3 plot.py results/TRIAL after a --probe run, with matplotlib."""

import json
import sys
from pathlib import Path
import numpy as np
import matplotlib as mpl

mpl.use("Agg")
import matplotlib.pyplot as plt
from matplotlib import font_manager

p = Path(sys.argv[1])
m = json.loads((p / "metrics.json").read_text())
engine = f"{m['engine']} {m['version']}"
if not m["perturbation_test"].get("passed"):
    raise SystemExit("Use a successful --probe record.")
chinese = any("Noto Sans CJK" in x.name for x in font_manager.fontManager.ttflist)
if chinese:
    family = next(x.name for x in font_manager.fontManager.ttflist if "Noto Sans CJK" in x.name)
    mpl.rcParams["font.sans-serif"] = [family, "DejaVu Sans"]
mpl.rcParams["axes.unicode_minus"] = False


def t(zh, en):
    return zh if chinese else en


d = np.loadtxt(p / "trace.csv", delimiter=",", skiprows=1)
sec = d[:, 1]
base = (sec > 0.05) & (sec < 0.24) & (d[:, 34] > 0)
pre = (sec <= 1.05) & (d[:, 34] > 0)
xyz = d[:, 35:41] - np.median(d[base, 35:41], axis=0)
tip = np.linalg.norm(xyz[:, :3], axis=1) * 1000
other = np.linalg.norm(xyz[:, 3:], axis=1) * 1000
navy = "#172d47"
teal = "#007f79"
blue = "#3258b8"
rust = "#b04415"
gray = "#4f6275"
fig = plt.figure(figsize=(12.2, 7.7), facecolor="white")
grid = fig.add_gridspec(
    2,
    2,
    left=0.088,
    right=0.965,
    bottom=0.115,
    top=0.81,
    hspace=0.62,
    wspace=0.25,
    height_ratios=(1, 1),
)
ax = [fig.add_subplot(grid[0, i]) for i in range(2)] + [fig.add_subplot(grid[1, :])]
fig.text(
    0.04,
    0.925,
    t("TRON 2  双臂仿真反馈与轨迹跟踪", "TRON 2   |   Simulated feedback and tracking"),
    fontsize=20,
    weight="bold",
    color=navy,
)
fig.text(
    0.041,
    0.876,
    t(
        f"V2.8.7 原版 ARM64 插件   /   QEMU 虚拟机   /   {engine}   /   DACH_TRON2A",
        f"V2.8.7 ARM64 plugin   /   QEMU virtual machine   /   {engine}   /   DACH_TRON2A",
    ),
    fontsize=11,
    color=gray,
)
for a, title in zip(
    ax,
    [
        t("仿真左肘角度（rad）", "Simulated left elbow (rad)"),
        t("ARM64 插件报告的末端位移（mm）", "Displacement reported by ARM64 (mm)"),
        t("双臂 MoveJ 轨迹（rad）", "Dual-arm MoveJ (rad)"),
    ],
):
    a.set_title(title, loc="left", pad=10, fontsize=12.5, color=navy, weight="bold")
    a.spines[["top", "right", "left"]].set_visible(False)
    a.spines["bottom"].set_color("#c4d0da")
    a.tick_params(axis="both", length=0, pad=6, labelsize=9.7, colors=gray)
    a.set_axisbelow(True)
    a.grid(axis="y", color="#e2e9ef", lw=0.8)
    a.set_xlabel(t("仿真时间（s）", "Simulation time (s)"), fontsize=10.5, color=gray)
for a in ax[:2]:
    a.axvspan(0.25, 0.55, fc="#ffe6d8", alpha=0.85)
    a.set_xlim(0, 1.05)
ax[0].plot(sec[pre], d[pre, 23], color=teal, lw=2.3)
ax[0].plot(sec[pre], d[pre, 9], color=navy, lw=1.5, ls="--")
ax[0].set_ylim(-0.069, -0.041)
ax[0].text(0.4, -0.056, "+8 N·m", ha="center", color=rust, fontsize=11)
ax[0].text(1.03, -0.063, t("保持目标", "Hold target"), color=navy, ha="right", fontsize=10)
ax[1].plot(sec[pre], tip[pre], color=teal, lw=2.3, label=t("左臂", "Left"))
ax[1].plot(sec[pre], other[pre], color=blue, lw=1.7, ls="--", label=t("右臂", "Right"))
peak_mm = m["perturbation_test"]["arm_left_ee_peak_m"] * 1000
ax[1].set_ylim(-0.6, max(10.2, peak_mm * 1.25))
ax[1].text(
    0.39,
    peak_mm + 0.6,
    f"{m['perturbation_test']['arm_left_ee_peak_m']*1000:.2f} mm",
    ha="center",
    color=teal,
    weight="bold",
    fontsize=11,
)
ax[1].legend(frameon=False, fontsize=10, loc="upper right")
for i, c, side in [(3, teal, t("左肘", "Left")), (10, blue, t("右肘", "Right"))]:
    ax[2].plot(sec, d[:, 20 + i], color=c, lw=2.6, label=side + t("实际角度", " simulated"))
    ax[2].plot(
        sec,
        d[:, 6 + i],
        color=navy if i == 3 else "#99863a",
        lw=1.5,
        ls=(0, (4, 4)),
        label=side + t("目标", " target"),
    )
ax[2].axvspan(0.25, 0.55, fc="#ffe6d8", alpha=0.85)
ax[2].set_xlim(0, sec[-1])
ax[2].set_ylim(-0.24, -0.02)
ax[2].legend(frameon=False, loc="lower left", ncol=2, fontsize=10)
fig.text(
    0.04,
    0.024,
    t(
        "浅橙色区域为仿真左肘受力时段。末端位移取自插件的正运动学反馈，横轴为仿真时间。",
        "Shading marks the simulated load. End-effector motion is from controller FK. The time axis uses simulation time.",
    ),
    fontsize=10,
    color=gray,
)
fig.savefig(p / "feedback.png", dpi=155)
