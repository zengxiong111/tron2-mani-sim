"""Run python validation/plot_robodojo.py FOLDER with matplotlib installed."""

import json
from pathlib import Path
import sys

import matplotlib
matplotlib.use("Agg")
from matplotlib import font_manager
import matplotlib.pyplot as plt
from matplotlib.ticker import MaxNLocator
import numpy as np

from summarize_robodojo import summarize


def plot(folder):
    files = [folder / f"repeat{i}.json" for i in range(1, 9)]
    summary = summarize(files)
    if summary["status"] != "complete":
        raise ValueError("expected eight valid independent Kit runs")
    runs = [json.loads(f.read_text()) for f in files]
    n = summary["max_differences_from_reference"]["common_frames"]
    samples = [r["samples"][:n] for r in runs]
    t = np.array([s["step"] for s in samples[0]]) / 1000
    xyz = 1000 * np.array([[s["scissors_xyz"] for s in trial] for trial in samples])
    pads = [[80 - 1000 * sum(s["sliders_m"]) for s in trial] for trial in samples]
    distance = np.linalg.norm(xyz - xyz[0], axis=2).max(axis=0)
    names = {f.name for f in font_manager.fontManager.ttflist}
    cjk = next((f for f in ("Noto Sans CJK SC", "Hiragino Sans GB", "Microsoft YaHei") if f in names), None)

    def label(zh, en):
        return zh if cjk else en

    ink, muted, grid = "#112d46", "#4d6578", "#dbe4eb"
    blue, green, amber = "#2063ae", "#057867", "#a24818"
    plt.rcParams.update({"font.family": ["DejaVu Sans", cjk] if cjk else "DejaVu Sans",
                         "font.size": 11, "text.color": ink, "axes.labelcolor": ink,
                         "xtick.color": muted, "ytick.color": muted, "axes.unicode_minus": False})
    fig, axes = plt.subplots(3, 1, figsize=(10, 7), sharex=True, height_ratios=[1, 1.5, 1])
    fig.subplots_adjust(left=.15, bottom=.12, right=.96, top=.80, hspace=.30)
    fig.text(.055, .922, label("剪刀抓取的 8 次独立复测", "Eight independent scissors grasps"),
             fontsize=20, weight="bold")
    fig.text(.055, .861, label("TRON2  /  RoboDojo General Pickup     ·     布局 0     ·     25 Hz 采样",
                               "TRON2  /  RoboDojo General Pickup     ·     Layout 0     ·     25 Hz"),
             color=muted)
    end = max(run["episode"]["physics_steps"] / 1000 for run in runs)
    for ax in axes:
        ax.spines[:].set_visible(False)
        ax.tick_params(length=0, pad=6)
        ax.set_axisbelow(True)
        ax.grid(axis="y", color=grid, lw=.8)
        ax.set_xlim(0, end + .06)
        ax.axvspan(.16, .46, color=blue, alpha=.06, lw=0)
        ax.axvline(.8, color=muted, ls=":", lw=1)
    axes[0].text(.31, 1.08, label("闭爪", "Close"), color=blue, ha="center",
                 transform=axes[0].get_xaxis_transform())
    axes[0].text(.8, 1.08, label("抬升指令", "Lift command"), color=muted, ha="center",
                 transform=axes[0].get_xaxis_transform())
    for i, run in enumerate(runs):
        axes[0].plot(t, pads[i], lw=2, color=blue, alpha=.65)
        ep = run["episode"]
        # Include the terminal score sample. Joint/pose traces end one tick earlier.
        z = xyz[i, :, 2] - xyz[i, 0, 2]
        axes[1].plot(t, z, lw=2, color=green, alpha=.65)
        axes[1].scatter(ep["physics_steps"] / 1000, ep["lift_m"] * 1000, color=green, s=24)
    axes[0].set_ylabel(label("指间距\nmm", "Jaw gap\nmm"), rotation=0, labelpad=34, va="center")
    axes[0].set_ylim(-2, 88)
    axes[0].set_yticks([0, 40, 80])
    axes[1].set_ylabel(label("目标升高\nmm", "Lift\nmm"), rotation=0, labelpad=34, va="center")
    axes[1].axhline(100, color=green, lw=1, ls="--")
    axes[1].text(.96, 106, label("判分阈值 100 mm", "Scoring threshold 100 mm"), color=green)
    axes[1].set_ylim(-6, 124)
    axes[1].set_yticks([0, 50, 100])
    axes[2].plot(t, distance, color=amber, lw=2)
    axes[2].fill_between(t, 0, distance, color=amber, alpha=.08)
    axes[2].set_ylabel(label("位置差¹\nmm", "Position\ngap¹ (mm)"), rotation=0, labelpad=34, va="center")
    axes[2].set_ylim(0, 1.15 * max(distance.max(), .01))
    axes[2].yaxis.set_major_locator(MaxNLocator(nbins=3))
    axes[2].set_xticks(np.arange(0, end + .06, .4))
    axes[2].set_xlabel(label("仿真时间（秒）", "Simulation time (s)"))
    fig.text(.055, .015, label("¹ 每一时刻，与首轮相比的剪刀三维位置最大偏差。前两图的各轮曲线几乎重合。",
                               "¹ Largest 3D distance from run 1 at each common sample. The upper traces overlap."),
             color=muted, fontsize=10)
    fig.savefig(folder / "pickup.png", dpi=160)
    plt.close(fig)


if __name__ == "__main__":
    plot(Path(sys.argv[1]))
