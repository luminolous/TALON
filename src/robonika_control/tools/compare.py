"""Plot the same flight_test.py sequence recorded in two fresh sessions."""

import argparse
from pathlib import Path

import matplotlib
import numpy as np

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402


def read(path, hover):
    trace = np.genfromtxt(path, delimiter=",", names=True, dtype=None, encoding="utf-8")
    if (trace.size < 2 or trace["t"][-1] < 26 + hover - 0.01
            or np.any(np.diff(trace["t"]) <= 0) or np.max(np.diff(trace["t"])) > 0.25):
        raise ValueError(f"Incomplete trace or incorrect hover duration in {path}")
    if np.any(trace["mode"] == "FAULT"):
        raise ValueError(f"Controller fault in {path}")
    return trace


def metrics(trace, hover):
    t = trace["t"]
    held = trace[(t >= 7) & (t < 7 + hover)]
    err = held["z"] - 1.6
    drift = np.hypot(held["x"] - held["x"][0], held["y"] - held["y"][0])
    rise = trace[(t >= 1) & (t < 7)]
    outside = np.flatnonzero(np.abs(rise["z"] - 1.6) > 0.10)
    i = outside[-1] + 1 if len(outside) else 0
    settling = rise["t"][i] - 1 if i < len(rise) else float("nan")
    print(f"n={len(held)}, z mean={held['z'].mean():.5f} m, "
          f"z RMSE={np.sqrt(np.mean(err**2)):.5f} m, "
          f"max |z-1.6|={np.max(np.abs(err)):.5f} m, "
          f"max XY drift={np.max(drift):.5f} m, "
          f"peak tilt per axis={np.rad2deg(max(np.max(np.abs(held[a])) for a in ('roll', 'pitch'))):.4f} deg, "
          f"settling ±10cm={settling:.2f} s, "
          f"overshoot={100*max(0, rise['z'].max()-1.6)/(1.6-rise['z'][0]):.2f}%")
    return held["t"] - 7, drift


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("gazebo", type=Path)
    parser.add_argument("pid", type=Path)
    parser.add_argument("--hover", type=float, default=60.0)
    parser.add_argument("--out", type=Path, default=Path("control.png"))
    args = parser.parse_args()
    hover = args.hover
    baseline, pid = [read(path, hover) for path in (args.gazebo, args.pid)]
    if "HOVER" not in pid["mode"] or "HOVER" in baseline["mode"]:
        raise ValueError("Expected Gazebo first and Robonika PID second")
    ink, muted, teal, rust = "#172b3a", "#536779", "#00796e", "#b24c26"
    plt.rcParams.update({"font.size": 10, "text.color": ink, "axes.labelcolor": muted,
                         "xtick.color": muted, "ytick.color": muted})
    fig, axes = plt.subplots(2, 2, figsize=(11.6, 7.6))
    fig.subplots_adjust(left=0.08, bottom=0.14, top=0.79, right=0.97, wspace=0.22, hspace=0.60)
    fig.text(0.055, 0.935, "Respons drone pada simulasi Gazebo", fontsize=19, weight="bold")
    fig.text(0.055, 0.89, f"standard_vtol   /   Arena datar   /   Hover {hover:g} detik   /   Waktu simulasi",
             color=muted, fontsize=11)
    titles = ["Lepas landas  ·  tinggi (m)", "Hover  ·  pergeseran horizontal (m)",
              "Maju  ·  kecepatan (m/s)", "Berputar  ·  laju yaw (rad/s)"]
    for ax, title in zip(axes.flat, titles):
        ax.set_title(title, loc="left", color=ink, fontsize=12, pad=10, weight="bold")
        ax.grid(axis="y", color="#dfe6eb", linewidth=0.8)
        ax.spines[:].set_visible(False)
        ax.set_xlabel("Waktu sejak awal tahap (s)")
        ax.tick_params(length=0, pad=6)
        ax.margins(x=0)
    axes[0, 0].axhline(1.6, color=muted, ls="--", lw=1.3, label="Target")
    axes[0, 0].set_xlim(0, 6)
    axes[0, 1].set_xlim(0, hover)
    for trace, color, label in [(baseline, rust, "Bawaan Gazebo"), (pid, teal, "PID Robonika")]:
        print(label)
        time, drift = metrics(trace, hover)
        rise = trace[(trace["t"] >= 1) & (trace["t"] <= 7)]
        axes[0, 0].plot(rise["t"]-1, rise["z"], color=color, lw=2, label=label)
        axes[0, 1].plot(time, drift, color=color, lw=2)
        for ax, offset, field in [(axes[1, 0], 0, "vx"), (axes[1, 1], 12, "wz")]:
            t = trace["t"] - (7 + hover + offset)
            mask = (t >= 0) & (t < 6)
            ax.plot(t[mask], trace[field][mask], color=color, lw=2)
    for ax, level in [(axes[1, 0], 0.8), (axes[1, 1], 0.5)]:
        ax.set_xlim(0, 6)
        ax.step([0, 3, 6], [level, 0, 0], where="post", color=muted, ls="--", lw=1.3)
    handles, labels = axes[0, 0].get_legend_handles_labels()
    fig.legend(handles, labels, ncol=3, loc="upper right", bbox_to_anchor=(0.98, 0.878), frameon=False)
    fig.text(0.055, 0.035, "Saat hover, kedua mode menerima kecepatan nol. PID juga menahan posisi saat perintah dilepas.",
             fontsize=10, color=muted)
    fig.savefig(args.out, dpi=160)
    plt.close(fig)


if __name__ == "__main__":
    main()
