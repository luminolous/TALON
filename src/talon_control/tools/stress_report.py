"""Score complete flat-world stress_test.py flights using independent /odom samples."""

import argparse
from pathlib import Path

import numpy as np


def recovery(time, error, tolerance):
    """First sample after the final excursion, or infinity if still unsettled."""
    outside = np.flatnonzero(abs(error) > tolerance)
    i = outside[-1]+1 if outside.size else 0
    return time[i] - time[0] if i < len(time) else np.inf


def displacement(trace):
    i = np.flatnonzero(trace["force_y"] > 0)[0]
    return np.hypot(trace["x"] - trace["x"][i], trace["y"] - trace["y"][i])


def load_trace(path):
    a = np.genfromtxt(path, delimiter=",", names=True, dtype=None, encoding="utf-8", ndmin=1)
    t = a["t"]
    if (len(t) < 2 or t[0] > 0.05 or t[-1] < 40 or a["mode"][-1] != "DISARMED"
            or "FAULT" in a["mode"] or "LANDING" not in a["mode"]
            or np.any(np.diff(t) <= 0) or np.max(np.diff(t)) > 0.15):
        raise ValueError(f"Incomplete stress test: {path}")
    for key in a.dtype.names:
        if key not in ("mode", "diagnostics") and not np.all(np.isfinite(a[key])):
            raise ValueError(f"Non-finite {key} in {path}")
    force = a["force_y"]
    if (np.max(force) != 3.5 or not np.array_equal(force > 0, (t >= 28) & (t < 29))):
        raise ValueError(f"Expected a one-second lateral force command in {path}")
    return a


def metrics(a):
    t = a["t"]
    result = {}
    for key, vel, end, stop in (("x", "vx", 10, 14), ("y", "vy", 17, 21), ("wz", "wz", 24, 28)):
        cmd = a["cmd_" + key]
        releases = np.flatnonzero((cmd[:-1] > 0) & (cmd[1:] == 0)) + 1
        if len(releases) != 1 or abs(t[releases[0]] - end) > 0.15:
            raise ValueError(f"Missing or unexpected release of {key}")
        i = releases[0]
        region = slice(i, np.searchsorted(t, stop))
        v = a[vel][region]
        result[key + "_mean"] = a[vel][(t >= t[i] - 1) & (t < t[i])].mean()
        result[key + "_reverse"] = max(0.0, -v.min())
        result[key + "_settle_s"] = recovery(t[region], v, 0.05)
        if key != "wz":
            result[key + "_travel_m"] = (a[key][region] - a[key][i]).max()
    offset = displacement(a)
    after = (t >= 29) & (t < 39)
    result["max_offset_m"] = offset[(t >= 28) & (t < 39)].max()
    result["recovery_s"] = recovery(t[after], offset[after], 0.05)
    result["altitude_error_m"] = abs(a["z"][(t >= 5) & (t < 39)] - a["z"][0] - 1.6).max()
    result["touchdown_error_m"] = abs(a["z"][-1] - a["z"][0])
    return result


# Regression limits for the supplied model and control_test.sdf only.
BOUNDS = {
    "x_mean": (0.75, 0.85), "y_mean": (0.55, 0.65), "wz_mean": (0.45, 0.55),
    "x_reverse": (0, 0.06), "y_reverse": (0, 0.06), "wz_reverse": (0, 0.04),
    "x_settle_s": (0, 1.5), "y_settle_s": (0, 1.5), "wz_settle_s": (0, 0.7),
    "x_travel_m": (0, 0.36), "y_travel_m": (0, 0.28), "max_offset_m": (0.05, 0.20),
    "recovery_s": (0, 2.0), "altitude_error_m": (0, 0.08), "touchdown_error_m": (0, 0.05),
}


def plot(traces, path):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    from matplotlib.ticker import FuncFormatter

    ink, gray, old, new = "#142e43", "#4d6579", "#bb5229", "#007974"
    plt.rcParams.update({"font.size": 10, "text.color": ink, "axes.labelcolor": gray,
                         "xtick.color": gray, "ytick.color": gray, "axes.titlecolor": ink})
    fig, axs = plt.subplots(2, 2, figsize=(11.8, 7.6), sharey="row")
    fig.subplots_adjust(left=.086, bottom=.13, top=.79, right=.965, wspace=.09, hspace=.45)
    fig.text(.055, .928, "Pengereman dan pemulihan setelah dorongan", weight="bold", fontsize=19)
    fig.text(.055, .879, "Gazebo Harmonic    /    Arena datar    /    Perintah maju 0,8 m/s    /    Dorongan 3,5 N selama 1 detik",
             fontsize=11, color=gray)
    for col, title in enumerate(["Odometri Gazebo", "GPS dan IMU"]):
        top, bottom = axs[:, col]
        top.set_title(title, loc="left", fontsize=13, weight="bold", pad=10)
        top.set(xlim=(-1, 4), xlabel="Waktu sejak perintah maju dilepas (s)")
        bottom.set(xlim=(-1, 10), xlabel="Waktu sejak dorongan berakhir (s)")
        top.axhline(0, lw=1, color=gray)
        top.axvline(0, lw=1, color=gray, linestyle=":")
        bottom.axvspan(-1, 0, color="#e6edf3")
        bottom.axhline(5, lw=1, color=gray, linestyle="--")
        for a, color, label in zip(traces[2*col:2*col+2], (old, new), ("Versi awal", "Versi 0.2")):
            t = a["t"]
            i = np.flatnonzero(a["cmd_x"] > 0)[-1]+1
            moving = (t >= t[i]-1.1) & (t < t[i]+4)
            top.plot(t[moving]-t[i], a["vx"][moving], color=color, lw=2.2, label=label)
            keep = (t >= 28) & (t < 39)
            bottom.plot(t[keep]-29, displacement(a)[keep]*100, color=color, lw=2.2)
    axs[1, 0].set_ylim(bottom=0)
    axs[0, 0].set_ylabel("Kecepatan maju (m/s)")
    axs[1, 0].set_ylabel("Pergeseran horizontal (cm)")
    for ax in axs.flat:
        ax.grid(axis="y", linewidth=.8, color="#e0e8ed")
        ax.spines[:].set_visible(False)
        ax.tick_params(length=0, pad=6)
        ax.yaxis.set_major_formatter(FuncFormatter(lambda value, _: f"{value:g}".replace(".", ",")))
    fig.legend(*axs[0, 0].get_legend_handles_labels(), loc="upper right",
               bbox_to_anchor=(.98, .875), ncol=2, frameon=False)
    fig.text(.055, .028, "Kecepatan negatif berarti drone bergerak mundur. Garis putus-putus menandai jarak 5 cm dari posisi awal dorongan.",
             color=gray, fontsize=10)
    fig.savefig(path, dpi=165)
    plt.close(fig)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("files", nargs="+", type=Path)
    parser.add_argument("--check", action="store_true", help="Fail if any flight exceeds regression limits")
    parser.add_argument("--plot", type=Path, help="Supply old/new odometry, then old/new fused traces")
    args = parser.parse_args()
    if args.plot and len(args.files) != 4:
        parser.error("--plot requires four CSV files")
    traces = []
    failures = []
    for path in args.files:
        a = load_trace(path)
        traces.append(a)
        result = metrics(a)
        print(path.name, " ".join(f"{k}={v:.4f}" for k, v in result.items()))
        if args.check:
            for key, (low, high) in BOUNDS.items():
                if not low <= result[key] <= high:
                    failures.append(f"{path.name}: {key} outside [{low}, {high}]")
    if args.plot:
        plot(traces, args.plot)
    if failures:
        raise SystemExit("\n".join(failures))


if __name__ == "__main__":
    main()
