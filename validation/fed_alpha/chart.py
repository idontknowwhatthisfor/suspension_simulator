"""Draws the comparison made by compare.py. Needs matplotlib."""
import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt

INK, SOFT, GRID = "#191919", "#666666", "#e7e7e7"
REAL, MODEL, OTHER = INK, "#257de0", "#a3a3a3"


def panel(axes, title, unit, x_label):
    axes.set_title(title, loc="left", fontsize=11, fontweight="bold", color=INK, pad=20)
    axes.text(0, 1.035, unit, transform=axes.transAxes, fontsize=9, color=SOFT)
    axes.set_xlabel(x_label, fontsize=9, color=SOFT)
    axes.tick_params(colors=SOFT, labelsize=9, length=0)
    axes.grid(axis="y", color=GRID, linewidth=0.8)
    axes.set_axisbelow(True)
    for side in ("top", "right", "left"):
        axes.spines[side].set_visible(False)
    axes.spines["bottom"].set_color("#c2c2c2")


def draw(path, measured, simulated, peaks, speeds):
    figure = plt.figure(figsize=(12, 7.6), dpi=150, facecolor="white")
    rows = figure.add_gridspec(2, 3, left=0.045, right=0.985, top=0.84, bottom=0.07, hspace=0.52, wspace=0.2)

    bumps, limits = measured["half_rounds"], measured["half_round_limits"]
    for column, inches in enumerate((4, 8)):
        axes = figure.add_subplot(rows[0, column])
        panel(axes, f"Over {'an' if inches == 8 else 'a'} {inches} inch half-round", "peak jolt at the driver's seat, g", "km/h")
        cases = [i for i, h in enumerate(bumps["height_in"]) if h == inches]
        speed = [bumps["speed_kmh"][i] for i in cases]
        axes.plot(speed, [bumps["chrono_g"][i] for i in cases], color=OTHER, linewidth=1.5)
        axes.plot(speed, [peaks[i] for i in cases], color=MODEL, linewidth=2, marker="o", markersize=5)
        axes.plot(speed, [bumps["measured_g"][i] for i in cases], color=REAL, linewidth=2, marker="o", markersize=5)
        axes.set_xticks(speed)
        axes.set_ylim(0, 2.8)
        if inches == 8:
            axes.plot([limits["test"][0]], [2.5], marker="D", markersize=8, color=REAL, markerfacecolor="white", markeredgewidth=2)
            axes.annotate("NATO's report\nputs it here", (limits["test"][0] - 1.6, 2.5), ha="right", va="center", fontsize=9, color=SOFT)

    axes = figure.add_subplot(rows[0, 2])
    panel(axes, "Speed that jolts the seat to 2.5 g", "km/h", "height of the half-round, inches")
    for name in ("asac", "msc", "roams", "cm_labs", "nrmm"):
        kept = [(h, v) for h, v in zip(limits["height_in"], limits[name]) if v is not None]
        axes.plot(*zip(*kept), color=OTHER, linestyle="none", marker="o", markersize=5)
    kept = [(h, v) for h, v in zip(limits["height_in"], speeds) if v is not None]
    axes.plot(*zip(*kept), color=MODEL, linewidth=2, marker="o", markersize=5)
    for h, v in zip(limits["height_in"], speeds):
        if v is None:
            axes.annotate("", (h, 60), (h, 54), arrowprops={"arrowstyle": "-|>", "color": MODEL, "linewidth": 2})
            axes.annotate("over 60", (h + 0.12, 57), va="center", fontsize=9, color=SOFT)
    axes.plot(limits["height_in"], limits["test"], color=REAL, linewidth=2, marker="o", markersize=5)
    axes.set_xticks(limits["height_in"])
    axes.set_xlim(7.7, 12.3)
    axes.set_ylim(0, 60)

    def traces(place, title, unit, real, model, channel, start, end, sign=1):
        axes = figure.add_subplot(rows[1, place])
        panel(axes, title, unit, "seconds")
        for run, color in ((real, REAL), (model, MODEL)):
            kept = [(t, sign * v) for t, v in zip(run["time_s"], run[channel]) if start <= t <= end]
            axes.plot(*zip(*kept), color=color, linewidth=1.6)
        axes.set_xlim(start, end)

    traces(0, "Hard stop from 33 km/h", "forward acceleration, g", measured["stop"], simulated["stop"], "accel_x_g", 2, 6)
    traces(1, "Full throttle, then brakes", "pitch, degrees nose up", measured["launch"], simulated["launch"], "pitch_deg", 0, 46.6, -1)
    traces(2, "NATO lane change at 50 km/h", "lean to the right, degrees", measured["lane_change_lean"], simulated["lane_change"],
           "roll_deg", 1.1, 11)

    figure.text(0.045, 0.965, "The FED-Alpha truck: recorded and simulated", fontsize=15, fontweight="bold", color=INK)
    x = 0.047
    for name, color, room in (("real truck", REAL, 0.105), ("susp_sim", MODEL, 0.1), ("other simulators, as published", OTHER, 0)):
        figure.add_artist(plt.Line2D([x, x + 0.022], [0.937, 0.937], color=color, linewidth=2.5))
        figure.text(x + 0.028, 0.937, name, fontsize=10, color=INK, va="center")
        x += room
    figure.savefig(path)
    plt.close(figure)
