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


def draw(path, measured, simulated, peaks):
    figure = plt.figure(figsize=(12, 7.6), dpi=150, facecolor="white")
    rows = figure.add_gridspec(2, 6, left=0.045, right=0.985, top=0.84, bottom=0.07, hspace=0.52, wspace=0.75)

    bumps = measured["half_rounds"]
    for column, height in enumerate((100, 200)):
        axes = figure.add_subplot(rows[0, 3 * column:3 * column + 3])
        panel(axes, f"Over a {height} mm half-round", "peak acceleration at the driver's seat, g", "km/h")
        cases = [i for i, h in enumerate(bumps["height_mm"]) if h == height]
        speed = [bumps["speed_kmh"][i] for i in cases]
        axes.plot(speed, [bumps["chrono_g"][i] for i in cases], color=OTHER, linewidth=1.5)
        axes.plot(speed, [peaks[i] for i in cases], color=MODEL, linewidth=2, marker="o", markersize=5)
        axes.plot(speed, [bumps["measured_g"][i] for i in cases], color=REAL, linewidth=2, marker="o", markersize=5)
        axes.set_xticks(speed)
        axes.set_ylim(0, 2.8)

    def traces(place, title, unit, name, channel, start, end, sign=1):
        axes = figure.add_subplot(rows[1, place:place + 2])
        panel(axes, title, unit, "seconds")
        for run, color, width in ((measured[name], REAL, 1.6), (simulated[name], MODEL, 1.6)):
            kept = [(t, sign * v) for t, v in zip(run["time_s"], run[channel]) if start <= t <= end]
            axes.plot(*zip(*kept), color=color, linewidth=width)
        axes.set_xlim(start, end)

    traces(0, "Hard stop from 33 km/h", "forward acceleration, g", "stop", "accel_x_g", 2, 6)
    traces(2, "Full throttle, then brakes", "pitch, degrees nose up", "launch", "pitch_deg", 0, 46.6, -1)
    traces(4, "NATO lane change at 50 km/h", "roll rate, degrees per second", "lane_change", "roll_rate_degps", 2, 14)

    figure.text(0.045, 0.965, "The FED-Alpha truck: recorded and simulated", fontsize=15, fontweight="bold", color=INK)
    x = 0.047
    for name, color, room in (("real truck", REAL, 0.105), ("susp_sim", MODEL, 0.1), ("Project Chrono, as published", OTHER, 0)):
        figure.add_artist(plt.Line2D([x, x + 0.022], [0.937, 0.937], color=color, linewidth=2.5))
        figure.text(x + 0.028, 0.937, name, fontsize=10, color=INK, va="center")
        x += room
    figure.savefig(path)
    plt.close(figure)
