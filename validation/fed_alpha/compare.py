#!/usr/bin/env python3
"""Repeats the road tests of the FED-Alpha and compares them with its recordings.

  python3 validation/fed_alpha/compare.py                  print the comparison
  python3 validation/fed_alpha/compare.py --chart out.png  also draw it (needs matplotlib)
  python3 validation/fed_alpha/compare.py --check          fail if the match has got worse
"""
import argparse
import bisect
import csv
import math
import os
import re
import subprocess
import sys
import tempfile
from concurrent.futures import ThreadPoolExecutor

HERE = os.path.dirname(os.path.abspath(__file__))
TRUCK, TRUCK_40PSI = "fed_alpha.yaml", "fed_alpha_40psi.yaml"  # road tires, and let down for obstacles


def read(path):
    """Columns of a CSV file, as lists of numbers."""
    with open(path) as f:
        rows = list(csv.DictReader(line for line in f if not line.startswith("#")))
    return {key: [float(row[key]) if row[key] else None for row in rows] for key in rows[0]}


def simulate(sim, vehicle, *arguments):
    """Runs susp_sim and returns its results."""
    handle, out = tempfile.mkstemp(suffix=".csv")
    os.close(handle)
    try:
        command = [sim, "run", os.path.join(HERE, vehicle), *arguments, "--csv", out]
        done = subprocess.run(command, capture_output=True, text=True)
        if done.returncode != 0:
            sys.exit(f"{' '.join(command)} failed:\n{done.stderr}")
        return read(out)
    finally:
        os.remove(out)


def at(times, values, t):
    """The value at time t, on straight lines between the samples."""
    i = min(max(bisect.bisect_right(times, t), 1), len(times) - 1)
    share = (t - times[i - 1]) / (times[i] - times[i - 1])
    return values[i - 1] + min(max(share, 0), 1) * (values[i] - values[i - 1])


def correlation(a, b):
    ma, mb = sum(a) / len(a), sum(b) / len(b)
    return sum((x - ma) * (y - mb) for x, y in zip(a, b)) / math.sqrt(
        sum((x - ma) ** 2 for x in a) * sum((y - mb) ** 2 for y in b))


def within(times, values, start, end):
    return [v for t, v in zip(times, values) if start <= t <= end]


def half_round(sim, inches, speed):
    """Largest upward acceleration at the driver's seat, g, at a speed in km/h."""
    speed /= 3.6
    seconds = (2 + 3.3 + 3) / speed  # both axles over it, and the landing
    run = simulate(sim, TRUCK_40PSI, os.path.join(HERE, f"half_round_{inches:.0f}in.yaml"),
                   "--speed", f"{speed:.4f}", "--time", f"{seconds:.2f}", "--rate", "500")
    return max(run["driver_seat_accel_z_g"])


def limiting_speed(sim, inches, limit=2.5, fastest=60):
    """Speed (km/h) at which the seat reaches `limit` g, or None if it never does."""
    low, high = 8, fastest
    if half_round(sim, inches, high) < limit:
        return None
    while high - low > 0.2:
        middle = 0.5 * (low + high)
        if half_round(sim, inches, middle) < limit:
            low = middle
        else:
            high = middle
    return 0.5 * (low + high)


def linkage(sim, sideways, radius=30):
    """How far (mm) the steering linkage moves to hold a circle at a sideways acceleration (g)."""
    speed = math.sqrt(sideways * 9.81 * radius)

    def curvature(steer):
        handle, plan = tempfile.mkstemp(suffix=".yaml")
        with os.fdopen(handle, "w") as f:
            f.write(f"version: 1\nkind: maneuver\nname: circle\nspeed: {speed}\nduration: 10\nsteer: [[0.3, 0], [1.5, {steer}]]\n")
        try:
            run = simulate(sim, TRUCK, "--maneuver", plan, "--step", "2", "--rate", "50")
        finally:
            os.remove(plan)
        turning, forwards = (within(run["time_s"], run[c], 8, 10) for c in ("yaw_rate_degps", "speed_kmh"))
        return math.radians(sum(turning)) / (sum(forwards) / 3.6)

    low, high = 0.22, 0.23  # shares of full lock, so close to the answers that a straight line through them will do
    turn_low, turn_high = curvature(low), curvature(high)
    steer = low + (1 / radius - turn_low) * (high - low) / (turn_high - turn_low)
    with open(os.path.join(HERE, TRUCK)) as f:
        return steer * float(re.search(r"rack_travel: ([\d.]+)", f.read())[1])  # mm at full lock


def turning_circle(sim):
    """Diameter of the circle swept by the outer front corner of the body."""
    run = simulate(sim, TRUCK, "--maneuver", os.path.join(HERE, "full_lock.yaml"), "--step", "2", "--rate", "20")
    corner = (1.914 + 0.383, -0.961 - 0.009)  # m from the body's centre of mass: the front fender, which touches first
    xs, ys = [], []
    for t, x, y, heading in zip(run["time_s"], run["x_m"], run["y_m"], run["heading_deg"]):
        if t > 4:
            c, s = math.cos(math.radians(heading)), math.sin(math.radians(heading))
            xs.append(x + c * corner[0] - s * corner[1])
            ys.append(y + s * corner[0] + c * corner[1])
    # The circle through the first, middle and last points.
    (ax, bx, cx), (ay, by, cy) = ([v[0], v[len(v) // 2], v[-1]] for v in (xs, ys))
    d = 2 * (ax * (by - cy) + bx * (cy - ay) + cx * (ay - by))
    a, b, c = ax * ax + ay * ay, bx * bx + by * by, cx * cx + cy * cy
    ux = (a * (by - cy) + b * (cy - ay) + c * (ay - by)) / d
    uy = (a * (cx - bx) + b * (ax - cx) + c * (bx - ax)) / d
    return 2 * math.hypot(ax - ux, ay - uy)


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--sim", default=os.path.join(HERE, "..", "..", "build", "susp_sim"), help="the susp_sim program")
    parser.add_argument("--chart", metavar="PNG", help="draw the comparison")
    parser.add_argument("--check", action="store_true", help="exit with an error if the match has got worse")
    args = parser.parse_args()
    measured = {name: read(os.path.join(HERE, "measured", name + ".csv"))
                for name in ("half_rounds", "half_round_limits", "stop", "launch", "lane_change", "lane_change_lean",
                             "cornering")}

    with ThreadPoolExecutor(os.cpu_count()) as pool:
        def later(name, *more):
            return pool.submit(simulate, args.sim, TRUCK, "--maneuver", os.path.join(HERE, name + ".yaml"), *more)
        waiting = {"launch": later("launch", "--step", "2"), "lane_change": later("lane_change"), "stop": later("stop")}
        circle = pool.submit(turning_circle, args.sim)
        gentle, hard = (pool.submit(linkage, args.sim, g) for g in (0.05, 0.5))
        bumps, limits = measured["half_rounds"], measured["half_round_limits"]
        speeds = pool.map(lambda inches: limiting_speed(args.sim, inches), limits["height_in"])
        jolts = pool.map(lambda case: half_round(args.sim, *case), zip(limits["height_in"], limits["test"]))
        peaks = pool.map(lambda case: half_round(args.sim, *case), zip(bumps["height_in"], bumps["speed_kmh"]))
        speeds, jolts, peaks = list(speeds), list(jolts), list(peaks)
        simulated = {name: run.result() for name, run in waiting.items()}
        circle, gentle, hard = circle.result(), gentle.result(), hard.result()

    problems = []

    def row(what, real, model, unit, allowed):
        """One line of the report. `allowed` is how far apart the two may be."""
        ok = abs(model - real) <= allowed
        if not ok:
            problems.append(what)
        print(f"  {what:<48}{real:>9.2f}{model:>10.2f}  {unit}{'' if ok else '   <-- worse than before'}")

    def heading(text):
        print(f"\n{text:<50}{'measured':>9}{'susp_sim':>10}")

    heading("Obstacles (NATO report): where the seat reaches 2.5 g")
    for inches, real, speed, jolt in zip(limits["height_in"], limits["test"], speeds, jolts):
        row(f"{inches:.0f} inch half-round, jolt at {real:.1f} km/h", 2.5, jolt, "g", 0.6)
        print(f"    speed for 2.5 g{real:>42.1f}" + (f"{speed:>10.1f}" if speed else "  over 60 ") + "  km/h")

    heading("Obstacles (thesis): peak acceleration at the seat")
    errors, chrono = {4: [], 8: []}, {4: [], 8: []}
    for inches, speed, real, other, model in zip(*(bumps[k] for k in ("height_in", "speed_kmh", "measured_g", "chrono_g")), peaks):
        row(f"{inches:.0f} inch half-round at {speed:.0f} km/h", real, model, "g", 0.7 * real)
        errors[inches].append(abs(model / real - 1))
        chrono[inches].append(abs(other / real - 1))
    for inches, most in ((4, 0.20), (8, 0.30)):
        average, theirs = (sum(e[inches]) / len(e[inches]) for e in (errors, chrono))
        print(f"  average error over {inches} inches: {100 * average:.0f}%; Project Chrono, as published: {100 * theirs:.0f}%")
        if average > most:
            problems.append(f"average error over {inches} inches")

    heading("Stopping hard: how the truck rocks afterwards")
    for name, start, end, pick in (("first swing, forwards", 3.9, 4.3, max), ("second swing, backwards", 4.25, 4.55, min),
                                   ("third swing, forwards", 4.5, 4.9, max)):
        real, model = (pick(within(d["time_s"], d["accel_x_g"], start, end)) for d in (measured["stop"], simulated["stop"]))
        row(name, real, model, "g", 0.05)

    heading("Launch and braking: how far the body pitches")
    real, model = measured["launch"], simulated["launch"]
    for run in (real, model):  # count from rest, where neither truck is quite level
        still = within(run["time_s"], run["pitch_deg"], 0, 3)
        run["pitch_deg"] = [p - sum(still) / len(still) for p in run["pitch_deg"]]
    for name, start, end, sign in (("nose up at launch", 4, 10, -1), ("nose down in braking", 40, 46, 1)):
        a, b = (max(sign * p for p in within(d["time_s"], d["pitch_deg"], start, end)) for d in (real, model))
        row(name, a, b, "deg", 0.25)

    heading("NATO lane change: how far the body leans")
    real, model = measured["lane_change_lean"], simulated["lane_change"]
    model["roll_deg"] = [r - model["roll_deg"][0] for r in model["roll_deg"]]
    row("to the right", max(real["roll_deg"]), max(model["roll_deg"]), "deg", 0.5)
    row("to the left", -min(real["roll_deg"]), -min(model["roll_deg"]), "deg", 0.5)
    match = correlation(real["roll_deg"], [at(model["time_s"], model["roll_deg"], t) for t in real["time_s"]])
    print(f"  correlation of the two curves: {match:.2f}")
    if match < 0.94:
        problems.append("shape of the lean")

    heading("Steering")
    test = measured["cornering"]
    # The linkage moves by the sine of the arm's angle, times the arm's length. That length is not published (see
    # README.md), so compare only how much the movement grows.
    slow, fast = (sum(sines) / len(sines) for sines in (
        [math.sin(math.radians(abs(a))) for g, a in zip(test["accel_y_g"], test["arm_deg"]) if low < abs(g) < high]
        for low, high in ((0.02, 0.1), (0.46, 0.54))))
    row("extra steering needed at 0.5 g, 30 m circle", 100 * (fast / slow - 1), 100 * (hard / gentle - 1), "%", 4)
    row("turning circle, used to set the steering stops", 15.53, circle, "m", 0.2)
    print(f"  length of steering arm that fits the slow 30 m circle: {gentle / slow:.0f} mm")

    if args.chart:
        from chart import draw  # beside this file
        draw(args.chart, measured, simulated, peaks, speeds)
        print(f"\nSaved a chart to {args.chart}")
    if args.check and problems:
        sys.exit("\nThe match has got worse: " + "; ".join(problems))


if __name__ == "__main__":
    main()
