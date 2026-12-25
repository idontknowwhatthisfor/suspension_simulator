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
    return {key: [float(row[key]) for row in rows] for key in rows[0]}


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


def slope(times, values):
    n = len(times) - 1
    return [(values[min(i + 1, n)] - values[max(i - 1, 0)]) / (times[min(i + 1, n)] - times[max(i - 1, 0)])
            for i in range(n + 1)]


def correlation(a, b):
    ma, mb = sum(a) / len(a), sum(b) / len(b)
    return sum((x - ma) * (y - mb) for x, y in zip(a, b)) / math.sqrt(
        sum((x - ma) ** 2 for x in a) * sum((y - mb) ** 2 for y in b))


def within(times, values, start, end):
    return [v for t, v in zip(times, values) if start <= t <= end]


def half_round(sim, height, speed):
    """Largest upward acceleration at the driver's seat."""
    speed /= 3.6
    seconds = (2 + 3.3 + 3) / speed  # both axles over it, and the landing
    run = simulate(sim, TRUCK_40PSI, os.path.join(HERE, f"half_round_{height:.0f}mm.yaml"),
                   "--speed", f"{speed:.4f}", "--time", f"{seconds:.2f}", "--rate", "500")
    return max(run["driver_seat_accel_z_g"])


def turning_circle(sim):
    """Diameter of the circle swept by the outer front corner of the body."""
    run = simulate(sim, TRUCK, "--maneuver", os.path.join(HERE, "full_lock.yaml"), "--step", "2", "--rate", "20")
    corner = (1.914 + 0.850, -1.150)  # m from the body's centre of mass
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
                for name in ("half_rounds", "stop", "launch", "lane_change")}

    with ThreadPoolExecutor(os.cpu_count()) as pool:
        def later(name, *more):
            return pool.submit(simulate, args.sim, TRUCK, "--maneuver", os.path.join(HERE, name + ".yaml"), *more)
        waiting = {"launch": later("launch", "--step", "2"), "lane_change": later("lane_change"), "stop": later("stop")}
        circle = pool.submit(turning_circle, args.sim)
        bumps = measured["half_rounds"]
        peaks = list(pool.map(lambda case: half_round(args.sim, *case), zip(bumps["height_mm"], bumps["speed_kmh"])))
        simulated = {name: run.result() for name, run in waiting.items()}
        circle = circle.result()

    problems = []

    def row(what, real, model, unit, allowed):
        """One line of the report. `allowed` is how far apart the two may be."""
        ok = abs(model - real) <= allowed
        if not ok:
            problems.append(what)
        print(f"  {what:<48}{real:>9.2f}{model:>10.2f}  {unit}{'' if ok else '   <-- worse than before'}")

    def heading(text):
        print(f"\n{text:<50}{'measured':>9}{'susp_sim':>10}")

    heading("Obstacles: peak acceleration at the driver's seat")
    errors, chrono = [], []
    for height, speed, real, other, model in zip(*(bumps[k] for k in ("height_mm", "speed_kmh", "measured_g", "chrono_g")), peaks):
        row(f"{height:.0f} mm half-round at {speed:.0f} km/h", real, model, "g", 0.7 * real)
        errors.append(abs(model / real - 1))
        chrono.append(abs(other / real - 1))
    average = sum(errors) / len(errors)
    print(f"  average error {100 * average:.0f}%; the published Project Chrono model of this truck: {100 * sum(chrono) / len(chrono):.0f}%")
    if average > 0.23:
        problems.append("average error on obstacles")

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

    heading("NATO lane change: how the body rolls")
    real, model = measured["lane_change"], simulated["lane_change"]
    model["roll_rate_degps"] = slope(model["time_s"], model["roll_deg"])
    row("fastest roll to the right", max(real["roll_rate_degps"]), max(model["roll_rate_degps"]), "deg/s", 0.8)
    row("fastest roll to the left", -min(real["roll_rate_degps"]), -min(model["roll_rate_degps"]), "deg/s", 0.8)
    match = correlation(real["roll_rate_degps"], [at(model["time_s"], model["roll_rate_degps"], t) for t in real["time_s"]])
    print(f"  correlation of the two roll rates: {match:.2f}")
    if match < 0.95:
        problems.append("shape of the roll rate")

    heading("Steering at full lock")
    row("turning circle between walls", 15.53, circle, "m", 0.4)

    if args.chart:
        from chart import draw  # beside this file
        draw(args.chart, measured, simulated, peaks)
        print(f"\nSaved a chart to {args.chart}")
    if args.check and problems:
        sys.exit("\nThe match has got worse: " + "; ".join(problems))


if __name__ == "__main__":
    main()
