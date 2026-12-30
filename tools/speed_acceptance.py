"""Evaluate steady-speed logs offline. Project targets, not an ODrive conformance test."""
import csv
import math
import statistics
import sys
from itertools import groupby
from pathlib import Path


def rms_limit(rpm):
    speed = abs(rpm)
    if speed == 5:
        return 0.8
    if speed == 10:
        return 1.0
    if 20 <= speed <= 50:
        return speed * 0.05
    if 100 <= speed <= 200:
        return speed * 0.03
    return None


def evaluate(rows):
    for trial, group in groupby(rows, key=lambda r: r["id"]):
        run = list(group)
        if run[0]["mode"] != "v":
            continue
        rpm = float(run[0]["target"])
        if not rpm:
            continue
        start = int(run[0]["tick_ms"]) + 1000 + 11 * abs(rpm)
        steady = [r for r in run if int(r["tick_ms"]) >= start]
        times = [(int(r["tick_ms"]) - start) / 1000 for r in steady]
        if (len(times) < 20 or times[-1] - times[0] < 2.8
                or any(not 0 < b-a <= .1 for a, b in zip(times, times[1:]))
                or any(float(r["target"]) != rpm or int(r["fault"]) for r in run)):
            raise ValueError(f"Trial {trial} incomplete, discontinuous or faulted")
        limit = rms_limit(rpm)
        for axis in (1, 2):
            positions = [float(r[f"pos{axis}_deg"]) for r in steady]
            slope = statistics.linear_regression(times, positions).slope
            bias = abs(slope / 6 / rpm - 1) * 100
            rms = math.sqrt(statistics.mean((float(r[f"rpm{axis}"]) - rpm)**2 for r in steady))
            iq = statistics.pstdev(float(r[f"iq{axis}_ma"]) for r in steady)
            result = "REVIEW" if limit is None else ("PASS" if rms <= limit and bias <= 1 else "FAIL")
            yield trial, rpm, axis, round(bias, 3), round(rms, 3), limit, round(iq, 2), result


if __name__ == "__main__":
    folder = Path(sys.argv[1])
    with (folder / "live.csv").open(encoding="utf-8-sig", newline="") as stream:
        results = list(evaluate(csv.DictReader(stream)))
    if not results:
        raise SystemExit("No speed trials")
    with (folder / "acceptance.csv").open("w", newline="") as stream:
        writer = csv.writer(stream)
        writer.writerow("trial rpm axis bias_percent rms_rpm limit_rpm iq_sd_ma result".split())
        writer.writerows(results)
    for status in ("PASS", "FAIL", "REVIEW"):
        print(status, sum(row[-1] == status for row in results))

