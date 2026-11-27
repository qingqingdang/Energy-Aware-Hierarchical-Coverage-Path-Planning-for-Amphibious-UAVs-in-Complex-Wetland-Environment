"""Reproduce report values from unrounded measurement points and transition series."""

from __future__ import annotations

import csv
import math
from pathlib import Path
import statistics


ROOT = Path(__file__).resolve().parent
PLOT_DATA = ROOT / "plot/data"
OUTPUT = ROOT / "report_data"
EXAMPLE_LOG = "00000162.BIN"


# 读取保留原始精度的 CSV 记录。 / Read CSV records retaining their stored precision.
def read_csv(path: Path) -> list[dict[str, str]]:
    with path.open(encoding="utf-8-sig", newline="") as stream:
        return list(csv.DictReader(stream))


# 保存可追溯的数值表，字段顺序由首行确定。 / Save traceable numeric tables using the first row's field order.
def write_csv(path: Path, rows: list[dict]) -> None:
    if not rows:
        raise ValueError(f"No rows to write: {path}")
    path.parent.mkdir(parents=True, exist_ok=True)
    with path.open("w", encoding="utf-8", newline="") as stream:
        writer = csv.DictWriter(stream, fieldnames=list(rows[0]))
        writer.writeheader()
        writer.writerows(rows)


# 按明确的左闭右开速度窗口统计测量点，而不使用舍入后的绘图表。 / Summarize explicit half-open speed windows from measurements rather than rounded plot tables.
def reference_window(path: Path, log: str, mode: str, speed: float, half_width: float) -> dict:
    low, high = round(speed - half_width, 12), round(speed + half_width, 12)
    rows = [row for row in read_csv(path)
            if row["log"] == log and low <= float(row["speed_mps"]) < high
            and math.isfinite(float(row["power_W"]))]
    if len(rows) < 2:
        raise ValueError(f"Too few reference samples for {log} in [{low}, {high})")
    power = [float(row["power_W"]) for row in rows]
    return {
        "mode": mode, "log": log, "window_lower_mps": low, "window_upper_mps": high,
        "nominal_speed_mps": speed, "samples": len(rows),
        "mean_observed_speed_mps": statistics.fmean(float(row["speed_mps"]) for row in rows),
        "mean_power_W": statistics.fmean(power), "power_sample_sd_W": statistics.stdev(power),
        "energy_per_m_J": statistics.fmean(power) / speed,
    }


# 对每个起降窗口的功率时序进行梯形积分。 / Integrate each transition-window power series with the trapezoidal rule.
def transition_energies() -> list[dict]:
    grouped: dict[tuple[str, str], list[dict]] = {}
    for row in read_csv(PLOT_DATA / "flight_takeoff_landing_series.csv"):
        grouped.setdefault((row["log"], row["phase"]), []).append(row)
    results = []
    for (log, phase), rows in sorted(grouped.items()):
        rows.sort(key=lambda row: float(row["time_s"]))
        times = [float(row["time_s"]) for row in rows]
        powers = [float(row["power_W"]) for row in rows]
        if len(times) < 2 or times[-1] <= times[0]:
            raise ValueError(f"Invalid transition series: {log} {phase}")
        energy = math.fsum((p1 + p2) * 0.5 * (t2 - t1)
                           for t1, t2, p1, p2 in zip(times, times[1:], powers, powers[1:]))
        results.append({"phase": phase, "log": log, "duration_s": times[-1] - times[0],
                        "mean_power_W": statistics.fmean(powers), "energy_J": energy,
                        "energy_kJ": energy / 1000, "samples": len(rows)})
    return results


# 复算参考能耗比和假定按高度线性缩放的三米等效起降成本。 / Reproduce the reference ratio and three-meter transition costs under the stated linear-height assumption.
def main() -> None:
    water = reference_window(ROOT / "Navigation/Analysis/data/navigation_power_speed_points.csv",
                             "00000133.BIN", "surface_navigation", 0.4, 0.05)
    flight = reference_window(ROOT / "Flight/Analysis/data/flight_power_speed_points.csv",
                              "00000157.BIN", "aerial_flight", 3.0, 0.125)
    ratio = flight["energy_per_m_J"] / water["energy_per_m_J"]
    windows = [water, flight]
    write_csv(OUTPUT / "reference_window_statistics.csv", windows)
    write_csv(OUTPUT / "reference_energy_ratio.csv",
              [dict(row, flight_to_navigation_ratio=ratio) for row in windows])

    energies = transition_energies()
    write_csv(PLOT_DATA / "table_takeoff_landing_energy.csv", energies)
    phases = {row["log"]: row for row in read_csv(PLOT_DATA / "flight_takeoff_landing_phases.csv")}
    height = float(phases[EXAMPLE_LOG]["cruise_alt_m"])
    if height <= 0:
        raise ValueError("The nominal scaling height must be positive")
    scaled = []
    for row in energies:
        if row["log"] != EXAMPLE_LOG:
            continue
        energy_3m = row["energy_J"] * 3.0 / height
        scaled.append({"log": EXAMPLE_LOG, "phase": row["phase"], "nominal_height_m": height,
                       "window_duration_s": row["duration_s"], "window_energy_J": row["energy_J"],
                       "target_height_m": 3.0, "equivalent_energy_J": energy_3m,
                       "normalized_energy": energy_3m / water["energy_per_m_J"]})
    if len(scaled) != 2:
        raise ValueError("Both takeoff and landing windows are required")
    write_csv(OUTPUT / "transition_3m_example.csv", scaled)
    print(f"Reference flight/navigation energy ratio: {ratio:.6f}")
    print(f"Reference sample counts: navigation={water['samples']}, flight={flight['samples']}")
    for row in scaled:
        print(f"{row['phase']}: window={row['window_energy_J']:.4f} J, "
              f"3m-equivalent={row['equivalent_energy_J']:.4f} J, "
              f"normalized={row['normalized_energy']:.4f}")
    print("Three-meter values assume energy proportional to nominal height; they are not direct 3 m measurements.")


if __name__ == "__main__":
    main()
