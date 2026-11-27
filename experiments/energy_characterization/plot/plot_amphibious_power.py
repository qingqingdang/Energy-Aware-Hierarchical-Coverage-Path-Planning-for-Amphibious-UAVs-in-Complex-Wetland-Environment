# 实验日志分析与结果生成。 / Experimental log analysis and result generation.
"""Plot amphibious UAV power curves from Navigation experiment data.

Figures (under figures/):
  1. flight_power_vs_speed      – stable flight: GPS speed vs power
  2. navigation_power_vs_speed – stable navigation: GPS speed vs power
  3. takeoff_power             – takeoff power (and altitude) vs time
  4. landing_power             – landing power (and altitude) vs time

Stable flight samples exclude takeoff/landing segments detected from CTUN.Alt.
Navigation curve uses forward-propulsion samples already filtered in Analysis.
"""

from __future__ import annotations

import csv
import argparse
import struct
import statistics
from collections import defaultdict
from pathlib import Path
from typing import Any

import matplotlib.pyplot as plt
import numpy as np
from matplotlib import font_manager


# ---------------------------------------------------------------------------
# Paths
# ---------------------------------------------------------------------------

PLOT_DIR = Path(__file__).resolve().parent
NAV_ROOT = PLOT_DIR.parent
FLIGHT_DATA = NAV_ROOT / "Flight" / "Analysis" / "data"
FLIGHT_LOGS = NAV_ROOT / "Flight" / "Logs"
NAV_DATA = NAV_ROOT / "Navigation" / "Analysis" / "data"
FIG_DIR = PLOT_DIR / "figures"
CACHE_DIR = PLOT_DIR / "data"

FLIGHT_WINDOWS = {
    "00000157.BIN": (565.0, 1620.0),
    "00000158.BIN": (5.0, 1090.0),
    "00000161.BIN": (5.0, 1065.0),
    "00000162.BIN": (0.0, 1230.0),
}

FLIGHT_SPEED_BIN_MPS = 0.25
NAV_SPEED_BIN_MPS = 0.10
MIN_BIN_SAMPLES = 20

COLORS = ["#1f77b4", "#ff7f0e", "#2ca02c", "#d62728", "#9467bd"]


# ---------------------------------------------------------------------------
# DataFlash helpers (BAT + CTUN only)
# ---------------------------------------------------------------------------

MAGIC = b"\xa3\x95"
FMT_DEF = {
    "name": "FMT",
    "len": 89,
    "fmt": "BBnNZ",
    "cols": ["Type", "Length", "Name", "Format", "Columns"],
}
FMT_CHARS = {
    "b": ("b", 1),
    "B": ("B", 1),
    "h": ("h", 2),
    "H": ("H", 2),
    "i": ("i", 4),
    "I": ("I", 4),
    "q": ("q", 8),
    "Q": ("Q", 8),
    "f": ("f", 4),
    "d": ("d", 8),
    "n": ("4s", 4),
    "N": ("16s", 16),
    "Z": ("64s", 64),
    "c": ("h", 2),
    "C": ("H", 2),
    "e": ("i", 4),
    "E": ("I", 4),
    "L": ("i", 4),
    "M": ("B", 1),
}
TEXT_FORMATS = {"n", "N", "Z"}


# 选择可用字体并配置论文绘图样式。 / Select an available font and configure publication plotting styles.
def setup_style() -> None:
    candidates = [
        "Noto Serif CJK SC",
        "Noto Sans CJK SC",
        "AR PL UMing CN",
        "Droid Sans Fallback",
        "DejaVu Sans",
    ]
    available = {f.name for f in font_manager.fontManager.ttflist}
    for name in candidates:
        if name in available:
            plt.rcParams["font.family"] = name
            break
    plt.rcParams["axes.unicode_minus"] = False
    plt.rcParams.update(
        {
            "figure.dpi": 140,
            "savefig.dpi": 300,
            "axes.labelsize": 12,
            "axes.titlesize": 13,
            "legend.fontsize": 9,
            "xtick.labelsize": 10,
            "ytick.labelsize": 10,
            "axes.grid": True,
            "grid.alpha": 0.35,
            "grid.linestyle": "--",
        }
    )


# 解码以空字节结束的日志字符串。 / Decode a null-terminated log string.
def parse_c_string(raw: bytes) -> str:
    return raw.split(b"\0", 1)[0].decode("utf-8", "replace")


# 按 DataFlash 格式定义解码并缩放二进制字段。 / Decode and scale binary fields using DataFlash format definitions.
def decode_payload(fmt: str, cols: list[str], payload: bytes) -> dict[str, Any] | None:
    values: list[Any] = []
    offset = 0
    for char in fmt:
        if char not in FMT_CHARS:
            return None
        struct_fmt, size = FMT_CHARS[char]
        part = payload[offset : offset + size]
        offset += size
        if len(part) != size:
            return None
        if char in TEXT_FORMATS:
            value: Any = parse_c_string(part)
        else:
            value = struct.unpack("<" + struct_fmt, part)[0]
        if char in "cCeE":
            value *= 0.01
        elif char == "L":
            value *= 1e-7
        values.append(value)
    return dict(zip(cols, values))


# 从 DataFlash 日志提取电池和高度控制记录。 / Extract battery and altitude-control records from a DataFlash log.
def extract_bat_ctun(path: Path) -> tuple[list[tuple[float, float]], list[tuple[float, float, float]]]:
    data = path.read_bytes()
    defs: dict[int, dict[str, Any]] = {128: FMT_DEF.copy()}
    bat: list[tuple[float, float]] = []
    ctun: list[tuple[float, float, float]] = []
    first_us: int | None = None
    pos = 0

    while pos + 3 <= len(data):
        if data[pos : pos + 2] != MAGIC:
            nxt = data.find(MAGIC, pos + 1)
            if nxt < 0:
                break
            pos = nxt
            continue

        msg_def = defs.get(data[pos + 2])
        if msg_def is None:
            nxt = data.find(MAGIC, pos + 1)
            if nxt < 0:
                break
            pos = nxt
            continue

        total_len = int(msg_def["len"])
        if total_len < 3 or pos + total_len > len(data):
            break

        payload = data[pos + 3 : pos + total_len]
        name = str(msg_def["name"])
        rec = decode_payload(str(msg_def["fmt"]), list(msg_def["cols"]), payload)

        if name == "FMT" and rec:
            cols = [c.strip() for c in str(rec["Columns"]).split(",") if c.strip()]
            defs[int(rec["Type"])] = {
                "name": str(rec["Name"]),
                "len": int(rec["Length"]),
                "fmt": str(rec["Format"]),
                "cols": cols,
            }
        elif name == "BAT" and rec and "Volt" in rec and "Curr" in rec:
            t_us = int(rec["TimeUS"])
            if first_us is None:
                first_us = t_us
            bat.append(((t_us - first_us) * 1e-6, float(rec["Volt"]) * float(rec["Curr"])))
        elif name == "CTUN" and rec and "Alt" in rec:
            t_us = int(rec["TimeUS"])
            if first_us is None:
                first_us = t_us
            bat_crt = float(rec["CRt"]) if "CRt" in rec else float("nan")
            ctun.append(((t_us - first_us) * 1e-6, float(rec["Alt"]), bat_crt))

        pos += total_len

    return bat, ctun


# 在有效飞行窗口内根据高度检测起飞和降落阶段。 / Detect takeoff and landing phases from altitude within the flight window.
def detect_phases(
    ctun: list[tuple[float, float, float]],
    t0: float,
    t1: float,
) -> dict[str, Any]:
    """Detect takeoff / landing inside the effective flight window."""
    samples = [(t, a, crt) for t, a, crt in ctun if t0 <= t <= t1]
    if len(samples) < 50:
        raise ValueError("insufficient CTUN samples in flight window")

    mid = samples[len(samples) // 4 : 3 * len(samples) // 4]
    cruise = statistics.median(a for _, a, _ in mid)

    head = [r for r in samples if r[0] <= t0 + 90.0]
    hmax = max(a for _, a, _ in head)
    if head[0][1] < max(1.0, 0.5 * hmax):
        thr = max(2.0, 0.9 * hmax)
        ts, te = t0, head[-1][0]
        for t, a, _ in head:
            te = t
            if a >= thr:
                break
    else:
        early = [r for r in head if r[0] <= t0 + 30.0]
        i0 = min(range(len(early)), key=lambda i: early[i][1])
        i1 = max(range(i0, len(early)), key=lambda i: early[i][1])
        ts, te = early[i0][0], early[i1][0]
        if te - ts < 2.0:
            ts, te = t0, min(t0 + 15.0, t1)

    thr_land = max(2.0, 0.85 * cruise)
    end_alt = samples[-1][1]
    if end_alt < thr_land:
        ls = None
        for t, a, _ in reversed(samples):
            if a >= thr_land:
                ls = t
                break
        if ls is None:
            tail = [r for r in samples if r[0] >= t1 - 180.0]
            ls = max(tail, key=lambda r: r[1])[0]
    else:
        tail = [r for r in samples if r[0] >= t1 - 90.0]
        ls = max(tail, key=lambda r: r[1])[0]

    le = t1
    if le - ls > 180.0:
        ls = le - 180.0
    if le - ls < 5.0:
        ls = max(t0, le - 30.0)

    return {
        "cruise_alt_m": cruise,
        "takeoff_start_s": ts,
        "takeoff_end_s": te,
        "landing_start_s": ls,
        "landing_end_s": le,
    }


# 返回一秒容差内最近的高度记录。 / Return the nearest altitude record within a one-second tolerance.
def nearest_alt(ctun: list[tuple[float, float, float]], t: float) -> float:
    if not ctun:
        return float("nan")
    best = min(ctun, key=lambda r: abs(r[0] - t))
    return best[1] if abs(best[0] - t) <= 1.0 else float("nan")


# ---------------------------------------------------------------------------
# CSV / binning helpers
# ---------------------------------------------------------------------------

# 读取带可选 UTF-8 BOM 的 CSV 为字典列表。 / Read a CSV with optional UTF-8 BOM into dictionaries.
def read_csv_dicts(path: Path) -> list[dict[str, str]]:
    with path.open("r", encoding="utf-8-sig", newline="") as fh:
        return list(csv.DictReader(fh))


# 将指定字段的记录写入 CSV 表格。 / Write records with the specified fields to a CSV table.
def write_csv(path: Path, rows: list[dict[str, Any]], fieldnames: list[str]) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    with path.open("w", encoding="utf-8", newline="") as fh:
        writer = csv.DictWriter(fh, fieldnames=fieldnames)
        writer.writeheader()
        for row in rows:
            writer.writerow(row)


# 将速度功率样本分箱并返回均值及样本数。 / Bin speed-power samples and return means and sample counts.
def bin_speed_power(
    speeds: np.ndarray,
    powers: np.ndarray,
    bin_width: float,
    min_samples: int = MIN_BIN_SAMPLES,
) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
    if len(speeds) == 0:
        return np.array([]), np.array([]), np.array([])
    lo = np.floor(speeds.min() / bin_width) * bin_width
    hi = np.ceil(speeds.max() / bin_width) * bin_width
    edges = np.arange(lo, hi + bin_width * 0.5, bin_width)
    centers: list[float] = []
    means: list[float] = []
    counts: list[int] = []
    for i in range(len(edges) - 1):
        mask = (speeds >= edges[i]) & (speeds < edges[i + 1])
        n = int(mask.sum())
        if n < min_samples:
            continue
        centers.append(0.5 * (edges[i] + edges[i + 1]))
        means.append(float(powers[mask].mean()))
        counts.append(n)
    return np.asarray(centers), np.asarray(means), np.asarray(counts)


# ---------------------------------------------------------------------------
# Phase extraction / caching
# ---------------------------------------------------------------------------

# 提取各日志起降阶段并保存阶段定义与时序数据。 / Extract flight phases and save phase definitions and time series.
def build_flight_phases(force: bool = False) -> list[dict[str, Any]]:
    cache_path = CACHE_DIR / "flight_takeoff_landing_phases.csv"
    series_path = CACHE_DIR / "flight_takeoff_landing_series.csv"
    if not force and cache_path.exists() and series_path.exists():
        return read_csv_dicts(cache_path)

    # 从原始日志重算时检查全部输入，避免静默跳过缺失日志。 / Require every raw log when rebuilding phases to avoid silently skipping missing inputs.
    missing = [name for name in FLIGHT_WINDOWS if not (FLIGHT_LOGS / name).exists()]
    if missing:
        raise FileNotFoundError("Extract the separate raw-log archive into the dataset root first; missing: " + ", ".join(missing))

    phase_rows: list[dict[str, Any]] = []
    series_rows: list[dict[str, Any]] = []

    for log_name, (t0, t1) in FLIGHT_WINDOWS.items():
        path = FLIGHT_LOGS / log_name
        if not path.exists():
            continue
        print(f"  parsing {log_name} ...")
        bat, ctun = extract_bat_ctun(path)
        phases = detect_phases(ctun, t0, t1)
        phase_rows.append({"log": log_name, "flight_start_s": t0, "flight_end_s": t1, **phases})

        for phase_name, start_key, end_key in (
            ("takeoff", "takeoff_start_s", "takeoff_end_s"),
            ("landing", "landing_start_s", "landing_end_s"),
        ):
            start = float(phases[start_key])
            end = float(phases[end_key])
            for t, power in bat:
                if start <= t <= end:
                    series_rows.append(
                        {
                            "log": log_name,
                            "phase": phase_name,
                            "time_s": t,
                            "phase_time_s": t - start,
                            "power_W": power,
                            "alt_m": nearest_alt(ctun, t),
                        }
                    )

    write_csv(
        cache_path,
        phase_rows,
        [
            "log",
            "flight_start_s",
            "flight_end_s",
            "cruise_alt_m",
            "takeoff_start_s",
            "takeoff_end_s",
            "landing_start_s",
            "landing_end_s",
        ],
    )
    write_csv(
        series_path,
        series_rows,
        ["log", "phase", "time_s", "phase_time_s", "power_W", "alt_m"],
    )
    return phase_rows


# 将起降阶段表转换为按日志名索引的数值字典。 / Convert the flight phase table into numeric dictionaries keyed by log name.
def load_phase_map(phase_rows: list[dict[str, str]]) -> dict[str, dict[str, float]]:
    out: dict[str, dict[str, float]] = {}
    for row in phase_rows:
        out[row["log"]] = {k: float(row[k]) for k in row if k != "log"}
    return out


# ---------------------------------------------------------------------------
# Plot 1: stable flight speed–power
# ---------------------------------------------------------------------------

# 筛选稳定飞行数据并绘制速度功率曲线。 / Filter stable-flight data and plot speed-power curves.
def plot_flight_speed_power(phase_map: dict[str, dict[str, float]]) -> Path:
    points = read_csv_dicts(FLIGHT_DATA / "flight_power_speed_points.csv")
    by_log: dict[str, list[tuple[float, float]]] = defaultdict(list)

    for row in points:
        log = row["log"]
        if log not in phase_map:
            continue
        # points use flight-relative time
        flight_t = float(row["flight_time_s"])
        abs_t = phase_map[log]["flight_start_s"] + flight_t
        if abs_t < phase_map[log]["takeoff_end_s"]:
            continue
        if abs_t > phase_map[log]["landing_start_s"]:
            continue
        speed = float(row["speed_mps"])
        power = float(row["power_W"])
        if speed < 0.05:
            continue
        by_log[log].append((speed, power))

    fig, ax = plt.subplots(figsize=(7.2, 4.8))
    all_binned: list[dict[str, Any]] = []

    for idx, log in enumerate(sorted(by_log)):
        arr = np.asarray(by_log[log], dtype=float)
        speeds, powers = arr[:, 0], arr[:, 1]
        # light scatter of a subsample for context
        if len(speeds) > 2500:
            sel = np.random.default_rng(0).choice(len(speeds), 2500, replace=False)
            ax.scatter(
                speeds[sel],
                powers[sel],
                s=4,
                alpha=0.08,
                color=COLORS[idx % len(COLORS)],
                linewidths=0,
            )
        else:
            ax.scatter(speeds, powers, s=4, alpha=0.08, color=COLORS[idx % len(COLORS)], linewidths=0)

        cx, cy, cn = bin_speed_power(speeds, powers, FLIGHT_SPEED_BIN_MPS)
        ax.plot(
            cx,
            cy,
            "-o",
            color=COLORS[idx % len(COLORS)],
            markersize=4,
            linewidth=2.0,
            label=f"{Path(log).stem} (n={len(speeds)})",
        )
        for x, y, n in zip(cx, cy, cn):
            all_binned.append(
                {
                    "log": log,
                    "speed_bin_center_mps": f"{x:.6f}",
                    "mean_power_W": f"{y:.6f}",
                    "samples": int(n),
                }
            )

    # pooled curve
    if by_log:
        all_sp = np.concatenate([np.asarray(v)[:, 0] for v in by_log.values()])
        all_pw = np.concatenate([np.asarray(v)[:, 1] for v in by_log.values()])
        cx, cy, cn = bin_speed_power(all_sp, all_pw, FLIGHT_SPEED_BIN_MPS, min_samples=50)
        if len(cx):
            ax.plot(cx, cy, "-s", color="black", markersize=4.5, linewidth=2.4, label="All logs (binned)")
            for x, y, n in zip(cx, cy, cn):
                all_binned.append(
                    {
                        "log": "ALL",
                        "speed_bin_center_mps": f"{x:.6f}",
                        "mean_power_W": f"{y:.6f}",
                        "samples": int(n),
                    }
                )

    write_csv(
        CACHE_DIR / "flight_stable_power_speed_binned.csv",
        all_binned,
        ["log", "speed_bin_center_mps", "mean_power_W", "samples"],
    )

    ax.set_xlabel("GPS ground speed (m/s)")
    ax.set_ylabel("Power (W)")
    ax.set_title("Flight mode — speed vs power (stable cruise)")
    ax.legend(frameon=True, loc="best")
    fig.tight_layout()
    out = FIG_DIR / "flight_power_vs_speed.png"
    fig.savefig(out)
    fig.savefig(FIG_DIR / "flight_power_vs_speed.svg")
    plt.close(fig)
    return out


# ---------------------------------------------------------------------------
# Plot 2: stable navigation speed–power
# ---------------------------------------------------------------------------

# 绘制水面航行速度功率曲线并导出相关表格。 / Plot navigation speed-power curves and export related tables.
def plot_navigation_speed_power() -> Path:
    points = read_csv_dicts(NAV_DATA / "navigation_power_speed_points.csv")
    by_log: dict[str, list[tuple[float, float]]] = defaultdict(list)
    for row in points:
        speed = float(row["speed_mps"])
        power = float(row["power_W"])
        if speed < 0.05:
            continue
        by_log[row["log"]].append((speed, power))

    fig, ax = plt.subplots(figsize=(7.2, 4.8))
    all_binned: list[dict[str, Any]] = []

    for idx, log in enumerate(sorted(by_log)):
        arr = np.asarray(by_log[log], dtype=float)
        speeds, powers = arr[:, 0], arr[:, 1]
        ax.scatter(speeds, powers, s=8, alpha=0.15, color=COLORS[idx % len(COLORS)], linewidths=0)
        cx, cy, cn = bin_speed_power(speeds, powers, NAV_SPEED_BIN_MPS, min_samples=10)
        ax.plot(
            cx,
            cy,
            "-o",
            color=COLORS[idx % len(COLORS)],
            markersize=5,
            linewidth=2.0,
            label=f"{Path(log).stem} (n={len(speeds)})",
        )
        for x, y, n in zip(cx, cy, cn):
            all_binned.append(
                {
                    "log": log,
                    "speed_bin_center_mps": f"{x:.6f}",
                    "mean_power_W": f"{y:.6f}",
                    "samples": int(n),
                }
            )

    write_csv(
        CACHE_DIR / "navigation_stable_power_speed_binned.csv",
        all_binned,
        ["log", "speed_bin_center_mps", "mean_power_W", "samples"],
    )

    ax.set_xlabel("GPS ground speed (m/s)")
    ax.set_ylabel("Power (W)")
    ax.set_title("Navigation mode — speed vs power (stable forward motion)")
    ax.legend(frameon=True, loc="best")
    fig.tight_layout()
    out = FIG_DIR / "navigation_power_vs_speed.png"
    fig.savefig(out)
    fig.savefig(FIG_DIR / "navigation_power_vs_speed.svg")
    plt.close(fig)
    return out


# ---------------------------------------------------------------------------
# Plots 3–4: takeoff / landing power
# ---------------------------------------------------------------------------

# 绘制指定起飞或降落阶段的功率时序。 / Plot power time series for the selected takeoff or landing phase.
def plot_phase_power(phase: str, title: str, outfile_stem: str) -> Path:
    rows = read_csv_dicts(CACHE_DIR / "flight_takeoff_landing_series.csv")
    phase_rows = [r for r in rows if r["phase"] == phase]
    logs = sorted({r["log"] for r in phase_rows})

    fig, axes = plt.subplots(2, 1, figsize=(7.6, 6.2), sharex=True, gridspec_kw={"height_ratios": [2, 1]})
    ax_p, ax_a = axes

    for idx, log in enumerate(logs):
        rs = [r for r in phase_rows if r["log"] == log]
        rs.sort(key=lambda r: float(r["phase_time_s"]))
        t = np.asarray([float(r["phase_time_s"]) for r in rs])
        p = np.asarray([float(r["power_W"]) for r in rs])
        a = np.asarray([float(r["alt_m"]) for r in rs])
        color = COLORS[idx % len(COLORS)]
        label = Path(log).stem
        ax_p.plot(t, p, color=color, linewidth=1.4, label=label)
        ax_a.plot(t, a, color=color, linewidth=1.4, label=label)

    ax_p.set_ylabel("Power (W)")
    ax_p.set_title(title)
    ax_p.legend(ncol=2, frameon=True, loc="best")
    ax_a.set_ylabel("Altitude (m)")
    ax_a.set_xlabel("Time since phase start (s)")
    fig.tight_layout()
    out = FIG_DIR / f"{outfile_stem}.png"
    fig.savefig(out)
    fig.savefig(FIG_DIR / f"{outfile_stem}.svg")
    plt.close(fig)
    return out


# ---------------------------------------------------------------------------
# Main
# ---------------------------------------------------------------------------

# 执行本脚本的数据读取、分析和结果输出流程。 / Run this script's data loading, analysis, and output workflow.
def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--recompute-phases", action="store_true",
                        help="Rebuild transition phases from raw BIN logs instead of using included CSV data")
    args = parser.parse_args()
    setup_style()
    FIG_DIR.mkdir(parents=True, exist_ok=True)
    CACHE_DIR.mkdir(parents=True, exist_ok=True)

    print("Preparing takeoff/landing phases (included CSVs unless --recompute-phases) ...")
    phase_rows = build_flight_phases(force=args.recompute_phases)
    phase_map = load_phase_map(phase_rows)

    print("Plotting flight speed–power ...")
    p1 = plot_flight_speed_power(phase_map)
    print("Plotting navigation speed–power ...")
    p2 = plot_navigation_speed_power()
    print("Plotting takeoff power ...")
    p3 = plot_phase_power("takeoff", "Flight mode — takeoff power consumption", "takeoff_power")
    print("Plotting landing power ...")
    p4 = plot_phase_power("landing", "Flight mode — landing power consumption", "landing_power")

    print("\nDone. Figures:")
    for path in (p1, p2, p3, p4):
        print(f"  {path}")


if __name__ == "__main__":
    main()
