# Amphibious UAV energy characterization

This supplementary dataset contains four aerial-flight tests and two surface-navigation tests, the English energy report, processed measurements, and the code needed to reproduce its figures and numerical results.

The processed-data workflow runs without raw `.BIN` logs, LaTeX, or an internet connection after installing the project dependencies. Raw replay is optional and uses a separate archive.

## Installation

From the repository root, use the Python environment configured by the [project guide](../../README.md). Python 3.9 with `requirements.txt` is sufficient. The log parsers and numerical report script use the Python standard library; plotting additionally uses NumPy and Matplotlib.

For a venv installation on Windows, replace `python` in the commands below with `.\.venv\Scripts\python.exe`.

## Reproduce from the included measurements

Run from the repository root:

```bash
python experiments/energy_characterization/report_analysis.py
python experiments/energy_characterization/plot/plot_amphibious_power.py
```

The first command calculates the exact target-centered reference statistics and integrates the transition power series. Expected results, allowing for the printed rounding:

| Quantity | Result |
| --- | --- |
| Navigation reference window | 56 samples, `0.35 <= speed < 0.45 m/s` |
| Flight reference window | 44 samples, `2.875 <= speed < 3.125 m/s` |
| Flight/navigation energy-intensity ratio | `10.009944` |
| Log 00000162 takeoff window energy | `7705.6513 J` |
| Log 00000162 landing window energy | `11634.7491 J` |
| Three-meter-equivalent normalized takeoff | `117.9674` |
| Three-meter-equivalent normalized landing | `178.1187` |

The second command regenerates four PNG and SVG figures in `plot/figures/`. It uses the included transition phases and power series, so it does not require raw logs.

Numerical outputs are saved in `report_data/`; the integrated transition table is saved as `plot/data/table_takeoff_landing_energy.csv`. The reproduction script reads unrounded measurement points rather than the older rounded display tables.

## Interpretation

- Electrical power is calculated from the recorded battery voltage and current.
- GPS speed is ground speed. Wind and water-current effects are not removed.
- The surface-navigation current is unusually low; the report explicitly discusses the measurement-channel limitation. Log 00000131 has no valid GPS-speed curve and is retained as an endurance/channel diagnostic.
- The three-meter values assume energy proportional to a nominal scaling height. They are engineering equivalents, not measurements from independent standardized 3 m transition trials.
- The report's rounded transition weights, 120 and 180, are not automatically applied to the planner. The current planner defaults remain takeoff 10 and landing 5. Do not mix these two configurations when comparing results.

## English reports

- [Energy characterization report (PDF)](reports/amphibious_uav_energy_experiment_report_en.pdf)
- [LaTeX source](reports/amphibious_uav_energy_experiment_report_en.tex)
- [Flight technical report](Flight/Analysis/reports/flight_power_report.md)
- [Navigation technical report](Navigation/Analysis/reports/navigation_power_report.md)

The English PDF is rebuilt from the selected source and regenerated figures. It is a supplementary experimental report, separate from the IEEE journal article.

## Optional: replay the original DataFlash logs

Raw logs are distributed separately. Consult [raw_logs_manifest.csv](raw_logs_manifest.csv) for the six filenames, byte sizes, and SHA-256 checksums. The archive is named `energy-characterization-raw-logs.zip`; its public download link must be added when the author attaches it to a GitHub release.

The expected archive checksum is recorded in [raw_archive.sha256](raw_archive.sha256).

On Windows, extract the downloaded archive from the repository root:

```powershell
Expand-Archive -LiteralPath energy-characterization-raw-logs.zip -DestinationPath experiments/energy_characterization
```

The archive must create `Flight/Logs/*.BIN` and `Navigation/Logs/*.BIN` beneath the dataset root. Then run:

```bash
python experiments/energy_characterization/Flight/Analysis/scripts/analyze_flight_power.py
python experiments/energy_characterization/Navigation/Analysis/scripts/analyze_navigation_power.py
python experiments/energy_characterization/plot/plot_amphibious_power.py --recompute-phases
python experiments/energy_characterization/report_analysis.py
```

`--recompute-phases` forces reconstruction from all four flight logs instead of reusing included phase CSVs. Missing required logs produce an explicit error. Raw replay generates additional detailed CSVs and SVGs; these are reproducible working outputs and are excluded from the recommended GitHub file set.

## Optional: compile the report

Install a LaTeX distribution containing the packages declared in the source, then run from the repository root:

```bash
cd experiments/energy_characterization/reports
pdflatex -interaction=nonstopmode -halt-on-error amphibious_uav_energy_experiment_report_en.tex
pdflatex -interaction=nonstopmode -halt-on-error amphibious_uav_energy_experiment_report_en.tex
```

The source references `../plot/figures/`, so run compilation from this `reports/` directory. Two passes resolve the contents and cross-references. Reading the supplied PDF does not require LaTeX.

## Included files and provenance

```text
Flight/Analysis/       flight parser, combined speed-power points, bins, summary, English report
Navigation/Analysis/   navigation parser and corresponding measurements/report
plot/                  figure generator, transition series, phase definitions, four PNG figures
report_analysis.py     unrounded reference-window statistics and transition-energy integration
report_data/           numerical outputs supporting the English report
reports/               English PDF and LaTeX source
raw_logs_manifest.csv  raw file paths, byte sizes, and SHA-256 checksums
source_files.csv       provenance of the selected local source files
```

`Flight/Logs/` and `Navigation/Logs/` are populated only after extracting the separate raw archive. No duplicate older dataset, Python bytecode, or LaTeX build files is needed.

## Verification

On 2026-11-27, the commands above were tested in a fresh Windows/Python 3.9.21 venv. All six archived logs matched the checksum manifest. Both log parsers ran from scratch, transition phases were forcibly regenerated, and the resulting summary measurements and reference-window statistics matched the included data. The report was compiled from the selected source and regenerated figures, and all seven pages were visually checked.
