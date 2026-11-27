# Experiments selected for GitHub

本目录是从本地 `实验/` 筛选出的公开版本，原始整理目录保留不动。建议提交本目录；原始 `.BIN` 通过独立 Release 附件分发。

This directory contains the curated publication copy. The local Chinese-named working directory is retained separately. Commit this directory; distribute raw DataFlash logs as a separate release asset.

## 发布选择 / Publication selection

| 本地来源 / Local source | 选择 / Decision | 理由 / Reason |
| --- | --- | --- |
| `实验/Navigation/Flight/Analysis/scripts/` | 保留 / Include | 完整四份飞行日志的分析代码 / Analysis for all four flight logs |
| `实验/Navigation/Navigation/Analysis/scripts/` | 保留 / Include | 包含 GPS 与前进推进状态筛选的更新版本 / Updated GPS and forward-propulsion filtering |
| `实验/Navigation/amphibious_uav_energy_experiment_report_en.tex` | 保留并重编 PDF / Include and rebuild PDF | 英文综合补充报告，保留方法和测量局限说明 / English supplementary report with methods and measurement limitations |
| `实验/Navigation/*/Analysis/reports/*_power_report.md` | 保留 / Include | 两份英文技术报告 / English flight and navigation technical reports |
| `实验/Navigation/*/Analysis/data/` | 选择汇总、合并速度功率点及分箱表 / Include summaries, combined speed-power points, and bins | 足以离线复算并避免逐日志重复导出 / Reproduce offline without duplicate per-log exports |
| `实验/plot/` | 保留绘图脚本、必要 CSV 和四张 PNG / Include plotting code, required CSVs, and four PNGs | 支持英文报告与图表重建 / Rebuild the report figures |
| 六份唯一 `.BIN` | 独立 Release ZIP / Separate release ZIP | 总计 283.84 MiB；`00000131.BIN` 为 127.24 MiB，超过普通 Git 的文件上限 / Raw data total 283.84 MiB; one file exceeds GitHub's regular Git limit |
| `实验/Amphibious_aircraft_experiment/` | 不提交 / Exclude | 较旧的三飞行、一航行版本，大量内容重复 / Older three-flight, one-navigation version with duplicate content |
| `实验/Baseline/`, `W1/`, `W2/`, `x_1y_1/` | 暂缓 / Hold | 有路径和结果，但缺少对应生成器、固定参数和方法说明，暂不能完整重现对比 / Results exist without matching generators, fixed configurations, and method definitions |
| `实验/待处理素材/` | 不提交 / Exclude | 重复或未定稿图片 / Duplicate or unfinished artwork |
| `__pycache__`, LaTeX `.aux/.fls/.log/.toc/.xdv` 等 | 不提交 / Exclude | 可生成的运行与编译产物 / Generated runtime and compilation artifacts |

## 公开内容 / Published content

See [energy_characterization/README.md](energy_characterization/README.md) for installation, processed-data reproduction, raw-log replay, and report compilation.

- [English supplementary report](energy_characterization/reports/amphibious_uav_energy_experiment_report_en.pdf)
- [Report source](energy_characterization/reports/amphibious_uav_energy_experiment_report_en.tex)
- [Raw-log checksums and sizes](energy_characterization/raw_logs_manifest.csv)
- [Local source provenance](energy_characterization/source_files.csv)

`source_files.csv` 记录选取时的来源及来源文件哈希；发布副本中的路径、复算方法和 PDF 已按复现需要适配。它不是发布后文件的校验清单。

The provenance table records original source hashes at selection time. Paths, numerical reproduction, and the PDF are adapted in the publication copy; the table is not a checksum list for modified published files.

## 原始数据附件 / Raw-data release asset

已在本地准备 `.release-assets/energy-characterization-raw-logs.zip`，包含四份飞行和两份航行日志，ZIP 内目录可直接解压到 `energy_characterization/`。本次整理没有创建 GitHub Release 或上传数据。发布时将这个 ZIP 作为 Release 附件，并在数据集 README 中补充实际下载链接。

A local ZIP is prepared at `.release-assets/energy-characterization-raw-logs.zip`. It contains all six logs using paths relative to the dataset root. No GitHub release or upload is performed by this preparation. Attach the archive to a release and add its actual download link before announcing raw-data availability.

GitHub blocks ordinary Git files larger than 100 MiB; use a separate release asset or Git LFS for larger data. See [GitHub's file-size documentation](https://docs.github.com/en/repositories/working-with-files/managing-large-files/about-large-files-on-github) and [release asset documentation](https://docs.github.com/en/repositories/releasing-projects-on-github/about-releases).

不要直接 `git add -f 实验/` 或 `git add -f .release-assets/`。当前 `.gitignore` 已排除本地整理区、原始日志和附件目录，公开副本位于 `experiments/`。

The ignore rules exclude the local working collection, raw logs, and release-asset directory. The selected GitHub copy is under `experiments/`.
