# Energy-Aware Hierarchical Coverage Path Planning for Amphibious UAVs in Complex Wetland Environment

复杂湿地环境下两栖无人机的能量感知分层覆盖路径规划代码。项目从湿地几何地图生成栅格和水域核心点，用 A* 与 LKH 规划全局骨架，再求解各水域块的固定入口/出口覆盖路径，最后合并整体路径并进行可视化与评估。

Research code for energy-aware hierarchical coverage planning of amphibious UAVs: map extraction, grid and core point generation, A*/LKH skeleton routing, block coverage, path combination, and evaluation.

## 论文信息 / Publication

| 字段 / Field | 内容 / Value |
| --- | --- |
| Title | Energy-Aware Hierarchical Coverage Path Planning for Amphibious UAVs in Complex Wetland Environment |
| Journal | IEEE Transactions on Aerospace and Electronic Systems (TAES) |
| Publication status | Early Access，已接受，待编入后续期次或年度卷；依据作者提供的 IEEE 通知 / Accepted, awaiting issue or annual-volume assignment, per the author's IEEE notice |
| Year | 2026 |
| DOI | [10.1109/TAES.2026.3756640](https://doi.org/10.1109/TAES.2026.3756640) |
| IEEE Xplore | [Article 11810588](https://ieeexplore.ieee.org/document/11810588) |
| ISSN | Print: 0018-9251; Online: 1557-9603 |

引用时请使用上面的 DOI。以下 BibTeX 只列出已提供的字段；完整作者顺序和后续卷、期、页码请以 IEEE Xplore 为准。

Use the DOI when citing this work. This minimal BibTeX contains the supplied fields only; obtain the full author list and final bibliographic details from IEEE Xplore.

```bibtex
@article{energyaware2026amphibious,
  title   = {Energy-Aware Hierarchical Coverage Path Planning for Amphibious {UAVs} in Complex Wetland Environment},
  journal = {IEEE Transactions on Aerospace and Electronic Systems},
  year    = {2026},
  doi     = {10.1109/TAES.2026.3756640},
  url     = {https://ieeexplore.ieee.org/document/11810588},
  note    = {Early Access}
}
```

## 1. 运行条件 / Prerequisites

- **主要运行平台：Windows 64 位**。仓库提供 Windows 版 LKH 求解器；重新求解骨架或块内路径时需要它。
- **Python 3.9**。依赖版本与项目现有 Python 3.9.21 环境一致：NumPy 2.0.2、Matplotlib 3.9.2、Shapely 2.0.6。
- 安装 **Miniconda/Anaconda**，或使用 Python 自带的 `venv`；获取代码可使用 Git，也可下载 ZIP 后解压。
- 安装依赖需要网络。示例地图已内置在 `OSM_ENVIRONMENTS.py`，运行 `main.py` 不需要在线下载 OSM 地图。

The main target is 64-bit Windows with Python 3.9. The bundled LKH executables are Windows binaries. The example map is included, so planning does not require an OSM download after dependency installation.

## 2. 获取代码与安装 / Get the code and install

所有命令都在项目根目录执行，即 `main.py`、`README.md` 和 `environment.yml` 所在的目录。

Run commands from the project root containing `main.py`, `README.md`, and `environment.yml`.

```bash
git clone https://github.com/qingqingdang/Energy-Aware-Hierarchical-Coverage-Path-Planning-for-Amphibious-UAVs-in-Complex-Wetland-Environment.git
cd Energy-Aware-Hierarchical-Coverage-Path-Planning-for-Amphibious-UAVs-in-Complex-Wetland-Environment
```

### 方式 A：Conda / Option A: Conda

建议在 Anaconda Prompt 或已初始化 Conda 的终端运行：

```bash
conda env create -f environment.yml
conda activate Global_Path_Planning
```

`environment.yml` 只包含主流程依赖，没有作者电脑的绝对路径和平台构建号。环境已存在时，可使用 `conda env update -f environment.yml` 更新。

The environment file contains only main-pipeline dependencies, without author-specific paths or platform build IDs. Update an existing environment with `conda env update -f environment.yml`.

### 方式 B：venv + pip / Option B: venv + pip

Windows PowerShell，先让已安装的 Python 3.9 可通过 `python` 运行（使用 Conda 时先激活对应环境），再执行：

```powershell
python --version
python -m venv .venv
.\.venv\Scripts\python.exe -m pip install -r requirements.txt
.\.venv\Scripts\python.exe -c "import numpy, matplotlib, shapely; print('Dependencies OK')"
```

第一条应输出 `Python 3.9.x`。若使用 Windows Python Launcher 且已注册 Python 3.9，也可以用 `py -3.9 -m venv .venv` 创建环境；Conda 的 Python 不一定会注册到 Launcher。

使用该方式时，下文的 `python` 替换为 `.\.venv\Scripts\python.exe`，无需激活脚本。Linux/macOS 可用 `python3.9 -m venv .venv`，再用 `.venv/bin/python` 安装依赖及复用结果；本仓库的 `.exe` 无法在这些系统原生求解。

Verify that `python --version` reports 3.9.x first. `py -3.9` is an alternative when Python 3.9 is registered with the Windows launcher; Conda interpreters may not be registered. For venv, replace `python` below with `.\.venv\Scripts\python.exe`; activation is optional. On Linux/macOS use `python3.9 -m venv .venv` and `.venv/bin/python` for cached-result use. Native solving there requires a platform-specific LKH build and adjustment of the executable lookup in `lkh_solver.py`.

检查 Conda 环境的解释器和依赖 / Check the Conda interpreter and dependencies:

```bash
python -c "import sys, numpy, matplotlib, shapely; print(sys.executable); print(numpy.__version__, matplotlib.__version__, shapely.__version__)"
```

预期版本为 `2.0.2 3.9.2 2.0.6`。主流程不需要 `mlrose`、`scikit-learn` 或在线地图依赖。

Expected versions: `2.0.2 3.9.2 2.0.6`. The main pipeline does not require mlrose, scikit-learn, or the optional online-map packages.

## 3. 首次运行：复用示例结果 / First run: reuse example results

仓库包含示例地图的骨架和 54 个水域块结果。首次建议使用复用模式：在 `main.py` 的配置区设置以下值，再运行主程序。

The repository includes skeleton data and results for 54 visited water blocks. For a first run, set these values in the configuration block of `main.py`:

```python
CALCULATE_ALL_PAIRS = False
SOLVE_TSP_WITH_LKH = False
VISUALIZE_TSP_TOUR = True
RECOMPUTE_COVERAGE_PATHS = False

SHOW_GRID_SKELETON_MAP = False
SHOW_COVERAGE_SKELETON_MAP = True
SHOW_COVERAGE_PATH_MAP = True
```

```bash
python main.py
```

该模式会重新提取内置地图、生成栅格和核心点，读取已有骨架及块内路径，合并保存 `data/combined_path.txt`，并在项目根目录保存两张地图。它不调用 LKH。图窗出现后，关闭图窗才能继续后续统计和运行总结。

This mode rebuilds map/grid/core data, loads cached routing results, saves `data/combined_path.txt`, and creates two figures in the project root without invoking LKH. Close the plot windows to let the remaining statistics and summary finish.

需要保留的缓存文件 / Required cached files:

```text
data/core_points_tsp_path.txt
data/core_points_path.txt
data/coverage_paths/block_XX_coverage_path.txt
```

成功运行后应看到“运行完成”、核心点分类统计、加载的 54 块路径和整体路径输出信息。请同时检查终端是否有路径缺失或块被跳过的提示。

A successful example run reports completion, core point categories, 54 loaded block paths, and the combined-path output. Also review messages about missing paths or skipped blocks.

## 4. 重新计算 / Recompute paths

下面均为修改 `main.py` 配置后执行 `python main.py`，当前没有命令行配置选项。重新计算会覆盖相应的 `data/` 结果；请先备份需要保留的实验数据。

For each mode, edit `main.py` and run `python main.py`; configuration is currently source-based. Recomputation overwrites the corresponding files in `data/`, so retain copies of experimental results you need.

| 运行方式 / Mode | `CALCULATE_ALL_PAIRS` | `SOLVE_TSP_WITH_LKH` | `VISUALIZE_TSP_TOUR` | `RECOMPUTE_COVERAGE_PATHS` |
| --- | --- | --- | --- | --- |
| 复用所有结果 / Reuse all results | `False` | `False` | `True` | `False` |
| 复用骨架，仅重算块内覆盖 / Reuse skeleton, recompute coverage | `False` | `False` | `True` | `True` |
| 全部重算 / Recompute all stages | `True` | `True` | `True` | `True` |
| **源码当前默认值 / Current source defaults** | `False` | `True` | `True` | `True` |

**默认运行会重新求解骨架 TSP 和前 54 个块的覆盖路径，可能耗时较长。** 首次尝试块内重算时可设置 `MAX_WATER_BLOCKS_TO_COVER = 1`、`USE_PARALLEL_COVERAGE = False`，确认第一块成功后再恢复 `54` 或 `None`。

**The source defaults solve the skeleton TSP and recompute coverage for the first 54 blocks.** For an initial coverage solve, use `MAX_WATER_BLOCKS_TO_COVER = 1` and `USE_PARALLEL_COVERAGE = False`, then increase the limit after verifying the first block.

Windows 重新求解前，请检查两个位置都包含求解器 / Before solving on Windows, check both executable locations:

```powershell
Test-Path data\LKH-3.exe
Test-Path data\coverage_paths\LKH-3.exe
```

两条应返回 `True`。第一份用于骨架 TSP，第二份用于块内 Path TSP。每块生成的 `.tsp`、`.par`、`.tour` 和覆盖路径保存在 `data/coverage_paths/`。

Both should return `True`: the first solver handles the skeleton TSP, the second handles block Path TSPs. Block `.tsp`, `.par`, `.tour`, and coverage results are stored in `data/coverage_paths/`.

## 5. 配置参数 / Configuration reference

| 参数 / Parameter | 当前值 / Current value | 作用 / Purpose |
| --- | --- | --- |
| `CALCULATE_ALL_PAIRS` | `False` | 重算核心点全点对 A* 路径和骨架成本矩阵 / Recompute all-pairs A* and skeleton costs |
| `SOLVE_TSP_WITH_LKH` | `True` | 调用 LKH 求解骨架访问顺序 / Solve the skeleton tour with LKH |
| `VISUALIZE_TSP_TOUR` | `True` | 加载骨架数据，后续入口出口及覆盖规划也需要 / Load skeleton data required by coverage planning |
| `RECOMPUTE_COVERAGE_PATHS` | `True` | 重算块内采样和 Path TSP，关闭则读取缓存 / Recompute block samples/Path TSP or load caches |
| `MAX_WATER_BLOCKS_TO_COVER` | `54` | 重算前 N 个访问块；`None` 为全部；缓存模式不限制块数 / First N blocks to recompute; None means all; no cache-load limit |
| `FILL_SPACING` | `4.0` | 块内采样基距，单位米 / Base interior sample spacing in meters |
| `X_SCALE_FACTOR` | `0.85` | 垂直入口→出口方向的间距缩放 / Spacing scale perpendicular to entry-exit direction |
| `Y_SCALE_FACTOR` | `1.0` | 沿入口→出口方向的间距缩放 / Spacing scale along entry-exit direction |
| `LKH_RUNS` | `1` | 块内 LKH 独立运行次数；不控制骨架 `.par` / Number of block solver runs; does not control skeleton .par |
| `USE_PARALLEL_COVERAGE` | `True` | 块级多进程并行 / Multiprocessing across blocks |
| `COVERAGE_WORKERS` | `None` | 自动选 worker，上限 12；可指定较小正整数 / Automatic workers capped at 12, or a positive integer |
| `USE_PARALLEL_ALL_PAIRS` | `True` | 全点对 A* 多进程并行 / Multiprocessing for all-pairs A* |
| `ALL_PAIRS_WORKERS` | `None` | 自动选 worker，上限 12 / Automatic workers capped at 12 |
| `SHOW_GRID_SKELETON_MAP` | `False` | 栅格与骨架图 / Grid and skeleton figure |
| `SHOW_COVERAGE_SKELETON_MAP` | `True` | 水域和骨架概览 / Water and skeleton overview |
| `SHOW_COVERAGE_PATH_MAP` | `False` | 采样点与块内覆盖路径图 / Samples and block coverage figure |
| `SHOW_WATER_LABELS` | `False` | 水域及孔洞标记 / Water and hole labels |
| `SHOW_WATER_BLOCK_NUMBERS` | `False` | 骨架访问次序编号 / Block visit-order labels |
| `PRINT_ENTRY_EXIT_DEBUG` | `False` | 入口出口详细日志；模块中另有示例块调试设置 / Detailed entry/exit logs; module-level example diagnostics also exist |

地图与代价相关参数位于 `main.py` 的对应调用中 / Additional parameters are supplied directly in `main.py`:

- `OSM_ENV(UAV=1)`：无人机参数组 / UAV parameter preset.
- `extract_env_cartesian(..., shrink_dist=0.5, sample_dist=10)`：边界内缩与沿边采样间距，单位米 / Boundary inset and boundary sample spacing in meters.
- `GridGenerator(grid_size=4.0, boundary_padding=50.0)`：栅格边长及边界扩展 / Grid cell size and boundary padding in meters.
- `CostCalculator(base_water_cost=1.0, land_cost=10.0, outside_boundary_cost=100.0)`：骨架栅格成本；默认起飞/降落惩罚为 `10.0`/`5.0` / Skeleton grid costs with default takeoff/landing penalties of 10.0/5.0.
- `water_cost_matrix.py`：块内成本按不同区域的线段长度单独计算，并缩放为整数。调整骨架成本不会自动同步块内成本 / Block costs use separate segment-length weights and integer scaling; skeleton cost changes do not propagate automatically.

修改地图、栅格或骨架成本后应全部重算。仅调整块内采样参数可复用骨架，但需重算覆盖。缓存文件没有自动版本校验，不应混用不同地图或访问顺序的结果。

Recompute all stages after changing the map, grid, or skeleton costs. Sampling-only changes can reuse the skeleton but require coverage recomputation. Caches are not automatically versioned; keep them consistent with the map and tour order.

`LKH_RUNS=1` 仍可能进行许多次内部搜索：块内 `.par` 默认 `MAX_TRIALS=4005`，由 `water_tsp_generator.py` 写入。大水域块可能需要数分钟，且只有出现更优解时才更新部分日志。LKH 仍占用 CPU 时，长时间没有新日志不一定表示卡死；首次验证建议先重算 1 块。

One LKH run can still contain many internal trials: block parameter files use `MAX_TRIALS=4005`, written by `water_tsp_generator.py`. Large blocks can take minutes and may print no new improvements for a while. Start with one block when first checking the solver.

## 6. 输出与评估 / Outputs and evaluation

| 路径 / Path | 内容 / Contents |
| --- | --- |
| `map_structure.txt` | 水域、孔洞与嵌套结构报告，位于项目目录 / Water hierarchy report in the project directory |
| `grid_skeleton_map.png` | 开启对应开关时生成的栅格骨架图 / Grid-skeleton figure when enabled |
| `coverage_skeleton_map.png` | 开启对应开关时生成的骨架概览 / Skeleton overview when enabled |
| `coverage_path_map.png` | 开启对应开关时生成的覆盖路径图 / Coverage figure when enabled |
| `data/core_points.tsp`, `data/core_points.par` | 骨架 TSP 输入及参数 / Skeleton TSP input and parameters |
| `data/core_points_path.txt` | 核心点之间的 A* 路径详情 / Pairwise core point A* paths |
| `data/core_points_tsp_path.txt` | 核心点零基访问顺序 / Zero-based core point tour |
| `data/coverage_paths/block_XX_coverage_path.txt` | 按访问块号保存的采样坐标和覆盖顺序 / Block samples and coverage tour |
| `data/combined_path.txt` | 合并路径，局部米制坐标，每行 `x y` / Combined local-meter path, one x y pair per line |
| `data/path_analysis_report.txt` | 独立评估命令生成的路径报告 / Report produced by the evaluation command |

评估默认整体路径或其他方法生成的同坐标系路径 / Evaluate the combined path or another method's path in the same coordinate system:

```bash
python analysis_path.py
python analysis_path.py data/combined_path.txt
```

报告包含总长度、水域内/外长度、起降次数、转弯次数、相对能量和估算覆盖率。当前整体评估定义为：

```text
Energy = water_length × 1 + non_water_length × 10 + takeoffs × 10 + landings × 5
Estimated coverage ratio = water_length × coverage_width / total_water_area
Default coverage_width = 4 m; turn threshold = 30 degrees
```

覆盖率是“路径长度 × 覆盖宽度”的面积估算，未扣除重复覆盖，可能超过 1；能量是代码中的相对加权指标。调整评估系数、覆盖宽度和转弯阈值可修改 `analysis_path.py` 顶部常量。

Coverage is a length-times-width estimate, does not remove overlaps, and may exceed 1. Energy is a relative weighted metric. Adjust evaluation weights, swath width, and turn threshold in the constants at the top of `analysis_path.py`.

## 7. 使用自己的地图 / Use your own map

可以直接修改 `OSM_ENVIRONMENTS.py` 中的 `starting_position`、`boundary_points`、`water_terrain`。坐标格式为 `[latitude, longitude]`；每个水域条目为 `[outer_ring, hole_ring_1, ...]`。提取后转换为局部米制坐标。

Edit `starting_position`, `boundary_points`, and `water_terrain` in `OSM_ENVIRONMENTS.py`. Coordinates are `[latitude, longitude]`; each water entry is `[outer_ring, hole_ring_1, ...]`. Extraction converts these to local meters.

也可以从 OSM 在线提取新水域。这是可选步骤，需要网络与额外依赖 / Optionally download new waters from OSM; this requires network access and additional packages:

```bash
python -m pip install -r requirements-osm.txt
```

先在 `OSM_extract_water_terrain.py` 中修改 `polygon_coords`（检索区域）、`tags`（地物标签）和 `starting_position`，然后执行：

Edit `polygon_coords` (query region), `tags` (feature tags), and `starting_position` in `OSM_extract_water_terrain.py`, then run:

```bash
python OSM_extract_water_terrain.py
```

**此命令会覆盖 `OSM_ENVIRONMENTS.py`**，运行前请备份自定义地图。更换地图后需全部重算，并检查水域几何、禁飞区、入口出口及第 50 块距离阈值等示例地图相关设置。在线 OSM 数据可能随时间变化。

**This command overwrites `OSM_ENVIRONMENTS.py`.** Retain your custom map before regenerating it. For a new map, recompute all stages and review geometry, no-fly areas, entry/exit points, and example-specific settings such as the block-50 distance threshold. Online OSM data can change over time.

## 8. 代码结构 / Code layout

```text
main.py                            配置与主流程 / Configuration and pipeline
OSM_ENVIRONMENTS.py                 内置地图及 UAV 参数 / Bundled map and UAV presets
OSM_extract_water_terrain.py        可选在线地图生成 / Optional online map generation
extract_map.py, latlongcartconv.py  地图提取与坐标转换 / Extraction and coordinate conversion
grid_processing/                   栅格生成及成本 / Grid generation and costs
core_points_1.py                   核心点和聚类 / Core points and clustering
AStar/grid_based_a_star.py         主流程 A* / Main-pipeline A*
core_points_path_calculator.py     全点对路径和骨架文件 / All-pairs paths and skeleton files
lkh_solver.py                     LKH 调用与解析 / LKH invocation and parsing
water_entry_exit_calculator.py     覆盖入口出口 / Coverage entry and exit points
water_coverage.py                  块内采样 / Interior block sampling
water_cost_matrix.py               块内能量成本矩阵 / Block energy cost matrix
water_tsp_generator.py             固定端点 Path TSP / Fixed-endpoint Path TSP
water_coverage_processor.py        块内求解、缓存和并行 / Block solving, caches, and parallelism
water_coverage_statistics.py       单块统计 / Single-block statistics
combine_path.py                   路径拼接 / Path combination
analysis_path.py                  整体路径评估 / Combined-path evaluation
visualize.py                      地图绘制 / Map rendering
paths.py                          项目和数据目录 / Project and data directories
data/                             示例结果、求解器及生成文件 / Results, solvers, and generated files
```

`generate_sample_points.py` 为备用沿边巡检模块；`coverage_path_generator.py` 为备用扫描式覆盖模块，其螺旋策略尚未实现；`water_coverage.generate_water_coverage_path` 也是预留接口。当前 `main.py` 使用 `water_coverage_processor.py` 的采样点 + LKH 流程。`AStar/` 中其他脚本为独立示例。

`generate_sample_points.py` provides alternative boundary inspection. `coverage_path_generator.py` provides an alternative scan workflow with an unimplemented spiral strategy; `water_coverage.generate_water_coverage_path` is also a placeholder. The main pipeline uses sampling plus LKH through `water_coverage_processor.py`. Other AStar scripts are standalone examples.

飞行/水面航行实验的 GitHub 发布版本位于 `experiments/`，与路径规划主流程独立。参见 [发布文件筛选说明](experiments/README.md)、[实验复现指南](experiments/energy_characterization/README.md) 和 [英文综合实验报告](experiments/energy_characterization/reports/amphibious_uav_energy_experiment_report_en.pdf)。仓库包含图表和报告复算所需的处理后数据，六份原始 `.BIN` 日志单独打包为 Release 附件；附件仍需作者上传后提供下载链接。

The curated flight/navigation experiments are under `experiments/`. See the publication selection, reproduction guide, and English supplementary report linked above. Included processed measurements reproduce the report and figures. The six raw DataFlash logs are packaged separately; the author must attach the archive to a release before its download link is available.

## 9. 常见问题 / Troubleshooting

| 现象 / Symptom | 处理 / Action |
| --- | --- |
| `conda` 找不到或无法激活 / Conda unavailable | 使用 Anaconda Prompt，或改用 venv 方式 / Use Anaconda Prompt or the venv instructions |
| `ModuleNotFoundError` | 检查 `sys.executable`，在同一解释器下执行 `python -m pip install -r requirements.txt` / Check the interpreter and install into that interpreter |
| 找不到 `LKH-3.exe` / Missing solver | 检查上面两个求解器位置；只看示例结果可关闭两类求解 / Check both solver locations, or disable solving for cached results |
| 无法读取骨架或没有覆盖路径 / Missing skeleton or coverage | 保持 `VISUALIZE_TSP_TOUR=True`，检查缓存文件；缓存缺失时在 Windows 上使用全部重算模式 / Enable skeleton loading, check caches, or recompute all stages on Windows |
| 求解很慢或内存不足 / Slow solve or low memory | 先算 1 块；增大采样间距；降低 worker 数或关闭并行 / Start with one block, increase spacing, and reduce workers or disable multiprocessing |
| 图中只有骨架，看不到块内路径 / Only skeleton visible | 开启 `SHOW_COVERAGE_PATH_MAP=True` 并确认块路径已成功加载或求解 / Enable the coverage figure and verify block results were loaded or solved |
| 图窗打开后程序似乎未结束 / Waiting after plots open | `plt.show()` 会等待关闭图窗 / Close the plot windows to finish |
| 无桌面环境 / Headless execution | PowerShell 中先执行 `$env:MPLBACKEND = 'Agg'` 再运行；仍按开关保存 PNG / Set MPLBACKEND to Agg before running to save PNGs without windows |
| 个别块入口出口缺失 / Missing block endpoints | 检查边界与骨架交点；必要时在 `MANUAL_ENTRY_EXIT_OVERRIDES` 以访问块号配置修正 / Review intersections and optionally configure overrides by visit block number |

图片保存到当前工作目录，数据文件主要保存到项目 `data/`。建议始终从项目根目录运行；`main.py` 末尾保留的历史文件名提示不代表每张图都已生成，实际以本指南和绘图日志为准。

Figures are saved in the working directory; routing data goes mainly into the project's `data/` directory. Run from the root. Legacy filenames in the final console summary do not imply that every figure was generated; use this guide and the plotting logs for actual outputs.

## 10. 实际验证范围 / Verified execution scope

2026-11-27 在 Windows 64 位、Python 3.9.21 的新建 `.venv` 中验证，未复用旧环境的第三方包。主程序与原始日志重放均在临时副本中验证，仓库附带的规划结果与本地原始实验数据没有被覆盖。

Verified on 2026-11-27 in a fresh 64-bit Windows/Python 3.9.21 venv, without inheriting third-party packages from the existing environment. Main-pipeline tests and raw-log replay used isolated copies and preserved the distributed planning results and original experiments.

| 检查 / Check | 范围与结果 / Scope and result |
| --- | --- |
| pip 安装 / pip installation | 从 `requirements.txt` 全新安装成功，导入通过，`pip check` 无冲突 / Fresh install, imports, and pip check passed |
| Conda 配置 / Conda configuration | `conda env create --dry-run` 依赖解析通过；未另建完整 Conda 环境 / Dependency solve passed; a second full Conda installation was not performed |
| 复用示例结果 / Cached example | 按第 3 节配置加载 54 块路径，生成两张图并运行路径评估 / Loaded 54 blocks, created both figures, and evaluated the combined path |
| 全点对 A* / All-pairs A* | 从头计算全部 1431 对路径成功 / Recomputed all 1431 pairs successfully |
| 骨架 TSP / Skeleton TSP | LKH 正常结束 / LKH completed normally |
| 54 块覆盖流程 / 54-block coverage pipeline | 生成并合并 54/54 块；53 块自然求解完成，最后仍在运行的第 51 块使用已产生的可行解验证中断后的解析与后续流程，未等待其完整 4005 次搜索自然结束 / Combined all 54 blocks; 53 solves completed normally, and the remaining block 51's feasible tour validated interrupted-solver handling; its full 4005-trial completion was not verified |
| 可选 OSM 依赖 / Optional OSM dependencies | `requirements-osm.txt` 依赖解析通过；未执行实时 OSM 下载或覆盖示例地图 / Dependency resolution passed; no live OSM extraction was performed |
| 飞行、航行与报告 / Experiment reproduction | 六份原始日志解析、强制重建起降阶段、四张图和报告数值复算均通过；英文 PDF 已重编并逐页检查 / All six raw logs, forced phase reconstruction, four figures, and numerical reproduction passed; the English PDF was rebuilt and visually reviewed |

以上确认了示例的安装与运行流程，不代表 LKH 求解结果已证明全局最优。完整重算的耗时取决于水域块大小、机器和求解参数。Linux/macOS 的原生求解未验证。

These checks establish the example installation and execution workflow, not global optimality of the heuristic tours. Full recomputation time depends on block size, hardware, and solver settings. Native solving on Linux/macOS was not tested.
