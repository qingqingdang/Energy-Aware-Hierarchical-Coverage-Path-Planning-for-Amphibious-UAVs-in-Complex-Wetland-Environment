# 湿地两栖无人机分层覆盖规划主入口。 / Main entry for hierarchical amphibious UAV coverage planning.
# 流程：离线地图 → 栅格/核心点 → A* 骨架 → 块内 Path TSP → 整体路径 → 可视化/统计。
# Pipeline: offline map -> grid/core points -> A* skeleton -> block Path TSP -> combined path -> plots/statistics.
# 配置集中在 __main__ 开头；安装和三种运行方式见 README.md。
# Configuration is grouped at the start of __main__; see README.md for installation and three run modes.
# 坐标约定：环境文件存 [纬度, 经度]；提取后使用以米为单位的局部 [x, y]。
# Coordinates: environment rings use [latitude, longitude]; extracted geometry uses local [x, y] in meters.

# 标准库负责路径和计时；NumPy 用于距离计算。 / Standard libraries handle paths/timing; NumPy handles distances.
import os
import time
import numpy as np
from OSM_ENVIRONMENTS import OSM_ENV
from extract_map import extract_env_cartesian
from paths import DATA_DIR

# 规划模块按“地图—骨架—覆盖—合并”的顺序组织。 / Planning modules follow map, skeleton, coverage, and combination stages.
from visualize import draw_main_maps
from grid_processing import GridGenerator, CostCalculator
from core_points_1 import compute_core_points
from AStar.grid_based_a_star import GridBasedAStar
from core_points_path_calculator import (
    merge_core_points,
    calculate_all_pairs_paths,
    save_all_pairs_results,
    load_paths_from_file,
    load_tsp_tour_from_file
)
from lkh_solver import solve_tsp_with_lkh
from water_coverage_processor import (
    build_coverage_block_jobs,
    run_coverage_blocks,
    load_coverage_paths_from_files,
    COVERAGE_PATHS_SUBDIR,
)
from water_coverage_statistics import calculate_water_coverage_statistics
from water_entry_exit_calculator import compute_all_water_entry_exit
from combine_path import build_combined_path, save_combined_path


# 主入口保护避免 Windows 多进程启动时重复执行整个流程。
# The entry guard prevents Windows worker processes from rerunning the entire pipeline on import.
if __name__ == "__main__":
    # =============================================================================
    # 配置参数：显示与调试。 / Configuration: display and debugging.
    # =============================================================================
    SHOW_WATER_LABELS = False  # 显示水域/孔洞编号。 / Show water and hole labels.
    SHOW_WATER_BLOCK_NUMBERS = False  # 显示骨架访问块序号。 / Label blocks in skeleton visit order.
    PRINT_ENTRY_EXIT_DEBUG = False  # 输出交点与入口出口调试信息。 / Log intersections and entry/exit details.
    
    # 骨架配置：全点对计算、全局 TSP 求解、结果加载分别控制。
    # Skeleton configuration: all-pairs computation, global TSP solving, and result loading are separate switches.
    CALCULATE_ALL_PAIRS = False  # True 重算全点对；False 跳过计算并复用文件。 / Recompute all pairs or reuse files.
    SOLVE_TSP_WITH_LKH = True  # 求解骨架 TSP，需要 data/LKH-3.exe。 / Solve the skeleton TSP using data/LKH-3.exe.
    VISUALIZE_TSP_TOUR = True  # 加载骨架数据，覆盖规划也依赖此开关。 / Load skeleton data, also required for coverage planning.
    # 修改地图、栅格大小或骨架成本后，应同时重算全点对、骨架 TSP 和块内覆盖。
    # After changing the map, grid size, or skeleton costs, recompute all pairs, the skeleton TSP, and block coverage.
    
    # =============================================================================
    # 可视化图生成开关：图片保存在当前工作目录，有启用项时会调用 plt.show()。
    # Plot switches: figures are saved in the working directory; enabled plots trigger plt.show().
    # =============================================================================
    SHOW_GRID_SKELETON_MAP = False  # 栅格与骨架图。 / Grid and skeleton map.
    SHOW_COVERAGE_SKELETON_MAP = True  # 水域与骨架概览，不绘制块内覆盖。 / Water and skeleton overview without block coverage.
    SHOW_COVERAGE_PATH_MAP = False  # 叠加块内采样点和覆盖路径。 / Overlay block samples and coverage paths.
    
    # =============================================================================
    # 水域块内路径生成开关与块数限制。 / Block coverage recomputation and block count limit.
    # =============================================================================
    # False：直接读取 data/coverage_paths/ 中已有结果，不调用块内 LKH。
    # False: load cached results from data/coverage_paths/ without running block-level LKH.
    # True：重建采样点与成本矩阵，调用 LKH，并覆盖对应块的结果文件。
    # True: rebuild samples and costs, run LKH, and overwrite the corresponding block result files.
    RECOMPUTE_COVERAGE_PATHS = True
    MAX_WATER_BLOCKS_TO_COVER = 54  # 重算前 N 个访问块；None 表示全部。 / Recompute the first N visited blocks; None means all.
    # 块号从 1 开始，按骨架访问顺序编号；它与环境文件的水域索引不同。
    # Block numbers are one-based visit positions, distinct from water indices in the environment file.
    
    # 覆盖采样以入口→出口构造局部基向量；间距越小，采样点和成本矩阵规模越大。
    # Coverage sampling uses a local entry-to-exit basis; smaller spacing creates more samples and a larger cost matrix.
    FILL_SPACING = 4.0  # 采样基距，单位米。 / Base sampling distance in meters.
    X_SCALE_FACTOR = 0.85  # 垂直于入口→出口方向缩放。 / Scale perpendicular to the entry-to-exit direction.
    Y_SCALE_FACTOR = 1.0  # 沿入口→出口方向缩放。 / Scale along the entry-to-exit direction.
    # RUNS 是块内 LKH 独立运行次数；增加次数可能改善解，同时增加耗时。
    # RUNS is the number of independent block-level LKH runs; more runs may improve solutions at additional runtime.
    LKH_RUNS = 1  # 当前使用一次求解。 / Currently use one solver run.

    # =============================================================================
    # CPU 多进程配置；两个阶段分别运行。 / CPU multiprocessing configuration; the two stages run separately.
    # =============================================================================
    # 块级覆盖：各块独立计算；内存不足时降低 worker 数或改用串行。
    # Block coverage: blocks are independent; reduce worker counts or use serial execution when memory is limited.
    USE_PARALLEL_COVERAGE = True
    COVERAGE_WORKERS = None  # None 自动选择，最多 12。 / None selects automatically, capped at 12.
    # 全点对 A*：只在 CALCULATE_ALL_PAIRS=True 时使用。 / All-pairs A*: used only when CALCULATE_ALL_PAIRS=True.
    USE_PARALLEL_ALL_PAIRS = True
    ALL_PAIRS_WORKERS = None  # None 自动选择，最多 12。 / None selects automatically, capped at 12.

    # 记录整个流程耗时，包括交互式图窗等待时间。 / Time the whole pipeline, including waits for interactive plot windows.
    t_start = time.perf_counter()
    
    # 1. 加载代码内置的离线地图，UAV=1 选择对应无人机参数。
    # 1. Load the bundled offline map; UAV=1 selects the corresponding UAV parameter preset.
    print("1. 加载环境对象...")
    env = OSM_ENV(UAV=1)

    # 2. 转换为局部米制坐标；shrink_dist 控制边界内缩，sample_dist 控制沿边采样间距。
    # 2. Convert to local meters; shrink_dist controls boundary inset and sample_dist controls boundary sample spacing.
    # 此处的沿边点与后续 FILL_SPACING 控制的块内覆盖采样点不同。
    # These boundary samples differ from the interior coverage samples controlled later by FILL_SPACING.
    print("2. 提取地图数据...")
    env_data = extract_env_cartesian(env, shrink_dist=0.5, sample_dist=10)
    sampling_points = env_data["sampling_points"]
    water_with_hole = env_data["water_with_hole"]
    water_no_hole = env_data["water_no_hole"]
    boundary_polygon = env_data["boundary_polygon"]
    water_hierarchy = env_data["water_hierarchy"]  # 水域嵌套及孔洞关系。 / Water nesting and hole relationships.
    
    # =============================================================================
    # 2.5. 保留旧沿边巡检接口占位，当前主流程使用块内覆盖采样。
    # 2.5. Retain a placeholder for legacy boundary inspection; this pipeline uses interior coverage sampling.
    # =============================================================================
    inspection_data = None
    
    # 3. 生成 4 m 栅格并扩展边界 50 m；类型为 1 水域、0 陆地、-1 边界外。
    # 3. Build a 4 m grid with 50 m padding; types are 1 for water, 0 for land, and -1 for outside.
    print("\n3. 生成栅格地图...")
    grid_generator = GridGenerator(grid_size=4.0, boundary_padding=50.0) 

    grid_data = grid_generator.generate_grid(env_data)

    # 3.5. 无孔水域取质心，有孔水域聚类后生成核心点及凸包，供全局访问规划使用。
    # 3.5. Use centroids for simple waters and clustered centers/hulls for waters with holes to support global routing.
    print("\n3.5. 计算水域核心点...")
    core_points_data = compute_core_points(env_data, grid_data)
    # 此兼容总计也会计入聚类元数据；骨架实际节点数以 merge_core_points 合并的两类核心点为准。
    # This legacy total also counts cluster metadata; actual skeleton nodes come from the two core categories in merge_core_points.
    total_core_points = sum(
        len(points)
        for category in core_points_data.values()
        for points in category.values()
    )
    print(f"  ✓ 核心点生成完成！总核心点数: {total_core_points}")
    
    # 4. 设置骨架 A* 的相对通行成本；起降惩罚使用 CostCalculator 默认值 10 和 5。
    # 4. Set relative traversal costs for skeleton A*; takeoff/landing penalties retain CostCalculator defaults of 10 and 5.
    # 块内 TSP 的分段成本由 water_cost_matrix.py 单独定义，修改本对象不会自动同步那里。
    # Segment costs for block TSPs are defined separately in water_cost_matrix.py and do not inherit changes to this object.
    print("\n4. 初始化成本计算器...")
    cost_calculator = CostCalculator(base_water_cost=1.0, land_cost=10.0, outside_boundary_cost=100.0)
    
    # 4.5. 可选：计算核心点之间的全点对 A* 路径；关闭时不执行新的 A* 搜索。
    # 4.5. Optionally compute all-pairs A* paths between core points; disabling this performs no new A* search.
    path_result = None
    
    # 分别取两类核心点；合并顺序必须与缓存路径和 TSP 节点编号保持一致。
    # Extract both core point categories; merge order must match cached paths and TSP node numbering.
    no_hole_points = core_points_data.get('water_no_hole_core_points', {})
    with_hole_points = core_points_data.get('water_with_hole_core_points', {})
    
    if CALCULATE_ALL_PAIRS:
        # 全量计算会重写 data/ 中的骨架输入和路径结果。 / Full computation overwrites skeleton inputs and paths in data/.
        print("\n4.5. 计算所有核心点对之间的A*路径...")
        
        # 保留每个核心点的水域索引与聚类信息。 / Retain each core point's water index and cluster metadata.
        merged_points = merge_core_points(no_hole_points, with_hole_points)
        
        if len(merged_points) < 2:
            print("  - 核心点数量不足（至少需要2个点）")
        else:
            # 计算 n(n-1)/2 个点对，保存成本矩阵、路径详情、core_points.tsp 和 core_points.par。
            # Compute n(n-1)/2 pairs and save costs, path details, core_points.tsp, and core_points.par.
            cost_matrix, paths_dict = calculate_all_pairs_paths(
                merged_points,
                grid_data,
                cost_calculator,
                save_path='core_points_all_pairs_paths.txt',
                use_parallel=USE_PARALLEL_ALL_PAIRS,
                max_workers=ALL_PAIRS_WORKERS,
            )
            
            if cost_matrix is not None:
                print(f"  ✓ 所有点对路径计算完成！")
                print(f"    成本矩阵大小: {cost_matrix.shape}")
                print(f"    成功计算的路径数: {len(paths_dict)}")
                
                # 4.6. 由刚生成的成本矩阵求解全局核心点访问顺序。
                # 4.6. Solve the global core point tour using the newly generated cost matrix.
                if SOLVE_TSP_WITH_LKH:
                    print("\n4.6. 调用LKH-3.exe求解TSP问题...")
                    data_dir_full = str(DATA_DIR)
                    tour_order = solve_tsp_with_lkh(
                        data_dir_full,
                        par_name="core_points.par",
                        solution_name="core_points_solution.txt",
                        output_name="core_points_tsp_path.txt"
                    )
                    
                    if tour_order is not None:
                        print(f"  ✓ TSP求解完成！")
                        print(f"    最优访问顺序包含 {len(tour_order)} 个点")
                        print(f"    访问顺序: {' -> '.join(map(str, tour_order[:10]))}" + 
                              (f" -> ... -> {tour_order[-1]}" if len(tour_order) > 10 else ""))
                    else:
                        print(f"  ✗ TSP求解失败")
                else:
                    print("\n4.6. TSP求解（已跳过）")
                    print("  提示: 设置 SOLVE_TSP_WITH_LKH = True 以启用TSP求解")
    
    # 4.6. 独立求解骨架 TSP，也允许直接使用已有的 data/core_points.tsp 和 .par。
    # 4.6. Solve the skeleton TSP independently, including from existing data/core_points.tsp and .par files.
    # 当前流程在全点对分支中也有求解调用，因此两个开关都开启时会调用两次。
    # This workflow also solves inside the all-pairs branch, so enabling both switches invokes the solver twice.
    if SOLVE_TSP_WITH_LKH:
        print("\n4.6. 调用LKH-3.exe求解TSP问题...")
        data_dir_full = str(DATA_DIR)
        tour_order = solve_tsp_with_lkh(
            data_dir_full,
            par_name="core_points.par",
            solution_name="core_points_solution.txt",
            output_name="core_points_tsp_path.txt"
        )
        
        if tour_order is not None:
            print(f"  ✓ TSP求解完成！")
            print(f"    最优访问顺序包含 {len(tour_order)} 个点")
            print(f"    访问顺序: {' -> '.join(map(str, tour_order[:10]))}" + 
                  (f" -> ... -> {tour_order[-1]}" if len(tour_order) > 10 else ""))
        else:
            print(f"  ✗ TSP求解失败")
    elif CALCULATE_ALL_PAIRS:
        # 仅在请求全点对计算时提示已跳过骨架求解。 / Report a skipped skeleton solve only when all-pairs computation was requested.
        print("\n4.6. TSP求解（已跳过）")
        print("  提示: 设置 SOLVE_TSP_WITH_LKH = True 以启用TSP求解")
    
    # 5. 将文件中的访问顺序和 A* 路径组合为下游共享的骨架数据。
    # 5. Combine the saved tour and A* paths into skeleton data shared by downstream stages.
    # 虽然开关名包含 VISUALIZE，关闭它也会使入口出口计算与块内重算缺少输入。
    # Despite the VISUALIZE name, disabling this also removes inputs needed for entry/exit calculation and coverage recomputation.
    tsp_tour_result = None
    if VISUALIZE_TSP_TOUR:
        print("\n5. 读取TSP路径数据用于可视化...")
        
        data_dir_full = str(DATA_DIR)
        
        # 读取零基访问顺序；LKH 的一基索引已由求解模块转换。 / Read a zero-based tour; the solver module already converted LKH's one-based IDs.
        tsp_path_file = os.path.join(data_dir_full, "core_points_tsp_path.txt")
        tour_order = load_tsp_tour_from_file(tsp_path_file)
        
        if tour_order:
            # 读取各核心点对的路径坐标，用于恢复实际连接线。 / Read pairwise path coordinates to reconstruct actual connecting routes.
            paths_file = os.path.join(data_dir_full, "core_points_path.txt")
            paths_dict = load_paths_from_file(paths_file)
            
            if paths_dict:
                # 按原顺序合并，建立访问索引到水域与坐标的映射。 / Merge in the original order to map tour indices to waters and coordinates.
                merged_points = merge_core_points(no_hole_points, with_hole_points)
                
                if len(merged_points) > 0:
                    tsp_tour_result = {
                        'tour_order': tour_order,
                        'paths_dict': paths_dict,
                        'merged_points': merged_points
                    }
                    print(f"  ✓ TSP路径数据准备完成")
                    print(f"    访问顺序: {len(tour_order)} 个点")
                    print(f"    可用路径: {len(paths_dict)} 条")
                else:
                    print("  ✗ 无法合并核心点")
            else:
                print("  ✗ 无法读取路径文件")
        else:
            print("  ✗ 无法读取TSP访问顺序")
            print("    提示: 请确保已运行TSP求解（设置 SOLVE_TSP_WITH_LKH = True）")
    
    # =============================================================================
    # 5.3. 骨架与各水域边界求交，得到所有访问块的入口/出口，供覆盖和绘图共享。
    # 5.3. Intersect the skeleton with water boundaries to derive shared block entry/exit points for coverage and plotting.
    # 可在 water_entry_exit_calculator.py 的 MANUAL_ENTRY_EXIT_OVERRIDES 中配置手动修正，当前为空。
    # Optional manual corrections go in MANUAL_ENTRY_EXIT_OVERRIDES in water_entry_exit_calculator.py; it is currently empty.
    # =============================================================================
    coverage_result = None
    tour_order = (tsp_tour_result or {}).get("tour_order", [])
    merged_points = (tsp_tour_result or {}).get("merged_points", [])
    all_water_entry_exit = compute_all_water_entry_exit(
        tsp_tour_result,
        water_no_hole,
        water_with_hole,
        core_points_data=core_points_data,
        debug_print=PRINT_ENTRY_EXIT_DEBUG,
    )

    # =============================================================================
    # 5.4. 重算前 N 个访问块，或从 data/coverage_paths/ 加载已保存的块路径。
    # 5.4. Recompute the first N visited blocks or load saved block paths from data/coverage_paths/.
    # =============================================================================
    all_blocks_coverage_paths = {}
    # 首块数据单独保留，兼容专用绘图与统计接口。 / Keep first-block data separately for dedicated plotting and statistics interfaces.
    block1_entry = all_water_entry_exit.get(1, {})
    first_block_coverage_start = block1_entry.get("start_point")
    first_block_sampling_points = None
    first_block_coverage_tour = None
    first_block_exit_point = block1_entry.get("exit_point")

    data_dir = os.path.join(os.path.dirname(os.path.abspath(__file__)), "data")
    coverage_paths_dir = os.path.join(data_dir, COVERAGE_PATHS_SUBDIR)

    if RECOMPUTE_COVERAGE_PATHS and tsp_tour_result and len(tour_order) >= 2:
        N = (min(MAX_WATER_BLOCKS_TO_COVER, len(tour_order)) if MAX_WATER_BLOCKS_TO_COVER is not None
             else len(tour_order))
        # 以示例第 50 块入口出口距离作为近重合阈值；数据缺失时退化为 1 m。
        # Use block 50's entry-exit distance as the near-coincidence threshold, falling back to 1 m if unavailable.
        # 换地图时需检查此启发式设置，避免将不同入口出口误判为同一点。
        # Review this map-specific heuristic for new environments to avoid treating distinct endpoints as coincident.
        block50_entry = all_water_entry_exit.get(50, {})
        s50 = block50_entry.get("start_point")
        e50 = block50_entry.get("exit_point")
        if s50 is not None and e50 is not None:
            degenerate_threshold = float(np.sqrt((e50[0] - s50[0]) ** 2 + (e50[1] - s50[1]) ** 2))
        else:
            degenerate_threshold = 1.0
        mode_label = "并行" if USE_PARALLEL_COVERAGE else "串行"
        print(f"\n5.4. 重新计算前 {N} 块覆盖路径（{mode_label}），写入 {coverage_paths_dir} ...")
        print(f"  [阈值] 起点/终点视为同一点的距离阈值 = {degenerate_threshold:.4f} m（以块50起退点距离为准则）")
        # 每个任务包含水域几何、入口出口和采样参数；入口或出口缺失的块会跳过。
        # Each job holds water geometry, endpoints, and sampling parameters; blocks with missing endpoints are skipped.
        jobs = build_coverage_block_jobs(
            n_blocks=N,
            tour_order=tour_order,
            merged_points=merged_points,
            water_no_hole=water_no_hole,
            water_with_hole=water_with_hole,
            core_points_data=core_points_data,
            all_water_entry_exit=all_water_entry_exit,
            grid_data=grid_data,
            env_data=env_data,
            coverage_paths_dir=coverage_paths_dir,
            fill_spacing=FILL_SPACING,
            x_scale_factor=X_SCALE_FACTOR,
            y_scale_factor=Y_SCALE_FACTOR,
            degenerate_threshold=degenerate_threshold,
            lkh_runs=LKH_RUNS,
            quiet=USE_PARALLEL_COVERAGE,
        )
        # 块内使用虚拟节点把固定起终点问题转换为闭环 TSP，再移除虚拟节点恢复开放路径。
        # A dummy node converts fixed-endpoint routing to a cyclic TSP; removing it restores the open coverage path.
        all_blocks_coverage_paths = run_coverage_blocks(
            jobs,
            use_parallel=USE_PARALLEL_COVERAGE,
            max_workers=COVERAGE_WORKERS,
        )
        if 1 in all_blocks_coverage_paths:
            first_block_sampling_points = all_blocks_coverage_paths[1].get("sampling_points")
            first_block_coverage_tour = all_blocks_coverage_paths[1].get("tour_order")
    else:
        # 关闭重算或缺少有效骨架输入时读取缓存；缓存必须与当前地图和骨架匹配。
        # Load cached paths if recomputation is disabled or skeleton inputs are invalid; caches must match the current map and skeleton.
        print(f"\n5.4. 不重算覆盖路径，从 {coverage_paths_dir} 加载已有结果...")
        all_blocks_coverage_paths = load_coverage_paths_from_files(coverage_paths_dir)
        if 1 in all_blocks_coverage_paths:
            first_block_sampling_points = all_blocks_coverage_paths[1].get("sampling_points")
            first_block_coverage_tour = all_blocks_coverage_paths[1].get("tour_order")
        print(f"  已加载 {len(all_blocks_coverage_paths)} 块覆盖路径")
    
    # =============================================================================
    # 5.5. 按“块内覆盖 → 当前出口至下一入口的骨架段”拼接，保存到 data/combined_path.txt。
    # 5.5. Join block coverage with exit-to-next-entry skeleton segments and save to data/combined_path.txt.
    # 输出为局部米制坐标，每行 x y；可交给 analysis_path.py 进行独立评估。
    # Output uses local meters with one x y pair per line and can be evaluated independently with analysis_path.py.
    # =============================================================================
    if all_blocks_coverage_paths and tsp_tour_result and all_water_entry_exit:
        full_path, combine_info = build_combined_path(
            all_blocks_coverage_paths,
            tsp_tour_result,
            all_water_entry_exit,
            max_blocks=MAX_WATER_BLOCKS_TO_COVER if RECOMPUTE_COVERAGE_PATHS else None,
        )
        if full_path:
            data_dir = os.path.join(os.path.dirname(os.path.abspath(__file__)), "data")
            out_path = save_combined_path(full_path, data_dir, filename="combined_path.txt")
            print(f"\n5.5. 整体路径已合并并保存")
            print(f"  总点数: {len(full_path)}  输出: {out_path}")
        else:
            print(f"\n5.5. 未生成整体路径（{combine_info.get('error', '无有效块')}）")
    
    # =============================================================================
    # 6. 输出绘图设置；是否实际生成图片由下面三个 SHOW_*_MAP 开关决定。
    # 6. Report plotting settings; actual figures depend on the three SHOW_*_MAP switches below.
    # =============================================================================
    print("\n6. 可视化栅格地图...")
    print("  注意：栅格成本数字显示功能已暂时注释")
    if SHOW_WATER_LABELS:
        print("  水域和孔洞序号标记功能：已启用")
    else:
        print("  水域和孔洞序号标记功能：已禁用")
    
    # =============================================================================
    # 6.1. 将共享结果交给绘图模块；图窗显示后需关闭图窗才会继续统计和输出运行总结。
    # 6.1. Pass shared results to plotting; close interactive windows to continue with statistics and the run summary.
    # =============================================================================
    draw_main_maps(
        grid_data,
        env_data,
        cost_calculator=cost_calculator,
        tsp_tour_result=tsp_tour_result,
        core_points_data=core_points_data,
        path_result=path_result,
        all_water_entry_exit=all_water_entry_exit,
        first_block_coverage_start=first_block_coverage_start,
        first_block_sampling_points=first_block_sampling_points,
        first_block_coverage_tour=first_block_coverage_tour,
        first_block_exit_point=first_block_exit_point,
        all_blocks_coverage_paths=all_blocks_coverage_paths,
        show_grid_skeleton_map=SHOW_GRID_SKELETON_MAP,
        show_coverage_skeleton_map=SHOW_COVERAGE_SKELETON_MAP,
        show_coverage_path_map=SHOW_COVERAGE_PATH_MAP,
        show_water_labels=SHOW_WATER_LABELS,
        show_water_block_numbers=SHOW_WATER_BLOCK_NUMBERS,
    )

    # =============================================================================
    # 7. 仅统计首个访问块的路径长度、转弯和覆盖率，整体指标请运行 analysis_path.py。
    # 7. Compute length, turns, and coverage for the first visited block only; run analysis_path.py for overall metrics.
    # coverage_width 是统计覆盖宽度；调整采样参数后应检查其是否仍符合传感器覆盖宽度。
    # coverage_width is the statistical swath width; review it against the sensor footprint after sampling changes.
    # =============================================================================
    if first_block_sampling_points is not None and first_block_coverage_tour is not None:
        calculate_water_coverage_statistics(
            first_block_sampling_points,
            first_block_coverage_tour,
            tsp_tour_result,
            water_no_hole,
            water_with_hole,
            coverage_width=4.0
        )
    
    # 8. 输出核心点、骨架和运行时长；末尾文件列表还包含历史名称，实际图片名以绘图函数为准。
    # 8. Report core points, skeleton, and runtime; the summary retains legacy filenames, so use plotting output for actual figure names.
    print("\n" + "="*80)
    print("运行完成！")
    print("="*80)
    
    if total_core_points > 0:
        print(f"核心点: {total_core_points} 个")
        no_hole_count = sum(len(points) for points in core_points_data.get('water_no_hole_core_points', {}).values())
        with_hole_count = sum(len(points) for points in core_points_data.get('water_with_hole_core_points', {}).values())
        print(f"  无孔洞水域核心点: {no_hole_count} 个（五角星）")
        print(f"  有孔洞水域核心点: {with_hole_count} 个（菱形）")
    
    if tsp_tour_result:
        tour_order = tsp_tour_result.get('tour_order', [])
        paths_dict = tsp_tour_result.get('paths_dict', {})
        if tour_order:
            print(f"\nTSP求解结果:")
            print(f"  访问顺序: {len(tour_order)} 个点")
            print(f"  最优访问顺序: {' -> '.join(map(str, tour_order[:10]))}" + 
                  (f" -> ... -> {tour_order[-1]}" if len(tour_order) > 10 else ""))
            print(f"  可用路径数: {len(paths_dict)} 条")
    
    
    print(f"\n栅格地图: {grid_data['grid_type'].shape[0]} x {grid_data['grid_type'].shape[1]}")
    print(f"\n生成文件:")

    point_overlay_desc = []

    if total_core_points > 0:
        point_overlay_desc.append("核心点")
    if tsp_tour_result:
        point_overlay_desc.append("TSP骨架路径")
    overlay_suffix = " + ".join(point_overlay_desc)
    print(f"  - grid_map_visualization.png （栅格地图{(' + ' + overlay_suffix) if overlay_suffix else ''}）")
    print(f"  - map_structure.txt （水域层级结构）")
    if tsp_tour_result:
        print(f"  - core_points_tsp_path.txt （TSP访问顺序）")
        print(f"  - core_points_path.txt （核心点路径详情）")
    if SHOW_COVERAGE_SKELETON_MAP:
        print(f"  - coverage_skeleton_map.png （覆盖路径-骨架路径图）")
    if SHOW_COVERAGE_PATH_MAP:
        print(f"  - coverage_path_map.png （覆盖路径生成可视化地图）")
    elapsed = time.perf_counter() - t_start
    if elapsed >= 3600:
        h, r = divmod(elapsed, 3600)
        m, s = divmod(r, 60)
        duration_str = f"{int(h)} 小时 {int(m)} 分 {s:.1f} 秒"
    elif elapsed >= 60:
        m, s = divmod(elapsed, 60)
        duration_str = f"{int(m)} 分 {s:.1f} 秒"
    else:
        duration_str = f"{elapsed:.1f} 秒"
    print(f"\n本次运行时长: {duration_str}")
    print("="*80)
    

