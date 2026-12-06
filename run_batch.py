#!/usr/bin/env python3
"""Versioned ablation runner; edit the selection below or use --help.

No algorithm implementation lives here. Each episode starts the existing launcher.
Start poses are local geometry-checked positions, not author-published coordinates.
Results stay outside the repository. --preview never starts Docker or writes results.
"""
import argparse
import csv
import datetime
import hashlib
import json
import os
from pathlib import Path
import shlex
import shutil
import signal
import subprocess
import sys
import threading
import time

import math

# ==================== 用户配置：默认 12 轮 ====================
# 本批次要运行的实验
SELECT_SCENES = ['RetroNeighborhood']
SELECT_TASK_TYPES = ['I']

SELECT_TASKS = {
    'RetroNeighborhood': ['house'],
}

SELECT_STARTS = ['P1', 'P2', 'P3']
SELECT_VARIANTS = ['full', 'voxel', 'ray', 'voxel-ray']

SEED = 17
EPISODE_SECONDS = 1800
EPISODE_WALL_TIMEOUT = 21600
HEADLESS = True  # False: server 桌面显示 Isaac 和 RViz；True: 只保留 RViz
MAX_ATTEMPTS = 3  # 每个组合总尝试次数（包含首次）；仍无效则跳过
# ============================================================

tasks = {
    'ConstructionSite': ['blue tarp', 'orange towercrane', 'cabling winches', 'biotoilet'],
    'FireAcademy': ['water tower', 'radio tower', 'green container', 'fuel tank'],
    'RetroNeighborhood': ['blue container', 'bus stop', 'yellow car', 'house'],
    'AbandonedFactory': ['white silo', 'water tower', 'pipe', 'building'],
}
tasks_ii = {
    'ConstructionSite': ['orange towercrane, forklift', 'construction lift, asphalt roller', 'blue tarp, biotoilet, yellow towercrane'],
    'FireAcademy': ['water tower, fuel tank', 'radio tower, blue container', 'red container, water tower'],
    'RetroNeighborhood': ['bus stop, blue container', 'red container, yellow car, billboard', 'tunnel, blue container, red car'],
    'AbandonedFactory': ['water tower, pipe', 'white silo, building', 'building, pipe'],
}
variants = ['full', 'voxel', 'ray', 'voxel-ray']

# 起点与来源哈希；不依赖 ~/.cache/raven/ablation-type-I-prep。
# no_policy_run 指选点未使用策略表现/得分，不代表后续没有做导航短测。
# 原碰撞扫描会漏掉可见建筑；修订点另记可见网格检查与飞行验收状态。
START_CHECKS = {'ConstructionSite': {'scene': 'ConstructionSite',
                      'passed': True,
                      'validation': 'initial_collision_survey_with_per_start_visible_mesh_revisions',
                      'report_scope': 'report_sha256 and criteria describe the initial survey; revised starts have separate evidence below',
                      'no_target_annotations_used': True,
                      'no_policy_run': True,
                      'criteria': {'grid_step_m': 5,
                                   'grid_radius_m': 40,
                                   'flatness_m': 0.12,
                                   'minimum_normal_z': 0.97,
                                   'clearance_half_width_m': 0.6,
                                   'takeoff_column_height_m': 6,
                                   'minimum_start_separation_m': 20},
                      'meters_per_unit': 1.0,
                      'colliders': 682,
                      'starts': [{'pose': [-35, -6.5, -0.23000001192092895, 0.0, 0.0, 0.0, 1.0],
                                  'ground_height_range_m': [-0.30000001192092896, -0.30000001192092896],
                                  'collision_paths': ['/World/stage/stage/ConstructionSite/Land/Landscape2/Landscape2'],
                                  'start_id': 'P1',
                                  'provenance': 'deterministic local geometry selection; not paper-author '
                                                'coordinates'},
                                 {'pose': [10, -41.5, -0.23000001192092895, 0.0, 0.0, 0.0, 1.0],
                                  'ground_height_range_m': [-0.30000001192092896, -0.30000001192092896],
                                  'collision_paths': ['/World/stage/stage/ConstructionSite/Land/Landscape2/Landscape2'],
                                  'start_id': 'P2',
                                  'provenance': 'deterministic local geometry selection; not paper-author '
                                                'coordinates'},
                                 {'pose': [34, -4, -0.22729, 0.0, 0.0, 0.0, 1.0],
                                  'ground_height_range_m': [-0.3, -0.29729],
                                  'start_id': 'P3',
                                  'pose_revision': 'outdoor-v3-20261206',
                                  'previous_pose': [-10, 33.5, -0.23000001192092895, 0.0, 0.0, 0.0, 1.0],
                                  'revision_reason': 'Previous P3 was inside Building01, below visible floor at world z=3.20576 m',
                                  'provenance': 'outdoor road selected from visible scene geometry, without target annotations or policy scores; not author coordinates',
                                  'geometry_validation': {
                                      'method': 'visible USD mesh projection and vertical triangle intersections',
                                      'sample_offsets_xy_m': [[0, 0], [-0.6, -0.6], [-0.6, 0.6], [0.6, -0.6], [0.6, 0.6]],
                                      'no_overhead_surface_below_world_z_m': 200,
                                      'approx_open_sky_clearance_m': 4.94,
                                      'probe_sha256': 'db97730a259189e8e8e9f77f96f286495e42e787c1b14f4e4314865272725a65'},
                                  'navigation_validation': {
                                      'status': 'not_passed',
                                      'reason': '2026-12-06 short test: takeoff not confirmed; MAVROS odometry jumps, clock pauses and FCU disconnects. Not an algorithm result.'}}],
                      'report_sha256': 'f405581539bc41aa7babd07a050157eb5cc40f3920c55bc17f6bdde5bb5c60e9',
                      'scene_usd_sha256': 'd07b04097b7f1d75f99c6a411c86c66be5aa380757ad618e41c82e607065185c'},
 'FireAcademy': {'scene': 'FireAcademy',
                 'passed': True,
                 'validation': 'collision_geometry_only',
                 'no_target_annotations_used': True,
                 'no_policy_run': True,
                 'criteria': {'grid_step_m': 5,
                              'grid_radius_m': 40,
                              'flatness_m': 0.12,
                              'minimum_normal_z': 0.97,
                              'clearance_half_width_m': 0.6,
                              'takeoff_column_height_m': 6,
                              'minimum_start_separation_m': 20},
                 'meters_per_unit': 1.0,
                 'colliders': 4,
                 'starts': [{'pose': [25.7,
                                      11.5,
                                      -0.40230517864227294,
                                      0.0,
                                      0.0,
                                      -0.930532416857238,
                                      0.3662095317954291],
                             'ground_height_range_m': [-0.5539402961730957, -0.47230517864227295],
                             'collision_paths': ['/World/stage/stage/Ds/Ds_001'],
                             'start_id': 'P1',
                             'provenance': 'deterministic local geometry selection; not paper-author coordinates'},
                            {'pose': [-14.3,
                                      -28.5,
                                      -0.5842544364929199,
                                      0.0,
                                      0.0,
                                      -0.930532416857238,
                                      0.3662095317954291],
                             'ground_height_range_m': [-0.7275891304016113, -0.6542544364929199],
                             'collision_paths': ['/World/stage/stage/Ds/Ds_001'],
                             'start_id': 'P2',
                             'provenance': 'deterministic local geometry selection; not paper-author coordinates'},
                            {'pose': [-9.3,
                                      6.5,
                                      0.5376003456115723,
                                      0.0,
                                      0.0,
                                      -0.930532416857238,
                                      0.3662095317954291],
                             'ground_height_range_m': [0.39526277780532837, 0.46760034561157227],
                             'collision_paths': ['/World/stage/stage/Ds/Ds_001'],
                             'start_id': 'P3',
                             'provenance': 'deterministic local geometry selection; not paper-author '
                                           'coordinates'}],
                 'report_sha256': '03196855150b710191fe655436b0af0f6483cb84dfaeeff91efaf859ca551e35',
                 'scene_usd_sha256': '242dafc6f6315d1de9ac1f6023f1c931f11410aa27dde8345d2a45808e8db252'},
 'RetroNeighborhood': {'scene': 'RetroNeighborhood',
                       'passed': True,
                       'validation': 'collision_geometry_only',
                       'no_target_annotations_used': True,
                       'no_policy_run': True,
                       'criteria': {'grid_step_m': 5,
                                    'grid_radius_m': 40,
                                    'flatness_m': 0.12,
                                    'minimum_normal_z': 0.97,
                                    'clearance_half_width_m': 0.6,
                                    'takeoff_column_height_m': 6,
                                    'minimum_start_separation_m': 20},
                       'meters_per_unit': 1.0,
                       'colliders': 4280,
                       'starts': [{'pose': [0, 0, 0.06999999999987216, 0.0, 0.0, 0.0, 1.0],
                                   'ground_height_range_m': [-1.2791484993619762e-13, -1.278413681339574e-13],
                                   'collision_paths': ['/World/stage/stage/Neighborhood/Ground/SM_House_01_Lot27/SM_House_01_Lot'],
                                   'start_id': 'P1',
                                   'provenance': 'deterministic local geometry selection; not paper-author '
                                                 'coordinates'},
                                  {'pose': [40, 40, 0.06999999999987204, 0.0, 0.0, 0.0, 1.0],
                                   'ground_height_range_m': [-1.2804179645806851e-13, -1.279683146558283e-13],
                                   'collision_paths': ['/World/stage/stage/Neighborhood/Ground/SM_House_01_Lot68/SM_House_01_Lot'],
                                   'start_id': 'P2',
                                   'provenance': 'deterministic local geometry selection; not paper-author '
                                                 'coordinates'},
                                  {'pose': [-40, 40, 0.06999999999987204, 0.0, 0.0, 0.0, 1.0],
                                   'ground_height_range_m': [-1.2804179645806851e-13, -1.279683146558283e-13],
                                   'collision_paths': ['/World/stage/stage/Neighborhood/Ground/SM_House_01_Lot104/SM_House_01_Lot'],
                                   'start_id': 'P3',
                                   'provenance': 'deterministic local geometry selection; not paper-author '
                                                 'coordinates'}],
                       'report_sha256': 'f64e023eaab77a0c3090e9fa2383da2d548ede03a21409d051f19fe53f3c58c3',
                       'scene_usd_sha256': 'c3a5beba7d15e56d9750e6f442d9ccd235ded882840ff5421b86637965979e5d'},
 'AbandonedFactory': {'scene': 'AbandonedFactory',
                      'passed': True,
                      'validation': 'initial_collision_survey_with_per_start_visible_mesh_revisions',
                      'report_scope': 'report_sha256 and criteria describe the initial survey; revised starts have separate evidence below',
                      'no_target_annotations_used': True,
                      'no_policy_run': True,
                      'criteria': {'grid_step_m': 5,
                                   'grid_radius_m': 40,
                                   'flatness_m': 0.12,
                                   'minimum_normal_z': 0.97,
                                   'clearance_half_width_m': 0.6,
                                   'takeoff_column_height_m': 6,
                                   'minimum_start_separation_m': 20},
                      'meters_per_unit': 1.0,
                      'colliders': 108,
                      'starts': [{'pose': [7.57, -5.5, 0.6080991101264954, 0.0, 0.0, 0.0, 1.0],
                                  'ground_height_range_m': [0.5380990505218506, 0.5380991101264954],
                                  'collision_paths': ['/World/stage/stage/AbandonedFactory/MergedMeshes/merged_38'],
                                  'start_id': 'P1',
                                  'provenance': 'deterministic local geometry selection; not paper-author '
                                                'coordinates'},
                                 {'pose': [-2.43, 34.5, 0.6081, 0.0, 0.0, 0.0, 1.0],
                                  'ground_height_range_m': [0.5381, 0.5381],
                                  'start_id': 'P2',
                                  'pose_revision': 'outdoor-v3-20261206',
                                  'previous_pose': [-32.43, -45.5, 0.6080991101264954, 0.0, 0.0, 0.0, 1.0],
                                  'revision_reason': 'Previous P2 was under the merged_11 roof at world z=29.32898 m; the first replacement was also under a roof and withdrawn',
                                  'provenance': 'outdoor aisle connected to P1 selected from visible scene geometry, without target annotations or policy scores; not author coordinates',
                                  'geometry_validation': {
                                      'method': 'visible USD mesh projection and vertical triangle intersections',
                                      'sample_offsets_xy_m': [[0, 0], [-0.6, -0.6], [-0.6, 0.6], [0.6, -0.6], [0.6, 0.6]],
                                      'no_overhead_surface_below_world_z_m': 200,
                                      'approx_open_sky_clearance_m': 5.6,
                                      'probe_sha256': '6074384252707285c07e108402ae3ec5b5ddd5547e1fd35c3d416065a9e43744'},
                                  'navigation_validation': {'status': 'not_tested'}},
                                 {'pose': [-27.43, 34.5, 0.6080991101264954, 0.0, 0.0, 0.0, 1.0],
                                  'ground_height_range_m': [0.5380991101264954, 0.5380991101264954],
                                  'collision_paths': ['/World/stage/stage/AbandonedFactory/MergedMeshes/merged_38'],
                                  'start_id': 'P3',
                                  'provenance': 'deterministic local geometry selection; not paper-author '
                                                'coordinates'}],
                      'report_sha256': '5311512c64ca2b7eedf6ffe715b9e0b280fea95ff05cce289337873ff56facf6',
                      'scene_usd_sha256': 'c6d12e6ca061145daf7e95169446880ccfa8ce2661572a9a92d48f7e20539e16'}}

parser = argparse.ArgumentParser(description=__doc__)
parser.add_argument('--root', type=Path, default=Path(__file__).resolve().parent)
parser.add_argument('--output', type=Path, default=None, help='默认 ~/nagisa/raven-experiments/ablation-时间戳')
parser.add_argument('--scenes', nargs='+', choices=list(tasks), default=SELECT_SCENES)
parser.add_argument('--task-types', nargs='+', choices=['I', 'II'], default=SELECT_TASK_TYPES)
parser.add_argument('--tasks', nargs='+', help='每项任务分别加引号；多类别任务在同一引号内用逗号分隔')
parser.add_argument('--starts', nargs='+', choices=['P1', 'P2', 'P3'], default=SELECT_STARTS)
parser.add_argument('--variants', nargs='+', choices=variants, default=SELECT_VARIANTS)
parser.add_argument('--all', action='store_true', help='显式选择完整 I+II、四场景、三起点、四消融共 336 轮')
parser.add_argument('--seed', type=int, default=SEED)
parser.add_argument('--episode-seconds', type=float, default=EPISODE_SECONDS)
parser.add_argument('--episode-wall-timeout', type=float, default=EPISODE_WALL_TIMEOUT)
parser.add_argument('--preview', action='store_true', help='输出完整计划；不启动或停止实验')
parser.add_argument('--headless', action='store_true', default=HEADLESS, help='不显示 Isaac 观察窗口；保留传感器与 RViz')
parser.add_argument('--limit-runs', type=int, help='筛选完成后，只执行前 N 轮')
parser.add_argument('--resume-from', type=Path, help='严格检查来源；旧结果不重新标记为当前配置')
parser.add_argument('--resume-in-place', action='store_true', help='在 --resume-from 同一目录续跑，保留有效结果')
parser.add_argument('--consolidate-results', action='store_true', help='将复用的有效结果完整复制到本批次目录，保留原始来源')
retry_options = parser.add_mutually_exclusive_group()
retry_options.add_argument('--retry-invalid', dest='retry_invalid', action='store_true', help='异常记录清理后重试当前组合（默认），达到尝试上限则标记跳过')
retry_options.add_argument('--no-retry-invalid', dest='retry_invalid', action='store_false', help='保留旧的异常停止/跳过行为')
parser.set_defaults(retry_invalid=True)
parser.add_argument('--max-attempts', type=int, default=MAX_ATTEMPTS, help='每个组合最多尝试次数，包含首次及同目录续跑前的尝试，默认 3')
parser.add_argument('--retry-delay-seconds', type=float, default=30, help='重试退避初始秒数，逐步增加至最多 300 秒')
parser.add_argument('--resume-runtime-fixes', action='store_true', help='显式保留旧版本有效记录；只允许已列明的设备分配/空候选/清理兼容修复，分开统计版本')
parser.add_argument('--continue-on-review', action='store_true',
    help='导航待复核轮次保留为无效，清理成功后继续；不改变算法或有效成绩判定')
opts = parser.parse_args()
if opts.max_attempts < 1:
    parser.error('--max-attempts 必须为正整数')
if opts.all:
    if opts.tasks:
        parser.error('--all 不能与 --tasks 同时使用')
    opts.scenes, opts.task_types = list(tasks), ['I', 'II']
    opts.starts, opts.variants = ['P1', 'P2', 'P3'], variants[:]
for label, selected, allowed in [
        ('scenes', opts.scenes, tasks), ('task-types', opts.task_types, ['I', 'II']),
        ('starts', opts.starts, ['P1', 'P2', 'P3']), ('variants', opts.variants, variants)]:
    if not selected or set(selected) - set(allowed) or len(selected) != len(set(selected)):
        parser.error('--' + label + ' / SELECT_* 必须是有效且不重复的非空列表')
for value, label in [(opts.episode_seconds, 'episode-seconds'), (opts.episode_wall_timeout, 'episode-wall-timeout'), (opts.retry_delay_seconds, 'retry-delay-seconds')]:
    if not math.isfinite(value) or value <= 0:
        parser.error('--' + label + ' 必须是有限正数')
if not 0 <= opts.seed < 2**32:
    parser.error('--seed 必须位于 [0, 2**32)')
root = opts.root.expanduser().resolve()
if opts.output is None:
    opts.output = Path.home() / 'nagisa' / 'raven-experiments' / ('ablation-' + datetime.datetime.now().strftime('%Y%m%d_%H%M%S_%f'))
opts.output = opts.output.expanduser().resolve()
if opts.resume_in_place and (not opts.resume_from or opts.output != opts.resume_from.expanduser().resolve()):
    parser.error('--resume-in-place 要求 --output 与 --resume-from 指向同一个批次目录')
if opts.output.is_relative_to(root):
    parser.error('实验数据目录必须位于仓库外，避免把结果提交到 Git')
stop_marker = opts.output.parent / ('STOP-' + opts.output.name)
sys.dont_write_bytecode = True
sys.path.insert(0, str(root))
import launch_raven_console as launch
import raven_experiment_recorder as records

# A CLI scene override uses its task catalog unless --tasks is also specified.
selection_changed = any(a == '--scenes' or a.startswith('--scenes=') or a == '--task-types' or a.startswith('--task-types=') for a in sys.argv[1:])
requested_tasks = {}
for scene in opts.scenes:
    available = []
    for kind, catalog in [('I', tasks), ('II', tasks_ii)]:
        if kind in opts.task_types:
            available.extend(catalog[scene])
    requested = opts.tasks if opts.tasks is not None else (available if opts.all or selection_changed else SELECT_TASKS.get(scene, available))
    if not requested or set(requested) - set(available):
        parser.error(f'{scene}: 未知任务或任务类型不匹配: {requested}; 可选: {available}')
    requested_tasks[scene] = set(requested)

behavior_classes = {
    'full': 'VoxelBehavior,RayBehavior,LvlmBehavior,FrontierBehavior',
    'voxel': 'VoxelBehavior,FrontierBehavior',
    'ray': 'RayBehavior,FrontierBehavior',
    'voxel-ray': 'VoxelBehavior,RayBehavior,FrontierBehavior',
}
base = subprocess.check_output(['bash', '-c',
    'source "$1" --source-config; printf "%s\\0" "${args[@]}"',
    'raven-batch', str(root/'run_raven_experiment.sh')]).decode().split('\0')[:-1]
# Read the same value used by the single-run launcher; do not duplicate its default.
waypoint_radius = float(base[base.index('--waypoint-radius') + 1])
checks, plans = {}, []
for task_type, scene_tasks in (('I', tasks), ('II', tasks_ii)):
    if task_type not in opts.task_types:
        continue
    for scene, queries in scene_tasks.items():
        if scene not in opts.scenes:
            continue
        queries = [q for q in queries if q in requested_tasks[scene]]
        if not queries:
            continue
        report = START_CHECKS[scene]
        assert report['passed'] and len(report['starts']) == 3, scene
        assert report['no_target_annotations_used'] and report['no_policy_run'], scene
        checks[scene] = report
        for start in report['starts']:
            if start['start_id'] not in opts.starts:
                continue
            index = int(start['start_id'][1:])
            for query in queries:
                for variant in opts.variants:
                    task_slug = query.replace(' ', '_').replace(',', '+')
                    run_name = f'{len(plans)+1:03d}-{task_type}-{scene}-{start["start_id"]}-{task_slug}-{variant}'
                    overrides = ['--env', scene, '--task', query, '--task-type', task_type,
                        '--ablation', variant, '--repeat-index', str(index), '--seed', str(opts.seed),
                        '--episode-seconds', str(opts.episode_seconds), '--episode-wall-timeout', str(opts.episode_wall_timeout),
                        '--log-dir', str(opts.output/run_name)]
                    if opts.headless:
                        overrides.append('--low-vram')
                    for key, value in zip(('x','y','z','qx','qy','qz','qw'), start['pose']):
                        overrides += ['--'+key, str(value)]
                    args = launch.arguments(base+overrides)
                    assert args.episode_seconds == opts.episode_seconds and args.episode_wall_timeout == opts.episode_wall_timeout
                    assert args.goal_radius == 6 and args.waypoint_radius == waypoint_radius
                    assert args.auto_takeoff and args.auto_plan and args.restart
                    assert not args.disable_macvo and args.keep_random_walk and not args.comparison and args.low_vram == opts.headless
                    assert args.lvlm == (variant == 'full')
                    goals, annotation, digest = records.load_goals(scene, query, args.pose)
                    plans.append(dict(run_name=run_name, scene=scene, task=query, task_type=task_type,
                        variant=variant, start_id=start['start_id'], repeat_index=index,
                        pose=args.pose, pose_revision=start.get('pose_revision', 'initial-collision-survey'),
                        seed=args.seed, target_count=len(goals),
                        macvo_enabled=True, random_walk_enabled=True,
                        annotation_file=annotation, annotation_sha256=digest,
                        command=['bash', str(root/'run_raven_experiment.sh'), *overrides]))
if not plans:
    parser.error('没有匹配的实验，请检查选择参数')
if opts.limit_runs is not None:
    assert opts.limit_runs > 0
    plans = plans[:opts.limit_runs]
sources = ['run_batch.py', 'run_raven_experiment.sh', 'launch_raven_console.py', 'raven_experiment_recorder.py',
    'RayFronts/rayfronts/utils.py',
    'RayFronts/rayfronts/behavior_manager.py', 'RayFronts/run_mapping_server_rosnode.sh',
    'RayFronts/rayfronts/behaviors/voxel_behavior.py', 'RayFronts/rayfronts/behaviors/ray_behavior.py',
    'RayFronts/rayfronts/behaviors/frontier_behavior.py', 'RayFronts/rayfronts/behaviors/lvlm_behavior.py',
    'RayFronts/rayfronts/mapping_server_rosnode.py', 'RayFronts/rayfronts/visualizers/ros.py',
    'LVLM/internvl3.py', 'AirStack/.env',
    'AirStack/robot/ros_ws/src/robot_bringup/launch/sim.launch.xml',
    'AirStack/robot/ros_ws/src/autonomy/3_local/b_planners/droan_gl/src/gl_interface.cpp',
    'AirStack/robot/ros_ws/src/autonomy/3_local/b_planners/droan_gl/include/droan_gl/gl_interface.hpp',
    'AirStack/simulation/isaac-sim/extensions/PegasusSimulator/extensions/pegasus.simulator/pegasus/simulator/ogn/api/spawn_zed_camera.py',
    'AirStack/simulation/isaac-sim/extensions/PegasusSimulator/extensions/pegasus.simulator/pegasus/simulator/logic/vehicles/vehicle.py',
    'AirStack/simulation/isaac-sim/extensions/PegasusSimulator/extensions/pegasus.simulator/pegasus/simulator/logic/vehicles/multirotor.py',
    *('AirStack/simulation/isaac-sim/launch_scripts/'+s+'_Launch.py' for s in checks),
    *('RayFronts/rayfronts/annotations/'+s+'.json' for s in checks),
    *('AirStack/scenes/'+s+'/.raven-offline/resource_status.json' for s in checks)]
def sha(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()
hashes = {name: sha(root/name) for name in sources}
for scene, report in checks.items():
    if records.scene_resource_status(scene).get('source_usd_sha256') != report['scene_usd_sha256']:
        raise RuntimeError('场景资源与已检查起点版本不符: ' + scene)
carried = {}
previous_attempts = {}
previous = None
resume_source_changes = {}
if opts.resume_from:
    previous_dir = opts.resume_from.resolve()
    previous = json.loads((previous_dir/'manifest.json').read_text())
    runtime_fix_sources = {'launch_raven_console.py', 'RayFronts/rayfronts/behaviors/frontier_behavior.py',
        *('AirStack/simulation/isaac-sim/launch_scripts/'+s+'_Launch.py' for s in checks)}
    for name, digest in previous['source_sha256'].items():
        if name != 'run_batch.py' and hashes.get(name) != digest:
            if not opts.resume_runtime_fixes or name not in runtime_fix_sources:
                raise RuntimeError('Cannot carry results across changed source: '+name)
            resume_source_changes[name] = dict(previous=digest, current=hashes.get(name))
    for scene, old_check in previous['starts'].items():
        if scene in checks and old_check != checks[scene]:
            raise RuntimeError('Cannot carry results across changed starts: '+scene)
    for key, expected in dict(episode_seconds=opts.episode_seconds,
            episode_wall_timeout_s=opts.episode_wall_timeout,
            goal_radius_m=6, waypoint_radius_m=waypoint_radius, seed=opts.seed).items():
        if previous.get(key) != expected:
            raise RuntimeError('Cannot carry results across changed setting: '+key)
    if previous.get('runtime_profile', {}).get('headless') != opts.headless:
        raise RuntimeError('Cannot carry results across changed display configuration')
    def episode_key(plan):
        return json.dumps({k: plan[k] for k in
            ('scene','task','task_type','variant','pose','seed','annotation_sha256','target_count')},
            sort_keys=True)
    current_plans = {episode_key(plan): plan for plan in plans}
    old_plans = {plan['run_name']: plan for plan in previous['plans']}
    for row in json.loads((previous_dir/'summary.json').read_text()):
        if opts.resume_in_place:
            old_plan = old_plans.get(row['run_name'])
            if old_plan is not None:
                current_plan = current_plans.get(episode_key(old_plan))
                if current_plan is not None:
                    previous_attempts[current_plan['run_name']] = dict(
                        attempt_count=row.get('attempt_count', int(row.get('exit_code') is not None)),
                        retry_count=row.get('retry_count', 0) + int(opts.retry_invalid and
                            not row.get('valid_episode') and row.get('exit_code') is not None and
                            row.get('status') != 'skipped_retry_limit'),
                        failure_detail=row.get('failure_detail') if not row.get('valid_episode') else None)
        if not row.get('valid_episode'):
            continue
        old_name = row['run_name']
        plan = current_plans.get(episode_key(old_plans[old_name]))
        if plan is None:
            continue
        result_path = Path(row.get('result_file') or previous_dir/old_name/'result.json')
        old_digest = previous.get('continuation',{}).get('result_sha256',{}).get(old_name)
        if old_digest:
            assert sha(result_path) == old_digest, 'Carried result was modified: '+str(result_path)
        result = json.loads(result_path.read_text())
        assert result.get('cleanup_ok') is True and result['status'] in ('all_goals_reached','budget_exhausted')
        assert all(result[k] == previous[k] for k in ('episode_seconds','episode_wall_timeout_s','goal_radius_m','waypoint_radius_m'))
        assert all(result[k] == plan[k] for k in ('scene','task','task_type','variant','pose','seed','annotation_sha256','target_count'))
        carried[plan['run_name']] = dict(row, run_name=plan['run_name'], result_file=str(result_path),
            source_run_name=row.get('source_run_name',old_name),
            source_batch=row.get('source_batch',str(previous_dir)),
            runtime_profile_id=row.get('runtime_profile_id','legacy-'+result_path.parent.parent.name),
            sensor_validation=row.get('sensor_validation','see original session records'))

manifest = dict(created_at=datetime.datetime.now(datetime.timezone.utc).isoformat(),
    experiment_type='ablation', task_types=opts.task_types, total_runs=len(plans), plans=plans,
    starts=checks, source_sha256=hashes, runner_sha256=sha(__file__),
    episode_seconds=opts.episode_seconds, goal_radius_m=6, waypoint_radius_m=waypoint_radius,
    episode_wall_timeout_s=opts.episode_wall_timeout, data_timeout_s=60, auto_timeout_s=900,
    paper='https://arxiv.org/html/2509.23563v1', paper_exact_reproduction=False,
    pose_provenance='local geometry selection; see per-start revisions; author coordinates unavailable',
    pose_validation='geometry evidence and navigation validation recorded separately per start; geometry is not completed flight validation',
    task_aliases={'bio toilet':'biotoilet'},
    scoring='Progress K/M, odometry estimate to oriented annotation box <= 6m',
    ppl=None, collision_certified_success=None,
    method='raven', behavior_classes=behavior_classes, seed=opts.seed,
    macvo_enabled=True, random_walk_enabled=True,
    scene_resources={s: records.scene_resource_status(s) for s in checks},
    runtime_profile={'active_gpu':'explicit free-memory-based assignment recorded in each session', 'RAVEN_SIM_MULTI_GPU':'0', 'headless':opts.headless, 'isaac_cpu_limit':None, 'pegasus_cpu_io':'cached NumPy physics tensors and batched wrenches', 'physics_fabric':True, 'physics_worker_threads':0, 'planner_opengl':'NVIDIA EGL', 'observer':'RViz retained; Isaac viewport absent only with --headless'},
    sensor_validation='Stereo readiness plus planner heartbeat; actual local trajectory messages and spatial displacement required for execution confirmation; persistent no-trajectory hover stops for review',
    continuation=dict(runtime_fix_source_changes=resume_source_changes, previous_batch=str(opts.resume_from.resolve()) if opts.resume_from else None,
        carried_run_names=list(carried), previous_manifest_sha256=sha(opts.resume_from/'manifest.json') if opts.resume_from else None,
        result_sha256={name:sha(row['result_file']) for name,row in carried.items()},
        newly_tracked_sources=sorted(set(hashes)-set(previous['source_sha256'])) if previous else [],
        note='Carried results retain their original source and execution profile. Group statistics separate profiles; old runs are not relabeled as having used this performance fix.'),
    budget_provenance='Local configured simulation budget and wall watchdog, not author-published values; 600-second prefix also recorded when available',
    tasks_provenance='Paper appendix Table A.3, bio toilet annotation alias biotoilet',
    continue_on_review=opts.continue_on_review,
    retry_policy=dict(enabled=opts.retry_invalid, max_attempts=opts.max_attempts if opts.retry_invalid else 1,
        on_limit='skip_invalid_and_continue',
        discard_invalid_episode_files=opts.retry_invalid, initial_delay_s=opts.retry_delay_seconds,
        maximum_delay_s=300, successful_partial_budget_results_are_not_retried=True),
    execution=('one isolated episode at a time; reset scene/map and use identical settings on every retry; '
        'verify cleanup before deleting invalid attempt files; retry up to the attempt limit then skip; retain valid partial/zero scores; '
        'preserve attempt counts and original provenance' if opts.retry_invalid else
        'one isolated episode at a time; retain invalid episodes; continue only after verified cleanup; '
        'navigation-review continuation is explicit; halt on 3 consecutive infrastructure/validation failures'))
if opts.preview:
    print(json.dumps(manifest, ensure_ascii=False, indent=2))
    raise SystemExit(0)

for name in ('isaac-sim','airstack-robot-1','rayfronts_container','lvlm_container'):
    check=subprocess.run(['docker','inspect','--format','{{.State.Running}}',name],capture_output=True,text=True)
    assert check.returncode != 0 or check.stdout.strip() != 'true', 'Unexpected active experiment: '+name
lock = launch.open_run_lock()
opts.output.mkdir(parents=True, exist_ok=opts.resume_in_place)
if opts.resume_in_place:
    # Preserve the former manifest in the same file, including old runtime hashes.
    manifest['continuation']['previous_manifest'] = previous
if opts.consolidate_results:
    for name, row in carried.items():
        source = Path(row['result_file']).resolve().parent
        target = opts.output/name
        if source != target.resolve():
            if target.exists() or target.is_symlink():
                # A prior import may have finished just before a batch interruption.
                source_files = {p.relative_to(source): p for p in source.rglob('*') if p.is_file()}
                target_files = {p.relative_to(target): p for p in target.rglob('*') if p.is_file()}
                if (target.is_symlink() or source_files.keys() != target_files.keys() or
                        any(sha(p) != sha(target_files[name]) for name,p in source_files.items())):
                    raise RuntimeError('Refusing to overwrite an existing result directory: '+str(target))
            else:
                staging = opts.output/('.import-'+name)
                if staging.is_symlink():
                    raise RuntimeError('Unexpected import symlink: '+str(staging))
                if staging.exists():
                    shutil.rmtree(staging)
                shutil.copytree(source, staging)
                assert sha(staging/'result.json') == manifest['continuation']['result_sha256'][name]
                staging.rename(target)
            row['origin_result_file'] = row.get('origin_result_file') or str(source/'result.json')
            row['result_file'] = str(target/'result.json')
records.atomic_json(opts.output/'manifest.json', manifest)
(opts.output/'runner_snapshot.py').write_text(Path(__file__).read_text())
(opts.output/'batch.pid').write_text(str(os.getpid())+'\n')
rows=[dict(run_name=p['run_name'], source_run_name=p['run_name'], scene=p['scene'], task=p['task'], task_type=p['task_type'],
    origin_result_file=None, attempt_count=0, retry_count=0,
    start_id=p['start_id'], variant=p['variant'], seed=opts.seed,
    scene_resources=manifest['scene_resources'][p['scene']]['status'],
    status='not_run', valid_episode=False, observed_behavior=None, failure_detail=None, exit_code=None, reached_count=None,
    target_count=p['target_count'], progress=None, progress_600s=None, checkpoint_600_status=None, elapsed_sim_s=None,
    path_length_m=None, result_file=str(opts.output/p['run_name']/'result.json')) for p in plans]
for row in rows:
    row.update(source_batch=str(opts.output), runtime_profile_id=opts.output.name, sensor_validation='continuous stereo and local-planner health')
    row.update(previous_attempts.get(row['run_name'], {}))
    if row['run_name'] in carried:
        row.update(carried[row['run_name']])
        row['attempt_count'] = max(1, row['attempt_count'])
templates = {row['run_name']: dict(row) for row in rows if not row['valid_episode']}
def save():
    records.save_comparison_summary(opts.output, rows)
    grouped={}
    for row in rows:
        key=(row['task_type'],row['scene'],row['variant'],row['runtime_profile_id'])
        grouped.setdefault(key,[]).append(row)
    group_rows=[]
    for (kind,scene,variant,profile), group in grouped.items():
        valid=[r for r in group if r['valid_episode']]
        attempted=[r for r in group if r['exit_code'] is not None]
        prefix=[r['progress_600s'] for r in valid if r['checkpoint_600_status']=='available']
        group_rows.append(dict(task_type=kind,scene=scene,variant=variant,runtime_profile_id=profile,planned=len(group),
            attempted=len(attempted),valid=len(valid),invalid=len(attempted)-len(valid),
            pending=len(group)-len(attempted),
            skipped=sum(r['status']=='skipped_retry_limit' for r in group),
            mean_progress_valid_only=sum(r['progress'] for r in valid)/len(valid) if valid else None,
            mean_progress_600s_valid_only=sum(prefix)/len(prefix) if prefix else None,
            missing_resources=manifest['scene_resources'][scene]['status'],
            attempts_total=sum(r['attempt_count'] for r in group),
            retries_total=sum(r['retry_count'] for r in group),
            note=('Invalid attempt files are discarded; retry counts remain visible. Valid budget-exhausted partial/zero scores are retained.'
                if opts.retry_invalid else 'Invalid episodes remain explicitly reported, never converted to navigation failure or omitted from counts')))
    records.atomic_json(opts.output/'summary_by_group.json', group_rows)
    records.atomic_json(opts.output/'batch_status.json', dict(
        updated_at=datetime.datetime.now(datetime.timezone.utc).isoformat(), pid=os.getpid(),
        completed=sum(r['valid_episode'] for r in rows), attempted=sum(r['exit_code'] is not None for r in rows),
        failed=sum(r['exit_code'] is not None and not r['valid_episode'] for r in rows), total=len(rows),
        skipped=sum(r['status']=='skipped_retry_limit' for r in rows),
        attempts_total=sum(r['attempt_count'] for r in rows), retries_total=sum(r['retry_count'] for r in rows),
        current_run=current, state=batch_state, error=error, stop_marker=str(stop_marker)))
child=None
current=None
batch_state='running'
error=None
save()
def interrupted(signum, frame):
    raise KeyboardInterrupt
signal.signal(signal.SIGTERM, interrupted)

def retry_wait(seconds):
    deadline = time.monotonic() + seconds
    while time.monotonic() < deadline:
        if stop_marker.exists():
            raise KeyboardInterrupt
        time.sleep(min(1, max(0, deadline-time.monotonic())))

def wait_until_containers_stopped():
    # Read-only verification: never kill another job or restart the Docker daemon.
    while True:
        pending = []
        for name in ('isaac-sim', 'airstack-robot-1', 'rayfronts_container', 'lvlm_container'):
            try:
                check = subprocess.run(['docker', 'inspect', name], capture_output=True, text=True, timeout=15)
                if check.returncode:
                    if 'No such object:' not in check.stderr and 'No such container:' not in check.stderr:
                        pending.append(name)
                    continue
                state = json.loads(check.stdout)[0]['State']
                if state['Running'] or state.get('Restarting') or state.get('Pid') != 0 or state.get('Status') not in ('exited','dead','created'):
                    pending.append(name)
            except (subprocess.TimeoutExpired, ValueError, KeyError, IndexError):
                pending.append(name)
        if not pending:
            return
        print('[WAIT-CLEANUP]', ','.join(pending), flush=True)
        retry_wait(10)

def discard_attempt(plan, row):
    if row['valid_episode']:
        raise RuntimeError('Refusing to discard a valid episode')
    directory = opts.output/plan['run_name']
    if directory.parent.resolve() != opts.output or directory.is_symlink():
        raise RuntimeError('Unsafe retry result path: '+str(directory))
    if Path(row['result_file']) != directory/'result.json':
        raise RuntimeError('Refusing to remove another batch result')
    if directory.exists():
        shutil.rmtree(directory)
    (opts.output/(plan['run_name']+'.launcher.log')).unlink(missing_ok=True)

def skip_exhausted(row):
    detail = row.get('failure_detail') or 'Previous attempts did not pass episode validation'
    row.update(status='skipped_retry_limit', valid_episode=False, exit_code=1,
               failure_detail=detail)
    print('[SKIP]', row['run_name'], 'attempts=', row['attempt_count'],
          'limit=', opts.max_attempts, 'reason=', detail, flush=True)

def execute_episode(plan, row):
    global child
    # Keep the first 128 KiB for failures before Console exists. Once started,
    # Console owns bounded component logs and the complete telemetry stream.
    launch_log=opts.output/(current+'.launcher.log')
    with launch_log.open('w') as output:
        child=subprocess.Popen(plan['command'],cwd=root,env=env,pass_fds=(lock.fileno(),),
            stdout=subprocess.PIPE,stderr=subprocess.STDOUT,start_new_session=True)
        def drain(pipe, target):
            remaining=128*1024
            for line in pipe:
                decoded=line.decode(errors='replace')
                if 'method=raven ablation=' in decoded and 'behaviors=' in decoded:
                    row['observed_behavior']=decoded.strip()
                if remaining:
                    data=line[:remaining]
                    try:
                        target.write(data.decode(errors='replace'));target.flush();remaining-=len(data)
                    except (OSError,ValueError):
                        remaining=0  # Continue draining during signal cleanup even if log was closed
            pipe.close()
        reader=threading.Thread(target=drain,args=(child.stdout,output),daemon=True)
        reader.start()
        while child.poll() is None:
            if stop_marker.exists(): raise KeyboardInterrupt
            try:child.wait(timeout=30)
            except subprocess.TimeoutExpired:
                path=Path(row['result_file'])
                result=json.loads(path.read_text()) if path.exists() else {}
                for key in ('status','reached_count','progress','elapsed_sim_s','path_length_m'):
                    if key in result:row[key]=result[key]
                print('[RUNNING]',current,result.get('status','starting'),
                      'sim=',result.get('elapsed_sim_s'),'K=',result.get('reached_count'),flush=True)
                save()
        row['exit_code']=child.returncode
        reader.join()
    child=None
    path=Path(row['result_file'])
    result=json.loads(path.read_text()) if path.is_file() else {}
    for key in ('status','reached_count','target_count','progress','elapsed_sim_s','path_length_m'):
        if key in result:row[key]=result[key]
    session_path=path.parent/'session.json'
    session=json.loads(session_path.read_text()) if session_path.is_file() else {}
    required=dict(scene=plan['scene'],task=plan['task'],task_type=plan['task_type'],variant=plan['variant'],
        pose=plan['pose'],seed=opts.seed,experiment_type='ablation',comparison=False,
        annotation_sha256=plan['annotation_sha256'],target_count=plan['target_count'],
        episode_seconds=opts.episode_seconds,episode_wall_timeout_s=opts.episode_wall_timeout,goal_radius_m=6,waypoint_radius_m=waypoint_radius,
        scene_resources=manifest['scene_resources'][plan['scene']],
        macvo_enabled=True, random_walk_enabled=True)
    matching=all(result.get(k)==v for k,v in required.items())
    log=path.parent/'RAYFRONTS.log'
    behavior='method=raven ablation='+plan['variant']+' behaviors='+behavior_classes[plan['variant']]
    actual_behavior=behavior in (row['observed_behavior'] or '') or any(behavior in line for part in path.parent.glob('RAYFRONTS.log*') for line in part.open(errors='replace'))
    row['valid_episode']=(row['exit_code']==0 and result.get('cleanup_ok') is True and matching and
        actual_behavior and session.get('simulator_execution',{}).get('multi_gpu') is False and
        result.get('required_sensor_streams') == list(records.NAVIGATION_SENSOR_KEYS) and
        all(result.get('navigation_sensor_health',{}).get(k,{}).get('valid') for k in records.NAVIGATION_SENSOR_KEYS) and
        result.get('navigation_execution',{}).get('confirmed') is True and
        session.get('simulator_execution',{}).get('headless') == opts.headless and
        'NVIDIA' in session.get('local_planner_execution',{}).get('opengl_renderer', '') and
        result.get('status') in ('all_goals_reached','budget_exhausted') and
        session.get('ground_truth_status')=='available' and not session.get('recording_errors') and
        session.get('counts',{}).get('odometry',0)>0 and (path.parent/'flight_overview.png').is_file())
    return result

consecutive_invalid=0
try:
    if opts.retry_invalid:
        wait_until_containers_stopped()
        for pending_plan, pending_row in zip(plans, rows):
            if not pending_row['valid_episode']:
                discard_attempt(pending_plan, pending_row)
    plan_index = 0
    while plan_index < len(plans):
        plan, row = plans[plan_index], rows[plan_index]
        if stop_marker.exists(): raise KeyboardInterrupt
        if plan['run_name'] in carried:
            plan_index += 1
            continue
        if opts.retry_invalid and row['attempt_count'] >= opts.max_attempts:
            current=plan['run_name']
            skip_exhausted(row)
            save()
            plan_index += 1
            continue
        marker=root/'AirStack/scenes'/plan['scene']/'.raven-offline/READY'
        scene_usd=marker.parent.parent/(plan['scene']+'_Export.usd')
        expected=manifest['scene_resources'][plan['scene']].get('source_usd_sha256')
        if expected and sha(scene_usd)!=expected:
            raise RuntimeError('Scene USD changed after audited resource check: '+plan['scene'])
        if not marker.is_file():
            raise RuntimeError('Scene not ready; remaining episodes stay not_run: '+plan['scene'])
        if any(sha(root/p)!=digest for p,digest in hashes.items()):
            raise RuntimeError('Frozen source changed; refusing mixed-version experiment cohort')
        current=plan['run_name']
        while shutil.disk_usage(opts.output).free < 30*1024**3:
            if not opts.retry_invalid:
                raise RuntimeError('Less than 30 GiB free; preserved results and stopped before next episode')
            batch_state='waiting_for_space';save()
            print('[WAIT-SPACE] Less than 30 GiB free; preserving valid results', flush=True)
            retry_wait(60)
        wait_until_containers_stopped()
        if opts.retry_invalid:
            # Also removes an incomplete attempt left by an interrupted batch.
            discard_attempt(plan, row)
        batch_state='running';row['status']='starting';row['attempt_count']+=1;save()
        print('[START]',current,plan['task'],flush=True)
        env=dict(os.environ,RAVEN_CONSOLE_LOCK_FD=str(lock.fileno()),PYTHONUNBUFFERED='1',RAVEN_SIM_MULTI_GPU='0')
        try:
            result = execute_episode(plan, row)
        except Exception as exc:
            if child is not None and child.poll() is None:
                child.send_signal(signal.SIGINT)
                child.wait()
            child = None
            result = {'detail': str(exc)}
            row.update(status='runner_error', exit_code=1, valid_episode=False,
                       failure_detail=str(exc))
        save()
        print('[END]',current,row['status'],'valid=',row['valid_episode'],flush=True)
        if not row['valid_episode']:
            row['failure_detail']=result.get('detail') or 'validation mismatch; inspect run records'
        review_continuation = opts.continue_on_review and row['status'] == 'navigation_review_required'
        infrastructure_failure = not row['valid_episode'] and not review_continuation and row['status'] not in ('flight_state_changed','mode_changed')
        consecutive_invalid = consecutive_invalid + 1 if infrastructure_failure else 0
        row['progress_600s'] = result.get('budget_checkpoint_600s',{}).get('progress') if row['valid_episode'] else None
        row['checkpoint_600_status'] = result.get('budget_checkpoint_600s',{}).get('status')
        save()
        if opts.retry_invalid and not row['valid_episode']:
            batch_state='waiting_for_cleanup';save()
            wait_until_containers_stopped()
            discard_attempt(plan, row)
            attempts, retries = row['attempt_count'], row['retry_count']+1
            detail = row['failure_detail']
            row.clear();row.update(templates[plan['run_name']])
            row.update(attempt_count=attempts, retry_count=retries, status='retry_wait', failure_detail=detail)
            if attempts >= opts.max_attempts:
                skip_exhausted(row)
                batch_state='running';save()
                plan_index += 1
                continue
            batch_state='retry_wait';save()
            delay = min(300, opts.retry_delay_seconds * 2**min(retries-1, 4))
            print('[RETRY]',current,'attempts=',attempts,'delay_s=',delay,flush=True)
            retry_wait(delay)
            continue
        if not result.get('cleanup_ok'):
            raise RuntimeError('Cleanup not confirmed; refusing overlapping experiments: '+str(Path(row['result_file']).parent))
        if ((row['status'] == 'navigation_review_required' and not opts.continue_on_review) or
                (row['status'] in ('all_goals_reached','budget_exhausted') and
                 result.get('navigation_execution',{}).get('confirmed') is not True)):
            row['failure_detail'] = result.get('detail') or 'Actual local trajectory plus displacement not confirmed'
            batch_state = 'review_required'
            error = row['failure_detail']
            save()
            break
        if consecutive_invalid >= 3:
            raise RuntimeError('Three consecutive infrastructure/validation failures; retained failures and halted for diagnosis')
        plan_index += 1
    else:
        batch_state='completed' if all(r['valid_episode'] for r in rows) else 'completed_with_failures'
except KeyboardInterrupt:
    batch_state='interrupted';error='User or signal interruption'
except Exception as exc:
    batch_state='failed';error=str(exc)
    print('[HALT]',error,flush=True)
finally:
    signal.signal(signal.SIGINT,signal.SIG_IGN)
    signal.signal(signal.SIGTERM,signal.SIG_IGN)
    if child is not None:
        if child.poll() is None:
            child.send_signal(signal.SIGINT)
            child.wait()
        row['exit_code']=child.returncode
        path=Path(row['result_file'])
        last=json.loads(path.read_text()) if path.is_file() else {}
        for key in ('status','reached_count','target_count','progress','elapsed_sim_s','path_length_m'):
            if key in last:row[key]=last[key]
        row['valid_episode']=False
        row['failure_detail']=error
    save()
    lock.close()
    print('[BATCH]',batch_state,opts.output,flush=True)
raise SystemExit(0 if batch_state in ('completed','completed_with_failures') else 1)
