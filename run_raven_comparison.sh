#!/usr/bin/env bash
# 独立算法对比入口；不调用/执行消融批处理，不修改算法参数。
# bash run_raven_comparison.sh --preview
# bash run_raven_comparison.sh --scenes ConstructionSite --task-types I --tasks 'blue tarp'
# bash run_raven_comparison.sh --methods frontier3d --starts P1 --foreground
# bash run_raven_comparison.sh --resume /absolute/path/to/comparison-batch
set -Eeuo pipefail

# ==================== 可直接修改，也可用命令行覆盖 ====================
SCENES=(ConstructionSite FireAcademy RetroNeighborhood AbandonedFactory)
TASK_TYPES=(I II III)                 # I 单类别多实例；II 多类别；III 先找到第一类再公开第二类
TASKS=()                             # 空=所选场景的论文任务；如 ('blue tarp')，III 如 ('blue tarp -> orange towercrane')
STARTS=(P1 P2 P3)                     # 本地起点及修订/验收状态见 run_batch.py；非作者原始坐标
METHODS=(raven frontier3d fpv-lvlm vlfm3d)
SEED=17
EPISODE_SECONDS=1800                  # 四组相同的仿真预算；本地协议，非声称论文原值
WALL_TIMEOUT=21600                   # 导航阶段最多 6 小时现实时间
STARTUP_TIMEOUT=1800                 # 含模型加载/编译/起飞的整段启动最多 30 分钟
STALL_TIMEOUT=180                    # 仿真时间完全不推进的现实秒数；不以航程/得分判断卡死
GOAL_RADIUS=6                        # 评分到目标包围盒距离
WAYPOINT_RADIUS=5                    # 延续当前实验；作者原版 3 米，改为 3 可单独开新批次
MAX_ATTEMPTS=3                       # 包含第一次；耗尽后跳到下一组合，重启脚本不清零
HEADLESS=true                        # 关闭 Isaac 观察窗口，保留相机传感器和 RViz
BACKGROUND=true                      # 脱离 SSH 会话运行；--foreground 可在当前终端运行
OUTPUT_ROOT="$HOME/nagisa/raven-experiments/comparison"
# ====================================================================
RAVEN_COMPARISON_ROOT="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
export RAVEN_COMPARISON_ROOT
defaults=(--scenes "${SCENES[@]}" --task-types "${TASK_TYPES[@]}" --starts "${STARTS[@]}"
    --methods "${METHODS[@]}" --seed "$SEED" --episode-seconds "$EPISODE_SECONDS"
    --wall-timeout "$WALL_TIMEOUT" --startup-timeout "$STARTUP_TIMEOUT" --stall-timeout "$STALL_TIMEOUT"
    --goal-radius "$GOAL_RADIUS" --waypoint-radius "$WAYPOINT_RADIUS" --max-attempts "$MAX_ATTEMPTS"
    --output-root "$OUTPUT_ROOT")
((${#TASKS[@]} == 0)) || defaults+=(--tasks "${TASKS[@]}")
case "$HEADLESS" in true) defaults+=(--headless);; false) defaults+=(--gui);; *) exit 2;; esac
case "$BACKGROUND" in true) defaults+=(--background);; false) defaults+=(--foreground);; *) exit 2;; esac
exec python3 -u - "${defaults[@]}" "$@" <<'PYCOMPARISON'
"""Standard-library supervisor embedded here to keep a single comparison entry file."""
import argparse
import ast
import collections
import datetime
import hashlib
import json
import math
import os
from pathlib import Path
import re
import shlex
import shutil
import signal
import subprocess
import sys
import threading
import time
import zipfile

ROOT = Path(os.environ['RAVEN_COMPARISON_ROOT']).resolve()
ENTRY = ROOT / 'run_raven_comparison.sh'
sys.path.insert(0, str(ROOT))
import launch_raven_console as launch
import raven_experiment_recorder as records

SCENES = ('ConstructionSite', 'FireAcademy', 'RetroNeighborhood', 'AbandonedFactory')
# Paper Appendix A5, Table A.3: https://arxiv.org/html/2509.23563v1#A5
# 'bio toilet' is spelled 'biotoilet' in the author's machine-readable annotations.
TASKS_III = {
    'ConstructionSite': ['blue tarp -> orange towercrane', 'orange towercrane -> blue tarp', 'cabling winches -> biotoilet'],
    'FireAcademy': ['water tower -> radio tower', 'radio tower -> fuel tank', 'green container -> water tower'],
    'RetroNeighborhood': ['bus stop -> blue container', 'yellow car -> billboard', 'blue container -> tunnel'],
    'AbandonedFactory': ['water tower -> white silo', 'building -> white silo', 'white silo -> pipe'],
}
CONFIG_KEYS = ('scenes', 'task_types', 'tasks', 'starts', 'methods', 'seed', 'episode_seconds',
               'wall_timeout', 'startup_timeout', 'stall_timeout', 'goal_radius', 'waypoint_radius',
               'max_attempts', 'headless', 'limit_runs', 'min_free_gib')
FINAL = ('all_goals_reached', 'budget_exhausted')
CLEANUP_TIMEOUT = 180
RUNTIME_FIX_FILES = {'launch_raven_console.py', 'raven_experiment_recorder.py',
                     'run_raven_comparison.sh', 'LOCAL_CHANGES.md'}
# Exact reviewed runtime transitions; arbitrary edits to these files must not
# inherit old results merely because they touch a listed source file.
REVIEWED_RUNTIME_TRANSITIONS = {
    # Shared recorder now retains stationary full-budget trials in both runners.
    'run_batch.py': (
        'a56a6ed51bec5aac70b5db985da8ed88cdd3ccd8d6d69861016a5233dbb687ad',
        '7dab81ab033b8e5f302811d17dec99e1aa455cd456da976b45e7717a2cb1accb'),
    'RayFronts/rayfronts/mapping/semantic_ray_frontiers_map.py': (
        '05a9446af5b3e4a00399552f09185ca10d636058aadfa0b04fdecda15c665e6c',
        '25274f7d86220188dffe0ce2790bc20c020a64fc302adbfe73c842347a18e150'),
}


class InfrastructureUnavailable(RuntimeError):
    """Retry infrastructure checks while retaining the exclusive experiment lock."""


def log(message):
    print(f'[{datetime.datetime.now():%Y-%m-%d %H:%M:%S}] {message}', flush=True)


def read_json(path, default=None):
    try:
        return json.loads(Path(path).read_text())
    except (FileNotFoundError, json.JSONDecodeError):
        return default


def sha(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def command(argv, timeout=20, check=True):
    # Every host command has a wall deadline, including Docker/driver diagnostics.
    return subprocess.run(argv, text=True, capture_output=True, timeout=timeout, check=check)


def catalogs():
    # Read literal task/pose data only. Importing run_batch would START an ablation.
    wanted = {'tasks', 'tasks_ii', 'START_CHECKS'}
    data = {}
    for node in ast.parse((ROOT / 'run_batch.py').read_text()).body:
        if isinstance(node, ast.Assign):
            for target in node.targets:
                if isinstance(target, ast.Name) and target.id in wanted:
                    data[target.id] = ast.literal_eval(node.value)
    if set(data) != wanted:
        raise RuntimeError('run_batch.py 中的任务/起点数据格式已改变；未执行任何实验')
    return {'I': data['tasks'], 'II': data['tasks_ii'], 'III': TASKS_III}, data['START_CHECKS']


def build_plans(opts, output):
    tasks, starts = catalogs()
    plans = []
    matched = set()
    for kind in opts.task_types:
        for scene in opts.scenes:
            for start in starts[scene]['starts']:
                if start['start_id'] not in opts.starts:
                    continue
                for query in tasks[kind][scene]:
                    if opts.tasks and query not in opts.tasks:
                        continue
                    matched.add(query)
                    first, _, second = query.partition(' -> ')
                    for method in opts.methods:
                        slug = re.sub(r'[^a-zA-Z0-9_-]+', '_', query).strip('_')
                        name = f'{len(plans)+1:03d}-{kind}-{scene}-{start["start_id"]}-{slug}-{method}'
                        argv = ['--env', scene, '--task', first, '--task-type', kind,
                            '--method', method, '--comparison', '--experiment-type', 'comparison',
                            '--variant', method, '--seed', str(opts.seed),
                            '--repeat-index', start['start_id'][1:], '--auto-takeoff', '--auto-plan',
                            '--keep-random-walk', '--episode-seconds', str(opts.episode_seconds),
                            '--episode-wall-timeout', str(opts.wall_timeout), '--auto-timeout', '900',
                            '--data-timeout', '60', '--clock-stall-timeout', str(opts.stall_timeout),
                            '--min-free-vram', '0',
                            '--goal-radius', str(opts.goal_radius), '--waypoint-radius', str(opts.waypoint_radius),
                            '--log-dir', str(output / name)]
                        if second:
                            argv += ['--next-task', second]
                        if method in ('raven', 'fpv-lvlm'):
                            argv += ['--lvlm']
                        if opts.headless:
                            argv += ['--low-vram']
                        for key, value in zip(('x', 'y', 'z', 'qx', 'qy', 'qz', 'qw'), start['pose']):
                            argv += ['--' + key, str(value)]
                        args = launch.arguments(argv)
                        protocol, goals, annotation, digest = records.comparison_protocol(args)
                        plans.append(dict(run_name=name, scene=scene, task=query, task_type=kind,
                            start_id=start['start_id'], pose=start['pose'],
                            pose_revision=start.get('pose_revision', 'initial-collision-survey'),
                            method=method, target_count=len(goals),
                            protocol=protocol, argv=argv, planner_commands=launch.method_commands(args)))
    if opts.tasks and set(opts.tasks) - matched:
        raise ValueError('所选场景/任务类型中没有这些任务：' + str(sorted(set(opts.tasks) - matched)))
    if not plans:
        raise ValueError('没有匹配任务；用 --list-tasks 查看任务名')
    return plans[:opts.limit_runs] if opts.limit_runs else plans


def source_snapshot():
    # Pin all tracked source/config files, including dirty tracked content and nested
    # submodules, without hashing GB-sized untracked models or copying repositories.
    paths, repositories = set(), {}
    def visit(folder):
        relative = str(folder.relative_to(ROOT))
        listing = command(['git', '-C', str(folder), 'ls-files', '--stage', '-z']).stdout
        for entry in listing.split('\0'):
            if not entry:
                continue
            metadata, name = entry.split('\t', 1)
            mode = metadata.split()[0]
            path = folder / name
            if mode == '160000':
                if not (path / '.git').exists():
                    raise RuntimeError('子模块未初始化：' + str(path))
                visit(path)
            else:
                paths.add(str(path.relative_to(ROOT)))
        repositories[relative] = {
            'commit': command(['git', '-C', str(folder), 'rev-parse', 'HEAD']).stdout.strip(),
            'status': command(['git', '-C', str(folder), 'status', '--short', '--untracked-files=no']).stdout.strip()}
    visit(ROOT)
    paths.update(('run_raven_comparison.sh', 'run_batch.py', 'AirStack/.env'))
    hashes = {p: sha(ROOT / p) if (ROOT / p).is_file() else None for p in sorted(paths)}
    return hashes, repositories


def image_snapshot(plans):
    configured = command(['bash', '-c',
        'source "$1"; printf "%s\\n" '
        '"${PROJECT_DOCKER_REGISTRY}/${PROJECT_NAME}:v${ISAAC_SIM_IMAGE_TAG:-0.16.2-isaac6.0.0}_isaac-sim" '
        '"${PROJECT_DOCKER_REGISTRY}/${PROJECT_NAME}:v${DOCKER_IMAGE_TAG}_robot-x86-64"',
        'comparison', str(ROOT/'AirStack/.env')], timeout=10).stdout.splitlines()
    names = [*configured, 'rayfronts:desktop']
    if any(p['method'] in ('raven', 'fpv-lvlm') for p in plans):
        names.append('lvlm:latest')
    ids = command(['docker', 'image', 'inspect', '--format', '{{.Id}}', *names]).stdout.splitlines()
    if len(ids) != len(names):
        raise RuntimeError('镜像检查返回不完整')
    return dict(zip(names, ids))


def validate_result(row, plan, headless):
    result = read_json(row['result_file'], {})
    session = read_json(Path(row['result_file']).parent / 'session.json', {})
    records.collect_comparison_result(row, plan['protocol'])
    reasons = []
    if not row['valid_episode']:
        reasons.append(result.get('detail') or row['status'])
    expected = dict(experiment_type='comparison', macvo_enabled=True, random_walk_enabled=True,
                    lvlm_enabled=plan['method'] in ('raven', 'fpv-lvlm'),
                    episode_wall_timeout_s=plan['protocol']['episode_wall_timeout_s'])
    if any(result.get(k) != v for k, v in expected.items()):
        reasons.append('module/protocol mismatch')
    if result.get('required_sensor_streams') != list(records.NAVIGATION_SENSOR_KEYS) or not all(
            result.get('navigation_sensor_health', {}).get(k, {}).get('valid')
            for k in records.NAVIGATION_SENSOR_KEYS):
        reasons.append('sensor audit missing')
    # Once the navigation gate was acknowledged, remaining stationary with a
    # healthy stack is an algorithm outcome. Do not retry for a better score.
    if result.get('start_sim_time_s') is None:
        reasons.append('navigation start gate not confirmed')
    sim = session.get('simulator_execution', {})
    if sim.get('headless') != headless or sim.get('multi_gpu') is not False:
        reasons.append('simulator execution mismatch')
    if (session.get('recording_status') != 'closed' or
            session.get('ground_truth_status') != 'available' or session.get('recording_errors') or
            session.get('counts', {}).get('odometry', 0) <= 0):
        reasons.append('recording incomplete')
    if plan['method'] in ('raven', 'frontier3d'):
        classes = ('VoxelBehavior,RayBehavior,LvlmBehavior,FrontierBehavior'
                   if plan['method'] == 'raven' else 'FrontierBehavior')
        expected_line = f'method={plan["method"]} ablation=full behaviors={classes}'
        found = row.get('observed_behavior') == expected_line
        for path in Path(row['result_file']).parent.glob('RAYFRONTS.log*'):
            with path.open(errors='replace') as stream:
                found = found or any(behavior_evidence(line) == expected_line for line in stream)
        if not found:
            reasons.append('method behavior not confirmed')
    row['valid_episode'] = not reasons
    row['failure_detail'] = '; '.join(reasons)[:4000] if reasons else None
    if row['valid_episode']:
        row['result_sha256'] = sha(row['result_file'])
    return result


def behavior_evidence(line):
    match = re.search(r'\[RAVEN behavior configuration\] (method=\S+ ablation=\S+ behaviors=[A-Za-z,]+)(?:\s|$)', line)
    return match.group(1) if match else None


def runtime_profile(manifest):
    data = manifest['source_sha256']
    if 'runtime_supervision' in manifest:
        data = dict(source_sha256=data, runtime_supervision=manifest['runtime_supervision'])
    content = json.dumps(data, sort_keys=True).encode()
    return 'runtime-' + hashlib.sha256(content).hexdigest()[:12]


def carry_valid_results(source, output, manifest, rows):
    """Copy verified successes only; keep their original runtime profile and files."""
    import fcntl
    source = source.expanduser().resolve()
    with (source / 'batch.lock').open('a') as lock:
        fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        old = read_json(source / 'manifest.json', {})
        old_rows = read_json(source / 'summary.json', [])
        if old.get('experiment_type') != 'comparison':
            raise ValueError('复用来源不是算法对比批次')
        if read_json(source / 'batch_status.json', {}).get('state') in (
                'running', 'starting', 'waiting_for_existing_experiment'):
            raise ValueError('来源批次尚未结束，拒绝复制正在写入的结果')
        for key in ('configuration', 'scene_resources', 'images'):
            if old[key] != manifest[key]:
                raise ValueError('复用来源配置不一致：' + key)
        differences = {p for p in set(old['source_sha256']) | set(manifest['source_sha256'])
                       if old['source_sha256'].get(p) != manifest['source_sha256'].get(p)}
        equivalent = {p for p, pair in REVIEWED_RUNTIME_TRANSITIONS.items()
                      if (old['source_sha256'].get(p), manifest['source_sha256'].get(p)) == pair}
        unsupported = differences - RUNTIME_FIX_FILES - equivalent
        if unsupported:
            raise ValueError('算法/场景源文件有变化，拒绝混用：' + ', '.join(sorted(unsupported)))
        old_plans = {p['run_name']: p for p in old['plans']}
        previous = {r['run_name']: r for r in old_rows}
        if set(previous) != {p['run_name'] for p in manifest['plans']}:
            raise ValueError('复用来源的计划列表不一致')
        carried, retained_censored_successors = [], []
        for plan, row in zip(manifest['plans'], rows):
            old_plan, old_row = old_plans[plan['run_name']], previous[plan['run_name']]
            for key in ('protocol', 'method', 'pose', 'pose_revision', 'planner_commands'):
                if old_plan[key] != plan[key]:
                    raise ValueError('复用来源的单轮协议不一致：' + plan['run_name'] + '/' + key)
            if not old_row.get('valid_episode'):
                continue
            original = source / plan['run_name'] / 'result.json'
            if original.parent.is_symlink() or original.resolve().parent.parent != source:
                raise ValueError('非法来源结果路径')
            if sha(original) != old_row.get('result_sha256'):
                raise ValueError('来源有效结果已被修改：' + plan['run_name'])
            checked = dict(old_row, result_file=str(original))
            validate_result(checked, plan, manifest['configuration']['headless'])
            if not checked['valid_episode']:
                raise ValueError('来源有效结果复核不通过：' + plan['run_name'])
            if any(f['status'] == 'navigation_review_required' for f in old_row.get('failures', [])):
                # Keep the later completed trial, but do not silently select it
                # over a stationary predecessor discarded by the old supervisor.
                retained = dict(run_name=plan['run_name'], result_file=str(original),
                    result_sha256=old_row['result_sha256'],
                    reason='Valid completed result retained; repeat independently without the old stationary-censoring rule.')
                row['prior_valid_result'] = retained
                retained_censored_successors.append(retained)
                continue
            destination = output / plan['run_name']
            shutil.copytree(original.parent, destination)
            if sha(destination / 'result.json') != old_row['result_sha256']:
                raise ValueError('有效结果复制校验失败：' + plan['run_name'])
            row.update(checked, result_file=str(destination / 'result.json'),
                       source_batch=str(source), source_result_sha256=old_row['result_sha256'],
                       runtime_profile_id=old_row.get('runtime_profile_id', runtime_profile(old)))
            # Failed attempts remain in the immutable source archive, not merged
            # into this batch's new attempt numbers.
            for failure in row.get('failures', []):
                evidence = failure.get('evidence', {})
                if evidence.get('archive', '').startswith('diagnostics.zip:'):
                    evidence['archive'] = str(source / 'diagnostics.zip') + evidence['archive'][len('diagnostics.zip'):]
            carried.append(plan['run_name'])
        manifest['continuation'] = dict(source_batch=str(source),
            source_manifest_sha256=sha(source / 'manifest.json'),
            changed_runtime_files=sorted(differences), carried_valid_runs=carried,
            retained_valid_results_with_censored_predecessors=retained_censored_successors,
            reviewed_runtime_transitions={p: REVIEWED_RUNTIME_TRANSITIONS[p] for p in sorted(equivalent)},
            censored_attempt_review=[dict(run_name=r['run_name'], attempt=f['attempt'],
                original_status=f['status'], classification='supervisor_censored',
                explanation='Stopped after ~60 simulation seconds despite fresh sensors/FCU and planner heartbeat. No proof of process failure; cannot infer full-budget outcome.',
                later_valid_result_retained=r.get('valid_episode', False),
                evidence_archive=f.get('evidence', {}).get('archive'))
                for r in old_rows for f in r.get('failures', []) if f['status'] == 'navigation_review_required'],
            invalid_runs='fresh bounded attempts after runtime fixes; old diagnostics retained in source batch',
            note='Copied results retain original files and runtime profiles; no relabeling as newly run results.')
        log(f'直接复用 {len(carried)} 轮有效结果；另保留 {len(retained_censored_successors)} 轮有提前截断前序的有效原件，按新监督规则独立复测')


class Stack:
    """Only stop this repository's named containers after owning console.lock."""
    def __init__(self):
        project = command(['bash', '-c', 'source "$1"; printf "%s" "${COMPOSE_PROJECT_NAME:-airstack}"',
                           'comparison', str(ROOT / 'AirStack/.env')], timeout=10).stdout
        if not re.fullmatch(r'[a-zA-Z0-9_-]+', project):
            raise RuntimeError('无效的 Compose project 名称')
        self.names = ['isaac-sim', project + '-robot-1', launch.RAY, launch.LVLM]

    def inspect(self):
        result = command(['docker', 'inspect', *self.names], timeout=15, check=False)
        if result.returncode and any('No such' not in line for line in result.stderr.splitlines() if line.strip()):
            raise InfrastructureUnavailable(result.stderr[-2000:])
        infos = json.loads(result.stdout or '[]')
        for info in infos:
            sources = [Path(m['Source']).resolve() for m in info.get('Mounts', []) if m.get('Type') == 'bind']
            if not any(p == ROOT or ROOT in p.parents for p in sources):
                raise RuntimeError('同名容器不属于本仓库，拒绝接管：' + info['Name'])
        return infos

    @staticmethod
    def running(info):
        state = info['State']
        return state.get('Running') or state.get('Restarting') or bool(state.get('Pid'))

    def idle(self):
        return not any(self.running(i) for i in self.inspect())

    def cleanup(self):
        # Names are resolved once; subsequent actions address exact IDs. Never prune,
        # restart Docker, reset GPUs or stop another project's containers.
        infos = self.inspect()
        for info in infos:
            if not self.running(info):
                continue
            ident = info['Id']
            try:
                command(['docker', 'stop', '-t', '15', ident], timeout=30, check=False)
            except subprocess.TimeoutExpired:
                pass
            check = command(['docker', 'inspect', ident], timeout=15, check=False)
            if check.returncode == 0 and self.running(json.loads(check.stdout)[0]):
                command(['docker', 'kill', ident], timeout=20, check=False)
        deadline = time.monotonic() + 60
        while time.monotonic() < deadline:
            if self.idle():
                return
            time.sleep(2)
        raise InfrastructureUnavailable('Docker 尚未确认清理完成；等待后复核，不叠加新容器')


def process_tree(pid):
    # Linux start-time protects against PID reuse when cleaning orphaned clients.
    table = {}
    for path in Path('/proc').glob('[0-9]*/stat'):
        try:
            tail = path.read_text().rsplit(')', 1)[1].split()
            table[int(path.parent.name)] = (int(tail[1]), tail[19])
        except (OSError, ValueError, IndexError):
            pass
    descendants = {pid}
    while True:
        found = {p for p, (parent, _) in table.items() if parent in descendants}
        if found <= descendants:
            break
        descendants |= found
    return {p: table[p][1] for p in descendants if p in table}


def signal_processes(pids, signum):
    for pid, created in pids.items():
        try:
            current = Path(f'/proc/{pid}/stat').read_text().rsplit(')', 1)[1].split()[19]
            if current == created:
                os.kill(pid, signum)
        except (OSError, ValueError, IndexError):
            pass


def stop_child(child, grace=150):
    if child is None:
        return
    descendants = process_tree(child.pid)
    if child.poll() is None:
        child.send_signal(signal.SIGINT)
        try:
            child.wait(timeout=grace)
        except subprocess.TimeoutExpired:
            signal_processes(descendants, signal.SIGTERM)
            try:
                child.wait(timeout=10)
            except subprocess.TimeoutExpired:
                signal_processes(descendants, signal.SIGKILL)
                child.kill()
                child.wait(timeout=10)
    # Console starts some subprocesses in separate process groups.
    signal_processes(descendants, signal.SIGTERM)


class Batch:
    def __init__(self, opts, output, manifest, rows):
        self.opts, self.output, self.manifest, self.rows = opts, output, manifest, rows
        self.child = None
        self.current = None
        self.state = 'starting'
        self.error = None
        self.lock = None
        self.stack = None

    def save(self):
        records.save_comparison_summary(self.output, self.rows)
        status = dict(state=self.state, pid=os.getpid(), current_run=self.current,
            updated_at=datetime.datetime.now().astimezone().isoformat(), error=self.error,
            total=len(self.rows), valid=sum(r['valid_episode'] for r in self.rows),
            skipped=sum(r['status'] == 'skipped_retry_limit' for r in self.rows),
            attempts=sum(r['attempt_count'] for r in self.rows),
            retries=sum(max(0, r['attempt_count'] - 1) for r in self.rows))
        records.atomic_json(self.output / 'batch_status.json', status)
        grouped = []
        for kind in self.opts.task_types:
            for method in self.opts.methods:
                selected = [r for r in self.rows if r['task_type'] == kind and r['method'] == method]
                valid = [r for r in selected if r['valid_episode']]
                grouped.append(dict(task_type=kind, method=method, planned=len(selected), valid=len(valid),
                    skipped=sum(r['status'] == 'skipped_retry_limit' for r in selected),
                    all_found=sum(r['reached_count'] == r['target_count'] for r in valid),
                    mean_progress_valid_only=sum(r['progress'] for r in valid)/len(valid) if valid else None,
                    runtime_profiles=dict(collections.Counter(r.get('runtime_profile_id', 'legacy') for r in valid)),
                    note='Compare matched complete groups; skipped/invalid runs are not zero-score algorithm results.'))
        records.atomic_json(self.output / 'summary_by_method.json', grouped)

    def wait(self, seconds):
        until = time.monotonic() + seconds
        while time.monotonic() < until:
            if (self.output / 'STOP_NOW').exists():
                raise KeyboardInterrupt
            time.sleep(min(1, max(0, until - time.monotonic())))

    def infrastructure(self, operation, label):
        delay = 10
        while True:
            try:
                result = operation()
                self.state, self.error = 'running', None
                return result
            except (InfrastructureUnavailable, subprocess.SubprocessError, OSError) as exc:
                self.state, self.error = 'waiting_for_' + label, str(exc)
                self.save()
                log(f'{label} 暂未确认：{exc}；{delay}s 后复核，保留运行锁，不启动重叠实验')
                self.wait(delay)
                delay = min(300, delay * 2)

    def verify_sources(self):
        def check_files():
            changed = [p for p, digest in self.manifest['source_sha256'].items()
                       if (sha(ROOT / p) if (ROOT / p).is_file() else None) != digest]
            if changed:
                raise RuntimeError('代码/配置在批次中发生变化，停止混用版本：' + ', '.join(changed[:8]))
        check_files()
        if 'images' in self.manifest and self.infrastructure(
                lambda: image_snapshot(self.manifest['plans']), 'docker') != self.manifest['images']:
            raise RuntimeError('镜像版本发生变化；请新开批次，避免混组')
        check_files()  # Docker recovery may have taken minutes; recheck before launch.

    def discard_invalid(self, row):
        directory = self.output / row['run_name']
        if directory.is_symlink() or directory.resolve().parent != self.output:
            raise RuntimeError('非法轮次目录，拒绝删除：' + str(directory))
        if row['valid_episode']:
            raise RuntimeError('拒绝删除有效实验')
        if directory.exists():
            shutil.rmtree(directory)

    def failure_evidence(self, row):
        """Keep bounded diagnostics in summary.json before discarding large run data."""
        directory = self.output / row['run_name']
        evidence = {'result': read_json(directory / 'result.json', {}), 'logs': {}}
        session = read_json(directory / 'session.json', {})
        evidence['session'] = {k: session[k] for k in (
            'cuda_device_assignment', 'simulator_execution', 'configured_modules',
            'recording_errors', 'recording_status') if k in session}
        # Keep process errors even if later cleanup output pushed them out of the
        # launcher's ring buffer. Bound each stream; do not retain huge trajectories.
        for name in ('RAYFRONTS', 'ISAAC', 'ROBOT', 'AUTO', 'STATUS', 'EPISODE', 'EVALUATION', 'LVLM'):
            errors, tail = collections.deque(maxlen=24), collections.deque(maxlen=16)
            for path in sorted(directory.glob(name + '.log*'), key=lambda p: p.stat().st_mtime):
                with path.open(errors='replace') as stream:
                    context = 0
                    for line in stream:
                        line = line.rstrip()[:1000]
                        tail.append(line)
                        if re.search(r'traceback|error|exception|failed|failsafe|out of memory', line, re.I):
                            context = 6
                        if context:
                            errors.append(line)
                            context -= 1
            if errors or tail:
                evidence['logs'][name] = {'errors': list(errors), 'tail': list(tail)}
        # One compressed diagnostic archive per batch, kept separate from valid
        # episode directories. Preserve raw context instead of only a verdict.
        if not directory.is_dir():
            evidence['archive_note'] = 'No attempt directory was created; see failure_detail.'
            return evidence
        prefix = row['run_name'] + '/attempt-' + str(row['attempt_count'])
        with zipfile.ZipFile(self.output / 'diagnostics.zip', 'a',
                             compression=zipfile.ZIP_DEFLATED) as archive:
            for path in sorted(directory.iterdir()):
                if not path.is_file() or not (
                        path.suffix == '.log' or
                        path.name in ('result.json', 'session.json', 'source_snapshot.json',
                                      'events.jsonl', 'flight_trajectory.jsonl')):
                    continue
                cap = None if path.suffix == '.json' else (
                    2 * 1024 * 1024 if path.suffix == '.log' else 512 * 1024)
                with path.open('rb') as stream:
                    size = path.stat().st_size
                    stream.seek(max(0, size - cap) if cap else 0)
                    data = stream.read(cap) if cap else stream.read()
                if path.suffix == '.jsonl' and size > cap:
                    data = data.partition(b'\n')[2]
                archive.writestr(prefix + '/' + path.name, data)
        evidence['archive'] = 'diagnostics.zip:' + prefix
        evidence['archive_note'] = 'Logs: last 2 MiB each; JSON complete; telemetry: last 512 KiB on line boundaries.'
        return evidence

    def attempt(self, plan, row):
        directory = self.output / row['run_name']
        directory.mkdir()
        env = dict(os.environ, RAVEN_CONSOLE_LOCK_FD=str(self.lock.fileno()),
                   RAVEN_SIM_MULTI_GPU='0', PYTHONUNBUFFERED='1')
        argv = ['bash', str(ROOT / 'run_raven_experiment.sh'), '--explicit-config', *plan['argv']]
        log('启动 ' + row['run_name'] + f'；尝试 {row["attempt_count"]}/{self.opts.max_attempts}')
        self.child = subprocess.Popen(argv, cwd=ROOT, env=env, stdin=subprocess.DEVNULL,
            stdout=subprocess.PIPE, stderr=subprocess.STDOUT, start_new_session=True,
            pass_fds=(self.lock.fileno(),))
        tail = collections.deque(maxlen=64)
        pipe = self.child.stdout
        def drain():
            # Drain continuously even after log cap, so pipe backpressure cannot hang training.
            with pipe, (directory / 'launcher.log').open('wb') as stream:
                remaining = 2 * 1024 * 1024
                pending = ''
                while True:
                    block = pipe.read1(8192)
                    if not block:
                        break
                    tail.append(block)
                    lines = (pending + block.decode(errors='replace')).split('\n')
                    pending = lines.pop()[-16384:]
                    for line in lines:
                        evidence = behavior_evidence(line)
                        if evidence:
                            # Keep startup evidence even when long-run logs rotate.
                            row['observed_behavior'] = evidence
                    if remaining:
                        stream.write(block[:remaining])
                        stream.flush()
                        remaining = max(0, remaining - len(block))
        reader = threading.Thread(target=drain, daemon=True)
        reader.start()
        beginning = last_advance = last_report = time.monotonic()
        last_sim, nav_begin, terminal_seen = None, None, None
        watchdog = None
        try:
            while self.child.poll() is None:
                now = time.monotonic()
                result = read_json(row['result_file'], {})
                state = result.get('status')
                elapsed = result.get('elapsed_sim_s', 0)
                if state == 'running' or elapsed > 0 or state in FINAL:
                    if nav_begin is None:
                        nav_begin = now
                    if last_sim is None or elapsed > last_sim:
                        last_sim, last_advance = elapsed, now
                if state and state not in ('waiting_for_navigation', 'running') and terminal_seen is None:
                    terminal_seen = now
                if terminal_seen is not None and now-terminal_seen > CLEANUP_TIMEOUT:
                    watchdog = 'cleanup_timeout'
                elif now-beginning > self.opts.startup_timeout + self.opts.wall_timeout + 240:
                    watchdog = 'total_wall_timeout'
                elif nav_begin is None and now-beginning > self.opts.startup_timeout:
                    watchdog = 'startup_timeout'
                elif nav_begin is not None and terminal_seen is None and now-last_advance > self.opts.stall_timeout:
                    watchdog = 'simulation_clock_stalled'
                if watchdog:
                    log('看门狗触发：' + watchdog)
                    stop_child(self.child)
                    break
                if now-last_report >= 30:
                    log(f'{row["run_name"]}: {state or "loading"}, '
                        f'K/M={result.get("reached_count", 0)}/{row["target_count"]}, sim={elapsed:.1f}s')
                    last_report = now
                    self.save()
                self.wait(2)
            row['exit_code'] = self.child.wait(timeout=10)
        finally:
            try:
                stop_child(self.child)
            finally:
                reader.join(timeout=5)
                self.child = None
                self.infrastructure(self.stack.cleanup, 'cleanup')
        # A terminal result can survive a console crash during shutdown. Recover only
        # our stack, and record external recovery without rerunning a finished score.
        result = read_json(row['result_file'], {})
        if result.get('status') in FINAL and (row['exit_code'] != 0 or not result.get('cleanup_ok')):
            row['launcher_exit_code'] = row['exit_code']
            result.update(cleanup_ok=True, supervisor_cleanup_recovered=True)
            records.atomic_json(Path(row['result_file']), result)
            row['exit_code'] = 0
        validate_result(row, plan, self.opts.headless)
        if watchdog and not row['valid_episode']:
            row['status'] = watchdog
        if not row['valid_episode']:
            row['failure_detail'] = ((row.get('failure_detail') or '') + '\n' +
                b''.join(tail).decode(errors='replace')[-6000:])[-8000:]

    def run(self):
        self.stack = Stack()
        while self.lock is None:
            try:
                self.lock = launch.open_run_lock()
            except BlockingIOError:
                if not self.opts.wait_idle:
                    raise RuntimeError('其他实验仍在运行；未中断它。可加 --wait-idle 排队等待')
                self.state = 'waiting_for_existing_experiment'
                self.save()
                self.wait(30)
        if not self.infrastructure(self.stack.idle, 'docker'):
            raise RuntimeError('发现未被运行锁管理的活动容器；拒绝停止它们')
        self.state = 'running'
        try:
            for plan, row in zip(self.manifest['plans'], self.rows):
                if (self.output / 'STOP_AFTER_CURRENT').exists():
                    self.state = 'stopped_after_current'
                    break
                self.current = row['run_name']
                self.verify_sources()
                if row['valid_episode']:
                    if sha(row['result_file']) != row['result_sha256']:
                        raise RuntimeError('已完成结果文件被修改：' + row['run_name'])
                    continue
                # Reconcile a crash after result.json was saved but before summary.
                if row['status'] == 'running' and read_json(row['result_file'], {}).get('cleanup_ok'):
                    row['exit_code'] = 0
                    validate_result(row, plan, self.opts.headless)
                    if row['valid_episode']:
                        self.save()
                        continue
                while row['attempt_count'] < self.opts.max_attempts:
                    if (self.output / 'STOP_AFTER_CURRENT').exists():
                        self.state = 'stopped_after_current'
                        self.save()
                        return
                    self.verify_sources()
                    if shutil.disk_usage(self.output).free < self.opts.min_free_gib * 1024**3:
                        raise RuntimeError('结果盘空间低于保护阈值；未删除有效结果，请腾出空间后 --resume')
                    if not self.infrastructure(self.stack.idle, 'docker'):
                        raise RuntimeError('上一轮容器没有退出，拒绝重叠启动')
                    self.verify_sources()
                    self.discard_invalid(row)
                    row.update(attempt_count=row['attempt_count'] + 1, status='running',
                               exit_code=None, valid_episode=False, failure_detail=None, observed_behavior=None)
                    self.save()  # Persist attempts BEFORE spawning, even if the host crashes.
                    try:
                        self.attempt(plan, row)
                    except (OSError, ValueError, subprocess.SubprocessError) as exc:
                        row.update(status='supervisor_error', failure_detail=str(exc), exit_code=-1)
                        self.infrastructure(self.stack.cleanup, 'cleanup')
                    if row['valid_episode']:
                        self.save()
                        log('有效记录已保存：' + row['run_name'])
                        break
                    row['failures'].append(dict(attempt=row['attempt_count'], status=row['status'],
                        detail=row.get('failure_detail'), evidence=self.failure_evidence(row),
                        time=datetime.datetime.now().astimezone().isoformat()))
                    self.save()
                    # Invalid large logs/trajectory files are discarded; compact causes
                    # and attempt counts remain in the SAME batch's summary.json.
                    self.discard_invalid(row)
                    if row['attempt_count'] < self.opts.max_attempts:
                        log('异常轮次已清理，稍后重试：' + row['run_name'])
                        self.wait(min(300, 30 * 2**(row['attempt_count']-1)))
                if not row['valid_episode']:
                    row['status'] = 'skipped_retry_limit'
                    log('达到重试上限，跳过并继续：' + row['run_name'])
                self.save()
            else:
                self.state = 'completed_with_skips' if any(not r['valid_episode'] for r in self.rows) else 'completed'
            self.current = None
        finally:
            stop_child(self.child)
            self.save()
            self.lock.close()


def parse(argv):
    parser = argparse.ArgumentParser(description='独立的四方法论文任务对比；默认后台执行。--preview 不启动或写入。')
    parser.add_argument('--scenes', nargs='+', choices=SCENES, required=True)
    parser.add_argument('--task-types', nargs='+', choices=('I', 'II', 'III'), required=True)
    parser.add_argument('--tasks', nargs='+')
    parser.add_argument('--starts', nargs='+', choices=('P1', 'P2', 'P3'), required=True)
    parser.add_argument('--methods', nargs='+', choices=tuple(records.METHODS), required=True)
    parser.add_argument('--seed', type=int, default=17)
    for key, default in [('episode-seconds', 1800), ('wall-timeout', 21600), ('startup-timeout', 1800),
                         ('stall-timeout', 180), ('goal-radius', 6), ('waypoint-radius', 5), ('min-free-gib', 30)]:
        parser.add_argument('--' + key, type=float, default=default)
    parser.add_argument('--max-attempts', type=int, default=3)
    parser.add_argument('--limit-runs', type=int)
    parser.add_argument('--headless', dest='headless', action='store_true')
    parser.add_argument('--gui', dest='headless', action='store_false')
    parser.add_argument('--background', dest='background', action='store_true')
    parser.add_argument('--foreground', dest='background', action='store_false')
    parser.add_argument('--output-root', type=Path, default=Path.home()/'nagisa/raven-experiments/comparison')
    parser.add_argument('--output', type=Path, help='新批次的完整目录；不可覆盖已有批次')
    parser.add_argument('--resume', type=Path, help='沿用该批次的配置和计数；有效结果不重跑')
    parser.add_argument('--carry-valid-from', type=Path,
        help='运行维护修复后新开同配置批次：校验并复制有效结果，保留来源版本；其他组合重新尝试')
    parser.add_argument('--wait-idle', action='store_true', help='等待已有运行锁释放，不中断旧实验')
    parser.add_argument('--preview', action='store_true')
    parser.add_argument('--list-tasks', action='store_true')
    parser.add_argument('--worker', action='store_true', help=argparse.SUPPRESS)
    opts = parser.parse_args(argv)
    if opts.resume and opts.output:
        parser.error('--resume 与 --output 不能同时使用')
    if opts.resume and opts.carry_valid_from:
        parser.error('--resume 与 --carry-valid-from 不能同时使用')
    if not 0 <= opts.seed < 2**32 or opts.max_attempts < 1 or (opts.limit_runs is not None and opts.limit_runs < 1):
        parser.error('种子、次数或轮次数无效')
    for key in ('episode_seconds', 'wall_timeout', 'startup_timeout', 'stall_timeout', 'goal_radius', 'waypoint_radius', 'min_free_gib'):
        if not math.isfinite(getattr(opts, key)) or getattr(opts, key) <= 0:
            parser.error(key + ' 必须是有限正数')
    for key in ('scenes', 'task_types', 'tasks', 'starts', 'methods'):
        if getattr(opts, key):
            setattr(opts, key, list(dict.fromkeys(getattr(opts, key))))
    return opts


def main(argv):
    opts = parse(argv)
    if opts.list_tasks:
        tasks, _ = catalogs()
        print(json.dumps({k: {s: tasks[k][s] for s in opts.scenes} for k in opts.task_types}, ensure_ascii=False, indent=2))
        return 0
    previous = None
    if opts.resume:
        output = opts.resume.expanduser().resolve()
        previous = read_json(output/'manifest.json')
        if not previous or previous.get('experiment_type') != 'comparison':
            raise ValueError('不是本入口生成的算法对比批次')
        for key, value in previous['configuration'].items():
            setattr(opts, key, value)
    else:
        output = (opts.output or opts.output_root / datetime.datetime.now().strftime('comparison-%Y%m%d-%H%M%S-%f')).expanduser().resolve()
    if output == ROOT or ROOT in output.parents:
        raise ValueError('结果目录必须在源码仓库外')
    plans = build_plans(opts, output)
    if opts.preview:
        print(json.dumps(dict(output=str(output), total_runs=len(plans),
            configuration={k: getattr(opts, k) for k in CONFIG_KEYS},
            method_counts=dict(collections.Counter(p['method'] for p in plans)),
            examples=[{k: p[k] for k in ('run_name', 'task', 'pose', 'pose_revision', 'target_count', 'planner_commands')} for p in plans[:4]],
            paper_exact_reproduction=False, note='论文任务/方法；Isaac 6.0、4 场景、本地起点/预算/半径，PPL 无 oracle 不计算'), ensure_ascii=False, indent=2))
        return 0
    hashes, repos = source_snapshot()
    _, starts = catalogs()
    resources = {s: records.scene_resource_status(s) for s in opts.scenes}
    for scene, report in resources.items():
        if report.get('source_usd_sha256') != starts[scene]['scene_usd_sha256']:
            raise RuntimeError('场景资源与已检查起点版本不符：' + scene)
    images = image_snapshot(plans)
    # Exact Isaac/robot image configuration and GPU UUIDs are additionally recorded
    # by each existing SessionRecorder; these are not inferred from host GPU count.
    manifest = dict(schema_version=1, experiment_type='comparison', configuration={k: getattr(opts, k) for k in CONFIG_KEYS},
        plans=plans, start_checks={s: starts[s] for s in opts.scenes},
        source_sha256=hashes, repositories=repos, scene_resources=resources,
        runtime_supervision=dict(kit_task_workers=int(os.environ.get('RAVEN_KIT_WORKERS', '1')),
            stream_time_basis='wall_seconds_excluding_observed_clock_pauses',
            stationary_policy='record_and_continue_full_budget', ack_time_basis='simulation_seconds',
            global_plan_trigger='airborne_and_observation_ready_without_path_precondition'),
        images=images, total_runs=len(plans), created_at=datetime.datetime.now().astimezone().isoformat(),
        paper='https://arxiv.org/html/2509.23563v1#A5', paper_exact_reproduction=False,
        note='Only available four scenes; geometry-checked local starts; local 1800s/6m/5m defaults. No oracle PPL. Algorithms are not tuned by this runner.')
    if previous:
        for key in ('source_sha256', 'scene_resources', 'images', 'plans', 'runtime_supervision'):
            if previous[key] != manifest[key]:
                raise RuntimeError('续跑检测到版本/协议变化：' + key + '；请新开批次，避免混组')
        manifest = previous
        rows = read_json(output/'summary.json')
        if not rows or [r['run_name'] for r in rows] != [p['run_name'] for p in plans]:
            raise RuntimeError('断点汇总不完整；拒绝覆盖')
    else:
        output.mkdir(parents=True, exist_ok=False)
        rows = [dict(run_name=p['run_name'], scene=p['scene'], task=p['task'], task_type=p['task_type'],
            start_id=p['start_id'], method=p['method'], target_count=p['target_count'],
            runtime_profile_id=runtime_profile(manifest),
            status='not_run', valid_episode=False, attempt_count=0, failures=[], failure_detail=None,
            exit_code=None, reached_count=None, progress=None, elapsed_sim_s=None, path_length_m=None,
            result_file=str(output/p['run_name']/'result.json')) for p in plans]
        if opts.carry_valid_from:
            carry_valid_results(opts.carry_valid_from, output, manifest, rows)
        records.atomic_json(output/'manifest.json', manifest)
    batch = Batch(opts, output, manifest, rows)
    if opts.background and not opts.worker:
        import fcntl
        with (output/'batch.lock').open('a') as probe:
            try:
                fcntl.flock(probe, fcntl.LOCK_EX | fcntl.LOCK_NB)
            except BlockingIOError:
                raise RuntimeError('这个批次已经在后台运行；请查看 batch.log')
            if not previous:
                batch.save()
        child_args = ['--resume', str(output), '--worker', '--foreground']
        if opts.wait_idle:
            child_args += ['--wait-idle']
        with (output/'batch.log').open('ab') as stream:
            child = subprocess.Popen(['bash', str(ENTRY), *child_args], cwd=ROOT,
                stdin=subprocess.DEVNULL, stdout=stream, stderr=subprocess.STDOUT, start_new_session=True)
        log(f'预检查通过；后台监督进程 PID={child.pid}；SSH 断开不影响。')
        log('看日志：tail -f ' + shlex.quote(str(output/'batch.log')))
        log('看进度：cat ' + shlex.quote(str(output/'batch_status.json')))
        log('当前轮结束后停止：touch ' + shlex.quote(str(output/'STOP_AFTER_CURRENT')))
        log('断点续跑：bash ' + shlex.quote(str(ENTRY)) + ' --resume ' + shlex.quote(str(output)))
        return 0
    # Per-directory lock also prevents two resume workers overwriting the summaries
    # while both wait for the shared simulator lock.
    import fcntl
    with (output/'batch.lock').open('a') as directory_lock:
        fcntl.flock(directory_lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        batch.save()
        def interrupted(signum, frame):
            raise KeyboardInterrupt
        signal.signal(signal.SIGTERM, interrupted)
        signal.signal(signal.SIGINT, interrupted)
        try:
            batch.run()
        except KeyboardInterrupt:
            batch.state = 'interrupted'
            log('已停止；--resume 可继续未完成组合，尝试次数保留')
            return 130
        except Exception as exc:
            batch.state, batch.error = 'blocked', str(exc)
            log('停止队列：' + str(exc))
            return 1
        finally:
            batch.save()
    log(f'批次结束：{batch.state}；有效 {sum(r["valid_episode"] for r in rows)}/{len(rows)}')
    return 0


if __name__ == '__main__':
    try:
        sys.exit(main(sys.argv[1:]))
    except Exception as exc:
        log('启动失败：' + str(exc))
        sys.exit(1)
PYCOMPARISON
