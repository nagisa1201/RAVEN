#!/usr/bin/env python3
"""RAVEN experiment records: telemetry, scoring, continuous flight records and plots.

It never arms or publishes paths. The optional Type III evaluator asks the launcher
to reveal the second query only after the first-class arrival is scored.
All output goes into the run directory outside the source tree by default.
"""
import argparse
import ast
import csv
import datetime
import hashlib
import json
import math
import os
from pathlib import Path
import re
import subprocess
import sys
import time
import uuid

ROOT = Path(__file__).resolve().parent
METHODS = {'raven': 'RAVEN', 'frontier3d': 'Frontier-3D',
           'fpv-lvlm': 'FPV+LVLM', 'vlfm3d': 'VLFM-3D'}
ABLATIONS = {
    'full': ('voxel_behavior', 'ray_behavior', 'lvlm_guided_behavior', 'frontier_behavior'),
    'voxel': ('voxel_behavior', 'frontier_behavior'),
    'ray': ('ray_behavior', 'frontier_behavior'),
    'voxel-ray': ('voxel_behavior', 'ray_behavior', 'frontier_behavior'),
}

NAVIGATION_SENSOR_KEYS = ('left_camera_info', 'right_camera_info', 'stereo_disparity', 'local_planner')

# Shared by the startup gate and passive telemetry; never publishes sensor data.
NAVIGATION_SENSOR_HELPER = r'''
import math
from sensor_msgs.msg import CameraInfo
from stereo_msgs.msg import DisparityImage
from visualization_msgs.msg import MarkerArray
from std_msgs.msg import Bool
from rclpy.qos import qos_profile_sensor_data
def subscribe_navigation_sensors(node, record):
    def info_callback(side):
        def callback(msg):
            valid = (msg.width > 0 and msg.height > 0 and
                     all(math.isfinite(v) for v in list(msg.k) + list(msg.p)) and
                     msg.k[0] > 0 and msg.k[4] > 0 and msg.p[0] > 0)
            if side == 'right':
                valid = valid and msg.p[3] < 0  # Rectified stereo baseline.
            record(side + '_camera_info', bool(valid))
        return callback
    for side in ('left', 'right'):
        node.create_subscription(CameraInfo, '/robot_1/sensors/front_stereo/' + side + '/camera_info',
                                 info_callback(side), qos_profile_sensor_data)
    node.create_subscription(DisparityImage, '/robot_1/sensors/front_stereo/disparity',
        lambda msg: record('stereo_disparity', bool(msg.image.width * msg.image.height and
            math.isfinite(msg.f) and math.isfinite(msg.t) and msg.f > 0 and msg.t > 0)), qos_profile_sensor_data)
    def planner_callback(msg):
        counts = {m.ns: len(m.points) for m in msg.markers if m.action != 2}
        # This is a heartbeat only: an empty free_trajectories marker is NOT
        # evidence of a feasible trajectory or of a command reaching the vehicle.
        record('local_planner', 'free_trajectories' in counts)
        record('local_planner_candidates', {k: counts.get(k, 0) for k in
            ('free_trajectories', 'collision_trajectories', 'unseen_trajectories')})
    node.create_subscription(MarkerArray, '/robot_1/droan/traj_debug',
        planner_callback, qos_profile_sensor_data)
    node.create_subscription(Bool, '/robot_1/droan/stuck',
        lambda msg: record('planner_stuck', msg.data), qos_profile_sensor_data)
'''

# Read-only telemetry: no goal positions or evaluator decisions reach the planner.
EPISODE_HELPER = NAVIGATION_SENSOR_HELPER + r'''
import json, math, os, re, select, sys, time, rclpy
from std_msgs.msg import Bool, String
from rosgraph_msgs.msg import Clock
from nav_msgs.msg import Odometry, Path
from sensor_msgs.msg import PointCloud2, Image
from mavros_msgs.msg import State
from airstack_msgs.msg import TrajectoryXYZVYaw
from visualization_msgs.msg import Marker
from rclpy.qos import qos_profile_sensor_data
rclpy.init()
node = rclpy.create_node('raven_console_evaluation', enable_rosout=False,
                        start_parameter_services=False)
seen, values = {}, {}
last_clock = None
stream_sequence = 0
stop_flag = [False]
def finite_json(value):
    if isinstance(value, float) and not math.isfinite(value): return None
    if isinstance(value, dict): return {k: finite_json(v) for k,v in value.items()}
    if isinstance(value, (list, tuple)): return [finite_json(v) for v in value]
    return value
def stream(kind, data, stamp=None):
    global stream_sequence
    stream_sequence += 1
    print('RAVEN_RECORD ' + json.dumps(finite_json(dict(sequence=stream_sequence, kind=kind,
          sim_time_s=last_clock, wall_time_s=time.time(), source_stamp_s=stamp,
          data=data)), allow_nan=False, separators=(',', ':')), flush=True)
def record(key, value):
    changed = key not in values or values[key] != value
    values[key] = value
    seen[key] = time.monotonic()
    if changed and key not in ('clock', 'odom', 'map', 'image', 'path'):
        stream('state', {'key': key, 'value': value})
def clock_cb(msg):
    global last_clock
    value = msg.clock.sec + msg.clock.nanosec / 1e9
    if value != last_clock:
        record('clock', value)
    last_clock = value
def odom_cb(msg):
    p = msg.pose.pose.position
    q = msg.pose.pose.orientation
    v = msg.twist.twist.linear
    record('odom', {'position': [p.x, p.y, p.z], 'frame': msg.header.frame_id,
                   'stamp': msg.header.stamp.sec + msg.header.stamp.nanosec / 1e9})
    now = time.monotonic()
    keys = ('navigation_mode', 'state', 'actions', 'pause_commanded', 'land_commanded',
            'takeoff_complete', 'global_plan_commanded', 'disarm_commanded')
    stream('odometry', dict(position=[p.x,p.y,p.z], quaternion_xyzw=[q.x,q.y,q.z,q.w],
        velocity=[v.x,v.y,v.z], frame=msg.header.frame_id,
        state={k: values[k] for k in keys if k in values},
        state_ages={k: now-seen[k] for k in keys if k in seen}), values['odom']['stamp'])
def state_cb(msg):
    record('state', {'armed': msg.armed, 'connected': msg.connected, 'mode': msg.mode})
def bool_cb(key):
    def callback(msg): record(key, msg.data)
    return callback
def path_cb(msg):
    record('path', len(msg.poses) > 1)
    poses = []
    for item in msg.poses:
        p, q = item.pose.position, item.pose.orientation
        poses.append(dict(position=[p.x,p.y,p.z], quaternion_xyzw=[q.x,q.y,q.z,q.w],
            frame=item.header.frame_id,
            stamp_s=item.header.stamp.sec + item.header.stamp.nanosec/1e9))
    stream('plan', dict(frame=msg.header.frame_id, poses=poses),
           msg.header.stamp.sec + msg.header.stamp.nanosec/1e9)
def mode_cb(msg):
    match = re.search(r'Exploration Mode:\s*([^\n]+)', msg.text)
    if match:
        record('navigation_mode', match.group(1).strip())
node.create_subscription(String, '/input_prompt', lambda msg: record('task', msg.data), 10)
node.create_subscription(Marker, '/mode_text', mode_cb, 10)
node.create_subscription(Path, '/robot_1/global_plan', path_cb, qos_profile_sensor_data)
node.create_subscription(Clock, '/clock', clock_cb, qos_profile_sensor_data)
node.create_subscription(Odometry, '/robot_1/odometry_conversion/odometry', odom_cb, qos_profile_sensor_data)
node.create_subscription(State, '/robot_1/interface/mavros/state', state_cb, qos_profile_sensor_data)
subscribe_navigation_sensors(node, record)
local_sequence = 0
def local_trajectory_cb(msg):
    global local_sequence
    local_sequence += 1
    points = [[w.position.x, w.position.y, w.position.z] for w in msg.waypoints]
    valid = len(points) > 1 and all(math.isfinite(v) for p in points for v in p)
    record('local_trajectory', dict(sequence=local_sequence, valid=valid, count=len(points),
        frame=msg.header.frame_id, stamp_s=msg.header.stamp.sec + msg.header.stamp.nanosec/1e9,
        first=points[0] if points else None, last=points[-1] if points else None))
node.create_subscription(TrajectoryXYZVYaw, '/robot_1/trajectory_controller/trajectory_segment_to_add',
    local_trajectory_cb, qos_profile_sensor_data)
if os.environ.get('RAVEN_REQUIRE_MAP', '1') == '0':
    node.create_subscription(Image, '/robot_1/sensors/front_stereo/left/image_rect',
        lambda msg: record('image', bool(msg.width * msg.height)), qos_profile_sensor_data)
else:
    node.create_subscription(PointCloud2, '/rayfronts/voxel_rgb',
        lambda msg: record('map', bool(msg.width * msg.height)), qos_profile_sensor_data)
for key in ('global_plan_commanded', 'takeoff_complete', 'pause_commanded', 'land_commanded',
            'disarm_commanded', 'rewind_commanded', 'state_estimate_timed_out'):
    node.create_subscription(Bool, '/robot_1/behavior/' + key + '_success', bool_cb(key), 10)
node.create_subscription(String, '/robot_1/behavior/active_actions',
    lambda msg: record('actions', msg.data), 10)
lvlm_sequence = 0
def lvlm_cb(msg):
    global lvlm_sequence
    lvlm_sequence += 1
    record('lvlm_output', {'text': msg.data, 'sequence': lvlm_sequence})
node.create_subscription(String, '/lvlm_output', lvlm_cb, 10)
def report():
    now = time.monotonic()
    print('RAVEN_EVENT ' + json.dumps(finite_json({'values': values,
          'ages': {k: now - v for k, v in seen.items()}}), allow_nan=False), flush=True)
node.create_timer(0.2, report)
if os.environ.get('RAVEN_RECORD_CONTROL') == '1':
    def stop_requested():
        if select.select([sys.stdin], [], [], 0)[0]:
            if sys.stdin.readline().strip() in ('', 'stop'):
                stop_flag[0] = True
    node.create_timer(0.2, stop_requested)
print('RAVEN_RECORDER_READY', flush=True)
try:
    while rclpy.ok() and not stop_flag[0]:
        rclpy.spin_once(node, timeout_sec=0.2)
except KeyboardInterrupt:
    pass
finally:
    node.destroy_node()
    if rclpy.ok(): rclpy.shutdown()
'''


def load_goals(scene, task, pose):
    path = ROOT / 'RayFronts/rayfronts/annotations' / (scene + '.json')
    data = json.loads(path.read_text())
    classes = set(x.strip().lower() for x in task.split(',') if x.strip())
    available = set(x['class'].strip().lower() for x in data)
    missing = classes - available
    if missing:
        raise ValueError('标注中没有类别 ' + ', '.join(sorted(missing)) +
                         '；可选：' + ', '.join(sorted(available)))
    offset = [float(pose['DRONE_' + k]) for k in ('X', 'Y', 'Z')]
    goals = []
    for index, item in enumerate(data):
        if item['class'].strip().lower() not in classes:
            continue
        box = item['bbox_world']
        center, size = box['center_xyz_m'], box['size_xyz_m']
        angles = box.get('orientation_deg', [0., 0., 0.])
        quaternion = box.get('quat_xyzw')
        if quaternion is not None:
            if (len(quaternion) != 4 or not all(math.isfinite(v) for v in quaternion)
                    or sum(v*v for v in quaternion) < 1e-12):
                raise ValueError('无效标注四元数：' + str(index))
            norm = math.sqrt(sum(v*v for v in quaternion))
            quaternion = [v/norm for v in quaternion]
        if (any(len(x) != 3 for x in (center, size, angles)) or
                not all(math.isfinite(v) for v in [*center, *size, *angles]) or
                any(v <= 0 for v in size)):
            raise ValueError('无效标注包围盒：' + str(index))
        # Same ENU translation as upstream annotation_viz.py. MAVROS local ENU
        # axes are not rotated by the vehicle's initial heading.
        goals.append({'id': index, 'class': item['class'],
                      'center': [c - o for c, o in zip(center, offset)],
                      'center_world': list(center), 'size': size, 'orientation_deg': angles,
                      'quat_xyzw': quaternion, 'source_bbox_world': box})
    if not goals:
        raise ValueError('任务没有可评分的真实目标')
    return goals, str(path), hashlib.sha256(path.read_bytes()).hexdigest()


def box_rotation(goal):
    q = goal.get('quat_xyzw')
    if q is not None:
        x, y, z, w = q
        return ((1-2*(y*y+z*z), 2*(x*y-z*w), 2*(x*z+y*w)),
                (2*(x*y+z*w), 1-2*(x*x+z*z), 2*(y*z-x*w)),
                (2*(x*z-y*w), 2*(y*z+x*w), 1-2*(x*x+y*y)))
    roll, pitch, yaw = map(math.radians, goal['orientation_deg'])
    cr, sr, cp, sp, cy, sy = math.cos(roll), math.sin(roll), math.cos(pitch), math.sin(pitch), math.cos(yaw), math.sin(yaw)
    return ((cy*cp, cy*sp*sr-sy*cr, cy*sp*cr+sy*sr),
            (sy*cp, sy*sp*sr+cy*cr, sy*sp*cr-cy*sr), (-sp, cp*sr, cp*cr))


def box_corners(goal, center=None):
    center = goal['center'] if center is None else center
    rotation = box_rotation(goal)
    return [[center[i] + sum(rotation[i][j] * goal['size'][j]/2 *
                            (1 if index & (1 << j) else -1) for j in range(3))
             for i in range(3)] for index in range(8)]


def box_distance(point, goal):
    """Euclidean point-to-oriented-box distance, metres; zero inside the box."""
    delta = [p - c for p, c in zip(point, goal['center'])]
    rotation = box_rotation(goal)
    local = [sum(rotation[j][i]*delta[j] for j in range(3)) for i in range(3)]
    return math.sqrt(sum(max(abs(v) - s/2, 0.)**2 for v, s in zip(local, goal['size'])))


def scene_resource_status(scene):
    """Evaluation metadata only; an explicit missing-asset allowance is not completeness."""
    path = ROOT / 'AirStack' / 'scenes' / scene / '.raven-offline' / 'resource_status.json'
    if not path.is_file():
        return dict(status='not_audited', scene=scene)
    return dict(json.loads(path.read_text()), report_sha256=hashlib.sha256(path.read_bytes()).hexdigest())


class SimulationClockWatchdog:
    """Exclude observed /clock pauses from individual stream silence timers.

    This affects supervision only. Simulation time and the scoring budget are
    never shifted. Missing telemetry itself is NOT evidence of a clock pause.
    """
    pause_after = 5.0

    def __init__(self):
        self.value = None
        self.last_advance = None
        self.pauses = []
        self.pause_start = None

    def observe(self, value, age, now, co_stalled=False):
        if value is None or not math.isfinite(age) or age < 0:
            return
        if value != self.value:
            advanced_at = now - age
            if self.pause_start is not None and advanced_at > self.pause_start:
                self.pauses.append((self.pause_start, advanced_at))
            self.pause_start = None
            self.value, self.last_advance = value, advanced_at
        elif not co_stalled and self.pause_start is not None:
            self.pauses.append((self.pause_start, now))
            self.pause_start = None
        elif co_stalled and self.clock_age(now) > self.pause_after and self.pause_start is None:
            # Continuing reports must confirm that odometry/cameras also stopped;
            # a broken /clock publisher alone must not exempt every data watchdog.
            self.pause_start = self.last_advance + self.pause_after

    def clock_age(self, now):
        return math.inf if self.last_advance is None else max(0., now-self.last_advance)

    def elapsed(self, since, now):
        intervals = list(self.pauses)
        if self.pause_start is not None:
            intervals.append((self.pause_start, now))
        excluded = sum(max(0., min(end, now)-max(start, since)) for start, end in intervals)
        return max(0., now-since-excluded)

    def stream_age(self, age, now):
        return self.elapsed(now-age, now) if math.isfinite(age) else math.inf


class Episode:
    """Host-side scoring only. All local protocol choices are recorded explicitly."""
    def __init__(self, args, run_dir, emit, now=time.monotonic, goal_loader=None, event_sink=None,
                 task_switch=None):
        self.args, self.run_dir, self.emit, self.now = args, run_dir, emit, now
        self.event_sink = event_sink or (lambda *a, **k: None)
        self.task_switch = task_switch
        self.tasks = task_sequence(args)
        self.stage = 0
        self.switch_requested_at = None
        self.switch_requested_sim = None
        self.observation = 'image' if args.comparison or args.method == 'fpv-lvlm' else 'map'
        self.goals, annotation, digest = (goal_loader or load_goals)(args.env, ', '.join(self.tasks), args.pose)
        self.created = now()
        self.last_event = self.created
        self.started = None
        self.start_sim = None
        self.last_sim = None
        self.last_stamp = None
        self.last_position = None
        self.last_report = 0.
        self.hits = {}
        self.distance = 0.
        self.path_at_600 = 0.
        self.done = False
        self.telemetry = None
        self.trajectory = None
        self.execution_origin = None
        self.stationary_anchor = None
        self.stationary_since = None
        self.last_local_sequence = None
        self.last_local_sim = None
        self.link_lost_since = None
        self.link_grace = args.data_timeout  # Same existing wall-time data watchdog.
        self.clock_watchdog = SimulationClockWatchdog()
        self.result = {'schema_version': 1, 'status': 'waiting_for_navigation',
            'method': args.method, 'method_label': METHODS[args.method], 'seed': args.seed,
            'task_type': task_kind(args), 'experiment_type': experiment_kind(args),
            'variant': getattr(args, 'variant', None),
            'repeat_index': getattr(args, 'repeat_index', 1), 'task_sequence': self.tasks,
            'task_stages': [],
            'comparison': args.comparison, 'required_observation': self.observation,
            'scene': args.env, 'task': args.task, 'pose': args.pose,
            'annotation_file': annotation, 'annotation_sha256': digest,
            'protocol': 'local_progress_validation', 'paper_exact_reproduction': False,
            'paper': 'https://arxiv.org/html/2509.23563v1#S4.SS3',
            'protocol_note': 'Progress K/M follows paper; distance threshold, budget and clock origin are local choices; author values not published in reviewed sources.',
            'goal_radius_m': args.goal_radius, 'waypoint_radius_m': args.waypoint_radius,
            'episode_seconds': args.episode_seconds,
            'episode_wall_timeout_s': args.episode_wall_timeout,
            'required_sensor_streams': list(NAVIGATION_SENSOR_KEYS),
            'local_planner_health_semantics': 'debug heartbeat only; execution is verified separately',
            'flight_link_supervision': dict(disconnect_grace_wall_s=self.link_grace,
                grace_clock='wall_seconds_excluding_observed_clock_pauses',
                confirmed_disarm_or_mode_change='immediate failure when connected',
                scoring_during_unconfirmed_link='no goal arrivals; simulation budget continues',
                interruptions=[]),
            'navigation_execution': dict(local_segments_after_start=0,
                max_displacement_from_start_m=0., confirmed=False,
                review_guard_sim_s=60., stationary_radius_m=0.5,
                stationary_reviews=[],
                note='Passive audit only; stationary/no-path is retained through the full budget, not retried for a better score.'),
            'data_watchdog': dict(stream_timeout_active_wall_s=args.data_timeout,
                clock_stall_timeout_wall_s=args.clock_stall_timeout,
                pause_after_wall_s=self.clock_watchdog.pause_after,
                pauses=[], note='Pause requires clock, odometry and both CameraInfo streams to stop while telemetry reports continue. Isolated stream loss and process exits remain failures.'),
            'scene_resources': scene_resource_status(args.env),
            'budget_clock': 'simulation /clock', 'start_condition': 'armed OFFBOARD, takeoff complete, Follow Global Plan confirmed',
            'pose_source': '/robot_1/odometry_conversion/odometry (MAVROS estimate)',
            'annotation_transform': 'world ENU minus configured spawn translation; same as annotation_viz.py',
            'arrival_rule': 'sampled 3D distance to oriented ground-truth box <= radius; each instance once',
            'collision_detection': 'not available; proximity score is not collision-free certification',
            'PPL': None, 'PPL_note': 'Oracle optimal path d_K is unavailable',
            'lvlm_enabled': args.lvlm, 'macvo_enabled': not args.disable_macvo,
            'random_walk_enabled': args.keep_random_walk, 'goals': self.goals,
            'target_count': len(self.goals), 'reached_count': 0, 'progress': 0.,
            'elapsed_sim_s': 0., 'elapsed_wall_s': 0., 'path_length_m': 0.,
            'path_to_last_goal_m': None, 'reached': [], 'lvlm_responses': 0}
        self.last_lvlm = None
        self.save()
        emit('EPISODE', f'真实目标={len(self.goals)}；半径={args.goal_radius}m；预算={args.episode_seconds}s 仿真时间。参数来源=本地验证，非论文原值。')

    def save(self):
        for index, phase in enumerate(self.result['task_stages']):
            classes = task_classes(phase['task'])
            count = sum(g['class'].strip().lower() in classes for g in self.goals)
            hits = sum(h['class'].strip().lower() in classes and h.get('stage_index') == index + 1
                       for h in self.hits.values())
            phase.update(target_count=count, reached_count=hits, progress=hits/count if count else None)
        self.result.update(reached_count=len(self.hits), progress=len(self.hits)/len(self.goals),
                           path_length_m=self.distance, reached=list(self.hits.values()))
        if self.args.episode_seconds >= 600:
            hits = [hit for hit in self.hits.values() if hit['elapsed_sim_s'] <= 600]
            complete = self.result['elapsed_sim_s'] >= 600 or self.result['status'] == 'all_goals_reached'
            self.result['budget_checkpoint_600s'] = dict(
                status='available' if complete else 'not_reached', budget_sim_s=600,
                reached_count=len(hits), target_count=len(self.goals), progress=len(hits)/len(self.goals),
                reached_ids=[hit['id'] for hit in hits], path_length_m=self.path_at_600,
                note='Prefix of the same extended run, not an independently rerun 600-second trial')
        temporary = self.run_dir / 'result.json.tmp'
        temporary.write_text(json.dumps(self.result, ensure_ascii=False, indent=2, allow_nan=False)+'\n')
        temporary.replace(self.run_dir / 'result.json')

    def finish(self, reason, detail=''):
        if self.done:
            return
        self.done = True
        self.result.update(status=reason, detail=detail,
                           ended_at=datetime.datetime.now().astimezone().isoformat())
        if self.started is not None:
            self.result['elapsed_wall_s'] = self.now() - self.started
        if self.result['task_stages'] and self.result['task_stages'][-1]['score_status'] == 'running':
            self.result['task_stages'][-1].update(end_sim_s=self.last_sim, score_status=reason)
        self.save()
        if self.trajectory:
            self.trajectory.close()
        self.event_sink('episode_ended', sim_time_s=self.last_sim, status=reason, detail=detail)
        self.emit('RESULT', f'{reason} | Progress={len(self.hits)}/{len(self.goals)} '
                  f'({100*len(self.hits)/len(self.goals):.2f}%) | {detail} | {self.run_dir / "result.json"}')

    def flight_link_ready(self, state, age, now):
        # MAVROS reports armed=False and mode='' when HEARTBEAT times out. These
        # fields do not establish an actual PX4 disarm while connected=False.
        if not 0 <= age <= 5:
            return False
        if not state.get('connected'):
            if self.link_lost_since is None:
                self.link_lost_since = now
                gap = dict(start_sim_s=self.last_sim, recovered=False)
                self.result['flight_link_supervision']['interruptions'].append(gap)
                self.event_sink('flight_link_interrupted', sim_time_s=self.last_sim,
                                grace_wall_s=self.link_grace)
                self.emit('EPISODE', f'飞控连接暂未确认；暂停目标判定，沿用 {self.link_grace:g} 秒数据等待窗口，不发送控制指令。')
            if self.clock_watchdog.elapsed(self.link_lost_since, now) >= self.link_grace:
                self.finish('flight_state_changed', f'飞控失联持续超过 {self.link_grace:g} 秒数据等待窗口')
            return False
        if not state.get('armed') or state.get('mode') != 'OFFBOARD':
            self.finish('flight_state_changed', '连接正常时确认解除锁定或退出 OFFBOARD')
            return False
        if self.link_lost_since is not None:
            elapsed = self.clock_watchdog.elapsed(self.link_lost_since, now)
            if elapsed >= self.link_grace:
                self.finish('flight_state_changed', f'飞控恢复超过 {self.link_grace:g} 秒数据等待窗口')
                return False
            self.result['flight_link_supervision']['interruptions'][-1].update(
                recovered=True, duration_wall_s=now-self.link_lost_since,
                duration_active_wall_s=elapsed, end_sim_s=self.last_sim)
            self.event_sink('flight_link_recovered', sim_time_s=self.last_sim,
                            duration_wall_s=now-self.link_lost_since, duration_active_wall_s=elapsed)
            self.emit('EPISODE', f'飞控连接恢复（扣除仿真暂停后 {elapsed:.2f}s），已确认 armed + OFFBOARD；继续原预算。')
            self.link_lost_since = None
        return True

    def event(self, event):
        if self.done:
            return
        now = self.now()
        if self.started is not None and now-self.last_event > self.args.data_timeout:
            self.finish('telemetry_stale', '遥测整体中断超过数据上限，不能将未知间隔视为仿真暂停')
            return
        self.last_event, self.telemetry = now, event
        values, ages = event['values'], event['ages']
        co_stalled = all(k in ages and math.isfinite(ages[k]) and
                         ages[k] >= self.clock_watchdog.pause_after
                         for k in ('odom', 'left_camera_info', 'right_camera_info'))
        self.clock_watchdog.observe(values.get('clock'), ages.get('clock', math.inf), now, co_stalled)
        self.result['data_watchdog']['pauses'] = [dict(
            start_wall_elapsed_s=a-self.created, end_wall_elapsed_s=b-self.created,
            duration_wall_s=b-a) for a, b in self.clock_watchdog.pauses]
        self.result['navigation_sensor_health'] = {
            k: {'valid': bool(values.get(k)), 'age_wall_s': ages.get(k),
                'active_age_wall_s': self.clock_watchdog.stream_age(ages[k], now) if k in ages else None}
            for k in NAVIGATION_SENSOR_KEYS}
        def fresh(key, limit=5.):
            return key in values and 0 <= ages.get(key, math.inf) <= limit
        if fresh('lvlm_output'):
            response = values['lvlm_output']
            # Count response arrivals (even repeated text), not 5 Hz telemetry copies.
            token = response['sequence']
            if token != self.last_lvlm:
                self.last_lvlm = token
                self.result['lvlm_responses'] += 1
                self.emit('LVLM-RESULT', response['text'])
        flight_ready = self.started is None or self.flight_link_ready(
            values.get('state', {}), ages.get('state', math.inf), now)
        if self.done:
            return
        if not fresh('clock') or not fresh('odom'):
            return
        sim = values['clock']
        odom = values['odom']
        point, stamp = odom['position'], odom['stamp']
        if (odom['frame'] != 'map' or len(point) != 3 or
                not all(math.isfinite(v) for v in [sim, stamp, *point])):
            self.finish('invalid_pose', '需要有限数值的 map 坐标位置')
            return
        state = values.get('state', {})
        if self.started is None:
            ready = (fresh('state') and state.get('connected') and state.get('armed') and
                state.get('mode') == 'OFFBOARD' and fresh('takeoff_complete') and values['takeoff_complete'] and
                fresh('global_plan_commanded') and values['global_plan_commanded'] and
                fresh('actions') and 'Follow Global Plan' in values['actions'] and
                all(fresh(k) and values[k] for k in NAVIGATION_SENSOR_KEYS) and
                fresh(self.observation, 60.) and values[self.observation] and
                (self.observation == 'map' or (fresh('path', 30.) and values['path'])))
            if not ready:
                return
            self.started, self.start_sim = now, sim
            self.execution_origin = list(point)
            self.stationary_anchor, self.stationary_since = list(point), sim
            self.last_local_sim = sim
            self.last_local_sequence = values.get('local_trajectory', {}).get('sequence')
            self.result.update(status='running', start_sim_time_s=sim, started_at=datetime.datetime.now().astimezone().isoformat())
            self.result['task_stages'].append(dict(task=self.tasks[0], stage_index=1,
                start_sim_s=sim, end_sim_s=None, score_status='running'))
            self.event_sink('navigation_started', sim_time_s=sim, task=self.args.task, task_type=task_kind(self.args))
            self.trajectory = (self.run_dir / 'trajectory.jsonl').open('w', buffering=1)
            self.emit('EPISODE', 'START：导航已确认，开始计算预算和 Progress。')
        if self.last_sim is not None and sim < self.last_sim - .001:
            self.finish('clock_reset', '仿真时钟倒退，不能合并不同轮次')
            return
        self.last_sim = sim
        elapsed = sim - self.start_sim
        self.result.update(elapsed_sim_s=elapsed, elapsed_wall_s=now-self.started)
        for key in NAVIGATION_SENSOR_KEYS:
            if not values.get(key) or self.clock_watchdog.stream_age(ages.get(key, math.inf), now) > self.args.data_timeout:
                self.finish('sensor_pipeline_failed', f'{key} 缺失、无效或超过数据时限；不是算法搜索失败')
                return
        execution = self.result['navigation_execution']
        local = values.get('local_trajectory', {})
        if fresh('local_trajectory') and local.get('valid') and local.get('sequence') != self.last_local_sequence:
            self.last_local_sequence, self.last_local_sim = local['sequence'], sim
            execution['local_segments_after_start'] += 1
        execution['max_displacement_from_start_m'] = max(
            execution['max_displacement_from_start_m'], math.dist(point, self.execution_origin))
        execution['confirmed'] = (execution['local_segments_after_start'] > 0 and
                                  execution['max_displacement_from_start_m'] >= 2.)
        if math.dist(point, self.stationary_anchor) > execution['stationary_radius_m']:
            self.stationary_anchor, self.stationary_since = list(point), sim
        execution['stationary_sim_s'] = sim - self.stationary_since
        execution['no_local_segment_sim_s'] = sim - self.last_local_sim
        execution['candidate_point_counts'] = values.get('local_planner_candidates')
        if (execution['stationary_sim_s'] >= execution['review_guard_sim_s'] and
                execution['no_local_segment_sim_s'] >= execution['review_guard_sim_s'] and
                fresh('planner_stuck') and values['planner_stuck'] and
                fresh('local_planner_candidates') and
                values['local_planner_candidates'].get('free_trajectories') == 0):
            if not execution['stationary_reviews'] or execution['stationary_reviews'][-1]['anchor_sim_s'] != self.stationary_since:
                review = dict(anchor_sim_s=self.stationary_since, observed_sim_s=sim,
                    candidate_point_counts=values['local_planner_candidates'])
                execution['stationary_reviews'].append(review)
                self.event_sink('navigation_stationary_review', sim_time_s=sim, **review)
                self.emit('EPISODE', '持续停留且无可行局部轨迹；只记录，不提前结束、不自动恢复，继续原仿真预算。')
        if elapsed > self.args.episode_seconds:
            # Link confirmation must not grant extra scoring/distance samples
            # beyond the unchanged simulation budget.
            if flight_ready:
                self.finish('budget_exhausted', '仿真时间预算耗尽，保留部分完成比例')
            return
        for key in ('pause_commanded', 'land_commanded', 'disarm_commanded', 'rewind_commanded'):
            if fresh(key) and values[key]:
                self.finish('mode_changed', key)
                return
        if (len(self.tasks) == 2 and self.switch_requested_at is None and fresh('task') and
                task_classes(values['task']) != task_classes(self.tasks[0])):
            self.finish('task_protocol_violation', '第一类实例到达前任务被外部切换')
            return
        if self.switch_requested_at is not None and self.stage == 0:
            # Only enable second-class scoring after observing its actual publication.
            if fresh('task') and task_classes(values['task']) == task_classes(self.tasks[1]):
                self.stage = 1
                self.result['task_stages'].append(dict(task=self.tasks[1], stage_index=2,
                    start_sim_s=sim, end_sim_s=None, score_status='running'))
                self.event_sink('task_revealed', sim_time_s=sim, task=self.tasks[1], stage_index=2)
                self.save()
            elif sim - self.switch_requested_sim > 15:
                self.finish('task_switch_timeout', '第二阶段任务未在 /input_prompt 上确认')
                return
        if stamp != self.last_stamp:
            if self.last_stamp is not None and stamp < self.last_stamp:
                self.finish('odometry_reset', '里程计时间倒退')
                return
            if self.last_position is not None:
                self.distance += math.dist(point, self.last_position)
            self.last_position, self.last_stamp = point, stamp
            if elapsed <= 600:
                self.path_at_600 = self.distance
            self.trajectory.write(json.dumps({'sim_elapsed_s': elapsed, 'wall_elapsed_s': now-self.started,
                'odom_stamp': stamp, 'position_map': point, 'path_length_m': self.distance})+'\n')
            for goal in self.goals if flight_ready else ():
                if goal['id'] in self.hits:
                    continue
                if len(self.tasks) == 2 and self.stage == 0 and goal['class'].strip().lower() not in task_classes(self.tasks[0]):
                    continue
                distance = box_distance(point, goal)
                if distance <= self.args.goal_radius:
                    self.hits[goal['id']] = {'id': goal['id'], 'class': goal['class'],
                        'distance_m': distance, 'position_map': point, 'elapsed_sim_s': elapsed,
                        'elapsed_wall_s': now-self.started, 'path_length_m': self.distance,
                        'stage_index': self.stage + 1}
                    self.result['path_to_last_goal_m'] = self.distance
                    self.event_sink('goal_reached', sim_time_s=sim, **self.hits[goal['id']])
                    self.emit('EPISODE', f'REACHED {goal["class"]}#{goal["id"]} distance={distance:.3f}m；{len(self.hits)}/{len(self.goals)}')
                    self.save()
            if len(self.tasks) == 2 and self.stage == 0 and self.hits and self.switch_requested_at is None:
                self.switch_requested_at = now
                self.switch_requested_sim = sim
                self.result['task_stages'][0].update(end_sim_s=sim, score_status='first_class_found')
                self.event_sink('task_switch_requested', sim_time_s=sim, task=self.tasks[1], stage_index=2)
                if self.task_switch is None:
                    self.finish('task_switch_failed', '没有连接顺序任务发布器')
                    return
                try:
                    self.task_switch(self.tasks[1])
                except Exception as exc:
                    self.finish('task_switch_failed', str(exc))
                    return
                self.save()
            if len(self.hits) == len(self.goals):
                self.finish('all_goals_reached', '全部真实目标实例满足配置的距离条件')
                return
        if elapsed >= self.args.episode_seconds and flight_ready:
            self.finish('budget_exhausted')

    def tick(self):
        if self.done:
            return
        now = self.now()
        if now-self.last_event > self.args.data_timeout:
            if self.started is not None:
                self.finish('telemetry_stale', '记录器遥测整体中断；不能据此推断仿真暂停')
                return
        if self.started is not None and self.clock_watchdog.clock_age(now) > self.args.clock_stall_timeout:
            self.finish('simulation_clock_stalled', '遥测仍在，但 /clock 超过现实时间保护上限未推进')
            return
        if self.link_lost_since is not None and self.clock_watchdog.elapsed(self.link_lost_since, now) >= self.link_grace:
            self.finish('flight_state_changed', f'飞控失联持续超过 {self.link_grace:g} 秒数据等待窗口')
            return
        if (self.switch_requested_sim is not None and self.stage == 0 and
                self.last_sim is not None and self.last_sim-self.switch_requested_sim > 15):
            self.finish('task_switch_timeout', '第二阶段任务未在 /input_prompt 上确认')
            return
        if self.started is None:
            if now-self.created > self.args.auto_timeout:
                self.finish('startup_timeout', '在启动等待上限内未进入导航')
        else:
            if now-self.started > self.args.episode_wall_timeout:
                self.finish('wall_watchdog', '真实时间保护上限；不算论文预算正常结束')
            event = self.telemetry or {'ages': {}}
            for key in ('clock', 'odom', self.observation, 'state', 'actions') + NAVIGATION_SENSOR_KEYS:
                age = event['ages'].get(key, math.inf) + now-self.last_event
                active_age = self.clock_watchdog.stream_age(age, now)
                if active_age > self.args.data_timeout:
                    self.finish('data_stale', f'{key} 未更新 {age:.1f} 现实秒，其中 {active_age:.1f}s 不属于已观测的仿真暂停')
                    break
        if not self.done and now-self.last_report >= 10:
            self.last_report = now
            self.save()
            self.emit('EPISODE', f'{self.result["status"]} | Progress={len(self.hits)}/{len(self.goals)} '
                f'| sim={self.result["elapsed_sim_s"]:.1f}/{self.args.episode_seconds:.1f}s '
                f'| wall={self.result["elapsed_wall_s"]:.1f}s | path={self.distance:.1f}m')



MODE_COLORS = {'Frontier-based': '#64748b', 'Voxel-based': '#16a34a',
               'Ray-based': '#2563eb', 'LVLM-guided': '#9333ea',
               'VLFM-based': '#0891b2', 'FPV+LVLM': '#c026d3',
               'unknown': '#a3a3a3', 'Pause': '#ef4444', 'Takeoff': '#f59e0b',
               'Land': '#92400e', 'Disarmed': '#475569', 'Follow Global Plan': '#10b981'}


def atomic_json(path, value):
    temporary = path.with_name(path.name + '.tmp')
    temporary.write_text(json.dumps(value, ensure_ascii=False, indent=2, allow_nan=False) + '\n')
    temporary.replace(path)


def task_classes(text):
    return sorted(set(x.strip().lower() for x in (text or '').split(',') if x.strip()))


def task_kind(args, text=None):
    declared = getattr(args, 'task_type', None)
    return declared or ('II' if len(task_classes(text if text is not None else args.task)) > 1 else 'I')


def task_sequence(args):
    """Second query stays in the host evaluator until the first-class arrival."""
    following = getattr(args, 'next_task', None)
    return [args.task, following] if following else [args.task]


def experiment_kind(args):
    return 'comparison' if getattr(args, 'comparison', False) else getattr(args, 'experiment_type', 'single_run')


class SessionRecorder:
    """Passive, whole-scene recorder; task changes and Pause never close its files.

    Each received odometry/path message is written immediately. ROS QoS delivery
    is not a guarantee of recording every message published by the simulator.
    Algorithm modes and flight execution states are separate dimensions.
    """
    def __init__(self, args, run_dir, emit, now=time.monotonic):
        self.args, self.run_dir, self.emit, self.now = args, Path(run_dir), emit, now
        self.run_dir.mkdir(parents=True, exist_ok=True)
        self.created = now()
        self.last_save = self.created
        self.closed = False
        self.sequence = 0
        self.last_source_sequence = None
        self.last_sim = None
        self.last_odom = None
        self.last_effective_state = None
        self.segment = 0
        self.total_distance = 0.
        self.phase = None
        self.phases = []
        self.files = {}
        names = ('flight_trajectory.jsonl', 'waypoints.jsonl', 'events.jsonl')
        if any((self.run_dir / name).exists() for name in (*names, 'session.json')):
            raise FileExistsError('拒绝覆盖已有实验记录：' + str(self.run_dir))
        for name in names:
            self.files[name] = (self.run_dir / name).open('x', buffering=1)
        self.metadata = dict(schema_version=1, run_id=self.run_dir.name + '-' + uuid.uuid4().hex[:12],
            run_directory=str(self.run_dir.resolve()),
            experiment_type=experiment_kind(args), method=args.method,
            declared_variant=getattr(args, 'variant', None),
            repeat_index=getattr(args, 'repeat_index', 1), configured_task_sequence=task_sequence(args),
            task_type=task_kind(args), task_type_source='declared' if getattr(args, 'task_type', None) else 'inferred_from_initial_query',
            configured_task=args.task, scene=args.env, pose=args.pose, seed=args.seed,
            episode_seconds=args.episode_seconds, goal_radius_m=args.goal_radius,
            episode_wall_timeout_s=getattr(args, 'episode_wall_timeout', None),
            scene_resources=scene_resource_status(args.env),
            waypoint_radius_m=args.waypoint_radius,
            started_at=datetime.datetime.now(datetime.timezone.utc).isoformat(),
            coordinate_frame='map', pose_source='MAVROS odometry estimate, not simulator ground truth',
            sampling='every received odometry and global-plan message; no recorder downsampling',
            clock_policy='simulation /clock + message source stamp + UTC receipt + host monotonic time',
            trajectory_scope='whole session including startup, takeoff, Pause and task changes',
            path_length_policy='sum of continuous received odometry segments; exclude frame/clock resets and gaps over 1 simulation second',
            mode_source='/mode_text; unavailable mode remains unknown, never guessed from method name',
            task_stage_source='changes received on /input_prompt; a change does not prove previous task completion',
            record_only=True, phases=self.phases, counts={'odometry': 0, 'plans': 0, 'events': 0},
            source_sequence_gaps=0, path_length_m=0., recording_status='running',
            collision_detection='unavailable', paper_exact_reproduction=False)
        self.capture_ground_truth()
        atomic_json(self.run_dir / 'session.json', self.metadata)

    def capture_ground_truth(self):
        """Archive evaluator-only target annotations, never publish them to the policy."""
        record = dict(run_id=self.metadata['run_id'], scene=self.args.env,
                      task_sequence=task_sequence(self.args), status='unavailable',
                      source_kind='scene annotation boxes; not detector predictions',
                      world_frame='Isaac world ENU', navigation_frame='map',
                      world_to_map='subtract configured spawn translation; ENU axes unchanged',
                      spawn_pose=self.args.pose, targets=[])
        try:
            goals, annotation, digest = load_goals(
                self.args.env, ', '.join(task_sequence(self.args)), self.args.pose)
            for goal in goals:
                goal['center_map'] = list(goal['center'])
                goal['corners_map'] = box_corners(goal)
                goal['corners_world'] = box_corners(goal, goal['center_world'])
            record.update(status='available', annotation_file=annotation, annotation_sha256=digest,
                          targets=goals, annotation_snapshot=json.loads(Path(annotation).read_text()))
        except (OSError, ValueError, KeyError, TypeError) as exc:
            record['error'] = str(exc)
        atomic_json(self.run_dir/'ground_truth_goals.json', record)
        self.metadata['ground_truth_file'] = 'ground_truth_goals.json'
        self.metadata['ground_truth_status'] = record['status']
        with (self.run_dir/'ground_truth_goals.csv').open('w', newline='') as file:
            fields = ['run_id', 'scene', 'task', 'target_id', 'class',
                      'world_x_m', 'world_y_m', 'world_z_m', 'map_x_m', 'map_y_m', 'map_z_m',
                      'size_x_m', 'size_y_m', 'size_z_m', 'orientation_deg', 'quat_xyzw']
            writer = csv.DictWriter(file, fieldnames=fields)
            writer.writeheader()
            for goal in record['targets']:
                row = dict(run_id=record['run_id'], scene=self.args.env, task=self.args.task,
                           target_id=goal['id'], **{'class': goal['class']},
                           orientation_deg=json.dumps(goal['orientation_deg']),
                           quat_xyzw=json.dumps(goal.get('quat_xyzw')))
                for prefix, values in [('world',goal['center_world']), ('map',goal['center_map']), ('size',goal['size'])]:
                    row.update({prefix+'_'+axis+'_m': value for axis,value in zip('xyz',values)})
                writer.writerow(row)

    def capture_metadata(self):
        def command(argv):
            try:
                p = subprocess.run(argv, capture_output=True, text=True, timeout=8)
                return p.stdout.strip() if p.returncode == 0 else None
            except (OSError, subprocess.TimeoutExpired):
                return None
        repositories = {}
        for relative in ('.', 'RayFronts', 'LVLM', 'AirStack', 'AirStack/simulation/isaac-sim/extensions/PegasusSimulator'):
            path = ROOT / relative
            diff = command(['git', '-C', str(path), 'diff', '--no-ext-diff', '--binary', 'HEAD', '--'])
            repositories[relative] = dict(commit=command(['git', '-C', str(path), 'rev-parse', 'HEAD']),
                status=command(['git', '-C', str(path), 'status', '--short']),
                tracked_changes_sha256=hashlib.sha256(diff.encode()).hexdigest() if diff is not None else None)
        source_names = ('raven_experiment_recorder.py', 'launch_raven_console.py', 'run_raven_experiment.sh',
                        'run_raven_comparison.sh', 'RayFronts/rayfronts/behavior_manager.py',
                        'RayFronts/rayfronts/utils.py',
                        'RayFronts/rayfronts/datasets/ros.py',
                        'RayFronts/rayfronts/visualizers/base.py',
                        'RayFronts/rayfronts/mapping_server_rosnode.py',
                        'RayFronts/rayfronts/behaviors/voxel_behavior.py',
                        'RayFronts/rayfronts/behaviors/ray_behavior.py',
                        'RayFronts/rayfronts/behaviors/frontier_behavior.py',
                        'RayFronts/rayfronts/behaviors/lvlm_behavior.py',
                        'RayFronts/rayfronts/visualizers/ros.py',
                        'RayFronts/rayfronts/vlfm_manager.py', 'RayFronts/run_mapping_server_rosnode.sh',
                        'RayFronts/rayfronts/mapping/semantic_ray_frontiers_map.py',
                        'RayFronts/run_vlfm.sh', 'LVLM/baseline.py', 'LVLM/internvl3.py',
                        'AirStack/robot/ros_ws/src/autonomy/3_local/b_planners/trajectory_library/src/trajectory_library.cpp',
                        'AirStack/robot/ros_ws/src/autonomy/3_local/b_planners/trajectory_library/include/trajectory_library/trajectory_library.hpp',
                        'AirStack/robot/ros_ws/src/autonomy/3_local/c_controls/trajectory_controller/src/trajectory_controller.cpp',
                        'AirStack/robot/ros_ws/src/autonomy/3_local/b_planners/droan_gl/src/expand.cpp',
                        'AirStack/robot/ros_ws/src/autonomy/3_local/b_planners/droan_gl/src/gl_interface.cpp',
                        'AirStack/robot/ros_ws/src/autonomy/3_local/b_planners/droan_gl/include/droan_gl/gl_interface.hpp',
                        'AirStack/robot/ros_ws/src/autonomy/3_local/b_planners/droan_gl/shaders/disparity_expand_horizontal.cs',
                        'AirStack/robot/ros_ws/src/autonomy/3_local/b_planners/droan_gl/shaders/disparity_expand_vertical.cs',
                        'AirStack/robot/ros_ws/src/robot_bringup/launch/sim.launch.xml',
                        'AirStack/simulation/isaac-sim/extensions/PegasusSimulator/extensions/pegasus.simulator/pegasus/simulator/ogn/api/spawn_zed_camera.py',
                        'AirStack/simulation/isaac-sim/extensions/PegasusSimulator/extensions/pegasus.simulator/pegasus/simulator/logic/vehicles/vehicle.py',
                        'AirStack/simulation/isaac-sim/extensions/PegasusSimulator/extensions/pegasus.simulator/pegasus/simulator/logic/vehicles/multirotor.py',
                        'AirStack/simulation/isaac-sim/launch_scripts/' + self.args.env + '_Launch.py')
        sources = {name: dict(sha256=hashlib.sha256((ROOT/name).read_bytes()).hexdigest(),
                             text=(ROOT/name).read_text()) for name in source_names if (ROOT/name).is_file()}
        atomic_json(self.run_dir / 'source_snapshot.json', sources)
        self.metadata['repositories'] = repositories
        self.metadata['gpu_inventory'] = command(['nvidia-smi', '--query-gpu=uuid,name,driver_version,memory.total', '--format=csv,noheader'])
        self.metadata['container_images'] = command(['docker', 'ps', '--format', '{{.Names}}\t{{.Image}}\t{{.ID}}'])
        container_ids = command(['docker', 'ps', '-q'])
        if container_ids:
            self.metadata['container_image_ids'] = command(['docker', 'inspect', '--format',
                '{{.Name}}\t{{.Image}}\t{{.Config.Image}}', *container_ids.split()])
        self.metadata['simulator_declared_version'] = '6.0.0' if 'ISAAC_SIM_VERSION=6.0.0' in (ROOT/'AirStack/.env').read_text() else 'see AirStack configuration'
        self.metadata['simulator_version'] = command(['docker', 'exec', 'isaac-sim', 'cat', '/isaac-sim/VERSION'])
        self.metadata['model_cache_revisions'] = {}
        for cache in (Path.home()/'.cache/huggingface/hub', Path.home()/'.cache/raven/huggingface/hub'):
            for ref in cache.glob('models--*/refs/*'):
                if ref.is_file() and any(token in str(ref).lower() for token in ('siglip','radio','internvl')):
                    self.metadata['model_cache_revisions'][str(ref)] = ref.read_text().strip()
        self.metadata['configured_modules'] = self.configured_modules()
        launched_here = hasattr(self.args, 'low_vram')
        self.metadata['simulator_execution'] = dict(
            multi_gpu=(os.environ.get('RAVEN_SIM_MULTI_GPU', '0') == '1') if launched_here else None,
            active_gpu='auto_for_display' if launched_here else None,
            headless=getattr(self.args, 'low_vram', None),
            physics_and_sensor_settings='physics timestep and sensor dimensions/intrinsics/rates unchanged' if launched_here else 'not_observed',
            provenance='launcher configuration' if launched_here else 'passive observer; runtime flags not inferred')
        self.metadata['module_configuration_source'] = 'source_snapshot.json; actual active mode in events/trajectory'
        source_text = lambda name: sources.get(name, {}).get('text', '')
        planner = 'AirStack/robot/ros_ws/src/autonomy/3_local/b_planners/'
        queue_source = source_text('RayFronts/rayfronts/datasets/ros.py')
        queue_default = re.search(r'frame_queue_size: int = (\d+)', queue_source)
        trajectory_source = source_text(planner + 'trajectory_library/src/trajectory_library.cpp')
        gl_source = source_text(planner + 'droan_gl/src/gl_interface.cpp')
        self.metadata['reproduction_stability_profile'] = dict(
            profile_id='reproduction_environment_stability_20261208',
            validation_status='pending_validation',
            provenance='source inspection; runtime observations are recorded separately',
            fixes=dict(
                nvidia_egl=dict(source_present='EGL_PLATFORM_DEVICE_EXT' in source_text(planner + 'droan_gl/src/gl_interface.cpp'),
                                runtime_evidence='runtime_observations.planner_gl'),
                synchronized_frame_queue=dict(source_present='get_nowait()' in queue_source and 'frame_queue_size' in queue_source,
                    source_default_pending_frames=int(queue_default.group(1)) if queue_default else None,
                    runtime_evidence='runtime_observations.frame_queue'),
                trajectory_tf_timestamp=dict(source_present='traj.to_frame(frame_id, traj.get_stamp())' in trajectory_source),
                empty_depth_visualization_guard=dict(source_present='if mask.any():' in source_text('RayFronts/rayfronts/visualizers/base.py'),
                    scope='diagnostic depth color image only; mapping depth and similarity math unchanged'),
                time_aware_trajectory_merge=dict(validation_status='withdrawn_not_active',
                    source_present='merge_at_time(' in trajectory_source,
                    note='The lookahead stamp/path-anchor candidate patch was withdrawn; the existing min_time rejection guard remains active'),
                planner_gpu_binding_and_fault=dict(validation_status='pending_validation',
                    binding_source_present='PLANNER_GPU_BOUND' in gl_source,
                    fault_source_present='PLANNER_GPU_FAULT' in gl_source,
                    runtime_evidence='local_planner_execution; runtime_observations.planner_gl',
                    scope='Explicit PCI binding and fault termination; origin consistency checks candidate first-point xyz only'),
                disparity_shader_boundary_guards=dict(validation_status='pending_validation',
                    scope='Actual output-image bounds and pre-clipped integer loops; valid-pixel formulas and NaN-to-int behavior unchanged',
                    implementation_evidence='source_snapshot.json: disparity_expand_horizontal.cs and disparity_expand_vertical.cs')))
        radius = getattr(self.args, 'waypoint_radius', None)
        self.metadata['experiment_configuration'] = dict(
            waypoint_radius_m=radius, author_waypoint_radius_m=3.0,
            waypoint_radius_differs_from_author=(radius != 3.0) if radius is not None else None,
            macvo_requested=(not self.args.disable_macvo) if launched_here else None,
            random_walk_requested=self.args.keep_random_walk if launched_here else None,
            note='Experiment choices, separate from stability fixes; requests are not proof of active processes')
        self.metadata['simulator_execution']['headless_declared'] = getattr(self.args, 'low_vram', None)
        self._capture_runtime_observations()
        self.save()

    def _capture_runtime_observations(self):
        """Read existing logs only; never infer an active backend from a flag."""
        patterns = {
            'headless': ('ISAAC', re.compile(r'\[Render\] headless=(True|False), disable_viewport_updates=(True|False)')),
            'planner_gl': ('ROBOT', re.compile(r'Planner OpenGL: NVIDIA EGL device (\d+)|NVIDIA EGL unavailable; using the desktop OpenGL context')),
            'frame_queue': ('RAYFRONTS', re.compile(r'\[FrameQueue\] max_pending=(\d+) policy=(\w+) frame_skip=(-?\d+)')),
        }
        observed = {}
        for key, (label, pattern) in patterns.items():
            evidence = dict(status='not_observed', value=None)
            for suffix in ('.3', '.2', '.1', ''):
                path = self.run_dir / (label + '.log' + suffix)
                try:
                    with path.open(errors='replace') as log:
                        for line in log:
                            line = re.sub(r'\x1b\[[0-?]*[ -/]*[@-~]', '', line)
                            if key == 'planner_gl' and '[expand-' in line:
                                renderer = re.search(r'\bRenderer:\s+(.+)', line)
                                binding = re.search(
                                    r'\bPLANNER_GPU_BOUND requested_pci=(\S+) actual_pci=(\S+) '
                                    r'render_node=(\S+) renderer=(.+)$', line.rstrip('\r\n'))
                                if renderer or binding:
                                    execution = self.metadata.setdefault('local_planner_execution', {})
                                    if renderer:
                                        execution.update(opengl_renderer=renderer.group(1).strip())
                                        execution.setdefault('provenance', 'droan_gl GL_RENDERER output in ROBOT.log')
                                    if binding:
                                        execution.update(
                                            requested_pci=binding.group(1), actual_pci=binding.group(2),
                                            render_node=binding.group(3), opengl_renderer=binding.group(4).strip())
                                        execution.setdefault('gpu_binding_provenance', 'PLANNER_GPU_BOUND output in ROBOT.log')
                                        evidence = dict(status='observed_in_runtime_log',
                                            value=dict(backend='nvidia_egl', requested_pci=binding.group(1),
                                                actual_pci=binding.group(2), render_node=binding.group(3)),
                                            source=path.name, line=line.strip())
                                        continue
                            match = pattern.search(line)
                            if not match:
                                continue
                            if key == 'headless':
                                value = dict(headless=match[1] == 'True', disable_viewport_updates=match[2] == 'True')
                            elif key == 'planner_gl':
                                value = dict(backend='nvidia_egl' if match[1] is not None else 'desktop_glfw_fallback',
                                             device_index=int(match[1]) if match[1] is not None else None)
                            else:
                                value = dict(max_pending=int(match[1]), policy=match[2], frame_skip=int(match[3]))
                            evidence = dict(status='observed_in_runtime_log', value=value,
                                            source=path.name, line=line.strip())
                except OSError:
                    continue
            observed[key] = evidence
        self.metadata['runtime_observations'] = observed

    def configured_modules(self):
        """Read local declarations only; this is not proof of an attached process's configuration."""
        method = self.args.method
        behaviors = []
        if method == 'raven' and getattr(self.args, 'ablation', None):
            behaviors = list(ABLATIONS[self.args.ablation])
        elif method == 'frontier3d':
            behaviors = ['frontier_behavior']
        elif method in ('raven', 'vlfm3d'):
            filename = 'behavior_manager.py' if method == 'raven' else 'vlfm_manager.py'
            tree = ast.parse((ROOT/'RayFronts/rayfronts'/filename).read_text())
            for cls in (x for x in tree.body if isinstance(x, ast.ClassDef)):
                for function in (x for x in cls.body if isinstance(x, ast.FunctionDef) and x.name == '__init__'):
                    for statement in function.body:
                        if isinstance(statement, ast.Assign) and any(isinstance(t, ast.Attribute) and t.attr == 'behaviors' for t in statement.targets):
                            if isinstance(statement.value, ast.List):
                                behaviors = [x.attr for x in statement.value.elts if isinstance(x, ast.Attribute)]
        return dict(behavior_list=behaviors, image_encoder=method != 'fpv-lvlm',
                    lvlm_process=getattr(self.args, 'lvlm', None),
                    provenance='local source + declared method; observed state is recorded separately')

    def save(self):
        self.metadata['path_length_m'] = self.total_distance
        atomic_json(self.run_dir / 'session.json', self.metadata)

    def write(self, filename, record):
        self.files[filename].write(json.dumps(record, ensure_ascii=False, separators=(',', ':'), allow_nan=False) + '\n')

    def event(self, kind, envelope, **data):
        self.metadata['counts']['events'] += 1
        self.write('events.jsonl', dict(envelope, event=kind, **data))

    def _new_task(self, text, envelope):
        targets = task_classes(text)
        if self.phase and self.phase['targets'] == targets:
            return
        if self.phase:
            self.phase.update(end_sim_s=envelope['sim_time_s'], end_wall_time_s=envelope['wall_time_s'],
                              end_reason='task_changed')
        phase = dict(task_id=len(self.phases)+1, task=text, targets=targets,
                     task_type=task_kind(self.args, text), start_sim_s=envelope['sim_time_s'],
                     start_wall_time_s=envelope['wall_time_s'], end_sim_s=None,
                     reached_count=None, target_count=None, progress=None,
                     score_status='not_scored_by_passive_recorder')
        try:
            goals, _, digest = load_goals(self.args.env, text, self.args.pose)
            phase.update(target_count=len(goals), annotation_sha256=digest)
        except (ValueError, OSError, KeyError, TypeError) as exc:
            phase['annotation_error'] = str(exc)
        self.phases.append(phase)
        self.phase = phase
        self.event('task_started', dict(envelope, task_id=phase['task_id'], task=text), targets=targets,
                   task_type=phase['task_type'])
        self.save()

    @staticmethod
    def effective_state(data):
        values, ages = data.get('state', {}), data.get('state_ages', {})
        def fresh(key, limit=5.):
            return key in values and 0 <= ages.get(key, math.inf) <= limit
        nav = values.get('navigation_mode', 'unknown') if fresh('navigation_mode', 60.) else 'unknown'
        actions = values.get('actions', '') if fresh('actions') else ''
        flight = 'unknown'
        if fresh('pause_commanded') and values['pause_commanded'] or 'Pause' in actions:
            flight = 'Pause'
        elif fresh('land_commanded') and values['land_commanded'] or 'Land' in actions:
            flight = 'Land'
        elif 'Takeoff' in actions:
            flight = 'Takeoff'
        elif 'Follow Global Plan' in actions:
            flight = 'Follow Global Plan'
        elif fresh('state') and not values['state'].get('armed'):
            flight = 'Disarmed'
        fcu = values.get('state', {}) if fresh('state') else {}
        return dict(navigation_mode=nav, flight_state=flight, active_actions=actions,
                    armed=fcu.get('armed'), fcu_mode=fcu.get('mode'), connected=fcu.get('connected'))

    def consume(self, message):
        if self.closed:
            return
        self.sequence += 1
        source_sequence = message.get('sequence')
        sim = message.get('sim_time_s')
        if source_sequence is not None and self.last_source_sequence is not None:
            self.metadata['source_sequence_gaps'] += max(0, source_sequence-self.last_source_sequence-1)
        self.last_source_sequence = source_sequence
        envelope = dict(sequence=self.sequence, source_sequence=source_sequence,
            sim_time_s=sim, wall_time_s=message.get('wall_time_s', time.time()),
            host_elapsed_s=self.now()-self.created, source_stamp_s=message.get('source_stamp_s'),
            segment=self.segment, task_id=self.phase['task_id'] if self.phase else None,
            task=self.phase['task'] if self.phase else None,
            task_type=self.phase['task_type'] if self.phase else task_kind(self.args))
        if sim is not None and self.last_sim is not None and sim < self.last_sim-0.001:
            self.segment += 1
            self.last_odom = None
            self.event('clock_reset', envelope, previous_sim_time_s=self.last_sim)
        if sim is not None:
            self.last_sim = sim
        envelope['segment'] = self.segment
        data, kind = message.get('data', {}), message['kind']
        if kind == 'state':
            if data['key'] == 'task':
                self._new_task(data['value'], envelope)
            else:
                self.event('state_changed', envelope, **data)
        elif kind == 'plan':
            self.metadata['counts']['plans'] += 1
            self.write('waypoints.jsonl', dict(envelope, **data))
        elif kind == 'odometry':
            self.metadata['counts']['odometry'] += 1
            point, frame, stamp = data.get('position', []), data.get('frame'), message.get('source_stamp_s')
            valid = len(point) == 3 and all(isinstance(x, (int, float)) and math.isfinite(x) for x in point)
            if not valid:
                self.event('invalid_odometry', envelope, raw=data)
                self.segment += 1
                self.last_odom = None
                return
            if self.last_odom:
                old_point, old_frame, old_stamp, old_sim = self.last_odom
                reset = frame != old_frame or (stamp is not None and old_stamp is not None and stamp < old_stamp)
                gap = sim is not None and old_sim is not None and sim-old_sim > 1.
                if reset or gap:
                    self.segment += 1
                    envelope['segment'] = self.segment
                    self.event('trajectory_gap' if gap else 'odometry_reset', envelope)
                elif stamp != old_stamp:
                    self.total_distance += math.dist(point, old_point)
            self.last_odom = (point, frame, stamp, sim)
            state = self.effective_state(data)
            if state != self.last_effective_state:
                self.event('effective_state_changed', envelope, **state)
                self.last_effective_state = state
            row = dict(envelope, frame=frame, position=point, quaternion_xyzw=data.get('quaternion_xyzw'),
                       velocity=data.get('velocity'), path_length_m=self.total_distance, **state)
            self.write('flight_trajectory.jsonl', row)
        else:
            self.event(kind, envelope, **data)
        if self.now()-self.last_save >= 10:
            self.last_save = self.now()
            self.save()

    def record_score(self, result):
        """Attach the evaluator's result; never relabel partial observations as scores."""
        atomic_json(self.run_dir / 'result.json', result)
        self.metadata['evaluation_status'] = result.get('status')
        scores = result.get('task_stages') or [dict(result, score_status=result.get('status'))]
        for score in scores:
            matches = [phase for phase in self.phases if phase['targets'] == task_classes(score.get('task'))]
            if len(matches) == 1:
                for key in ('target_count', 'reached_count', 'progress'):
                    matches[0][key] = score.get(key)
                matches[0]['score_status'] = score.get('score_status')
        self.save()

    def evaluation_event(self, kind, sim_time_s=None, **data):
        envelope = dict(sim_time_s=sim_time_s, wall_time_s=time.time(), host_elapsed_s=self.now()-self.created,
                        segment=self.segment, task_id=self.phase['task_id'] if self.phase else None,
                        task=self.phase['task'] if self.phase else self.args.task,
                        task_type=self.phase['task_type'] if self.phase else task_kind(self.args))
        self.event(kind, envelope, **data)

    def close(self, plot=True):
        if self.closed:
            return
        self.closed = True
        if self.phase:
            self.phase.update(end_sim_s=self.last_sim, end_wall_time_s=time.time(), end_reason='session_ended')
        for file in self.files.values():
            file.close()
        self.metadata.update(recording_status='closed', ended_at=datetime.datetime.now(datetime.timezone.utc).isoformat())
        self._capture_runtime_observations()
        self.save()
        with (self.run_dir/'tasks.csv').open('w', newline='') as file:
            identity = {key: self.metadata.get(key) for key in
                        ('run_id','experiment_type','method','declared_variant','repeat_index','scene','seed')}
            fields = (*identity, 'task_id','task_type','task','start_sim_s','end_sim_s','target_count','reached_count','progress','score_status','end_reason')
            writer = csv.DictWriter(file, fieldnames=fields, extrasaction='ignore')
            writer.writeheader(); writer.writerows(dict(identity, **phase) for phase in self.phases)
        if plot:
            try:
                plot_session(self.run_dir)
                self.emit('RECORD', '全程轨迹与状态图：' + str(self.run_dir/'flight_overview.png'))
            except Exception as exc:
                self.metadata['plot_error'] = str(exc)
                self.save()
                self.emit('RECORD', '原始记录已保存，绘图未完成：' + str(exc))


def read_jsonl(path):
    with path.open() as file:
        for line in file:
            try:
                yield json.loads(line)
            except json.JSONDecodeError:
                if line.endswith('\n'):
                    raise
                # A killed process can leave an incomplete final line.


def plot_session(directory, max_points=50000, container_fallback=True):
    directory = Path(directory).resolve()
    try:
        import matplotlib
        matplotlib.use('Agg')
        import matplotlib.pyplot as plt
        from matplotlib.collections import LineCollection
        from matplotlib.lines import Line2D
        from mpl_toolkits.mplot3d.art3d import Line3DCollection
    except ImportError:
        if not container_fallback:
            raise
        # Reuse the existing offline image; never apt/pip install or pull.
        command = ['docker', 'run', '--rm', '--pull=never', '--network', 'none',
            '--user', f'{os.getuid()}:{os.getgid()}', '-e', 'MPLCONFIGDIR=/tmp/mpl',
            '-v', f'{directory}:/records', '-v', f'{Path(__file__).resolve()}:/recorder.py:ro',
            '--entrypoint', 'python3', 'rayfronts:desktop', '/recorder.py',
            'plot', '/records', '--no-container-fallback']
        subprocess.run(command, check=True, timeout=180)
        return
    points, stride, total = [], 1, 0
    for row in read_jsonl(directory/'flight_trajectory.jsonl'):
        total += 1
        if row.get('frame') != 'map' or total % stride:
            continue
        points.append(row)
        if len(points) > 2*max_points:
            points = points[::2]
            stride *= 2
    if not points:
        raise ValueError('没有可绘制的 map 坐标轨迹；原始记录仍完整保留')
    events = list(read_jsonl(directory/'events.jsonl'))
    metadata = json.loads((directory/'session.json').read_text())
    fig = plt.figure(figsize=(14, 10), layout='constrained')
    xy = fig.add_subplot(2,2,1)
    xyz = fig.add_subplot(2,2,2, projection='3d')
    height = fig.add_subplot(2,2,3)
    timeline = fig.add_subplot(2,2,4)
    segments, colors = [], []
    for a,b in zip(points,points[1:]):
        if a['segment'] != b['segment']:
            continue
        segments.append([a['position'],b['position']])
        key = 'Pause' if a.get('flight_state') == 'Pause' else a.get('navigation_mode','unknown')
        colors.append(MODE_COLORS.get(key,MODE_COLORS['unknown']))
    if segments:
        xy.add_collection(LineCollection([[p[:2] for p in segment] for segment in segments], colors=colors, linewidths=1.4))
        xyz.add_collection3d(Line3DCollection(segments, colors=colors, linewidths=1.))
    positions = [p['position'] for p in points]
    xs,ys,zs = zip(*positions)
    xy.update_datalim(list(zip(xs,ys)));xy.autoscale_view()
    xyz.auto_scale_xyz(xs,ys,zs)
    xy.scatter([xs[0]],[ys[0]],c='black',marker='o',s=45,label='Start',zorder=6)
    xy.scatter([xs[-1]],[ys[-1]],c='black',marker='X',s=55,label='End',zorder=6)
    waypoints, plan_stride, plans_seen = [],1,0
    for plan in read_jsonl(directory/'waypoints.jsonl'):
        plans_seen += 1
        if plan.get('frame') != 'map' or plans_seen % plan_stride:
            continue
        waypoints.extend(p['position'] for p in plan['poses']
                         if len(p.get('position', [])) == 3 and
                         all(isinstance(v, (int, float)) and math.isfinite(v) for v in p['position']))
        if len(waypoints)>2000:
            waypoints=waypoints[::2];plan_stride*=2
    if waypoints:
        xy.scatter([p[0] for p in waypoints],[p[1] for p in waypoints],s=4,c='#94a3b8',alpha=.35,label='Planned waypoints (sampled)')
    truth_path = directory/'ground_truth_goals.json'
    if truth_path.is_file():
        truth = json.loads(truth_path.read_text())
        reached_ids = {e['id'] for e in events if e.get('event') == 'goal_reached' and 'id' in e}
        edges = [(i,j) for i in range(8) for j in range(i+1,8) if (i^j) in (1,2,4)]
        target_points, legends = [], set()
        for goal in truth.get('targets', []):
            corners = goal.get('corners_map') or box_corners(goal)
            center = goal.get('center_map', goal['center'])
            reached = goal['id'] in reached_ids
            color = '#16a34a' if reached else '#dc2626'
            label = 'Target reached (scorer)' if reached else 'Target not reached'
            xy.add_collection(LineCollection([[corners[i][:2],corners[j][:2]] for i,j in edges],
                                             colors=color, linewidths=.8, alpha=.7))
            xyz.add_collection3d(Line3DCollection([[corners[i],corners[j]] for i,j in edges],
                                                  colors=color, linewidths=.7, alpha=.7))
            xy.scatter([center[0]],[center[1]],marker='s',s=25,c=color,
                       label=label if label not in legends else None,zorder=5)
            xy.annotate('G'+str(goal['id']),center[:2],xytext=(4,4),textcoords='offset points',fontsize=7,color=color)
            legends.add(label)
            target_points.extend(corners)
        if target_points:
            xy.update_datalim([p[:2] for p in target_points]);xy.autoscale_view()
            gx,gy,gz = zip(*(positions+target_points))
            xyz.auto_scale_xyz(gx,gy,gz)
    seen_tasks = set()
    for p in points:
        task_id = p.get('task_id')
        if task_id is not None and task_id not in seen_tasks:
            seen_tasks.add(task_id)
            xy.annotate(f'T{task_id}',p['position'][:2],xytext=(5,5),textcoords='offset points',weight='bold')
    for event in events:
        if event['event'] == 'goal_reached':
            p = event['position_map']
            xy.scatter([p[0]],[p[1]],marker='*',s=110,c='#f59e0b',edgecolors='black',zorder=7)
    xy.set(xlabel='Map X (m)',ylabel='Map Y (m)',title='Full flight path and planned waypoints')
    xy.set_aspect('equal',adjustable='datalim');xy.grid(alpha=.2)
    xyz.set(xlabel='X (m)',ylabel='Y (m)',zlabel='Z (m)',title='3D flight path')
    for segment_id in sorted({p['segment'] for p in points}):
        segment_points=[p for p in points if p['segment']==segment_id]
        height.plot([p['host_elapsed_s'] for p in segment_points],[p['position'][2] for p in segment_points],lw=1.)
    height.set(xlabel='Recorder elapsed wall time (s)',ylabel='Map Z (m)',title='Altitude; gaps/resets are not connected')
    height.grid(alpha=.2)
    end=max(p['host_elapsed_s'] for p in points)
    states=[e for e in events if e['event']=='effective_state_changed']
    for i,e in enumerate(states):
        t=e['host_elapsed_s']; stop=states[i+1]['host_elapsed_s'] if i+1<len(states) else end
        if stop<=t:continue
        for y,key in ((1,'flight_state'),(2,'navigation_mode')):
            timeline.broken_barh([(t,stop-t)],(y-.3,.6),facecolors=MODE_COLORS.get(e.get(key),MODE_COLORS['unknown']))
    tasks=[e for e in events if e['event']=='task_started']
    palette=plt.get_cmap('tab10')
    for i,e in enumerate(tasks):
        t=e['host_elapsed_s'];stop=tasks[i+1]['host_elapsed_s'] if i+1<len(tasks) else end
        if stop>t:
            timeline.broken_barh([(t,stop-t)],(-.3,.6),facecolors=[palette(i%10)])
            timeline.text((t+stop)/2,0,f'T{e["task_id"]}',ha='center',va='center',fontsize=8)
    timeline.set(yticks=[0,1,2],yticklabels=['Task','Flight control','Navigation strategy'],
        xlabel='Recorder elapsed wall time (s)',title='Task stages and state transitions',xlim=(0,max(end,1)),ylim=(-.6,2.6))
    modes=set(p.get('navigation_mode','unknown') for p in points)
    modes.update(e.get('flight_state','unknown') for e in states)
    handles=[Line2D([0],[0],color=MODE_COLORS.get(m,MODE_COLORS['unknown']),lw=3,label=m) for m in sorted(modes)]
    plotted_handles, _ = xy.get_legend_handles_labels()
    xy.legend(handles=plotted_handles + handles,loc='best',fontsize=7)
    task_labels=' | '.join(f'T{p["task_id"]} [{p["task_type"]}] {p["task"]}' for p in metadata.get('phases',[]))
    import textwrap
    task_labels = textwrap.fill(task_labels, width=120)
    label = 'SYNTHETIC TEST - NOT AN EXPERIMENT RESULT\n' if metadata.get('synthetic_test_data') else ''
    result_path = directory/'result.json'
    status = json.loads(result_path.read_text()).get('status', 'unknown') if result_path.is_file() else 'record only'
    variant = metadata.get('declared_variant') or metadata['experiment_type']
    fig.suptitle(label + f'{metadata["scene"]} | {metadata["method"]} / {variant} | repeat {metadata.get("repeat_index", 1)} | {status}\n{task_labels}\n'
                 f'{total} received samples; plot stride {stride}; colors show observed modes, not inferred methods',fontsize=11)
    fig.savefig(directory/'flight_overview.png',dpi=160)
    fig.savefig(directory/'flight_overview.pdf')
    plt.close(fig)


def record_attached(args):
    """Observe an existing ROS stack without changing tasks, containers or flight."""
    import signal
    import queue
    import threading
    from types import SimpleNamespace
    if not args.container:
        found=subprocess.run(['docker','ps','--filter','label=com.docker.compose.service=robot','--format','{{.Names}}'],
                             check=True,capture_output=True,text=True).stdout.split()
        if len(found)!=1:
            raise ValueError('无法唯一确定 robot 容器，请使用 --container 指定')
        args.container=found[0]
    pose = dict(zip(('DRONE_X','DRONE_Y','DRONE_Z','DRONE_QX','DRONE_QY','DRONE_QZ','DRONE_QW'),map(str,args.spawn))) if args.spawn else {}
    settings=SimpleNamespace(env=args.scene,pose=pose,task=args.task,task_type=args.task_type,
        method=args.method,variant=args.variant,seed=args.seed,comparison=False,
        repeat_index=args.repeat_index,
        experiment_type=args.experiment_type,episode_seconds=None,goal_radius=args.goal_radius,waypoint_radius=None)
    recorder=SessionRecorder(settings,args.output_dir,lambda label,msg:print(f'[{label}] {msg}',flush=True))
    recorder.capture_metadata()
    command=['docker','exec','-i','-e',f'ROS_DOMAIN_ID={args.ros_domain_id}',
             '-e','RAVEN_RECORD_CONTROL=1','-e','RAVEN_REQUIRE_MAP=0',args.container,
             'bash','-ic','sws && exec python3 -u -c '+__import__('shlex').quote(EPISODE_HELPER)]
    try:
        child=subprocess.Popen(command,stdin=subprocess.PIPE,stdout=subprocess.PIPE,stderr=None,text=True,start_new_session=True)
    except BaseException:
        recorder.close(plot=False)
        raise
    pending=queue.Queue()
    def read_stdout():
        try:
            for line in child.stdout:pending.put(line)
        finally:
            pending.put(None)
    reader=threading.Thread(target=read_stdout,daemon=True)
    reader.start()
    def consume_line(line):
        if line and line.startswith('RAVEN_RECORD '):
            recorder.consume(json.loads(line[len('RAVEN_RECORD '):]))
    def interrupt(signum,frame):raise KeyboardInterrupt
    signal.signal(signal.SIGTERM,interrupt)
    print('[记录] '+str(recorder.run_dir)+'；Ctrl+C 仅结束记录，保留仿真运行。',flush=True)
    try:
        while True:
            try:line=pending.get(timeout=.2)
            except queue.Empty:continue
            if line is None:break
            consume_line(line)
        if child.wait()!=0:raise RuntimeError('ROS 记录进程异常退出')
    finally:
        signal.signal(signal.SIGINT,signal.SIG_IGN)
        signal.signal(signal.SIGTERM,signal.SIG_IGN)
        if child.poll() is None:
            try:
                child.stdin.write('stop\n');child.stdin.flush()
                deadline=time.monotonic()+10
                while child.poll() is None and time.monotonic()<deadline:
                    try:consume_line(pending.get(timeout=.2))
                    except queue.Empty:pass
                child.wait(timeout=max(.1,deadline-time.monotonic()))
            except (BrokenPipeError,subprocess.TimeoutExpired):
                child.terminate()
                recorder.metadata['recording_errors']=['Remote recorder did not exit cleanly after stop request']
                try:child.wait(timeout=3)
                except subprocess.TimeoutExpired:child.kill();child.wait()
        reader.join(timeout=3)
        while not pending.empty():consume_line(pending.get_nowait())
        recorder.close()


def comparison_protocol(args):
    goals, annotation, annotation_hash = load_goals(args.env, ', '.join(task_sequence(args)), args.pose)
    protocol = dict(scene=args.env, task=args.task, pose=args.pose, seed=args.seed,
        task_sequence=task_sequence(args),
        episode_seconds=args.episode_seconds, goal_radius_m=args.goal_radius,
        waypoint_radius_m=args.waypoint_radius, episode_wall_timeout_s=args.episode_wall_timeout,
        data_timeout_s=args.data_timeout, auto_timeout_s=args.auto_timeout,
        min_free_vram_mib=args.min_free_vram, macvo=not args.disable_macvo,
        low_vram=args.low_vram, random_walk=args.keep_random_walk,
        annotation_sha256=annotation_hash, target_count=len(goals),
        budget_clock='simulation /clock', required_observation='image',
        start_condition='armed OFFBOARD, takeoff complete, Follow Global Plan, fresh RGB/odometry/path',
        scoring='sampled 3D distance to oriented ground-truth box <= radius; each instance once',
        protocol='local_progress_validation', paper_exact_reproduction=False, ppl=None,
        note='单场景、单起点、单任务、单种子；保留各基线内部参数；无 oracle 路径，不能计算论文 PPL。')
    protocol['task_type'] = task_kind(args)
    return protocol, goals, annotation, annotation_hash

def write_comparison_manifest(output, protocol, plans):
    source_paths = ['run_raven_experiment.sh', 'run_raven_comparison.sh', 'launch_raven_console.py', 'raven_experiment_recorder.py',
        'RayFronts/run_mapping_server_rosnode.sh', 'RayFronts/run_vlfm.sh',
        'RayFronts/rayfronts/behavior_manager.py', 'RayFronts/rayfronts/behaviors/frontier_behavior.py',
        'RayFronts/rayfronts/mapping_server_rosnode.py', 'RayFronts/rayfronts/mapping_server_vlfm.py',
        'LVLM/baseline.py', 'LVLM/internvl3.py']
    def source_hashes():
        return {p: hashlib.sha256((ROOT / p).read_bytes()).hexdigest() for p in source_paths}
    def git_state(folder):
        def query(*args):
            p = subprocess.run(['git', '-C', str(folder), *args], text=True, capture_output=True)
            return p.stdout.strip() if p.returncode == 0 else None
        return dict(commit=query('rev-parse', 'HEAD'), status=query('status', '--short'))
    manifest = dict(protocol=protocol, protocol_sha256=hashlib.sha256(json.dumps(protocol, sort_keys=True).encode()).hexdigest(), plans=plans,
        sources_sha256=source_hashes(), repositories={p: git_state(ROOT / p)
        for p in ('.', 'RayFronts', 'LVLM', 'AirStack',
                  'AirStack/simulation/isaac-sim/extensions/PegasusSimulator')})
    (output / 'manifest.json').write_text(json.dumps(manifest, ensure_ascii=False, indent=2) + '\n')
    return manifest

def verify_comparison_sources(manifest, annotation, annotation_hash):
    return (all(hashlib.sha256((ROOT / p).read_bytes()).hexdigest() == digest
                for p, digest in manifest['sources_sha256'].items())
            and hashlib.sha256(Path(annotation).read_bytes()).hexdigest() == annotation_hash)


def save_comparison_summary(output, rows):
    temporary = output / 'summary.json.tmp'
    temporary.write_text(json.dumps(rows, ensure_ascii=False, indent=2) + '\n')
    temporary.replace(output / 'summary.json')
    csv_temporary = output / 'summary.csv.tmp'
    with csv_temporary.open('w', newline='') as f:
        writer = csv.DictWriter(f, fieldnames=list(dict.fromkeys(k for row in rows for k in row)))
        writer.writeheader()
        writer.writerows(rows)
    csv_temporary.replace(output / 'summary.csv')


def collect_comparison_result(row, protocol):
    path = Path(row['result_file'])
    result = json.loads(path.read_text()) if path.exists() else {}
    if 'PPL' in result:
        result['ppl'] = result['PPL']
    for key in ('status', 'reached_count', 'target_count', 'progress', 'path_length_m', 'elapsed_sim_s', 'ppl'):
        if key in result:
            row[key] = result[key]
    matches = all(result.get(k) == protocol[k] for k in (
        'scene', 'task', 'pose', 'seed', 'episode_seconds', 'goal_radius_m',
        'waypoint_radius_m', 'annotation_sha256', 'required_observation', 'target_count', 'task_type', 'task_sequence'))
    matches = matches and result.get('method') == row['method'] and result.get('comparison') is True
    row['valid_episode'] = (row['exit_code'] == 0 and result.get('cleanup_ok') is True and matches and
                           row['status'] in ('all_goals_reached', 'budget_exhausted'))
    if not result:
        row['status'] = 'missing_result'
    elif not matches:
        row['status'] = 'protocol_mismatch'

def main():
    parser=argparse.ArgumentParser(description=__doc__)
    commands=parser.add_subparsers(dest='command',required=True)
    plot=commands.add_parser('plot',help='从已保存的完整记录重绘 PNG/PDF，不启动仿真')
    plot.add_argument('directory',type=Path)
    plot.add_argument('--no-container-fallback',action='store_true',help=argparse.SUPPRESS)
    record=commands.add_parser('record',help='只读记录已运行的场景；不切换任务、不控制飞行')
    record.add_argument('--scene',required=True)
    record.add_argument('--task',default='',help='初始任务标签；实际任务按 /input_prompt 记录')
    record.add_argument('--task-type',choices=('I','II','III'),required=True,help='论文任务类别标签，不会自动创建或切换任务')
    record.add_argument('--experiment-type',choices=('ablation','comparison','single_run'),required=True)
    record.add_argument('--method',choices=METHODS,default='raven')
    record.add_argument('--variant',help='消融配置标签；只记录，不改变算法开关')
    record.add_argument('--repeat-index',type=int,default=1,help='本任务的重复编号；仅记录，不自动启动实验')
    record.add_argument('--seed',type=int)
    record.add_argument('--spawn',type=float,nargs=7,metavar=('X','Y','Z','QX','QY','QZ','QW'),help='实际出生位姿；未提供时不推断目标坐标')
    record.add_argument('--goal-radius',type=float,default=6.)
    record.add_argument('--container',help='运行 ROS 的 robot 容器；默认自动查找唯一 robot 容器')
    record.add_argument('--ros-domain-id',type=int,default=1)
    record.add_argument('--output-dir',type=Path,default=Path.home()/'.cache/raven/records'/datetime.datetime.now().astimezone().strftime('%Y%m%d-%H%M%S-%f'))
    args=parser.parse_args()
    if args.command=='plot':plot_session(args.directory,container_fallback=not args.no_container_fallback)
    else:
        try:record_attached(args)
        except KeyboardInterrupt:pass


if __name__=='__main__':
    main()
