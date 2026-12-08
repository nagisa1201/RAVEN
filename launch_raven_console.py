#!/usr/bin/env python3
"""RAVEN 单文件前台启动器（Python 3 标准库，无需 pip、宿主 tmux）。

./launch_raven_console.py --env RetroNeighborhood --task 'water tower'
./launch_raven_console.py --env FireAcademy --task 'fire truck' --lvlm
./launch_raven_console.py --env RetroNeighborhood --task 'water tower' --dry-run
./launch_raven_console.py --task 'water tower' --auto-takeoff --auto-plan
./launch_raven_console.py --task 'house' --low-vram --auto-takeoff --auto-plan

已有服务运行时默认拒绝启动；--restart 明确停止旧仿真并重新开始。
Ctrl+C 停止本次管理的容器，不删除镜像、卷或缓存。
默认手动起飞/跟随路径；仅显式开启 --auto-takeoff / --auto-plan 时自动发送启动指令。
实验模式：--episode-seconds 600 --goal-radius 3（本地验证参数，非已确认的论文原值）。
导航接近航点阈值：默认 3 米，可显式调整；独立于评分半径。
实验模式完成、预算耗尽或关键进程失败后保存结果并停止本轮容器。
默认按作者配置启动 MACVO 和随机规划器，不自动删减模块。
只有显式 --disable-macvo / --disable-random-walk 才停用对应模块。
此启动器不能保证任意长时运行均无 CUDA OOM。
"""

import argparse
import concurrent.futures
import datetime
import fcntl
import json
import logging
from logging.handlers import RotatingFileHandler
import math
import os
from pathlib import Path
import queue
import re
import shlex
import signal
import subprocess
import sys
import threading
import time


ROOT = Path(__file__).resolve().parent
STACK = ROOT / 'AirStack'
RAY = 'rayfronts_container'
LVLM = 'lvlm_container'
METHODS = {'raven': 'RAVEN', 'frontier3d': 'Frontier-3D',
           'fpv-lvlm': 'FPV+LVLM', 'vlfm3d': 'VLFM-3D'}
ANSI = re.compile(r'\x1b(?:\[[0-?]*[ -/]*[@-~]|\][^\x07]*(?:\x07|\x1b\\))')

# Passed as a single argv item, never interpolated into shell source.
# The original input_prompt.py publishes the same String at 5 Hz.
ROS_HELPER = r'''
import json, os, select, sys, time, rclpy
from std_msgs.msg import String
from rosgraph_msgs.msg import Clock
from nav_msgs.msg import Odometry
from sensor_msgs.msg import PointCloud2, Image
from rclpy.qos import qos_profile_sensor_data
rclpy.init()
node = rclpy.create_node('raven_console_task', enable_rosout=False)
task = os.environ['RAVEN_TASK']
pub = node.create_publisher(String, '/input_prompt', 10)
def publish():
    msg = String(); msg.data = task; pub.publish(msg)
node.create_timer(0.2, publish)
if os.environ.get('RAVEN_TASK_CONTROL') == '1':
    def update_task():
        global task
        if select.select([sys.stdin], [], [], 0)[0]:
            line = sys.stdin.readline()
            if not line:
                raise RuntimeError('Task controller disconnected')
            command = json.loads(line)
            task = command['task']
            if not isinstance(task, str) or not task.strip():
                raise ValueError('Empty task update')
            publish()
            print('TASK_SWITCHED ' + json.dumps({'task': task}), flush=True)
    node.create_timer(0.1, update_task)
seen = {}
started = time.monotonic()
clock = [None, None]
def clock_cb(msg):
    value = msg.clock.sec + msg.clock.nanosec / 1e9
    if value != clock[0]:
        seen['clock'] = time.monotonic()
    clock[0] = value
def mark(key):
    return lambda msg: seen.update({key: time.monotonic()})
node.create_subscription(Clock, '/clock', clock_cb, qos_profile_sensor_data)
node.create_subscription(Odometry, '/robot_1/odometry_conversion/odometry', mark('odom'), qos_profile_sensor_data)
observation = 'image' if os.environ.get('RAVEN_REQUIRE_MAP', '1') == '0' else 'map'
if observation == 'image':
    node.create_subscription(Image, '/robot_1/sensors/front_stereo/left/image_rect', mark('image'), qos_profile_sensor_data)
else:
    node.create_subscription(PointCloud2, '/rayfronts/voxel_rgb', mark('map'), qos_profile_sensor_data)
def report():
    now = time.monotonic()
    details = []
    bad = []
    for key, limit in [('clock', 10), ('odom', 10), (observation, 60)]:
        age = now - seen.get(key, started)
        state = ('%.1fs ago' % age) if key in seen else 'waiting %.0fs' % age
        details.append(key + '=' + state)
        if (key in seen and age > limit) or (key not in seen and age > 300):
            bad.append(key)
    if clock[1] is not None and clock[0] is not None:
        old_wall, old_sim = clock[1]
        details.append('RTF=%.2f' % ((clock[0] - old_sim) / (now - old_wall)))
    if clock[0] is not None:
        clock[1] = (now, clock[0])
    if bad:
        print('WARNING 数据未更新: ' + ','.join(bad) + ' | ' + ' '.join(details), flush=True)
    else:
        print('DATA ' + ' '.join(details) + ' (进程运行/数据到达不等于任务完成)', flush=True)
node.create_timer(10.0, report)
print('TASK 已持续发布到 /input_prompt (5 Hz): ' + repr(task), flush=True)
try:
    rclpy.spin(node)
except KeyboardInterrupt:
    pass
finally:
    node.destroy_node()
    if rclpy.ok(): rclpy.shutdown()
'''


# Runs inside the robot container, which has the custom behavior_tree_msgs package.
# Commands use the same topic/status messages as the RQT buttons, never direct
# MAVROS arming calls. Once completed/cancelled, this helper never re-arms.
AUTO_HELPER = r'''
import json, os, time, rclpy
from std_msgs.msg import Bool, String
from rosgraph_msgs.msg import Clock
from nav_msgs.msg import Odometry, Path
from sensor_msgs.msg import PointCloud2
from mavros_msgs.msg import State, SysStatus, ExtendedState, StatusText
from behavior_tree_msgs.msg import BehaviorTreeCommand, BehaviorTreeCommands, Status
from rclpy.qos import qos_profile_sensor_data

class AutoStart:
    # Command ACK/arming/synchronization use simulation seconds, matching the FCU.
    # Independent wall watchdogs still bound a paused or dead simulator.
    PREARM_CHECK = 1 << 28
    MAX_ATTEMPTS = 3
    ARM_TIMEOUT = 30.0
    RETRY_DELAY = 10.0
    ACK_TIMEOUT = 15.0
    STATE_SYNC_TIMEOUT = 15.0
    STABLE_SECONDS = 3.0
    MANUAL_MODES = ('pause_commanded', 'land_commanded', 'disarm_commanded',
                    'rewind_commanded', 'fixed_trajectory_commanded',
                    'autonomously_explore_commanded')
    MANUAL_START_MODES = ('arm_commanded', 'takeoff_commanded', 'offboard_commanded')

    def __init__(self, node):
        self.node = node
        self.takeoff = os.environ['RAVEN_AUTO_TAKEOFF'] == '1'
        self.plan = os.environ['RAVEN_AUTO_PLAN'] == '1'
        self.timeout = float(os.environ['RAVEN_AUTO_TIMEOUT'])
        self.observation = 'image' if os.environ.get('RAVEN_REQUIRE_MAP', '1') == '0' else 'map'
        self.phase = 'WAIT_READY' if self.takeoff else 'WAIT_TAKEOFF'
        self.phase_start = time.monotonic()
        self.last_report = 0.0
        self.ready_since = None
        self.sent_at = None
        self.sent_sim = None
        self.phase_sim = None
        self.attempts = 0
        self.owns_takeoff = False
        self.ever_armed_or_airborne = False
        self.retry_at = None
        self.last_fcu_warning = ''
        self.seen = {}
        self.values = {}
        subscribe_navigation_sensors(node, self.record)
        self.clock_value = None
        self.pub = node.create_publisher(BehaviorTreeCommands, '/robot_1/behavior/behavior_tree_commands', 10)
        node.create_subscription(Clock, '/clock', self.clock_cb, qos_profile_sensor_data)
        node.create_subscription(State, '/robot_1/interface/mavros/state',
                                 lambda msg: self.record('state', msg), qos_profile_sensor_data)
        node.create_subscription(SysStatus, '/robot_1/interface/mavros/sys_status',
                                 lambda msg: self.record('health', msg), qos_profile_sensor_data)
        node.create_subscription(ExtendedState, '/robot_1/interface/mavros/extended_state',
                                 lambda msg: self.record('landed', msg.landed_state), qos_profile_sensor_data)
        node.create_subscription(StatusText, '/robot_1/interface/mavros/statustext/recv',
                                 self.status_text_cb, qos_profile_sensor_data)
        node.create_subscription(Odometry, '/robot_1/odometry_conversion/odometry',
                                 lambda msg: self.record('odom', True), qos_profile_sensor_data)
        if self.observation == 'image':
            from sensor_msgs.msg import Image
            node.create_subscription(Image, '/robot_1/sensors/front_stereo/left/image_rect',
                                     lambda msg: self.record('image', msg.width * msg.height > 0), qos_profile_sensor_data)
        else:
            node.create_subscription(PointCloud2, '/rayfronts/voxel_rgb',
                                     lambda msg: self.record('map', msg.width * msg.height > 0), qos_profile_sensor_data)
        node.create_subscription(Path, '/robot_1/global_plan',
                                 lambda msg: self.record('path', len(msg.poses) > 1), qos_profile_sensor_data)
        def bool_callback(key):
            # A single-argument callback: rclpy supplies MessageInfo to callbacks
            # with two parameters, so don't capture key as a default parameter.
            def callback(msg):
                self.record(key, msg.data)
            return callback
        for key in ('auto_takeoff_commanded', 'takeoff_complete', 'global_plan_commanded',
                    'state_estimate_timed_out') + self.MANUAL_MODES + self.MANUAL_START_MODES:
            node.create_subscription(Bool, '/robot_1/behavior/' + key + '_success',
                                     bool_callback(key), 10)
        node.create_subscription(String, '/robot_1/behavior/active_actions',
                                 lambda msg: self.record('actions', msg.data), 10)
        print('AUTO flags: takeoff=%s plan=%s; starting %s' % (self.takeoff, self.plan, self.phase), flush=True)
        node.create_timer(0.2, self.tick)

    def record(self, key, value):
        previous = self.values.get(key)
        self.values[key] = value
        self.seen[key] = time.monotonic()
        if ((key == 'state' and value.armed) or
                (key == 'landed' and value in (ExtendedState.LANDED_STATE_IN_AIR,
                                              ExtendedState.LANDED_STATE_TAKEOFF,
                                              ExtendedState.LANDED_STATE_LANDING))):
            # Latched for the lifetime of this helper, including a later landing.
            self.ever_armed_or_airborne = True
        if key == 'state':
            current_flags = (value.connected, value.armed, value.mode)
            old_flags = ((previous.connected, previous.armed, previous.mode)
                         if previous is not None else None)
            if current_flags != old_flags:
                print('AUTO FCU state changed: ' + self.state_snapshot(), flush=True)
        elif key == 'landed' and value != previous:
            print('AUTO FCU landed changed: ' + self.state_snapshot(), flush=True)

    def state_snapshot(self):
        now = time.monotonic()
        state = self.values.get('state')
        age = lambda key: '%.2fs' % (now - self.seen[key]) if key in self.seen else 'missing'
        return 'connected=%s armed=%s mode=%s state_age=%s landed=%s landed_age=%s retry_locked=%s' % (
            state.connected if state else 'unknown', state.armed if state else 'unknown',
            state.mode if state else 'unknown', age('state'), self.values.get('landed', 'unknown'),
            age('landed'), self.ever_armed_or_airborne)

    def status_text_cb(self, msg):
        if msg.severity <= StatusText.WARNING:
            warning = msg.text.strip()
            if warning and warning != self.last_fcu_warning:
                print('AUTO FCU warning: ' + warning, flush=True)
            self.last_fcu_warning = warning

    def clock_cb(self, msg):
        value = (msg.clock.sec, msg.clock.nanosec)
        if value != self.clock_value:
            self.record('clock', True)
        self.clock_value = value

    def fresh(self, key, seconds=5):
        return key in self.seen and time.monotonic() - self.seen[key] < seconds

    def truth(self, key, seconds=5):
        return self.fresh(key, seconds) and bool(self.values.get(key))

    def ready(self):
        return (self.truth('clock') and self.truth('odom') and self.fresh('state')
                and all(self.truth(k) for k in ('left_camera_info', 'right_camera_info', 'stereo_disparity'))
                and self.values['state'].connected
                and self.fresh('state_estimate_timed_out')
                and not self.values['state_estimate_timed_out']
                and self.pub.get_subscription_count() > 0)

    def airborne(self):
        return (self.ready() and self.values['state'].armed
                and self.values['state'].mode == 'OFFBOARD' and self.truth('takeoff_complete')
                and self.fresh('landed') and self.values['landed'] == ExtendedState.LANDED_STATE_IN_AIR)

    def ground_unarmed(self):
        return (self.ready() and not self.values['state'].armed and self.fresh('landed')
                and self.values['landed'] == ExtendedState.LANDED_STATE_ON_GROUND)

    def prearm_ready(self):
        # PX4 v1.16.1 SYS_STATUS.hpp sets PREARM_CHECK in health only, using
        # can_arm_mode_flags for the current mode; present/enabled omit this bit.
        return self.fresh('health') and bool(self.values['health'].sensors_health & self.PREARM_CHECK)

    def wait_reason(self):
        missing = [k for k in ('left_camera_info', 'right_camera_info', 'stereo_disparity') if not self.truth(k)]
        if missing:
            return 'waiting for valid stereo sensor streams: ' + ', '.join(missing)
        if not self.ready():
            return 'waiting for fresh clock/odometry/FCU/behavior-tree connection'
        if not self.fresh('landed'):
            return 'waiting for fresh FCU extended_state (landed state unknown)'
        if not self.fresh('health'):
            return 'waiting for fresh FCU sys_status (pre-arm health unknown)'
        if not self.prearm_ready() and not self.values['state'].armed:
            return 'PX4 pre-arm checks not passed'
        return 'waiting for ' + self.phase

    def fail(self, reason):
        detail = '%s; phase=%s; attempts=%d/%d; %s' % (
            reason, self.phase, self.attempts, self.MAX_ATTEMPTS, self.wait_reason())
        detail += '; ' + self.state_snapshot()
        if self.last_fcu_warning:
            detail += '; last FCU warning: ' + self.last_fcu_warning
        raise RuntimeError(detail)

    def move(self, phase):
        self.phase = phase
        self.phase_start = time.monotonic()
        self.phase_sim = self.sim_seconds()
        print('AUTO -> ' + phase, flush=True)

    def sim_seconds(self):
        return None if self.clock_value is None else self.clock_value[0] + self.clock_value[1] / 1e9

    def sim_elapsed(self, origin):
        current = self.sim_seconds()
        return 0. if origin is None or current is None else max(0., current-origin)

    def send(self, selected):
        msg = BehaviorTreeCommands()
        for name in ('Auto Takeoff Commanded', 'Fixed Trajectory Commanded', 'Global Plan Commanded',
                     'Pause Commanded', 'Rewind Commanded', 'Disarm Commanded', 'Land Commanded',
                     'Autonomously Explore Commanded', 'Arm Commanded', 'Takeoff Commanded',
                     'Offboard Commanded'):
            command = BehaviorTreeCommand()
            command.condition_name = name
            command.status = Status.SUCCESS if name == selected else Status.FAILURE
            msg.commands.append(command)
        self.pub.publish(msg)
        self.sent_at = time.monotonic()
        self.sent_sim = self.sim_seconds()
        print('AUTO SEND ONCE: ' + selected, flush=True)

    def start_takeoff(self):
        self.attempts += 1
        self.owns_takeoff = True
        self.last_fcu_warning = ''
        self.send('Auto Takeoff Commanded')
        print('AUTO TAKEOFF attempt %d/%d; waiting for command ACK, then FCU armed=true' %
              (self.attempts, self.MAX_ATTEMPTS), flush=True)
        self.move('ACK_TAKEOFF')

    def clear_failed_takeoff(self):
        # Only retract our own failed request. Never clear a user's other modes.
        msg = BehaviorTreeCommands()
        command = BehaviorTreeCommand()
        command.condition_name = 'Auto Takeoff Commanded'
        command.status = Status.FAILURE
        msg.commands.append(command)
        self.pub.publish(msg)
        self.sent_at = time.monotonic()
        self.sent_sim = self.sim_seconds()
        self.ready_since = None
        print('AUTO arm not confirmed after %.0f simulation seconds; clearing failed takeoff request (attempt %d/%d); %s%s' %
              (self.ARM_TIMEOUT, self.attempts, self.MAX_ATTEMPTS, self.wait_reason(),
               '; last FCU warning: ' + self.last_fcu_warning if self.last_fcu_warning else ''), flush=True)
        self.move('RESET_TAKEOFF')

    def tick(self):
        if self.phase == 'DONE':
            return
        now = time.monotonic()
        # A user's mode selection takes precedence over pending automation.
        # With --auto-plan alone, manual arm/takeoff is the expected prerequisite.
        manual_modes = self.MANUAL_MODES + (self.MANUAL_START_MODES if self.takeoff else ())
        for key in manual_modes:
            if self.truth(key):
                print('AUTO CANCELLED: manual mode ' + key, flush=True)
                self.move('DONE')
                return
        if self.truth('global_plan_commanded') and self.phase not in ('WAIT_PLAN', 'ACK_PLAN'):
            print('AUTO CANCELLED: global plan already selected externally', flush=True)
            self.move('DONE')
            return
        if (self.owns_takeoff and self.phase in ('WAIT_ARMED', 'WAIT_FCU_SYNC', 'WAIT_TAKEOFF', 'WAIT_PLAN')
                and self.fresh('auto_takeoff_commanded') and not self.values['auto_takeoff_commanded']
                and self.seen['auto_takeoff_commanded'] >= self.sent_at):
            print('AUTO CANCELLED: takeoff request cleared externally', flush=True)
            self.move('DONE')
            return
        if now - self.phase_start > self.timeout:
            self.fail('automatic startup timed out; no further commands will be sent')
        if (self.phase not in ('WAIT_READY', 'DONE') and 'clock' in self.seen and
                now-self.seen['clock'] > float(os.environ.get('RAVEN_CLOCK_STALL_TIMEOUT', '180'))):
            self.fail('simulation clock stalled; wall watchdog expired, no command resend')
        if now - self.last_report >= 10:
            self.last_report = now
            state = self.values.get('state')
            print('AUTO WAIT %s | ready=%s prearm=%s armed=%s landed=%s airborne=%s %s=%s path=%s attempt=%d/%d | %s' %
                  (self.phase, self.ready(), self.prearm_ready(),
                   state.armed if state and self.fresh('state') else 'unknown',
                   self.values.get('landed') if self.fresh('landed') else 'unknown',
                   self.airborne(), self.observation, self.truth(self.observation, 60), self.truth('path', 30),
                   self.attempts, self.MAX_ATTEMPTS, self.wait_reason()), flush=True)
        if self.phase == 'WAIT_READY':
            if self.ever_armed_or_airborne or self.truth('auto_takeoff_commanded'):
                # Observe an existing/manual sequence; never take ownership of it.
                self.move('WAIT_TAKEOFF')
                return
            if not (self.ground_unarmed() and self.prearm_ready()):
                self.ready_since = None
                return
            if self.ready_since is None:
                self.ready_since = now
            if now - self.ready_since < self.STABLE_SECONDS:
                return
            self.start_takeoff()
        elif self.phase == 'ACK_TAKEOFF':
            if self.truth('auto_takeoff_commanded') and self.seen['auto_takeoff_commanded'] >= self.sent_at:
                print('AUTO takeoff request acknowledged; this does not confirm arming', flush=True)
                self.move('WAIT_ARMED')
            elif self.sim_elapsed(self.sent_sim) > self.ACK_TIMEOUT:
                self.fail('takeoff request not acknowledged; not retrying')
        elif self.phase == 'WAIT_ARMED':
            if self.fresh('state') and self.values['state'].connected and self.values['state'].armed:
                print('AUTO FCU armed=true confirmed; takeoff retries disabled', flush=True)
                self.move('WAIT_TAKEOFF')
            elif self.ever_armed_or_airborne:
                # EXTENDED_SYS_STATE can report takeoff before the slower
                # HEARTBEAT updates State.armed. This locks out retries, but
                # is not by itself a disarm event or a startup failure.
                print('AUTO takeoff/arming evidence received; retries disabled, waiting up to %.0fs '
                      'for FCU state synchronization; %s' %
                      (self.STATE_SYNC_TIMEOUT, self.state_snapshot()), flush=True)
                self.move('WAIT_FCU_SYNC')
            elif self.sim_elapsed(self.sent_sim) >= self.ARM_TIMEOUT and self.ground_unarmed():
                self.clear_failed_takeoff()
        elif self.phase == 'WAIT_FCU_SYNC':
            if self.fresh('state') and self.values['state'].connected and self.values['state'].armed:
                print('AUTO FCU state synchronized: armed=true confirmed; ' + self.state_snapshot(), flush=True)
                self.move('WAIT_TAKEOFF')
            elif self.sim_elapsed(self.phase_sim) >= self.STATE_SYNC_TIMEOUT:
                self.fail('FCU state synchronization timed out after takeoff/arming evidence; not retrying')
        elif self.phase == 'RESET_TAKEOFF':
            if self.ever_armed_or_airborne:
                self.fail('FCU armed/airborne observed during retry reset; not retrying')
            actions = {a.strip() for a in self.values.get('actions', '').split(',')}
            if (self.ground_unarmed() and self.fresh('auto_takeoff_commanded')
                    and not self.values['auto_takeoff_commanded']
                    and self.seen['auto_takeoff_commanded'] >= self.sent_at
                    and self.fresh('actions') and self.seen['actions'] >= self.sent_at
                    and not actions.intersection(('Arm', 'Takeoff', 'Request Control'))):
                if self.attempts >= self.MAX_ATTEMPTS:
                    self.fail('arming failed: maximum takeoff attempts reached')
                self.retry_at = now + self.RETRY_DELAY
                self.move('RETRY_WAIT')
            elif self.sim_elapsed(self.sent_sim) > self.ACK_TIMEOUT:
                self.fail('failed takeoff request/Arm action did not deactivate; not retrying')
        elif self.phase == 'RETRY_WAIT':
            if self.ever_armed_or_airborne:
                print('AUTO CANCELLED: FCU armed/airborne during retry wait', flush=True)
                self.move('DONE')
                return
            if self.truth('auto_takeoff_commanded'):
                print('AUTO CANCELLED: takeoff request selected externally during retry wait', flush=True)
                self.move('DONE')
                return
            if not (self.ground_unarmed() and self.prearm_ready()
                    and self.fresh('auto_takeoff_commanded')
                    and not self.values['auto_takeoff_commanded']):
                self.ready_since = None
                return
            if self.ready_since is None:
                self.ready_since = now
            if now >= self.retry_at and now - self.ready_since >= self.STABLE_SECONDS:
                self.start_takeoff()
        elif self.phase == 'WAIT_TAKEOFF':
            if self.airborne():
                print('AUTO takeoff complete confirmed (armed + OFFBOARD + IN_AIR + takeoff_complete)', flush=True)
                self.move('WAIT_PLAN' if self.plan else 'DONE')
        elif self.phase == 'WAIT_PLAN':
            # The original Global Plan action enables the random-walk planner,
            # which may produce the first path. Do not wait for that output
            # before issuing the action that starts its producer.
            if self.airborne() and self.truth(self.observation, 60):
                if self.truth('global_plan_commanded') and self.truth('actions') and 'Follow Global Plan' in self.values['actions']:
                    self.move('DONE')
                else:
                    self.send('Global Plan Commanded')
                    self.move('ACK_PLAN')
        elif self.phase == 'ACK_PLAN':
            if (self.truth('global_plan_commanded') and self.seen['global_plan_commanded'] >= self.sent_at
                    and self.truth('actions') and self.seen['actions'] >= self.sent_at
                    and 'Follow Global Plan' in self.values['actions']):
                print('AUTO following global plan confirmed; automatic startup finished', flush=True)
                self.move('DONE')
            elif self.sim_elapsed(self.sent_sim) > self.ACK_TIMEOUT:
                self.fail('Global Plan not confirmed; not retrying')

def main():
    rclpy.init()
    node = rclpy.create_node('raven_console_auto_start', enable_rosout=False)
    controller = AutoStart(node)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    except Exception as exc:
        print('AUTO_FAILURE ' + json.dumps({'phase': controller.phase, 'attempts': controller.attempts,
                                           'reason': str(exc)}, ensure_ascii=False), flush=True)
        raise
    finally:
        node.destroy_node()
        if rclpy.ok(): rclpy.shutdown()

if __name__ == '__main__':
    main()
'''


# Experiment data collection/scoring is isolated from process supervision.
from raven_experiment_recorder import (
    EPISODE_HELPER, Episode as _Episode, SessionRecorder, box_distance, load_goals,
    task_classes, task_kind, task_sequence,
    NAVIGATION_SENSOR_HELPER,
)
AUTO_HELPER = NAVIGATION_SENSOR_HELPER + AUTO_HELPER


class Episode(_Episode):
    def __init__(self, args, run_dir, emit, now=time.monotonic, event_sink=None, task_switch=None):
        super().__init__(args, run_dir, emit, now=now, goal_loader=load_goals,
                         event_sink=event_sink, task_switch=task_switch)


def arguments(argv=None):
    scenes = sorted(p.name.removesuffix('_Launch.py') for p in
                    (STACK / 'simulation/isaac-sim/launch_scripts').glob('*_Launch.py'))
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('--env', choices=scenes, default='RetroNeighborhood', help='场景名')
    parser.add_argument('--task', help='语义目标，例如 "water tower"；未填时在启动前输入')
    parser.add_argument('--task-type', choices=('I', 'II', 'III'), help='论文任务类别；默认按目标类别数判断 I/II；III 须提供 --next-task')
    parser.add_argument('--next-task', help='III 类第二个目标类别：第一类至少到达一个实例后公开，保留地图和整轮预算')
    parser.add_argument('--experiment-type', choices=('single_run', 'ablation', 'comparison'), default='single_run', help='实验记录分类标签')
    parser.add_argument('--variant', help='实验设置的记录标签；不改变算法模块开关')
    parser.add_argument('--ablation', choices=('full', 'voxel', 'ray', 'voxel-ray'),
                        help='论文消融开关：完整、仅体素、仅射线、体素＋射线；均保留前沿兜底')
    parser.add_argument('--repeat-index', type=int, default=1, help='同一任务的重复试验编号；仅记录，不自动连续运行')
    parser.add_argument('--method', choices=METHODS, default='raven', help='算法对比方法；默认保留 RAVEN')
    parser.add_argument('--comparison', action='store_true', help='四组共用相机和路径就绪条件；非消融实验')
    parser.add_argument('--seed', type=int, help='固定算法随机数种子；不保证 GPU/仿真逐位确定性')
    parser.add_argument('--lvlm', action='store_true', help='同时开启可选 LVLM（额外占用显存）')
    parser.add_argument('--disable-macvo', action='store_true', help='显式停用 MACVO；默认按作者配置启动')
    random_walk = parser.add_mutually_exclusive_group()
    random_walk.add_argument('--keep-random-walk', dest='keep_random_walk', action='store_true',
                             help='按作者配置启动随机规划器（默认；由原 Global Plan 流程启用）')
    random_walk.add_argument('--disable-random-walk', dest='keep_random_walk', action='store_false',
                             help='显式停用随机规划器；属于偏离作者默认的实验配置')
    parser.set_defaults(keep_random_walk=True)
    parser.add_argument('--episode-seconds', type=float, help='启用评估：导航开始后的仿真时间预算；必须同时指定 --goal-radius')
    parser.add_argument('--goal-radius', type=float, help='到真实目标包围盒的距离阈值（米）；作者原始评估阈值未公开')
    parser.add_argument(
        '--waypoint-radius', type=float, default=3.0,
        help='体素航点到达距离，单位米；作者原版为 3 米，独立于评分半径',
    )
    parser.add_argument('--episode-wall-timeout', type=float, default=10800, help='评估的真实时间保护上限，默认 10800 秒（3 小时）')
    parser.add_argument('--data-timeout', type=float, default=60, help='关键数据中断的现实秒数（扣除已观测的全局 /clock 暂停），默认 60')
    parser.add_argument('--clock-stall-timeout', type=float, default=180,
                        help='遥测正常时允许 /clock 连续暂停的现实秒数；不增加仿真预算')
    parser.add_argument('--min-free-vram', type=float, default=512, help='评估时空闲显存连续 5 秒低于该 MiB 值则记录资源不足并结束；默认 512，0 关闭；不能保证捕获瞬时 OOM')
    parser.add_argument('--low-vram', action='store_true',
                        help='关闭 Isaac 观察窗口/视口刷新，RayFronts 使用 expandable_segments；不改算法或传感器')
    parser.add_argument('--auto-takeoff', action='store_true', help='就绪后自动执行 Arm and Takeoff')
    parser.add_argument('--auto-plan', action='store_true', help='起飞完成且观测就绪后自动执行 Global Plan；由原规划器生成路径，不隐含自动起飞')
    parser.add_argument('--auto-timeout', type=float, default=900,
                        help='自动流程每阶段现实时间上限，默认 900；指令确认等待 15 仿真秒，另受 /clock 停滞保护')
    for key in ('x', 'y', 'z', 'qx', 'qy', 'qz', 'qw'):
        parser.add_argument('--' + key, type=float, help='覆盖出生位置/四元数')
    parser.add_argument('--restart', action='store_true', help='停止已有 RAVEN 容器，重新启动仿真')
    parser.add_argument('--dry-run', action='store_true', help='只显示计划，不访问 Docker、不启动服务')
    parser.add_argument('--skip-build', action='store_true', help='跳过原启动流程的 colcon build')
    parser.add_argument('--log-dir', type=Path, help='日志目录；默认 ~/.cache/raven/console/<时间>')
    args = parser.parse_args(argv)
    if args.ablation:
        if args.method != 'raven' or args.comparison or args.experiment_type == 'comparison':
            parser.error('--ablation 不能与算法对比混用')
        if args.variant and args.variant != args.ablation:
            parser.error('--variant 与实际 --ablation 配置不一致')
        args.experiment_type = 'ablation'
        args.variant = args.ablation
        args.lvlm = args.ablation == 'full'
    if args.seed is not None and not 0 <= args.seed < 2**32:
        parser.error('--seed 必须在 0 到 2**32-1 之间')
    if args.method == 'fpv-lvlm':
        args.lvlm = True
    elif args.method in ('frontier3d', 'vlfm3d'):
        args.lvlm = False
    if not math.isfinite(args.auto_timeout) or args.auto_timeout <= 0:
        parser.error('--auto-timeout 必须为有限正数')
    if (args.episode_seconds is None) != (args.goal_radius is None):
        parser.error('--episode-seconds 和 --goal-radius 必须一起指定；不隐含论文原值')
    for key in ('episode_seconds', 'goal_radius', 'waypoint_radius', 'episode_wall_timeout', 'data_timeout', 'clock_stall_timeout'):
        value = getattr(args, key)
        if value is not None and (not math.isfinite(value) or value <= 0):
            parser.error('--' + key.replace('_', '-') + ' 必须为有限正数')
    if not math.isfinite(args.min_free_vram) or args.min_free_vram < 0:
        parser.error('--min-free-vram 必须是有限非负数')
    if args.task is None:
        if args.dry_run:
            args.task = '<启动时输入任务>'
        elif sys.stdin.isatty():
            args.task = input('请输入语义目标（例如 water tower）：').strip()
        else:
            parser.error('非交互终端必须提供 --task')
    if not args.task.strip():
        parser.error('--task 不能为空')
    classes = task_classes(args.task)
    if args.repeat_index < 1:
        parser.error('--repeat-index 必须为正整数')
    if args.next_task:
        if args.task_type not in (None, 'III'):
            parser.error('--next-task 只能用于 III 类任务')
        args.task_type = 'III'
    if args.task_type == 'III':
        if (not args.next_task or len(classes) != 1 or len(task_classes(args.next_task)) != 1 or
                classes == task_classes(args.next_task)):
            parser.error('III 类需要两个不同的单类别：--task 第一类 --next-task 第二类')
        if args.episode_seconds is None:
            parser.error('III 类自动切换需要启用评估：--episode-seconds 和 --goal-radius')
    elif args.task_type == 'I' and len(classes) != 1:
        parser.error('I 类只能指定一个类别')
    elif args.task_type == 'II' and len(classes) < 2:
        parser.error('II 类至少需要两个逗号分隔的类别')
    pose = [0., 0., .07, 0., 0., 0., 1.]
    defaults = {'FireAcademy': [25.7, 11.5, .07, 0., 0., -.93, .366],
                'ConstructionSite': [-30., -1.5, .07, 0., 0., 0., 1.],
                'AbandonedFactory': [7.57, -5.5, .71, 0., 0., 0., 1.]}
    pose = defaults.get(args.env, pose)
    keys = ('x', 'y', 'z', 'qx', 'qy', 'qz', 'qw')
    pose = [getattr(args, k) if getattr(args, k) is not None else v for k, v in zip(keys, pose)]
    if not all(math.isfinite(v) for v in pose) or sum(v*v for v in pose[3:]) < 1e-12:
        parser.error('位姿必须为有限数字，四元数不能全为零')
    args.pose = dict(zip(('DRONE_' + k.upper() for k in keys), map(str, pose)))
    if args.episode_seconds is not None:
        try:
            load_goals(args.env, ', '.join(task_sequence(args)), args.pose)
        except (OSError, ValueError, KeyError, TypeError) as exc:
            parser.error('无法建立评估任务：' + str(exc))
    return args


def method_commands(args):
    """One global planner per method; RAVEN's LVLM only provides semantic hints."""
    ray = None
    if args.method != 'fpv-lvlm':
        script = 'run_vlfm.sh' if args.method == 'vlfm3d' else 'run_mapping_server_rosnode.sh'
        ray = 'exec bash /workspace/RayFronts/' + script
        if args.seed is not None:
            ray += ' ' + shlex.quote('seed=' + str(args.seed))
    lvlm = None
    if args.lvlm:
        script = 'baseline.py' if args.method == 'fpv-lvlm' else 'internvl3.py'
        if args.seed is None:
            lvlm = 'exec python3 -u ' + script
        else:
            code = ('import random, runpy, numpy as np, torch; '
                    f'random.seed({args.seed}); np.random.seed({args.seed}); '
                    f'torch.manual_seed({args.seed}); torch.cuda.manual_seed_all({args.seed}); '
                    f'runpy.run_path({script!r}, run_name="__main__")')
            lvlm = 'exec python3 -u -c ' + shlex.quote(code)
    return {'mapping': ray, 'lvlm': lvlm}


def open_run_lock(inherited_fd=None):
    """Batch keeps this same flock across rounds; children only close their copy."""
    path = Path.home() / '.cache/raven/console.lock'
    path.parent.mkdir(parents=True, exist_ok=True)
    if inherited_fd is None:
        lock = path.open('a')
    else:
        fd = int(inherited_fd)
        if not os.path.samestat(os.fstat(fd), path.stat()):
            raise ValueError('对比实验继承的运行锁与 console.lock 不一致')
        lock = os.fdopen(os.dup(fd), 'a')
    try:
        fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
    except BaseException:
        lock.close()
        raise
    return lock


class Console:
    def __init__(self, args):
        self.args = args
        self.env = os.environ.copy()
        self.children = {}
        self.events = queue.Queue()
        self.failed = set()
        self.auto_failure = None
        self.planner_gpu_fault = None
        self.containers = []
        self.stopping = False
        self.last_status = 0.
        self.handlers = {}
        self.repeated_notices = {}
        self.lvlm_ready = False
        self.recorder_ready = False
        self.low_memory_since = {}
        self.gpu_assignment = {}
        self.run_dir = args.log_dir or (Path.home() / '.cache/raven/console' /
                                       datetime.datetime.now().strftime('%Y%m%d-%H%M%S-%f'))
        self.run_dir.mkdir(parents=True, exist_ok=True)
        self.recorder = SessionRecorder(args, self.run_dir, self.emit)
        self.episode = Episode(args, self.run_dir, self.emit, event_sink=self.recorder.evaluation_event,
                               task_switch=self.switch_task) if args.episode_seconds is not None else None
        if self.episode:
            self.episode.result['run_id'] = self.recorder.metadata['run_id']
            self.episode.save()

    def emit(self, label, message):
        message = ANSI.sub('', message).rstrip('\r\n')
        line = f'[{datetime.datetime.now():%H:%M:%S}] [{label}] {message}'
        for name in ('all', label):
            if name not in self.handlers:
                handler = RotatingFileHandler(self.run_dir / (name + '.log'),
                                              maxBytes=64*1024*1024, backupCount=3, encoding='utf-8')
                self.handlers[name] = handler
            self.handlers[name].emit(logging.LogRecord(name, logging.INFO, '', 0, line, (), None))
        # Keep complete raw logs, but don't flood the terminal with one notice
        # emitted by bitsandbytes for every quantized matrix multiplication.
        if label == 'LVLM' and 'MatMul8bitLt: inputs will be cast from torch.bfloat16 to float16' in message:
            now = time.monotonic()
            count, last = self.repeated_notices.get(label, (0, -math.inf))
            self.repeated_notices[label] = (count + 1, last)
            if count and now-last < 10:
                return
            self.repeated_notices[label] = (count + 1, now)
            line += f' [同类提示累计 {count+1} 次；原文全部保存在 LVLM.log]'
        print(line, flush=True)

    def spawn(self, label, cmd):
        controlled_task = label == 'TASK' and self.args.next_task is not None
        if controlled_task:
            cmd = cmd[:2] + ['-i'] + cmd[2:]
        proc = subprocess.Popen(cmd, cwd=STACK, env=self.env,
                                stdin=subprocess.PIPE if controlled_task else subprocess.DEVNULL,
                                stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
                                text=True, errors='replace', bufsize=1, start_new_session=True)
        self.children[label] = proc
        def read():
            for line in proc.stdout:
                self.events.put((label, line))
            proc.stdout.close()
            self.events.put((label, None))
        threading.Thread(target=read, daemon=True).start()
        return proc

    def switch_task(self, task):
        proc = self.children.get('TASK')
        if proc is None or proc.poll() is not None or proc.stdin is None:
            raise RuntimeError('任务发布器未运行，无法公开第二阶段目标')
        proc.stdin.write(json.dumps({'task': task}) + '\n')
        proc.stdin.flush()
        self.emit('TASK', '第一类实例已到达；公开第二阶段目标：' + task + '；地图、轨迹和预算不重置。')

    def pump(self, timeout=.2):
        try:
            label, line = self.events.get(timeout=timeout)
        except queue.Empty:
            return
        if line is not None:
            if label == 'EVALUATION' and line.startswith('RAVEN_RECORD '):
                try:
                    self.recorder.consume(json.loads(line[len('RAVEN_RECORD '):]))
                except Exception as exc:
                    self.emit('ALERT', '实验记录失败：' + str(exc))
                    self.recorder.metadata.setdefault('recording_errors', []).append(str(exc))
                    if self.episode:
                        self.episode.finish('recording_error', str(exc))
                return
            if label == 'EVALUATION' and line.startswith('RAVEN_RECORDER_READY'):
                self.recorder_ready = True
                return
            if label == 'EVALUATION' and line.startswith('RAVEN_EVENT '):
                if self.episode and not self.stopping:
                    try:
                        self.episode.event(json.loads(line[len('RAVEN_EVENT '):]))
                    except Exception as exc:
                        self.episode.finish('evaluation_error', str(exc))
                return
            self.emit(label, line)
            if label == 'ROBOT' and '[expand-' in line:
                clean_line = ANSI.sub('', line).rstrip('\r\n')
                execution = self.recorder.metadata.setdefault('local_planner_execution', {})
                renderer = re.search(r'\bRenderer:\s+(.+)', clean_line)
                binding = re.search(
                    r'\bPLANNER_GPU_BOUND requested_pci=(\S+) actual_pci=(\S+) '
                    r'render_node=(\S+) renderer=(.+)$', clean_line)
                if renderer:
                    execution.update(
                        opengl_renderer=renderer.group(1).strip(),
                        provenance='live droan_gl GL_RENDERER output in ROBOT.log')
                if binding:
                    execution.update(
                        requested_pci=binding.group(1), actual_pci=binding.group(2),
                        render_node=binding.group(3), opengl_renderer=binding.group(4).strip(),
                        gpu_binding_provenance='live PLANNER_GPU_BOUND output in ROBOT.log')
                if renderer or binding:
                    self.recorder.save()
                if (not self.stopping and self.planner_gpu_fault is None and
                        re.search(r'\bPLANNER_GPU_FAULT\b', clean_line)):
                    # Keep the complete first fault in detail: the existing batch retry
                    # retains this string even when it removes the invalid run directory.
                    self.planner_gpu_fault = dict(
                        raw_log=clean_line,
                        requested_pci=self.gpu_assignment.get('sim', {}).get('pci_bus_id'),
                        actual_pci=execution.get('actual_pci'),
                        render_node=execution.get('render_node'))
                    self.failed.add('ROBOT')
                    self.recorder.metadata['planner_gpu_fault'] = self.planner_gpu_fault
                    self.recorder.save()
                    if self.episode and not self.episode.done:
                        self.episode.result['planner_gpu_fault'] = self.planner_gpu_fault
                        self.episode.finish(
                            'planner_gpu_fault',
                            json.dumps(self.planner_gpu_fault, ensure_ascii=False,
                                       separators=(',', ':')))
            if label == 'AUTO' and line.startswith('AUTO_FAILURE ') and not self.stopping:
                try:
                    self.auto_failure = json.loads(line[len('AUTO_FAILURE '):])
                except (ValueError, TypeError):
                    self.auto_failure = {'reason': line.strip()}
                self.emit('ALERT', '自动启动失败，将结束本轮：' + str(self.auto_failure))
                if self.episode:
                    self.episode.result['auto_start_failure'] = self.auto_failure
                    self.episode.finish('auto_start_failed', str(self.auto_failure))
            if label == 'LVLM' and 'InternVL3-2B model loaded!' in line:
                self.lvlm_ready = True
            if label == 'GPU' and self.episode and not self.stopping:
                columns = line.strip().split(',')
                if len(columns) == 5:
                    try:
                        gpu = columns[1].strip()
                        used, free = float(columns[2]), float(columns[3])
                        self.episode.result['gpu_peak_used_mib'] = max(used, self.episode.result.get('gpu_peak_used_mib', 0))
                        if self.args.min_free_vram and free < self.args.min_free_vram:
                            if gpu not in self.low_memory_since:
                                self.low_memory_since[gpu] = time.monotonic()
                                self.emit('ALERT', f'显存保护观察：GPU={gpu}, free={free:.0f}MiB')
                            elif time.monotonic()-self.low_memory_since[gpu] >= 5:
                                self.episode.finish('resource_limit', f'GPU={gpu} 空闲显存持续低于 {self.args.min_free_vram}MiB')
                        else:
                            self.low_memory_since.pop(gpu, None)
                    except ValueError:
                        pass
            if 'CUDA out of memory' in line:
                self.emit('ALERT', f'!!! {label} 显存不足；请查看上方堆栈和 {label}.log !!!')
            return
        code = self.children[label].wait()
        if not self.stopping and label not in ('SETUP', 'STOP'):
            self.failed.add(label)
            self.emit('ALERT', f'!!! {label} 已退出，exit={code}；容器 Up 不代表服务正常 !!!')
            if self.episode and label in ('ISAAC', 'ROBOT', 'RAYFRONTS', 'TASK', 'AUTO', 'LVLM', 'EVALUATION', 'GPU'):
                self.episode.finish('process_failed', f'{label} exit={code}')

    def run(self, cmd, timeout=30, check=True):
        result = subprocess.run(cmd, cwd=STACK, env=self.env, capture_output=True,
                                text=True, timeout=timeout)
        if check and result.returncode:
            raise RuntimeError(f'{shlex.join(cmd[:3])}: {result.stderr.strip() or result.stdout.strip()}')
        return result

    def inspect(self, name, timeout=30):
        result = self.run(['docker', 'inspect', name], timeout=timeout, check=False)
        return json.loads(result.stdout)[0] if result.returncode == 0 else None

    def exec_cmd(self, container, command, extra=None, workdir=None):
        cmd = ['docker', 'exec', '-e', 'PYTHONUNBUFFERED=1', '-e', 'RCUTILS_LOGGING_BUFFERED_STREAM=0']
        values = dict(self.args.pose, ISAAC_SIM_SCRIPT_NAME=self.args.env + '_Launch.py',
                      ROS_DOMAIN_ID=self.env.get('ROS_DOMAIN_ID', '1'))
        values['RAVEN_REQUIRE_MAP'] = '0' if self.args.comparison or self.args.method == 'fpv-lvlm' else '1'
        if self.args.seed is not None:
            values['PYTHONHASHSEED'] = str(self.args.seed)
        for key in ('HF_HUB_OFFLINE', 'TRANSFORMERS_OFFLINE', 'HF_HUB_DISABLE_TELEMETRY',
                    'ISAACSIM_ASSET_ROOT'):
            if key in self.env:
                values[key] = self.env[key]
        values.update(extra or {})
        for key, value in values.items():
            cmd += ['-e', key + '=' + value]
        if workdir:
            cmd += ['-w', workdir]
        # Some images return early from .bashrc in noninteractive shells. -i loads
        # the same ROS setup as the original launcher; docker exec needs no TTY.
        return cmd + [container, 'bash', '-ic', command]

    def configure_cuda_devices(self):
        # Placement only: leave model precision, weights and navigation math intact.
        query = self.run(['nvidia-smi', '--query-gpu=index,uuid,memory.free,pci.bus_id',
                          '--format=csv,noheader,nounits'], timeout=60)
        devices = []
        for line in query.stdout.splitlines():
            index, uuid, free, pci = [part.strip() for part in line.split(',')]
            devices.append(dict(index=int(index), uuid=uuid, free_mib=float(free),
                                pci_bus_id=pci))
        if not devices:
            raise RuntimeError('No NVIDIA GPU reported')
        by_id = {str(d['index']): d for d in devices}
        by_id.update({d['uuid']: d for d in devices})
        reserved = set()
        assignment = {}
        for role, minimum in [('ray', 26*1024), ('sim', 12*1024), ('lvlm', 8*1024)]:
            if role == 'lvlm' and not self.args.lvlm:
                continue
            requested = self.env.get('RAVEN_' + role.upper() + '_GPU', 'auto')
            if requested != 'auto':
                if requested not in by_id:
                    raise RuntimeError('Unknown GPU for ' + role + ': ' + requested)
                selected = by_id[requested]
            elif len(devices) == 1:
                selected = devices[0]
                self.emit('SETUP', 'Single GPU: shared placement; long-run memory capacity is not guaranteed')
            else:
                candidates = [d for d in devices if d['uuid'] not in reserved and d['free_mib'] >= minimum]
                if not candidates:
                    raise RuntimeError(f'{role}: no separate GPU with {minimum} MiB free; stop before starting containers')
                selected = max(candidates, key=lambda d: d['free_mib'])
            assignment[role] = selected
            reserved.add(selected['uuid'])
        self.gpu_assignment = assignment
        self.recorder.metadata['cuda_device_assignment'] = assignment
        self.recorder.save()
        self.emit('SETUP', 'CUDA device placement: ' + json.dumps(assignment))

    def stop_container_verified(self, name):
        # Docker may time out before containerd delivers the exit event.
        initial = self.inspect(name)
        if initial is None:
            return name, 1, 'Container missing; final state not verified'
        container_id = initial['Id']
        try:
            result = self.run(['docker', 'stop', '-t', '15', container_id], timeout=35, check=False)
            error = result.stderr.strip()
        except Exception as exc:
            error = str(exc)
        deadline = time.monotonic() + 90
        while True:
            try:
                current = self.inspect(name)
                if current is None:
                    return name, 1, 'Container disappeared; final state not verified: ' + error
                if current['Id'] != container_id:
                    return name, 1, 'Container was replaced during cleanup'
                state = current['State']
                if (not state['Running'] and not state.get('Restarting') and
                        state.get('Pid') == 0 and state.get('Status') in ('exited', 'dead', 'created')):
                    return name, 0, error
            except Exception as exc:
                error = str(exc)
            if time.monotonic() >= deadline:
                return name, 1, 'Exit state not confirmed within cleanup deadline: ' + error
            time.sleep(1)

    def setup(self):
        commands = method_commands(self.args)
        # Load trusted local .env, then override only this run; never rewrite it.
        result = self.run(['bash', '-c', 'set -a; source "$1" && env -0', 'raven', str(STACK / '.env')])
        self.env.update(dict(entry.split('=', 1) for entry in result.stdout.split('\0') if '=' in entry))
        self.env.update(self.args.pose)
        self.env.update(ISAAC_SIM_SCRIPT_NAME=self.args.env + '_Launch.py', AUTOLAUNCH='false',
                        ISAAC_SIM_USE_STANDALONE='true', PLAY_SIM_ON_START='true', NUM_ROBOTS='1')
        self.run(['docker', 'info', '--format', '{{.DockerRootDir}}'])
        self.configure_cuda_devices()
        project = self.env.get('COMPOSE_PROJECT_NAME', 'airstack')
        # Discover robot container from Compose labels; don't assume its generated name.
        robots = self.run(['docker', 'ps', '-a', '--filter', 'label=com.docker.compose.project=' + project,
                          '--filter', 'label=com.docker.compose.service=robot', '--format', '{{.Names}}']).stdout.split()
        if len(robots) > 1:
            raise RuntimeError('检测到多个 robot 容器，此启动器仅支持单机单无人机。')
        existing = ['isaac-sim', *robots, RAY, LVLM]
        infos = {name: self.inspect(name) for name in existing}
        for name, destination, source in [(RAY, '/workspace/RayFronts', ROOT / 'RayFronts'),
                                           (LVLM, '/app', ROOT / 'LVLM')]:
            info = infos[name]
            if info and not any(m['Destination'] == destination and
                                Path(m['Source']).resolve() == source.resolve() for m in info['Mounts']):
                raise RuntimeError(f'{name} 属于另一目录，拒绝接管。')
            if info:
                command = ' '.join((info['Config'].get('Entrypoint') or []) +
                                   (info['Config'].get('Cmd') or []))
                if any(token in command for token in ('mapping_server', 'internvl3', 'baseline.py', 'input_prompt', 'annotation_viz')):
                    raise RuntimeError(f'{name} 自带自动启动命令，无法重复启动。请先停止并移除此旧容器后重试（保留镜像/缓存）。')
        running = [name for name, info in infos.items() if info and info['State']['Running']]
        if running and not self.args.restart:
            raise RuntimeError('已有服务运行：' + ', '.join(running) +
                               '。要重新开始请加 --restart（会结束当前仿真）。')
        if running:
            self.emit('SETUP', '停止旧运行：' + ', '.join(running))
            self.run(['docker', 'stop', '-t', '15', *running], timeout=90)
        # Track the expected names before startup so partial startup is also cleaned up.
        self.containers = ['isaac-sim', *(robots or [project + '-robot-1'])]
        proc = self.spawn('SETUP', ['bash', str(STACK / 'airstack.sh'), 'up',
                                  '--force-recreate', '--no-build', 'isaac-sim', 'robot'])
        while proc.poll() is None:
            self.pump()
        while not self.events.empty():
            self.pump(0)
        if proc.returncode:
            raise RuntimeError('AirStack 容器启动失败，见 SETUP.log')
        robots = self.run(['docker', 'ps', '--filter', 'label=com.docker.compose.project=' + project,
                          '--filter', 'label=com.docker.compose.service=robot', '--format', '{{.Names}}']).stdout.split()
        if len(robots) != 1:
            raise RuntimeError('无法唯一确定已启动的 robot 容器')
        robot = robots[0]
        self.containers = ['isaac-sim', robot]
        # Subscribe before starting the simulator so takeoff is part of the full record.
        self.spawn('EVALUATION', self.exec_cmd(robot,
            'source /opt/ros/humble/setup.bash && exec python3 -u -c ' + shlex.quote(EPISODE_HELPER)))
        deadline = time.monotonic() + 30
        while not self.recorder_ready:
            self.pump()
            if self.children['EVALUATION'].poll() is not None or time.monotonic() > deadline:
                raise RuntimeError('实验记录器未就绪，见 EVALUATION.log')
        self.start_aux(RAY, 'rayfronts:desktop', ROOT / 'RayFronts', '/workspace/RayFronts')
        if self.args.lvlm:
            self.start_aux(LVLM, 'lvlm:latest', ROOT / 'LVLM', '/app')
            # Cache lives on /home. Transformers must not use the image's old /app/cache path.
            self.spawn('LVLM', self.exec_cmd(LVLM, commands['lvlm'],
                {'CUDA_VISIBLE_DEVICES': self.gpu_assignment['lvlm']['uuid'],
                 'HF_HOME': '/root/.cache/huggingface', 'TRANSFORMERS_CACHE': '/root/.cache/huggingface/hub',
                 'PYTORCH_CUDA_ALLOC_CONF': 'expandable_segments:True'}, workdir='/app'))
            deadline = time.monotonic() + self.args.auto_timeout
            while not self.lvlm_ready:
                self.pump()
                if self.children['LVLM'].poll() is not None:
                    raise RuntimeError('LVLM 未成功加载，终止启动，见 LVLM.log')
                if time.monotonic() > deadline:
                    raise RuntimeError('LVLM 加载超时，终止启动')
            self.emit('SETUP', 'LVLM 模型加载已确认；继续启动仿真与导航。')
        self.recorder.capture_metadata()
        for name in self.containers:
            self.spawn('DOCKER-' + name, ['docker', 'logs', '--follow', '--since', '1m', name])
        scene = '/isaac-sim/AirStack/simulation/isaac-sim/launch_scripts/' + self.args.env + '_Launch.py'
        offline_kit = ' --/app/extensions/registryEnabled=false' if self.env.get('RAVEN_OFFLINE') == '1' else ''
        # rtx.materialdb crashes occur on concurrent Kit task workers. Bound this
        # pool without changing physics threads, materials, sensors or navigation.
        kit_workers = int(self.env.get('RAVEN_KIT_WORKERS', '1'))
        if kit_workers < 1:
            raise ValueError('RAVEN_KIT_WORKERS must be a positive integer')
        kit_flags = ' --/plugins/carb.tasking.plugin/threadCount=' + str(kit_workers)
        self.recorder.metadata['simulator_execution']['kit_task_workers'] = kit_workers
        self.recorder.save()
        isaac_env = {'CUDA_VISIBLE_DEVICES': self.gpu_assignment['sim']['uuid'],
                     'PLAY_SIM_ON_START': 'true', 'RAVEN_HEADLESS': '1' if self.args.low_vram else '0',
                     'RAVEN_SIM_MULTI_GPU': self.env.get('RAVEN_SIM_MULTI_GPU', '0'),
                     'RAVEN_SIM_GPU': str(self.gpu_assignment['sim']['index'])}
        self.spawn('ISAAC', self.exec_cmd('isaac-sim',
                   'run_isaac_python ' + shlex.quote(scene) +
                   ' --ext-folder /isaac-sim/.local/share/ov/data/documents/Kit/shared/exts' +
                   ' --/crashreporter/preserveDump=true' + offline_kit + kit_flags,
                   isaac_env))
        launch = shlex.join(['ros2', 'launch', self.env.get('ROBOT_LAUNCH_PACKAGE', 'robot_bringup'),
                             self.env.get('ROBOT_LAUNCH_FILE', 'robot.launch.xml')])
        self.spawn('ROBOT', self.exec_cmd(robot,
                   ('' if self.args.skip_build else 'bws && ') + 'sws && exec ' + launch,
                   {'CUDA_VISIBLE_DEVICES': self.gpu_assignment['sim']['uuid'],
                    'RAVEN_PLANNER_GPU_PCI': self.gpu_assignment['sim']['pci_bus_id'],
                    'RAVEN_ENABLE_MACVO': 'false' if self.args.disable_macvo else 'true',
                    'RAVEN_ENABLE_RANDOM_WALK': 'true' if self.args.keep_random_walk else 'false'}))
        self.emit('SETUP', f'方法={METHODS[self.args.method]}，MACVO={not self.args.disable_macvo}，随机规划器={self.args.keep_random_walk}。')
        ray_env = {
            'CUDA_VISIBLE_DEVICES': self.gpu_assignment['ray']['uuid'],
            'RAVEN_METHOD': self.args.method,
            'RAVEN_ABLATION': self.args.ablation or 'full',
            'RAVEN_WAYPOINT_RADIUS': str(self.args.waypoint_radius),
        }
        if self.args.low_vram:
            ray_env['PYTORCH_CUDA_ALLOC_CONF'] = 'expandable_segments:True'
        self.emit('SETUP', f'体素导航航点到达阈值 <{self.args.waypoint_radius:g}m；独立于 --goal-radius 评分半径。')
        if commands['mapping']:
            self.spawn('RAYFRONTS', self.exec_cmd(RAY, commands['mapping'], ray_env,
                                                 workdir='/workspace/RayFronts'))
        if self.args.low_vram:
            self.emit('SETUP', 'LOW_VRAM: Isaac 无观察窗口、关闭视口刷新；RayFronts expandable_segments=True；此开关不调整传感器配置。')
        if self.args.low_vram or self.episode:
            self.emit('GPU', '列顺序：采样时间, GPU UUID, 已用显存(MiB), 空闲显存(MiB), GPU利用率(%)')
            self.spawn('GPU', ['nvidia-smi', '-i', ','.join(sorted({d['uuid'] for d in self.gpu_assignment.values()})),
                               '--query-gpu=timestamp,uuid,memory.used,memory.free,utilization.gpu',
                               '--format=csv,noheader,nounits', '-l', '2'])
        self.spawn('ANNOTATION', self.exec_cmd(RAY, 'exec python3 -u annotation_viz.py',
                                              workdir='/workspace/RayFronts'))
        self.spawn('TASK', self.exec_cmd(RAY, 'exec python3 -u -c ' + shlex.quote(ROS_HELPER),
                                        {'RAVEN_TASK': self.args.task,
                                         'RAVEN_TASK_CONTROL': '1' if self.args.next_task else '0'}, '/workspace/RayFronts'))
        if self.args.auto_takeoff or self.args.auto_plan:
            self.spawn('AUTO', self.exec_cmd(robot, 'sws && exec python3 -u -c ' + shlex.quote(AUTO_HELPER),
                       {'RAVEN_AUTO_TAKEOFF': str(int(self.args.auto_takeoff)),
                        'RAVEN_AUTO_PLAN': str(int(self.args.auto_plan)),
                        'RAVEN_AUTO_TIMEOUT': str(self.args.auto_timeout),
                        'RAVEN_CLOCK_STALL_TIMEOUT': str(self.args.clock_stall_timeout)}))
        self.emit('STATUS', '所有启动命令已发出，等待模型/场景加载及 DATA 心跳；'
                  f'自动起飞={self.args.auto_takeoff}，自动跟随全局规划={self.args.auto_plan}。')

    def start_aux(self, name, image, host_dir, container_dir):
        info = self.inspect(name)
        self.containers.append(name)
        if info:
            # Reuse old containers to preserve their model cache; explicit exec env
            # above avoids stale scene/pose from the old container's configuration.
            self.start_container_verified(name, ['docker', 'start', info['Id']],
                                          host_dir, container_dir, info['Id'])
            return
        cache = Path.home() / '.cache/raven'
        cmd = ['docker', 'run', '-d', '--name', name, '--gpus', 'all', '--network', 'host',
               '--ipc', 'host', '--privileged', '--runtime=nvidia',
               '-e', 'NVIDIA_DRIVER_CAPABILITIES=all', '-e', 'ROS_DOMAIN_ID=1',
               '-v', f'{host_dir}:{container_dir}', '-w', container_dir]
        caches = ([(cache / 'torch', '/root/.cache/torch'),
                   (cache / 'huggingface', '/root/.cache/huggingface')] if name == RAY else
                  [(Path.home() / '.cache/huggingface', '/root/.cache/huggingface')])
        for host, target in caches:
            host.mkdir(parents=True, exist_ok=True)
            cmd += ['-v', f'{host}:{target}']
        self.start_container_verified(name,
            cmd + ['--entrypoint', '/bin/bash', image, '-c', 'exec sleep infinity'],
            host_dir, container_dir)

    def start_container_verified(self, name, cmd, host_dir, container_dir, container_id=None):
        """A CLI timeout does not tell us whether the Docker daemon started it."""
        started = time.monotonic()
        deadline = started + 180
        audit = dict(container=name, deadline_wall_s=180, command_timeout_s=120,
                     cli_timed_out=False, ready=False)
        self.recorder.metadata.setdefault('container_start_checks', []).append(audit)
        self.recorder.save()
        try:
            self.run(cmd, timeout=120)
        except subprocess.TimeoutExpired:
            audit['cli_timed_out'] = True
            self.emit('SETUP', name + ' 启动命令等待超时；核对 Docker 实际状态，不重复发起启动。')
        last_error = 'container not running'
        while time.monotonic() < deadline:
            remaining = deadline - time.monotonic()
            try:
                current = self.inspect(name, timeout=min(10, max(.1, remaining)))
                if current:
                    if container_id is not None and current['Id'] != container_id:
                        raise RuntimeError(name + ' 在启动期间被替换，拒绝接管')
                    if not any(m.get('Destination') == container_dir and
                               Path(m.get('Source', '')).resolve() == Path(host_dir).resolve()
                               for m in current.get('Mounts', [])):
                        raise RuntimeError(name + ' 挂载目录不符，拒绝接管')
                    container_id = current['Id']
                    state = current['State']
                    last_error = state.get('Error') or state.get('Status', 'unknown')
                    if state.get('Running') and not state.get('Restarting') and state.get('Pid'):
                        remaining = deadline - time.monotonic()
                        if remaining <= 0:
                            break
                        probe = self.run(['docker', 'exec', container_id, '/bin/true'],
                                         timeout=min(10, remaining), check=False)
                        if probe.returncode == 0:
                            audit.update(ready=True, container_id=container_id,
                                         elapsed_wall_s=time.monotonic()-started)
                            self.recorder.save()
                            self.emit('SETUP', f'{name} 已确认运行且可执行命令；耗时 {audit["elapsed_wall_s"]:.1f}s')
                            return
                        last_error = probe.stderr.strip() or 'docker exec readiness probe failed'
            except subprocess.TimeoutExpired as exc:
                last_error = str(exc)
            self.pump(min(.5, max(0, deadline-time.monotonic())))
        audit.update(elapsed_wall_s=time.monotonic()-started, error=last_error)
        self.recorder.save()
        raise RuntimeError(f'{name} 在 180 秒内未确认就绪：{last_error}')

    def monitor(self):
        while True:
            self.pump()
            if self.planner_gpu_fault is not None or self.auto_failure is not None:
                return 1
            if self.episode:
                self.episode.tick()
                if self.episode.done:
                    return 0 if self.episode.result['status'] in ('all_goals_reached', 'budget_exhausted') else 1
            if time.monotonic() - self.last_status >= 10:
                self.last_status = time.monotonic()
                labels = [k for k in self.children if k not in ('SETUP', 'STOP') and not k.startswith('DOCKER-')]
                states = [k + ('=运行中' if self.children[k].poll() is None else '=已退出!') for k in labels]
                self.emit('STATUS', ' | '.join(states))
                if self.failed:
                    self.emit('ALERT', '!!! 故障仍未恢复: ' + ', '.join(sorted(self.failed)) +
                              '；未自动重启/悬停，其他程序可能仍继续运行。Ctrl+C 停止整套仿真。')

    def shutdown(self):
        self.stopping = True
        cleanup_ok = True
        if self.episode and not self.episode.done:
            self.episode.finish('interrupted', '启动器结束或人工中断')
        signal.signal(signal.SIGINT, signal.SIG_IGN)
        signal.signal(signal.SIGTERM, signal.SIG_IGN)
        # Cancel in-flight Compose first, preventing containers appearing after stop.
        setup = self.children.get('SETUP')
        if setup and setup.poll() is None:
            os.killpg(setup.pid, signal.SIGTERM)
            try:
                setup.wait(timeout=5)
            except subprocess.TimeoutExpired:
                os.killpg(setup.pid, signal.SIGKILL)
        if self.containers:
            self.emit('STOP', '停止本次容器（保留镜像/数据）：' + ', '.join(self.containers))
            with concurrent.futures.ThreadPoolExecutor(max_workers=4) as pool:
                futures = [pool.submit(self.stop_container_verified, name) for name in self.containers]
                while any(not f.done() for f in futures):
                    self.pump()
                for future in futures:
                    name, code, error = future.result()
                    cleanup_ok = cleanup_ok and code == 0
                    self.emit('STOP', name + ((' 已核实停止' + ('（此前 Docker 报错：' + error + '）' if error else '')) if code == 0 else ' 停止失败: ' + error))
        for proc in self.children.values():
            if proc.poll() is None:
                os.killpg(proc.pid, signal.SIGTERM)
        for proc in self.children.values():
            try:
                proc.wait(timeout=2)
            except subprocess.TimeoutExpired:
                os.killpg(proc.pid, signal.SIGKILL)
        while not self.events.empty():
            self.pump(0)
        if self.episode:
            self.episode.result['cleanup_ok'] = cleanup_ok
            self.episode.save()
            self.recorder.record_score(self.episode.result)
        self.recorder.close()
        self.emit('STOP', '日志：' + str(self.run_dir))
        for handler in self.handlers.values():
            handler.close()
        return cleanup_ok


def main():
    args = arguments()
    if args.dry_run:
        print(json.dumps({'scene': args.env, 'task': args.task, 'pose': args.pose,
                          'task_type': task_kind(args), 'task_sequence': task_sequence(args),
                          'experiment_type': 'comparison' if args.comparison else args.experiment_type,
                          'variant': args.variant, 'repeat_index': args.repeat_index,
                          'method': args.method, 'method_label': METHODS[args.method],
                          'seed': args.seed, 'comparison': args.comparison,
                          'planner_commands': method_commands(args),
                          'services': ['Isaac Sim', 'Robot (含 RViz)', 'Annotation',
                                       'Task publisher + data heartbeat'] +
                                      (['RayFronts'] if args.method != 'fpv-lvlm' else []) +
                                      (['LVLM'] if args.lvlm else []),
                          'restart_existing': args.restart, 'build_robot_workspace': not args.skip_build,
                          'logs': str(args.log_dir or Path.home() / '.cache/raven/console/<时间>'),
                          'ctrl_c': '停止本次启动的容器', 'auto_arm_takeoff': args.auto_takeoff,
                          'auto_global_plan': args.auto_plan, 'auto_timeout': args.auto_timeout,
                          'low_vram': args.low_vram, 'macvo': not args.disable_macvo,
                          'random_walk': args.keep_random_walk, 'episode_seconds': args.episode_seconds,
                          'goal_radius_m': args.goal_radius, 'waypoint_radius_m': args.waypoint_radius,
                          'protocol': 'local_progress_validation',
                          'paper_exact_reproduction': False,
                          'goal_count': len(load_goals(args.env, ', '.join(task_sequence(args)), args.pose)[0]) if args.episode_seconds else None},
                         ensure_ascii=False, indent=2))
        return 0
    # One launch owns the stack; release automatically on exit/crash.
    try:
        lock = open_run_lock(os.environ.get('RAVEN_CONSOLE_LOCK_FD'))
    except BlockingIOError:
        print('已有 RAVEN 构建、实验或四组对比占用运行锁；请等原任务结束。', file=sys.stderr)
        return 1
    with lock:
        console = Console(args)
        def interrupt(signum, frame):
            raise KeyboardInterrupt
        signal.signal(signal.SIGTERM, interrupt)
        console.emit('SETUP', f'场景={args.env} 任务={args.task!r} 日志={console.run_dir}')
        console.emit('SETUP', 'Ctrl+C 会停止本次整套仿真；'
                     f'自动起飞={args.auto_takeoff}，自动跟随全局规划={args.auto_plan}。')
        code = 0
        try:
            console.setup()
            code = console.monitor() or 0
        except KeyboardInterrupt:
            code = 130
        except Exception as exc:
            console.emit('ALERT', str(exc))
            if console.episode:
                console.episode.finish('startup_or_supervisor_error', str(exc))
            code = 1
        finally:
            if console.shutdown() is False:
                code = code or 1
        return code


if __name__ == '__main__':
    sys.exit(main())
