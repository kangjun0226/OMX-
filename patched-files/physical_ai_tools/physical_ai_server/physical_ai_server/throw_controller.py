"""OMX-F taught-pose throw planning and ROS 2 action ownership."""

from collections.abc import Callable
from dataclasses import dataclass
import json
import math
from collections import deque
import os
from pathlib import Path
import tempfile
import time
import xml.etree.ElementTree as ET

import numpy as np
from action_msgs.msg import GoalStatus, GoalStatusArray
from builtin_interfaces.msg import Duration
from control_msgs.action import FollowJointTrajectory
from rcl_interfaces.msg import ParameterType, SetParametersResult
from rcl_interfaces.srv import SetParametersAtomically
from rclpy.action import ActionClient
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from sensor_msgs.msg import CompressedImage, JointState
from std_msgs.msg import String
from std_srvs.srv import SetBool, Trigger
from trajectory_msgs.msg import JointTrajectoryPoint

from physical_ai_server.grasp_detection import GraspDetector


JOINTS = ('joint1', 'joint2', 'joint3', 'joint4', 'joint5', 'gripper_joint_1')
# Median initial joint positions across the 54 pingpong ACT episodes.
PINGPONG_ACT_START = np.array([.058, -1.466, 1.467, .303, -.033, .676])
THROW_POSES = ('ready', 'swing', 'reset')
REQUIRED_POSES = {'ready': ('ready',), 'swing_end': ('swing',), 'swing_test': ('ready', 'swing'),
                  'throw': THROW_POSES}
STATE_TIMEOUT = .35            # s before /joint_states counts as stale
FRAME_TIMEOUT = .5             # s before a wrist-camera frame counts as stale
SETTLE_SECONDS = .55           # s after an ACT handoff before direct motion may start
HANDOFF_TIMEOUT = 3.0          # s to settle after a handoff before giving up
SETTLED_ARM_SPEED = .12        # rad/s; faster arm joints mean the arm is still moving
MIN_GRIPPER_TRAVEL = .06       # rad of opening needed for a release to be meaningful
ACTION = '/arm_controller/follow_joint_trajectory'
ACT_TOPIC = '/leader/joint_trajectory'
TICK_RADIANS = math.pi / 2048
MIN_SNAP_OPEN_RAD = .272
ACT_MIN_OPEN_CLEARANCE_M = .05
LOWER = np.array([-math.pi * 1.5, (830 - 2048) * TICK_RADIANS, -math.pi / 2,
                  -math.radians(100), -math.pi, 0.0])
UPPER = np.array([math.pi * 2, (3129 - 2048) * TICK_RADIANS, (3140 - 2048) * TICK_RADIANS,
                  math.radians(100), math.pi, 1.1])
DEFAULTS = {
    'speed': 0.25, 'release_fraction': 0.50, 'release_delay_ms': 0.0,
    'table_height_m': 0.0, 'clearance_m': 0.025, 'open_position': 0.92,
    'closed_position': 0.17,
    'grasp_image_max': .14, 'grasp_empty_margin': .025, 'grasp_angle_rad': .10,
    'act_gripper_snap': 0.0, 'act_gripper_close_rad': .10, 'act_gripper_close_s': .60,
    'grasp_hold_s': .45, 'grasp_retry_s': 30.0, 'grasp_retry_enabled': 0.0,
}
SETTING_BOUNDS = {
    'speed': (0.05, 2.0), 'release_fraction': (0.20, 0.80),
    'release_delay_ms': (0.0, 500.0), 'table_height_m': (-0.10, 0.10),
    'clearance_m': (0.015, 0.10), 'open_position': (0.0, 1.1),
    'closed_position': (0.0, 1.1),
    'grasp_image_max': (.05, .30), 'grasp_empty_margin': (.02, .35),
    'act_gripper_snap': (0.0, 1.0), 'act_gripper_close_rad': (0.0, .13),
    'act_gripper_close_s': (0.0, 5.0),
    'grasp_angle_rad': (.02, .22), 'grasp_hold_s': (.35, 3.0),
    'grasp_retry_s': (5.0, 180.0), 'grasp_retry_enabled': (0.0, 1.0),
}


@dataclass
class ActGripperSnap:
    open_angle: float
    close_angle: float
    target: float | None = None

    def update(self, requested, measured):
        if not math.isfinite(requested) or not math.isfinite(measured):
            raise ValueError('ACT 그리퍼 목표 또는 실측값을 확인하세요.')
        span = self.open_angle - self.close_angle
        if requested <= self.close_angle + .35 * span:
            self.target = self.close_angle
        elif requested >= self.close_angle + .65 * span:
            self.target = self.open_angle
        elif self.target is None:
            self.target = min(self.open_angle, max(self.close_angle, measured))
        return self.target


def duration_message(seconds):
    sec, nanosec = divmod(round(seconds * 1e9), 1_000_000_000)
    return Duration(sec=sec, nanosec=nanosec)


def stamp_seconds(stamp):
    return stamp.sec + stamp.nanosec / 1e9


def limit_violation(q, source):
    """Return the joint-limit error message for one pose, or None when it is valid."""
    outside = np.flatnonzero(~np.isfinite(q) | (q < LOWER) | (q > UPPER))
    if not outside.size:
        return None
    detail = ', '.join(
        f'{JOINTS[i]} {q[i]:+.4f} rad (허용 {LOWER[i]:+.4f} ~ {UPPER[i]:+.4f})'
        for i in outside
    )
    return f'{source} 관절 제한 초과 · {detail}'


def check_position(q, source='자세'):
    q = np.asarray(q, dtype=float)
    if q.shape != (len(JOINTS),):
        raise ValueError(f'{source}: 관절 위치가 {len(JOINTS)}개여야 합니다.')
    error = limit_violation(q, source)
    if error:
        raise ValueError(error)
    return q


def nominal_duration(start, end, scale):
    distance = float(np.max(np.abs(end - start)))
    velocity = 1.8 * scale
    acceleration = 12.0 * min(scale, 1.25) ** 2
    return max(0.30, 1.875 * distance / velocity,
               math.sqrt(10 * math.sqrt(3) * distance / (3 * acceleration)))


def profile(start, end, duration, seconds):
    """Rest-to-rest quintic position, velocity and acceleration.

    ``seconds`` may be a scalar (returns 1-D arrays) or a 1-D array of sample
    times (returns arrays with one row per sample).  Samples at or outside the
    segment return the exact endpoint with zero velocity and acceleration.
    """
    t = np.asarray(seconds, dtype=float)
    scalar = t.ndim == 0
    t = np.atleast_1d(t)[:, None]
    delta = end - start
    u = np.clip(t / duration, 0.0, 1.0)
    inside = (t > 0) & (t < duration)
    q = np.where(t <= 0, start, np.where(inside, start + delta * (10 * u**3 - 15 * u**4 + 6 * u**5), end))
    v = np.where(inside, delta * (30 * u**2 - 60 * u**3 + 30 * u**4) / duration, 0.0)
    a = np.where(inside, delta * (60 * u - 180 * u**2 + 120 * u**3) / duration**2, 0.0)
    return (q[0], v[0], a[0]) if scalar else (q, v, a)


def skew_matrix(axis):
    x, y, z = axis / np.linalg.norm(axis)
    return np.array([[0, -z, y], [z, 0, -x], [-y, x, 0]])


def axis_rotation(axis, angle):
    skew = skew_matrix(axis)
    return np.eye(3) + math.sin(angle) * skew + (1 - math.cos(angle)) * (skew @ skew)


class OmxGeometry:
    SELF_CLEARANCE_M = .025
    SEGMENT_SAMPLES = 7

    def __init__(self, description):
        robot = ET.fromstring(description)
        by_child = {joint.find('child').get('link'): joint for joint in robot.findall('joint')}
        self.chain = []
        link = 'end_effector_link'
        while link != 'link0':
            joint = by_child.get(link)
            if joint is None:
                raise ValueError('OMX link0 → end_effector_link chain not found.')
            origin = joint.find('origin')
            xyz = np.fromstring(origin.get('xyz', '0 0 0'), sep=' ')
            r, p, y = np.fromstring(origin.get('rpy', '0 0 0'), sep=' ')
            rotation = (axis_rotation(np.array([0, 0, 1]), y) @
                        axis_rotation(np.array([0, 1, 0]), p) @
                        axis_rotation(np.array([1, 0, 0]), r))
            name = joint.get('name')
            axis = None
            if joint.get('type') != 'fixed':
                axis = np.fromstring(joint.find('axis').get('xyz'), sep=' ')
            self.chain.append((name, xyz, rotation, axis))
            link = joint.find('parent').get('link')
        self.chain.reverse()
        if [name for name, _, _, axis in self.chain if axis is not None] != list(JOINTS[:5]):
            raise ValueError('Unexpected joint order in OMX robot description.')
        # Precompute per-joint constants so forward kinematics runs on many poses at once.
        self._links = [
            (xyz, rotation, None if axis is None else
             (JOINTS.index(name), skew_matrix(axis), skew_matrix(axis) @ skew_matrix(axis)))
            for name, xyz, rotation, axis in self.chain
        ]
        segment_count = len(self.chain) - 2
        self._segment_pairs = np.array(
            [(i, j) for i in range(segment_count) for j in range(i + 3, segment_count)],
            dtype=int).reshape(-1, 2)

    def _batch_forward_kinematics(self, positions):
        """Joint origins (N, links + 1, 3) and tool rotation (N, 3, 3) for (N, 6) poses."""
        q = np.asarray(positions, dtype=float)
        rotation = np.broadcast_to(np.eye(3), (len(q), 3, 3))
        point = np.zeros((len(q), 3))
        points = [point]
        for xyz, origin_rotation, joint in self._links:
            point = point + rotation @ xyz
            rotation = rotation @ origin_rotation
            if joint is not None:
                index, skew, skew2 = joint
                angle = q[:, index, None, None]
                rotation = rotation @ (np.eye(3) + np.sin(angle) * skew + (1 - np.cos(angle)) * skew2)
            points.append(point)
        return np.stack(points, axis=1), rotation

    def batch_arm_points(self, positions):
        """Joint origins and TCP for an (N, 6) array of poses: shape (N, links + 1, 3)."""
        return self._batch_forward_kinematics(positions)[0]

    def arm_points(self, q):
        return self.batch_arm_points(np.asarray(q, dtype=float)[None])[0]

    def tool_transform(self, q):
        points, rotation = self._batch_forward_kinematics(np.asarray(q, dtype=float)[None])
        transform = np.eye(4)
        transform[:3, :3] = rotation[0]
        transform[:3, 3] = points[0, -1]
        return transform

    def lowest_arm_point(self, points):
        index = int(np.argmin(points[3:, 2])) + 3
        name = self.chain[index - 1][0]
        return ('TCP' if index == len(points) - 1 else name), float(points[index, 2])

    def _self_collisions(self, points):
        """True for each pose whose non-adjacent link centerlines come too close."""
        if not len(self._segment_pairs):
            return np.zeros(len(points), dtype=bool)
        segments = np.linspace(points[:, 2:-1], points[:, 3:], self.SEGMENT_SAMPLES, axis=2)
        first = segments[:, self._segment_pairs[:, 0], :, None]
        second = segments[:, self._segment_pairs[:, 1], None, :]
        distance = np.linalg.norm(first - second, axis=-1)
        return (distance < self.SELF_CLEARANCE_M).any(axis=(1, 2, 3))

    def screen(self, positions, minimum_height, sources):
        """Check joint limits, table clearance and self-clearance for many poses.

        Poses are checked in order and the first failure raises the same error
        a one-by-one check would.  ``sources`` maps a pose index to its label.
        Returns the TCP height of every pose.
        """
        q = np.asarray(positions, dtype=float)
        with np.errstate(invalid='ignore'):
            limit_bad = (~np.isfinite(q) | (q < LOWER) | (q > UPPER)).any(axis=1)
            points = self.batch_arm_points(q)
            heights = points[:, 3:, 2]
            table_bad = heights.min(axis=1) < minimum_height
            self_bad = self._self_collisions(points)
        failed = np.flatnonzero(limit_bad | table_bad | self_bad)
        if failed.size:
            i = int(failed[0])
            source = sources(i)
            if limit_bad[i]:
                raise ValueError(limit_violation(q[i], source))
            if table_bad[i]:
                name, height = self.lowest_arm_point(points[i])
                raise ValueError(
                    f'{source} 작업면 여유 부족 · {name} 높이 {height * 100:.2f} cm, '
                    f'필요 높이 {minimum_height * 100:.2f} cm (로봇 베이스 기준).')
            raise ValueError('Non-adjacent arm links are too close in the sampled path.')
        return points[:, -1, 2]

    def check_clearance(self, q, minimum_height, source='자세'):
        """Table and self-clearance for one pose; returns its TCP height."""
        q = np.asarray(q, dtype=float)
        points = self.batch_arm_points(q[None])
        name, height = self.lowest_arm_point(points[0])
        if height < minimum_height:
            raise ValueError(
                f'{source} 작업면 여유 부족 · {name} 높이 {height * 100:.2f} cm, '
                f'필요 높이 {minimum_height * 100:.2f} cm (로봇 베이스 기준).')
        if self._self_collisions(points)[0]:
            raise ValueError('Non-adjacent arm links are too close in the sampled path.')
        return float(points[0, -1, 2])


@dataclass
class MotionPlan:
    goal: FollowJointTrajectory.Goal
    duration: float
    phases: list
    end: np.ndarray
    minimum_tcp: float
    release_command_at: float | None = None


@dataclass
class GraspRecovery:
    restart: Callable[[], None]
    restore_dry_run: bool
    stage: str = 'wait'
    start_angle: float = 0.0
    target_angle: float = 0.0
    opened_at: float = 0.0


def build_plan(current, mode, poses, settings, geometry):
    start = check_position(current, '동작 시작 자세')
    boundaries = []
    release_command_at = None
    minimum_height = settings['table_height_m'] + settings['clearance_m']
    tcp_heights = []
    goal = FollowJointTrajectory.Goal()
    goal.trajectory.joint_names = list(JOINTS)
    points = goal.trajectory.points

    def append_samples(times, q, v, a, source):
        # Validate the whole batch first; the first failing sample raises, as before.
        tcp_heights.extend(geometry.screen(q, minimum_height, lambda i: source(times[i])).tolist())
        for seconds, position, velocity, acceleration in zip(
                times, q.tolist(), v.tolist(), a.tolist()):
            at = duration_message(seconds)
            if points and at == points[-1].time_from_start:
                continue
            points.append(JointTrajectoryPoint(
                positions=position, velocities=velocity, accelerations=acceleration,
                time_from_start=at,
            ))

    append_samples([0.0], start[None], np.zeros((1, 6)), np.zeros((1, 6)),
                   lambda _seconds: '동작 시작 자세')
    elapsed = 0.0
    cursor = start.copy()
    if mode in ('ready', 'swing_test', 'throw'):
        ready = check_position(poses['ready'], '저장한 준비 자세').copy()
        ready[5] = cursor[5]
        boundaries.append(('READY', ready, False))
    if mode in ('swing_end', 'swing_test', 'throw'):
        swing = check_position(poses['swing'], '저장한 스윙 끝 자세').copy()
        swing[5] = cursor[5]
        if mode != 'swing_end' and np.max(np.abs(swing[:5] - ready[:5])) < .02:
            raise ValueError('Teach different READY and SWING arm poses.')
        boundaries.append(('SWING', swing, mode == 'throw'))
    if mode == 'reset':
        home_steps = json.loads(os.environ.get('OMX_INFERENCE_HOME_STEPS') or '[]')
        if not home_steps:
            raise ValueError('추론 모드 초기 자세 설정이 없습니다. OMX 매니저를 다시 시작하세요.')
        boundaries.extend(('RESET', check_position(step, '추론 모드 초기 자세'), False)
                          for step in home_steps)
    if mode == 'throw':
        reset = check_position(poses['reset'], '저장한 초기 자세').copy()
        reset[5] = settings['open_position']
        boundaries.append(('RESET', reset, False))
    if mode == 'act_home':
        boundaries.append(('ACT_HOME', PINGPONG_ACT_START, False))
    if mode in ('open', 'close', 'measure'):
        target = cursor.copy()
        target[5] = settings['closed_position'] if mode == 'close' else settings['open_position']
        boundaries.append(('GRIPPER', target, False))

    phases = []
    for label, endpoint, release in boundaries:
        # Calibrate the same opening profile that will run inside a throw.
        scale = 1.0 if mode == 'measure' else settings['speed']
        duration = nominal_duration(cursor, endpoint, scale)
        phase_duration = duration
        start_time = elapsed
        phases.append((start_time, label))
        samples = set(np.linspace(0, duration, max(12, math.ceil(duration * 50)) + 1)[1:])
        if release:
            release_at = settings['release_fraction'] * duration
            open_at = release_at - settings['release_delay_ms'] / 1000
            gripper_time = nominal_duration(np.array([cursor[5]]), np.array([settings['open_position']]), 1.0)
            if not 0 < open_at < duration:
                raise ValueError('Release timing puts the opening command outside the swing.')
            phases.extend([(start_time + release_at, 'RELEASE'),
                           (start_time + max(duration / 2, release_at) + .02, 'FOLLOW_THROUGH')])
            release_command_at = start_time + open_at
            samples.update((open_at, open_at + gripper_time, release_at))
            phase_duration = max(duration, open_at + gripper_time)
            if phase_duration > duration:
                samples.update(np.linspace(
                    duration, phase_duration, math.ceil((phase_duration - duration) * 50) + 1,
                ))
        elif label == 'SWING':
            phases.append((start_time + duration / 2, 'FOLLOW_THROUGH'))
        times = np.array(sorted(samples))
        q, v, a = profile(cursor, endpoint, duration, times)
        if release:
            grip = profile(np.array([cursor[5]]), np.array([settings['open_position']]),
                           gripper_time, times - open_at)
            for array, column in zip((q, v, a), grip):
                array[:, 5] = column[:, 0]
        append_samples((start_time + times).tolist(), q, v, a,
                       lambda seconds, label=label: f'{label} 궤적 {seconds:.3f}초')
        cursor = endpoint.copy()
        if release:
            cursor[5] = settings['open_position']
        elapsed += phase_duration

    return MotionPlan(goal, elapsed, sorted(phases), cursor, min(tcp_heights), release_command_at)


class ThrowController:
    """Single-executor direct-control session integrated into Physical AI Server."""

    def __init__(self, node, stop_act, act_running=lambda: False, act_ready=lambda: True,
                 retry_act=lambda: None):
        self.node = node
        self.stop_act = stop_act
        self.act_running = act_running
        self.act_ready = act_ready
        self.retry_act = retry_act
        self.recovery = None
        self.ambiguous_since = None
        self.ambiguous_position = None
        self.approach_open_angle = None
        self.reset_act_gripper_approach()
        self.leader_mode = False
        self.hardware_enabled = os.environ.get('OMX_THROW_ENABLE_HARDWARE') == '1'
        self.release_enabled = os.environ.get('OMX_THROW_ENABLE_RELEASE') == '1'
        self.dry_run = True
        self.owns_control = False
        self.pose_save_unlocked = False
        self.queued_throw = False
        self.auto_executing = False
        self.queued_auto_throw = False
        self.handoff_grip = None
        self.auto_selected = False
        self.auto_armed = False
        self.auto_started_act = False
        self.auto_message = '수동 제어'
        self.camera_frame = None
        self.grasp_frames = deque(maxlen=3)
        self.last_grasp_stamp = None
        self.checked_sample_at = None
        self.last_match_frame = None
        self.match_started_at = None
        self.match_count = 0
        self.match_angle = None
        self.handoff_at = 0.0
        self.state = None
        self.arm_speed = None
        self.action_busy = False
        self.geometry = None
        self.phase = 'GRASP'
        self.message = 'ACT controls grasping.'
        self.plan = None
        self.motion_start = None
        self.pending_since = None
        self.handle = None
        self.cancelled = False
        self.preview_q = None
        self.measure_start = None
        self.measure_position = None
        self.measured_delay_ms = None
        self.file = Path(os.environ.get('OMX_THROW_SETTINGS', '/workspace/omx_throw_settings.json'))
        self.grasp_detector = GraspDetector(self.file.with_name('omx_grasp_references.npz'))
        self.settings = DEFAULTS.copy()
        self.poses = {}
        self.load()
        self.client = ActionClient(node, FollowJointTrajectory, ACTION)
        self.subscriptions = [
            node.create_subscription(CompressedImage, '/camera2/image_raw/compressed',
                                     self.on_grasp_frame, qos_profile_sensor_data),
            node.create_subscription(JointState, '/joint_states', self.on_state,
                                     qos_profile_sensor_data),
            node.create_subscription(String, '/robot_description', self.on_description,
                                     QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)),
            node.create_subscription(
                GoalStatusArray, f'{ACTION}/_action/status', self.on_action_status,
                QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL),
            ),
        ]
        commands = {
            'status': self.status, 'take_control': self.claim, 'give_back': self.give_back,
            'preview_swing': self.preview_swing, 'claim_and_throw': self.claim_and_throw,
            'capture_empty_grasp': lambda: self.capture_grasp('empty'),
            'capture_held_grasp': lambda: self.capture_grasp('held'),
            'save_ready': lambda: self.save_pose('ready'),
            'save_swing': lambda: self.save_pose('swing'),
            'save_reset': lambda: self.save_pose('reset'),
            'save_open': lambda: self.save_gripper('open_position'),
            'save_closed': lambda: self.save_gripper('closed_position'),
            'ready': lambda: self.run('ready'), 'swing_test': lambda: self.run('swing_test'),
            'act_home': lambda: self.run('act_home'),
            'swing_end': lambda: self.run('swing_end'),
            'open': lambda: self.run('open'), 'close': lambda: self.run('close'),
            'throw': lambda: self.run('throw'), 'reset': lambda: self.run('reset'),
            'measure_delay': lambda: self.run('measure'), 'stop': self.stop,
        }
        for slot, key in enumerate(self.grasp_detector.HELD_KEYS, 1):
            commands[f'delete_held_{slot}'] = lambda key=key: self.delete_held(key)
        self.services = [
            node.create_service(Trigger, f'/omx_throw/{name}', self.trigger(fn))
            for name, fn in commands.items()
        ]
        self.services.extend([
            node.create_service(SetBool, '/omx_throw/dry_run', self.set_dry),
            node.create_service(SetBool, '/omx_throw/auto_grasp_throw', self.set_auto_throw),
            node.create_service(SetBool, '/omx_throw/pose_save_lock', self.set_pose_save_lock),
            node.create_service(SetParametersAtomically, '/omx_throw/settings', self.configure),
        ])
        self.timer = node.create_timer(.025, self.tick)

    @property
    def busy(self):
        return self.plan is not None or self.queued_throw or self.recovery is not None

    # Shared readiness checks -------------------------------------------------

    def throw_poses_saved(self):
        return all(name in self.poses for name in THROW_POSES)

    def frame_fresh(self, now=None):
        now = time.monotonic() if now is None else now
        return self.camera_frame is not None and now - self.camera_frame[0] <= FRAME_TIMEOUT

    def arm_settled(self):
        return not self.action_busy and self.arm_speed is not None and self.arm_speed <= SETTLED_ARM_SPEED

    def gripper_can_open(self, q):
        return self.settings['open_position'] - q[5] > MIN_GRIPPER_TRAVEL

    def reset_grasp_match(self):
        self.match_started_at = self.match_angle = None
        self.match_count = 0
        self.ambiguous_since = self.ambiguous_position = None

    def trigger(self, operation):
        def callback(_request, response):
            try:
                response.message = operation()
                response.success = True
            except (KeyError, OSError, ValueError, RuntimeError) as error:
                response.message = str(error)
                response.success = False
            return response
        return callback

    def load(self):
        if not self.file.is_file():
            return
        try:
            data = json.loads(self.file.read_text())
            if not isinstance(data, dict):
                raise ValueError('Expected a JSON object.')
            settings = DEFAULTS | data.get('settings', {})
            self.validate(settings)
            poses = {}
            for name, pose in data.get('poses', {}).items():
                if name in THROW_POSES:
                    poses[name] = check_position(pose).tolist()
            self.settings, self.poses = settings, poses
        except (ValueError, TypeError, OSError) as error:
            self.node.get_logger().warning(f'Could not read OMX throw settings: {error}')

    @staticmethod
    def validate(settings):
        for name, value in settings.items():
            if name not in SETTING_BOUNDS:
                raise ValueError(f'Unknown setting: {name}')
            lo, hi = SETTING_BOUNDS[name]
            if not isinstance(value, (int, float)) or not math.isfinite(value) or not lo <= value <= hi:
                raise ValueError(f'{name} must be in [{lo}, {hi}].')
        if settings['grasp_retry_enabled'] not in (0.0, 1.0):
            raise ValueError('재집기 사용 여부는 켜기 또는 끄기로 설정하세요.')
        if settings['act_gripper_snap'] not in (0.0, 1.0):
            raise ValueError('ACT 그리퍼 즉시 개폐는 켜기 또는 끄기로 설정하세요.')
        if settings['act_gripper_snap'] and settings['open_position'] < MIN_SNAP_OPEN_RAD:
            raise ValueError('즉시 개폐를 사용하려면 그리퍼 열림 목표를 0.272 rad 이상으로 저장하세요.')
        if settings['closed_position'] >= settings['open_position']:
            raise ValueError('OMX gripper open position must be above closed position.')

    def save(self, settings, poses):
        self.file.parent.mkdir(parents=True, exist_ok=True)
        with tempfile.NamedTemporaryFile(mode='w', dir=self.file.parent, delete=False) as out:
            temporary = Path(out.name)
            json.dump({'settings': settings, 'poses': poses}, out, indent=2)
        try:
            temporary.replace(self.file)
        finally:
            temporary.unlink(missing_ok=True)
        self.settings, self.poses = settings, poses

    def reset_act_gripper_approach(self):
        self.act_gripper_approach = 'opening'
        self.act_gripper_command_at = None

    def guard_act_gripper_opening(self, action, joint_order):
        if not self.joint_state_ready():
            return None, 'ACT 명령 대기 · 최신 관절값 필요'
        if self.geometry is None:
            return None, 'ACT 명령 대기 · 로봇 모델 수신 필요'

        indices = [joint_order.index(joint) for joint in JOINTS]
        target = np.asarray(action, dtype=float)[indices]
        measured = self.state[1]
        if not np.all(np.isfinite(target)):
            raise ValueError('ACT 관절 목표에 유효하지 않은 값이 있습니다.')
        table_height = self.settings['table_height_m']
        height = float(self.geometry.arm_points(measured)[-1, 2]) - table_height
        goal_height = float(self.geometry.arm_points(target)[-1, 2]) - table_height
        boundary = ACT_MIN_OPEN_CLEARANCE_M + 1e-9
        open_angle = self.settings['open_position']
        guarded = action.copy()

        if self.act_gripper_approach == 'opening':
            if height <= boundary:
                guarded[indices[5]] = measured[5]
                if goal_height <= height:
                    guarded[indices[:5]] = measured[:5]
                return guarded, 'ACT 접근 준비 · 작업면 위 5 cm를 넘어야 그리퍼를 열 수 있습니다.'
            if measured[5] < open_angle - .04:
                guarded[indices[:5]] = measured[:5]
                guarded[indices[5]] = open_angle
                return guarded, 'ACT 접근 전 그리퍼 열림 확인 중'
            self.act_gripper_approach = 'approaching'

        if self.act_gripper_approach == 'approaching':
            if height > boundary:
                guarded[indices[5]] = measured[5]
                return guarded, f'ACT 열린 그리퍼로 접근 중 · 작업면 위 {height * 100:.1f} cm'
            if target[5] < measured[5]:
                self.act_gripper_approach = 'grasping'

        if target[5] > measured[5] and min(height, goal_height) <= boundary:
            guarded[indices[5]] = measured[5]
            return guarded, (f'ACT 그리퍼 열림 제한 · 작업면 위 실측 {height * 100:.1f} cm, '
                             f'목표 {goal_height * 100:.1f} cm (5 cm 이하 제한)')
        return action, None

    def limit_act_gripper_closing(self, action, joint_order, fps):
        now = time.monotonic()
        period = 1.0 / max(1, fps)
        elapsed = period if self.act_gripper_command_at is None else now - self.act_gripper_command_at
        self.act_gripper_command_at = now
        duration = self.settings['act_gripper_close_s']
        if duration == 0:
            return action
        index = joint_order.index('gripper_joint_1')
        measured = float(self.state[1][5])
        if action[index] >= measured:
            return action
        stroke = self.settings['open_position'] - self.settings['act_gripper_close_rad']
        max_step = min(2 * period, elapsed) * max(0.0, stroke) / duration
        limited = action.copy()
        limited[index] = max(float(action[index]), measured - max_step)
        return limited

    def act_gripper_snap(self):
        if not self.settings['act_gripper_snap']:
            return None
        return ActGripperSnap(self.settings['open_position'], self.settings['act_gripper_close_rad'])

    def configure(self, request, response):
        try:
            if self.busy or self.auto_armed:
                raise ValueError('동작을 종료하거나 수동 제어로 전환한 뒤 설정을 바꾸세요.')
            settings = self.settings.copy()
            for parameter in request.parameters:
                if parameter.value.type != ParameterType.PARAMETER_DOUBLE:
                    raise ValueError(f'{parameter.name} must be a number.')
                settings[parameter.name] = parameter.value.double_value
            self.validate(settings)
            self.save(settings, self.poses)
            response.result = SetParametersResult(successful=True)
        except (ValueError, OSError) as error:
            response.result = SetParametersResult(successful=False, reason=str(error))
        return response

    def on_state(self, message):
        names = list(message.name)
        if not all(name in names and names.index(name) < len(message.position) for name in JOINTS):
            return
        q = np.array([message.position[names.index(name)] for name in JOINTS])
        if np.all(np.isfinite(q)):
            self.state = (time.monotonic(), q)
            velocities = dict(zip(message.name, message.velocity))
            if all(name in velocities and math.isfinite(velocities[name]) for name in JOINTS[:5]):
                self.arm_speed = max(abs(velocities[name]) for name in JOINTS[:5])
            else:
                self.arm_speed = None
            if (self.measure_start is not None and self.measured_delay_ms is None and
                    q[5] - self.measure_position >= .03):
                self.measured_delay_ms = round((self.state[0] - self.measure_start) * 1000, 1)

    def on_action_status(self, message):
        self.action_busy = any(item.status in (
            GoalStatus.STATUS_ACCEPTED, GoalStatus.STATUS_EXECUTING, GoalStatus.STATUS_CANCELING,
        ) for item in message.status_list)

    def on_description(self, message):
        try:
            self.geometry = OmxGeometry(message.data)
        except (ValueError, AttributeError, ET.ParseError):
            self.geometry = None

    def joint_state_ready(self):
        return self.state is not None and time.monotonic() - self.state[0] <= STATE_TIMEOUT

    def measured(self):
        if not self.joint_state_ready():
            raise RuntimeError('OMX-F 관절값 수신 대기 중입니다. 팔로워의 /joint_states를 확인하세요.')
        return check_position(self.state[1], '현재 실측 자세').copy()

    def external_publishers(self):
        own = (self.node.get_name(), self.node.get_namespace())
        publishers = self.node.get_publishers_info_by_topic(ACT_TOPIC)
        return len(publishers) > 1 or any(
            (pub.node_name, pub.node_namespace) != own for pub in publishers
        )

    def claim(self):
        if self.leader_mode:
            raise RuntimeError("추론 전용 OMX 모드로 전환하세요.")
        if self.busy:
            raise RuntimeError('A direct-control operation is running.')
        if self.external_publishers():
            raise RuntimeError('Stop leader or external trajectory publishers before handoff.')
        self.stop_act()
        if self.auto_armed:
            self.disarm_auto('자동 제어 · ACT 정지 후 제어권 전환 중')
        else:
            self.disarm_auto()
        self.pose_save_unlocked = False
        self.owns_control = True
        self.handoff_at = time.monotonic()
        self.preview_q = None
        self.phase = 'HOLD'
        self.message = 'ACT stopped. Holding the current grip.'
        return self.message

    def give_back(self):
        if self.busy:
            raise RuntimeError('Stop and wait for the direct trajectory before giving control back.')
        self.owns_control = False
        self.preview_q = None
        self.phase = 'GRASP'
        self.message = 'ACT inference can be started again.'
        return self.message

    def set_pose_save_lock(self, request, response):
        if not request.data and (self.busy or self.act_running() or self.auto_armed):
            response.message = '동작 또는 ACT 추론이 끝난 뒤 잠금을 해제하세요.'
            return response
        self.pose_save_unlocked = not request.data
        response.success = True
        response.message = '자세 저장 잠금' if request.data else '자세 저장 잠금 해제'
        return response

    def require_pose_save(self):
        if not self.pose_save_unlocked:
            raise RuntimeError('자세 저장 잠금을 먼저 해제하세요.')
        if self.busy or self.act_running():
            raise RuntimeError('동작 또는 ACT 추론이 끝난 뒤 저장하세요.')

    def save_pose(self, name):
        self.require_pose_save()
        current = self.measured()
        if self.geometry is None:
            raise RuntimeError('작업면 높이를 검사하려면 OMX-F 로봇 모델을 수신해야 합니다.')
        minimum_height = self.settings['table_height_m'] + self.settings['clearance_m']
        self.geometry.check_clearance(current, minimum_height, '저장할 현재 자세')
        poses = self.poses | {name: current.tolist()}
        self.save(self.settings, poses)
        return f'Saved measured {name} pose.'

    def save_gripper(self, name):
        self.require_pose_save()
        candidate = self.settings | {name: float(self.measured()[5])}
        self.validate(candidate)
        self.save(candidate, self.poses)
        return f'Saved measured {name}.'

    def set_dry(self, request, response):
        if self.busy:
            response.message = '현재 동작을 먼저 정지하세요.'
            return response
        if not request.data:
            if not self.hardware_enabled:
                response.message = '실물 테스트 옵션으로 매니저를 시작하세요.'
                return response
            if not self.owns_control or self.leader_mode or self.external_publishers():
                response.message = '리더를 종료하고 OMX 직접 제어권을 가져오세요.'
                return response
            if not self.joint_state_ready() or self.geometry is None or not self.client.server_is_ready():
                response.message = 'OMX-F 관절값, 로봇 모델 또는 팔 컨트롤러를 확인하세요.'
                return response
        self.dry_run = request.data
        self.preview_q = None
        response.success = True
        response.message = 'Dry Run' if self.dry_run else 'Hardware test mode, speed capped at 25%.'
        return response

    def preview_swing(self):
        if self.geometry is None:
            raise RuntimeError('OMX-F 로봇 모델을 수신해야 합니다.')
        if not self.throw_poses_saved():
            raise RuntimeError('준비 자세, 스윙 끝 자세, 초기 자세를 먼저 저장하세요.')

        start = self.measured()
        if not self.gripper_can_open(start):
            raise RuntimeError('현재 그리퍼에서 열림 목표까지의 이동 범위가 부족합니다. 파지 후 다시 확인하세요.')
        plan = build_plan(start, 'throw', self.poses, self.settings, self.geometry)
        release_at = next(t for t, phase in plan.phases if phase == 'RELEASE')
        points = plan.goal.trajectory.points
        times = [stamp_seconds(point.time_from_start) for point in points]

        release_index = min(range(len(points)), key=lambda i: abs(times[i] - release_at))
        q = np.asarray(points[release_index].positions)
        velocity = np.asarray(points[release_index].velocities)
        step = 1e-4
        geometry = self.geometry
        origin, ahead, behind = geometry.batch_arm_points(
            [q, q + velocity * step, q - velocity * step])[:, -1]
        tcp_velocity = (ahead - behind) / (2 * step)
        floor = self.settings['table_height_m']
        gravity = 9.81
        vertical = tcp_velocity[2]
        flight_time = (vertical + math.sqrt(vertical ** 2 + 2 * gravity * (origin[2] - floor))) / gravity
        stride = max(1, math.ceil(len(points) / 160))
        selected = [i for i in range(len(points))
                    if not i % stride or i == release_index or i == len(points) - 1]
        arm = geometry.batch_arm_points([points[i].positions for i in selected]).round(5)
        frames = [[times[i], arm[k].tolist(), round(points[i].positions[5], 5)]
                  for k, i in enumerate(selected)]
        return json.dumps({
            'frames': frames, 'duration': plan.duration, 'phases': plan.phases,
            'floor': floor, 'release_at': release_at, 'open_at': plan.release_command_at,
            'release_position': origin.tolist(), 'release_velocity': tcp_velocity.tolist(),
            'flight_time': flight_time, 'gravity': gravity,
            'closed': float(start[5]), 'open': self.settings['open_position'],
        })

    def on_grasp_frame(self, message):
        stamp = (message.header.stamp.sec, message.header.stamp.nanosec)
        if not message.data:
            self.grasp_frames.clear()
            self.camera_frame = None
            return
        if stamp != (0, 0) and stamp == self.last_grasp_stamp:
            return
        self.last_grasp_stamp = stamp
        self.camera_frame = (time.monotonic(), bytes(message.data))
        self.grasp_frames.append(self.camera_frame)

    def ball_visible(self, now, *, after=None):
        frames = tuple(self.grasp_frames)
        if len(frames) < 3 or now - frames[-1][0] > .25 or now - frames[0][0] > .5:
            return False
        if after is not None and frames[0][0] <= after:
            return False
        return all(self.grasp_detector.image_match(
            data, image_max=self.settings['grasp_image_max'],
            empty_margin=self.settings['grasp_empty_margin'],
        ) for _, data in frames)

    def require_ball(self, *, after=None):
        if not self.ball_visible(time.monotonic(), after=after):
            raise RuntimeError('camera2에서 탁구공 파지를 확인하지 못했습니다. 투척을 중단합니다.')

    def capture_grasp(self, label):
        self.require_pose_save()
        if self.auto_armed:
            raise RuntimeError('수동 제어로 전환한 뒤 기준 영상을 저장하세요.')
        if not self.frame_fresh():
            raise RuntimeError('그리퍼 카메라의 최신 프레임이 필요합니다.')
        angle = float(self.measured()[5])
        self.grasp_detector.capture(label, self.camera_frame[1], angle)
        if label == 'empty':
            return '빈 그리퍼 기준 저장 완료'
        return f'탁구공 파지 기준 추가 완료 · {len(self.grasp_detector.held_keys())}/8장'

    def delete_held(self, key):
        self.require_pose_save()
        if self.auto_armed:
            raise RuntimeError('자동 제어 대기를 해제하세요.')
        self.grasp_detector.remove_held(key)
        return '선택한 파지 사진 삭제 완료'

    def disarm_auto(self, message='수동 제어'):
        self.auto_armed = False
        self.auto_started_act = False
        self.auto_message = message
        self.reset_grasp_match()
        self.checked_sample_at = None
        self.last_match_frame = None
        self.approach_open_angle = None

    def set_auto_throw(self, request, response):
        if not request.data:
            if self.auto_executing:
                response.success = False
                response.message = '자동 투척 동작 중입니다. 중단하려면 정지 요청을 사용하세요.'
                return response
            self.auto_selected = False
            self.disarm_auto()
            if self.queued_auto_throw or self.recovery is not None:
                self.stop()
            response.success = True
            response.message = self.auto_message
            return response
        try:
            if self.busy or self.owns_control or self.leader_mode or self.external_publishers():
                raise ValueError('정지 상태의 추론 전용 모드에서 ACT 제어권을 확인하세요.')
            if not self.hardware_enabled or not self.release_enabled:
                raise ValueError('실물 투척과 릴리스를 활성화한 매니저에서 실행하세요.')
            if not self.throw_poses_saved():
                raise ValueError('준비·스윙 끝·초기 자세를 먼저 저장하세요.')
            self.grasp_detector.check_references()
            self.disarm_auto('자동 투척 대기 · 영상 파지 확인 시 1회 실행')
            self.auto_selected = True
            self.pose_save_unlocked = False
            self.auto_armed = True
            response.success = True
            response.message = self.auto_message
        except ValueError as error:
            response.success = False
            response.message = str(error)
        return response

    def watch_auto_grasp(self, now):
        if self.auto_started_act and not self.act_running():
            self.disarm_auto('ACT 추론이 종료됐습니다 · 자동 제어를 다시 시작하세요.')
            return
        if not self.act_running():
            self.auto_message = '자동 투척 대기 · ACT 추론을 시작하세요.'
            return
        if not self.auto_started_act:
            self.auto_started_act = True
            self.auto_message = '자동 투척 대기 · 파지 확인 중'
        if not self.act_ready():
            self.auto_message = '자동 투척 대기 · ACT 준비 중 (그리퍼 열림 확인 후 시작)'
            return
        if not self.joint_state_ready():
            self.reset_grasp_match()
            self.auto_message = '자동 투척 대기 · 최신 관절값을 받지 못했습니다.'
            return
        sample_at = self.state[0]
        if self.checked_sample_at is not None and sample_at - self.checked_sample_at < .08:
            return
        self.checked_sample_at = sample_at
        try:
            angle = float(self.state[1][5])
            open_position = self.settings['open_position']
            if angle >= open_position - .12:
                self.approach_open_angle = max(angle, self.approach_open_angle or angle)
            closing_seen = (
                self.approach_open_angle is not None
                and self.approach_open_angle - angle >= .10
                and open_position - angle >= .10
            )
            detail = f'그리퍼 실측 {angle:.3f} rad'
            if not closing_seen:
                self.match_started_at = self.match_angle = None
                self.match_count = 0
                self.auto_message = f'그리퍼 열림 후 닫힘 대기 · {detail}'
                self.watch_recovery_candidate(sample_at, False)
                return
            if self.camera_frame is None or now - self.camera_frame[0] > .25:
                self.match_started_at = self.match_angle = None
                self.match_count = 0
                self.watch_recovery_candidate(sample_at, False)
                self.auto_message = '자동 투척 대기 · camera2 최신 영상 필요'
                return
            frame_at = self.camera_frame[0]
            if frame_at == self.last_match_frame:
                return
            if self.last_match_frame is not None and frame_at - self.last_match_frame > .25:
                self.match_angle = None
            self.last_match_frame = frame_at
            if not self.ball_visible(now):
                self.match_started_at = self.match_angle = None
                self.match_count = 0
                self.auto_message = f'camera2 탁구공 미확인 · {detail}'
                self.watch_recovery_candidate(sample_at, True)
                return
            self.watch_recovery_candidate(sample_at, False)
            if self.match_angle is None or abs(angle - self.match_angle) > 2 * TICK_RADIANS:
                self.match_started_at = sample_at
                self.match_angle = angle
                self.match_count = 0
            self.match_count += 1
            held_time = sample_at - self.match_started_at
            hold = self.settings['grasp_hold_s']
            self.auto_message = f'영상 파지 확인 중 · {held_time:.2f}/{hold:.2f}초 · {detail}'
            if self.match_count >= 5 and held_time >= hold:
                self.claim_and_throw()
                self.queued_auto_throw = True
                self.handoff_grip = angle
                self.auto_message = 'camera2 파지 확인 · 자동 투척으로 전환'
        except (OSError, ValueError, RuntimeError) as error:
            self.disarm_auto(f'자동 투척 해제 · {error}')

    def watch_recovery_candidate(self, sample_at, retry_candidate):
        if not retry_candidate or self.arm_speed is None or self.arm_speed > SETTLED_ARM_SPEED:
            self.ambiguous_since = self.ambiguous_position = None
            return
        current = self.state[1]
        drift = np.abs(current - self.ambiguous_position) if self.ambiguous_position is not None else None
        if drift is None or np.max(drift[:5]) > .06 or drift[5] > .04:
            self.ambiguous_since, self.ambiguous_position = sample_at, current.copy()
        remaining = self.settings['grasp_retry_s'] - (sample_at - self.ambiguous_since)
        if remaining > 0:
            self.auto_message += f' · 동일 상태 지속 시 재집기까지 {math.ceil(remaining)}초'
            return

        restart = self.retry_act()
        if restart is None or self.geometry is None or not self.client.server_is_ready():
            raise RuntimeError('그리퍼 제어 또는 동일 ACT 모델 재시작이 준비되지 않았습니다.')
        current = self.measured()
        if not self.gripper_can_open(current):
            raise RuntimeError('공이 빠질 수 있도록 그리퍼 열림 목표를 다시 교시하세요.')
        build_plan(current, 'open', self.poses, self.settings | {'speed': .25}, self.geometry)
        self.claim()
        self.recovery = GraspRecovery(restart, self.dry_run)
        self.phase = 'HANDOFF'
        self.auto_message = '파지 판정 정체 · ACT 중지, 팔 정지 대기'

    def advance_recovery(self, now):
        recovery = self.recovery
        if recovery.stage == 'opening':
            return
        if not self.joint_state_ready() or self.external_publishers():
            self.finish('재집기 취소 · 관절 상태 또는 제어권을 확인하세요.')
            return
        elapsed = now - (self.handoff_at if recovery.stage == 'wait' else recovery.opened_at)
        if elapsed >= HANDOFF_TIMEOUT:
            self.finish(f'재집기 취소 · 팔 정지 또는 개방 미확인. 현재 그리퍼 {self.state[1][5]:.3f} rad.')
            return
        if not self.arm_settled():
            return
        if recovery.stage == 'wait' and elapsed >= SETTLE_SECONDS:
            recovery.start_angle = float(self.state[1][5])
            recovery.target_angle = self.settings['open_position']
            if recovery.target_angle - recovery.start_angle <= MIN_GRIPPER_TRAVEL:
                self.finish('재집기 취소 · 그리퍼 열림 목표까지 이동 여유가 부족합니다.')
                return
            self.recovery = None
            self.dry_run = False
            try:
                self.run('open')
            except (RuntimeError, ValueError, OSError) as error:
                self.dry_run = recovery.restore_dry_run
                self.finish(f'재집기 취소 · {error}')
                return
            recovery.stage = 'opening'
            self.recovery = recovery
            self.auto_message = '팔 정지 · 그리퍼 개방 중'
        elif (recovery.stage == 'hold' and elapsed >= .65 and
              self.state[1][5] - recovery.start_angle >= MIN_GRIPPER_TRAVEL and
              abs(self.state[1][5] - recovery.target_angle) <= .07):
            self.recovery = None
            self.dry_run = recovery.restore_dry_run
            try:
                self.give_back()
                recovery.restart()
            except (RuntimeError, ValueError, OSError) as error:
                self.finish(f'재집기 실패 · {error}')
                return
            self.approach_open_angle = float(self.state[1][5])
            self.auto_armed = True
            self.auto_message = '그리퍼 개방 확인 · 같은 ACT 추론으로 재집기 시작'

    def claim_and_throw(self):
        if not self.hardware_enabled or not self.release_enabled:
            raise RuntimeError('실물 투척과 릴리스를 활성화한 매니저에서 실행하세요.')
        if self.owns_control or not self.act_running() or not self.act_ready():
            raise RuntimeError('ACT 집기 추론 중 공을 잡았을 때 실행하세요.')
        if self.busy or self.leader_mode or self.external_publishers():
            raise RuntimeError('리더와 다른 제어 명령을 종료하세요.')
        if self.geometry is None or not self.client.server_is_ready():
            raise RuntimeError('OMX-F 로봇 모델과 팔 컨트롤러를 확인하세요.')
        if not self.throw_poses_saved():
            raise RuntimeError('준비 자세, 스윙 끝 자세, 초기 자세를 먼저 저장하세요.')
        current = self.measured()
        if not self.gripper_can_open(current):
            raise RuntimeError('그리퍼를 확인하세요. 현재 위치에서 열림 목표까지의 이동 범위가 부족합니다.')
        self.require_ball()
        build_plan(current, 'throw', self.poses, self.settings, self.geometry)

        self.claim()
        self.queued_throw = True
        self.phase = 'HANDOFF'
        self.message = 'ACT 정지 · 팔이 안정되면 실물 투척을 시작합니다.'
        return self.message

    def advance_queued_throw(self, now):
        elapsed = now - self.handoff_at
        reason = None
        if not self.joint_state_ready():
            reason = '관절 실측값 수신 지연'
        elif self.external_publishers():
            reason = '외부 관절 제어 명령 감지'
        elif elapsed >= HANDOFF_TIMEOUT:
            reason = '제어권 전환 후 3초 안에 팔 정지 확인 실패'
        if reason:
            self.queued_throw = False
            self.finish(f'투척 취소 · {reason}')
            return
        if elapsed < SETTLE_SECONDS or not self.arm_settled():
            if self.queued_auto_throw:
                self.auto_message = '닫힘 유지 확인 · ACT 정지, 팔이 안정될 때까지 대기'
            return
        self.queued_throw = False
        if self.queued_auto_throw:
            self.queued_auto_throw = False
            self.auto_executing = True
            self.auto_message = '자동 투척 진행 중 · 준비, 스윙, 복귀'
            try:
                # Check for movement during handoff, independent of the absolute grip.
                if self.handoff_grip is None or abs(float(self.state[1][5]) - self.handoff_grip) > 2 * TICK_RADIANS:
                    raise RuntimeError('제어권 전환 중 그리퍼 위치가 변했습니다.')
            except (ValueError, RuntimeError) as error:
                self.auto_message = f'자동 투척 취소 · {error}'
                self.finish(self.auto_message)
                return
        self.dry_run = False
        try:
            self.run('throw')
        except (KeyError, OSError, ValueError, RuntimeError) as error:
            self.auto_message = f'투척 취소 · {error}'
            self.finish(self.auto_message)

    def run(self, mode):
        if not self.owns_control or self.busy:
            raise RuntimeError('Take direct control and stop any current operation.')
        if self.external_publishers():
            raise RuntimeError('Another trajectory publisher is present.')
        if self.geometry is None:
            raise RuntimeError('A valid OMX-F /robot_description is required.')
        if not self.dry_run and time.monotonic() - self.handoff_at < SETTLE_SECONDS:
            raise RuntimeError('Wait for the previous ACT command to settle.')
        if mode == 'measure' and self.dry_run:
            raise RuntimeError('Gripper delay can only be measured during an approved hardware test.')
        if not self.dry_run and getattr(self.node, 'robot_type', None) not in (None, 'omx_f'):
            raise RuntimeError('OMX-F 이외의 로봇 유형이 설정되어 있습니다.')
        if not self.dry_run and not self.arm_settled():
            raise RuntimeError('Wait for the arm action to finish and the joints to settle.')
        if not self.dry_run and mode == 'throw' and not self.release_enabled:
            raise RuntimeError('Live ball release is disabled. Use Dry Run or the low-speed swing test.')
        for name in REQUIRED_POSES.get(mode, ()):
            if name not in self.poses:
                raise RuntimeError(f'Save the {name.upper()} pose first.')

        current = (self.preview_q if self.dry_run and self.preview_q is not None else self.measured())
        profile_settings = self.settings.copy()
        if not self.dry_run and mode != 'throw':
            profile_settings['speed'] = min(profile_settings['speed'], .25)
        if not self.dry_run and mode == 'throw' and not self.gripper_can_open(current):
            raise RuntimeError('현재 그리퍼 위치에서 열림 목표까지의 이동 범위를 확인하세요.')
        if mode == 'measure' and not self.gripper_can_open(current):
            raise RuntimeError('Close the gripper before measuring its opening delay.')
        plan = build_plan(current, mode, self.poses, profile_settings, self.geometry)
        if not self.dry_run and not self.client.server_is_ready():
            raise RuntimeError(f'{ACTION} is not ready.')
        if not self.dry_run and mode == 'throw':
            self.require_ball(after=self.handoff_at)
        self.plan = plan
        self.phase = plan.phases[0][1]
        self.cancelled = False
        self.message = (f'Planned {plan.duration:.2f}s, {len(plan.goal.trajectory.points)} points; '
                        f'lowest TCP {plan.minimum_tcp * 100:.1f}cm.')
        if plan.release_command_at is not None:
            self.message += f' Open command at {plan.release_command_at:.3f}s.'
        if self.dry_run:
            self.motion_start = time.monotonic()
        else:
            self.pending_since = time.monotonic()
            if mode == 'measure':
                self.measure_position = current[5]
                self.measured_delay_ms = None
                self.measure_start = self.pending_since
            future = self.client.send_goal_async(plan.goal)
            future.add_done_callback(self.goal_accepted)
        return self.message

    def goal_accepted(self, future):
        try:
            self.handle = future.result()
            if not self.handle.accepted:
                self.finish('Controller rejected the trajectory.')
                return
            self.handle.get_result_async().add_done_callback(self.goal_finished)
            self.motion_start = time.monotonic()
            if self.cancelled:
                self.handle.cancel_goal_async()
        except Exception as error:
            self.finish(f'Could not execute trajectory: {error}')

    def goal_finished(self, future):
        try:
            completed = future.result()
            result = completed.result
            recovery = self.recovery
            if recovery is not None:
                if (completed.status == GoalStatus.STATUS_SUCCEEDED and
                        result.error_code == FollowJointTrajectory.Result.SUCCESSFUL and not self.cancelled):
                    self.finish('재집기 · 개방 명령 종료, 실측 확인 중')
                    recovery.stage = 'hold'
                    recovery.opened_at = time.monotonic()
                    self.recovery = recovery
                else:
                    self.finish('재집기 취소 · 그리퍼 개방이 완료되지 않았습니다.')
                return
            succeeded = (completed.status == GoalStatus.STATUS_SUCCEEDED and
                         result.error_code == FollowJointTrajectory.Result.SUCCESSFUL and not self.cancelled)
            message = ('Controller finished the trajectory.' if succeeded else
                       f'Trajectory stopped: {result.error_string or result.error_code}')
            if self.auto_executing:
                message = ('자동 투척 동작 1회 완료 · 다음 투척은 ACT에 제어권을 반환한 뒤 다시 시작하세요.'
                           if succeeded else f'자동 투척 중단 · {result.error_string or completed.status}')
            if self.measure_start is not None:
                detail = ('No opening detected' if self.measured_delay_ms is None else
                          f'Opening detected after approximately {self.measured_delay_ms:.0f} ms')
                message += f' {detail}. This measures gripper motion, not ball separation.'
            self.finish(message)
        except Exception as error:
            self.finish(f'Trajectory result unavailable: {error}')

    def finish(self, message):
        if self.auto_executing or self.queued_auto_throw:
            self.auto_message = message
            self.auto_executing = False
        if self.recovery is not None:
            self.dry_run = self.recovery.restore_dry_run
            self.recovery = None
            if not message.startswith('재집기'):
                message = f'재집기 실패 · {message}'
        if message.startswith('재집기'):
            self.auto_message = message
        self.queued_auto_throw = False
        self.plan = self.handle = self.motion_start = self.pending_since = None
        self.measure_start = self.measure_position = None
        self.phase = 'HOLD'
        self.message = message

    def tick(self):
        if self.auto_armed:
            self.watch_auto_grasp(time.monotonic())
        if self.queued_throw:
            self.advance_queued_throw(time.monotonic())
        if self.recovery is not None:
            self.advance_recovery(time.monotonic())
        if self.plan is None:
            return
        now = time.monotonic()
        if not self.dry_run and not self.cancelled:
            # Live-motion watchdog: stale joints, a competing publisher, or a goal that
            # never started or overran its plan all cancel the trajectory.
            if (self.state is None or now - self.state[0] > STATE_TIMEOUT or self.external_publishers() or
                    (self.motion_start is None and now - self.pending_since > 3) or
                    (self.motion_start is not None and now - self.motion_start > self.plan.duration + 2)):
                self.stop()
                return
        if self.motion_start is None or self.cancelled:
            return
        elapsed = now - self.motion_start
        for start, phase in self.plan.phases:
            if elapsed >= start:
                self.phase = phase
        if self.dry_run and elapsed >= self.plan.duration:
            self.preview_q = self.plan.end
            self.finish('Dry Run completed. No motor command was sent.')

    def stop(self):
        was_auto_armed = self.auto_armed
        if was_auto_armed:
            self.disarm_auto('자동 투척 대기 취소')
        if self.recovery is not None and self.plan is None:
            self.finish('재집기를 취소했습니다.')
            return self.message
        if self.queued_throw:
            self.queued_throw = False
            self.finish('투척 대기를 취소했습니다. 그리퍼는 현재 위치를 유지합니다.')
            return self.message
        if self.plan is None:
            return self.auto_message if was_auto_armed else 'No direct trajectory is running.'
        if self.dry_run:
            self.finish('Dry Run stopped.')
        elif not self.cancelled:
            self.cancelled = True
            if self.handle is not None:
                self.handle.cancel_goal_async()
            self.phase = 'STOPPING'
            self.message = 'Cancellation requested. Waiting for controller result.'
        return self.message

    def grasp_preview(self):
        frame = self.camera_frame
        if frame is None or time.monotonic() - frame[0] > .25:
            return None
        try:
            held, empty = self.grasp_detector.image_distances(frame[1])
        except ValueError:
            return None
        return {'held': held, 'empty': empty, 'matches': self.grasp_detector.matches_distances(
            held, empty, self.settings['grasp_image_max'], self.settings['grasp_empty_margin'])}

    def status(self):
        joints = self.state[1].tolist() if self.state is not None else None
        preview = self.preview_q.tolist() if self.dry_run and self.preview_q is not None else None
        progress = None
        if self.dry_run and self.plan is not None and self.motion_start is not None:
            elapsed = time.monotonic() - self.motion_start
            progress = min(1.0, elapsed / self.plan.duration)
            for point in reversed(self.plan.goal.trajectory.points):
                if stamp_seconds(point.time_from_start) <= elapsed:
                    preview = list(point.positions)
                    break
        clearance = None
        if joints is not None and self.joint_state_ready() and self.geometry is not None:
            name, height = self.geometry.lowest_arm_point(self.geometry.arm_points(joints))
            clearance = {
                'point': name, 'height_m': height,
                'minimum_m': self.settings['table_height_m'] + self.settings['clearance_m'],
            }
        act_running = self.act_running()
        policy_path = getattr(getattr(self.node, 'inference_manager', None), 'policy_path', None)
        return json.dumps({
            'table_clearance': clearance,
            'owner': 'direct' if self.owns_control else 'act',
            'act_running': act_running,
            'act_stage': getattr(self.node, 'act_stage', None) if act_running else None,
            'act_error': (str(self.node.act_error) if getattr(self.node, 'act_error', None) else None),
            'active_policy_path': policy_path if act_running and isinstance(policy_path, str) else None,
            'act_policy_started': act_running and self.act_ready(),
            'leader_mode': self.leader_mode,
            'pose_save_unlocked': self.pose_save_unlocked,
            'auto_executing': self.auto_executing,
            'auto_selected': self.auto_selected,
            'auto_armed': self.auto_armed,
            'auto_recovery': self.recovery is not None,
            'auto_message': self.auto_message, 'auto_handoff': self.queued_auto_throw,
            'grasp_preview': self.grasp_preview(),
            'grasp_gallery': self.grasp_detector.gallery(),
            'grasp_references': (['empty'] if 'empty' in self.grasp_detector.references else [])
                                + (['held'] if self.grasp_detector.held_keys() else []),
            'grasp_reference_angles': {
                label: float(angle) for label, (_, angle) in self.grasp_detector.references.items()
            },
            'joint_state_ready': self.joint_state_ready(),
            'dry_run': self.dry_run, 'hardware_enabled': self.hardware_enabled,
            'release_enabled': self.release_enabled,
            'busy': self.busy, 'phase': self.phase, 'message': self.message,
            'joints': joints, 'joint_limits': list(zip(LOWER.tolist(), UPPER.tolist())),
            'preview_joints': preview, 'preview_progress': progress,
            'poses': self.poses, 'settings': self.settings,
            'geometry_ready': self.geometry is not None,
            'measured_delay_ms': self.measured_delay_ms,
        })
