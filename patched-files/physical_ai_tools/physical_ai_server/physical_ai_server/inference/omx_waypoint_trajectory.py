"""Time the original OMX policy waypoints for spline interpolation."""

import math
import time

from builtin_interfaces.msg import Duration
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint


JOINT_NAMES = ['joint1', 'joint2', 'joint3', 'joint4', 'joint5', 'gripper_joint_1']
MAX_SEGMENT_SECONDS = 0.45
GRIPPER_COMMAND_SECONDS = 0.01
STARTUP_OPEN_TOLERANCE = .035
QUINTIC_ACCELERATION_FACTOR = 10 * math.sqrt(3) / 3


def quintic_travel_time(distance, max_velocity, max_acceleration, minimum):
    """Shortest rest-to-rest quintic segment whose peak velocity and acceleration fit."""
    return max(minimum, 1.875 * distance / max_velocity,
               math.sqrt(QUINTIC_ACCELERATION_FACTOR * distance / max_acceleration))


class OmxWaypointTrajectory:
    def __init__(self, fps, max_velocity_rad_s, max_acceleration_rad_s2, arm_deadband_rad=0.0,
                 snap_gripper=False, gripper_open_rad=.70, gripper_closed_rad=.17,
                 startup_open_rad=None, keep_open_seconds=0.0):
        limits = (fps, max_velocity_rad_s, max_acceleration_rad_s2)
        if any(not math.isfinite(value) or value <= 0 for value in limits):
            raise ValueError('Waypoint FPS, velocity and acceleration limits must be positive.')
        if not math.isfinite(arm_deadband_rad) or not 0 <= arm_deadband_rad <= .03:
            raise ValueError('Waypoint arm deadband must be in [0, 0.03] rad.')
        self.period = 1.0 / fps
        self.max_velocity = max_velocity_rad_s
        self.max_acceleration = max_acceleration_rad_s2
        self.ready_at = 0.0
        self.last_gripper_target = None
        self.last_arm_target = None
        self.arm_deadband = arm_deadband_rad
        self.gripper_open = gripper_open_rad
        self.gripper_closed = gripper_closed_rad
        self.snap_gripper = snap_gripper
        if snap_gripper and (
            not 0.0 <= gripper_closed_rad < gripper_open_rad <= 1.1
            or gripper_open_rad - gripper_closed_rad < .10
        ):
            raise ValueError('Gripper snap targets need at least 0.10 rad of travel inside [0, 1.1].')

        if startup_open_rad is not None and not 0 <= startup_open_rad <= 1.1:
            raise ValueError('Startup gripper angle must be inside [0, 1.1] rad.')
        if not math.isfinite(keep_open_seconds) or keep_open_seconds < 0:
            raise ValueError('Startup open hold must be a non-negative duration.')
        self.startup_open = startup_open_rad
        self.keep_open_seconds = keep_open_seconds
        self.startup_open_deadline = None
        self.open_hold_until = None

    def prepare_startup_gripper(self, measured):
        if self.startup_open is None or self.open_hold_until is not None:
            return True, None
        start = [float(value) for value in measured]
        if len(start) != 6 or not all(map(math.isfinite, start)):
            raise ValueError('OMX startup requires six finite joint positions.')
        now = time.monotonic()
        delta = abs(start[5] - self.startup_open)
        if delta <= STARTUP_OPEN_TOLERANCE:
            self.open_hold_until = now + self.keep_open_seconds
            self.last_gripper_target = start[5]
            return True, None
        if self.startup_open_deadline is not None:
            if now >= self.startup_open_deadline:
                raise RuntimeError(
                    f'ACT 시작 전 그리퍼 열림 미확인: 실측 {start[5]:.3f}, 목표 {self.startup_open:.3f} rad.')
            return False, None

        duration = quintic_travel_time(delta, min(.8, self.max_velocity), self.max_acceleration, .3)
        self.startup_open_deadline = now + duration + 2
        goal = [*start[:5], self.startup_open]
        return False, JointTrajectory(
            joint_names=JOINT_NAMES, points=[self.point(start, 0), self.point(goal, duration)],
        )

    def ready(self):
        return time.monotonic() >= self.ready_at

    def gripper_target(self, measured, requested):
        if self.open_hold_until is not None and time.monotonic() < self.open_hold_until:
            return self.startup_open
        if not self.snap_gripper:
            return requested
        span = self.gripper_open - self.gripper_closed
        if requested >= self.gripper_closed + .65 * span:
            return self.gripper_open
        if requested <= self.gripper_closed + .45 * span:
            return self.gripper_closed
        if self.last_gripper_target is not None:
            return self.last_gripper_target
        return min(self.gripper_open, max(self.gripper_closed, measured))

    def build(self, measured, action):
        start = [float(value) for value in measured]
        target = [float(value) for value in action]
        if len(start) != 6 or len(target) != 6 or not all(map(math.isfinite, start + target)):
            raise ValueError('OMX waypoint interpolation requires six finite joint positions.')

        target[5] = self.gripper_target(start[5], target[5])

        # Suppress small repeat corrections only while the arm is already near the prior goal.
        if self.arm_deadband and self.last_arm_target is not None:
            arm_repeat = all(
                abs(target[i] - self.last_arm_target[i]) <= self.arm_deadband and
                abs(start[i] - self.last_arm_target[i]) <= self.arm_deadband
                for i in range(5)
            )
            if arm_repeat and target[5] == self.last_gripper_target:
                return None

        distance = max(abs(target[i] - start[i]) for i in range(5))
        travel_time = quintic_travel_time(
            distance, self.max_velocity, self.max_acceleration, self.period)
        if travel_time > MAX_SEGMENT_SECONDS:
            raise ValueError('OMX waypoint is too far from the measured pose for a short segment.')

        gripper = start[5] if self.last_gripper_target is None else self.last_gripper_target
        start[5] = gripper
        points = [
            self.point(start, 0),
            self.point([*target[:5], gripper], travel_time),
        ]
        if target[5] != gripper:
            travel_time += GRIPPER_COMMAND_SECONDS
            points.append(self.point(target, travel_time))

        self.ready_at = time.monotonic() + travel_time
        self.last_gripper_target = target[5]
        self.last_arm_target = target[:5]
        return JointTrajectory(joint_names=JOINT_NAMES, points=points)

    @staticmethod
    def point(positions, seconds):
        sec, nanosec = divmod(round(seconds * 1_000_000_000), 1_000_000_000)
        return JointTrajectoryPoint(
            positions=positions,
            velocities=[0.0] * len(JOINT_NAMES),
            accelerations=[0.0] * len(JOINT_NAMES),
            time_from_start=Duration(sec=sec, nanosec=nanosec),
        )
