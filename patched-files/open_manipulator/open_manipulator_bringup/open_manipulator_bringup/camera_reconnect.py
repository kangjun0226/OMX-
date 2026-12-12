"""Keep a USB camera publisher running through disconnects and stream failures."""

import argparse
import os
from pathlib import Path
import signal
import subprocess
import time

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.qos import qos_profile_sensor_data
from rclpy.utilities import remove_ros_args
from sensor_msgs.msg import CompressedImage


VIDEO_SYSFS = Path('/sys/class/video4linux')
RETRY_SECONDS = 1.0
FRAME_TIMEOUT_SECONDS = 6.0


def device_identity(device):
    if not device.is_char_device():
        return None
    entry = VIDEO_SYSFS / device.name
    try:
        return (entry / 'name').read_text().strip(), (entry / 'index').read_text().strip()
    except OSError:
        return None


class CameraDevice:
    def __init__(self, path):
        self.path = Path(path)
        device = self.path.resolve()
        self.identity = device_identity(device)
        self.stable_paths = [
            link
            for directory in ('/dev/v4l/by-id', '/dev/v4l/by-path')
            for link in sorted(Path(directory).glob('*'))
            if link.is_symlink() and link.resolve() == device
        ]
        if self.path.is_symlink() or self.path.parent != Path('/dev'):
            self.stable_paths.insert(0, self.path)

    def resolve(self):
        for link in self.stable_paths:
            device = link.resolve()
            identity = device_identity(device)
            if identity and (self.identity is None or self.identity == identity):
                return device
        if self.stable_paths:
            return None

        if self.identity is None:
            device = self.path.resolve()
            self.identity = device_identity(device)
            return device if self.identity else None

        matches = [
            device for entry in VIDEO_SYSFS.glob('video*')
            if device_identity(device := Path('/dev') / entry.name) == self.identity
        ]
        return matches[0] if len(matches) == 1 else None


def stop_camera(process):
    if process is None or process.poll() is not None:
        return
    for signum in (signal.SIGINT, signal.SIGTERM, signal.SIGKILL):
        try:
            os.killpg(process.pid, signum)
        except ProcessLookupError:
            break
        try:
            process.wait(timeout=1)
            return
        except subprocess.TimeoutExpired:
            continue
    process.wait()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('name')
    parser.add_argument('device')
    parser.add_argument('capture_args', nargs='*')
    args = parser.parse_args(remove_ros_args()[1:])

    camera = CameraDevice(args.device)
    rclpy.init()
    node = rclpy.create_node(f'{args.name}_reconnect')
    process = None
    active_device = None
    last_frame = 0.0
    waiting = False

    def on_frame(message):
        nonlocal last_frame
        if message.data:
            last_frame = time.monotonic()

    subscription = node.create_subscription(
        CompressedImage, f'/{args.name}/image_raw/compressed', on_frame, qos_profile_sensor_data,
    )
    try:
        while rclpy.ok():
            device = camera.resolve()
            if process is not None:
                if process.poll() is not None:
                    node.get_logger().warning('Camera publisher exited. Retrying.')
                elif device != active_device:
                    node.get_logger().warning('Camera device changed or disconnected.')
                elif time.monotonic() - last_frame > FRAME_TIMEOUT_SECONDS:
                    node.get_logger().warning('Camera frames timed out. Restarting the publisher.')
                else:
                    rclpy.spin_once(node, timeout_sec=RETRY_SECONDS)
                    continue
                stop_camera(process)
                process = None
                time.sleep(RETRY_SECONDS)
                continue

            if device is None:
                if not waiting:
                    node.get_logger().warning(f'Waiting for camera at {args.device}.')
                    waiting = True
            else:
                waiting = False
                options = ' '.join(args.capture_args)
                node.get_logger().info(f'Starting {args.name} on {device}. Capture options: {options or "default"}')
                process = subprocess.Popen([
                    'ros2', 'launch', 'open_manipulator_bringup', 'camera_usb_cam.launch.py',
                    f'name:={args.name}', f'video_device:={device}', *args.capture_args,
                ], start_new_session=True)
                active_device = device
                last_frame = time.monotonic()

            rclpy.spin_once(node, timeout_sec=0)
            if process is None:
                time.sleep(RETRY_SECONDS)
            else:
                rclpy.spin_once(node, timeout_sec=RETRY_SECONDS)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        stop_camera(process)
        node.destroy_subscription(subscription)
        node.destroy_node()
        rclpy.try_shutdown()
