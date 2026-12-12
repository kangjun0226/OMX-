#!/usr/bin/python3
"""Collect stationary OMX-F observations and fit ArUco-based arm encoder offsets."""

import argparse
from collections import deque
import json
from pathlib import Path
import sys
import time

import cv2
import numpy as np
from scipy.optimize import least_squares
from scipy.spatial.transform import Rotation

sys.path.insert(0, str(Path.home() / 'physical_ai_tools/physical_ai_server'))
from physical_ai_server.throw_controller import JOINTS, OmxGeometry


def transform(position, rotation):
    result = np.eye(4)
    result[:3, :3] = rotation
    result[:3, 3] = position
    return result


def marker_model(spec):
    half = float(spec['size_m']) / 2
    if not np.isfinite(half) or half <= 0:
        raise ValueError('Marker size_m must be positive.')
    points = np.array([[-half, half, 0], [half, half, 0],
                       [half, -half, 0], [-half, -half, 0]])
    xyz = np.asarray(spec['xyz_m'], dtype=float)
    rpy = np.asarray(spec['rpy_rad'], dtype=float)
    if xyz.shape != (3,) or rpy.shape != (3,) or not np.all(np.isfinite([xyz, rpy])):
        raise ValueError('Marker transform requires finite xyz_m and rpy_rad triples.')
    return points, transform(xyz, Rotation.from_euler('xyz', rpy).as_matrix())


def detect(image, dictionary):
    aruco = cv2.aruco
    predefined = aruco.getPredefinedDictionary(getattr(aruco, dictionary))
    parameters = aruco.DetectorParameters()
    parameters.cornerRefinementMethod = aruco.CORNER_REFINE_SUBPIX
    if hasattr(aruco, 'ArucoDetector'):
        corners, ids, _ = aruco.ArucoDetector(predefined, parameters).detectMarkers(image)
    else:
        corners, ids, _ = aruco.detectMarkers(image, predefined, parameters=parameters)
    return {int(i): corner.reshape(4, 2) for i, corner in zip(ids.ravel(), corners)} if ids is not None else {}


def capture(camera, config):
    import rclpy
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import CameraInfo, CompressedImage, JointState
    from std_msgs.msg import String
    from rclpy.qos import DurabilityPolicy, QoSProfile

    def seconds(header):
        return header.stamp.sec + header.stamp.nanosec / 1e9

    images, states, info, descriptions = deque(maxlen=40), deque(maxlen=200), [], []
    rclpy.init()
    try:
        node = rclpy.create_node('omx_aruco_calibration_capture')
        node.create_subscription(CompressedImage, f'/{camera}/image_raw/compressed',
                                 images.append, qos_profile_sensor_data)
        node.create_subscription(CameraInfo, f'/{camera}/camera_info',
                                 lambda msg: info.__setitem__(slice(None), [msg]), qos_profile_sensor_data)
        node.create_subscription(JointState, '/joint_states', states.append, qos_profile_sensor_data)
        node.create_subscription(String, '/robot_description', descriptions.append,
                                 QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        deadline = time.monotonic() + 8
        while time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=.1)
            if not (images and states and info and descriptions):
                continue
            intrinsics = info[-1]
            if intrinsics.k[0] <= 0 or intrinsics.k[4] <= 0:
                raise ValueError(f'/{camera}/camera_info has no calibrated intrinsics.')
            if intrinsics.distortion_model not in ('plumb_bob', 'rational_polynomial'):
                raise ValueError(f'Unsupported distortion model: {intrinsics.distortion_model}')
            image = images[-1]
            if image.header.frame_id != intrinsics.header.frame_id:
                continue
            stamp = seconds(image.header)
            recent = [msg for msg in states if stamp and abs(seconds(msg.header) - stamp) <= .15]
            if len(recent) < 3:
                continue
            positions = [dict(zip(msg.name, msg.position)) for msg in recent]
            if not all(all(joint in values for joint in JOINTS[:5]) for values in positions):
                continue
            arm = np.array([[values[joint] for joint in JOINTS[:5]] for values in positions])
            if not np.all(np.isfinite(arm)) or np.max(np.ptp(arm, axis=0)) > .008:
                continue
            frame = cv2.imdecode(np.frombuffer(image.data, np.uint8), cv2.IMREAD_GRAYSCALE)
            if frame is None or frame.shape != (intrinsics.height, intrinsics.width):
                continue
            markers = detect(frame, config['dictionary'])
            reference, tool = (config[key]['id'] for key in ('reference', 'tool'))
            if reference in markers and tool in markers:
                index = min(range(len(recent)), key=lambda i: abs(seconds(recent[i].header) - stamp))
                return {'q_rad': arm[index].tolist(), 'reference_px': markers[reference].tolist(),
                        'tool_px': markers[tool].tolist(), 'k': list(intrinsics.k),
                        'd': list(intrinsics.d), 'urdf': descriptions[-1].data}
        raise ValueError('No synchronized, stationary sample with both markers and camera calibration.')
    finally:
        rclpy.shutdown()


def load_observations(config, samples):
    reference, base_reference = marker_model(config['reference'])
    tool, link_tool = marker_model(config['tool'])
    geometry = OmxGeometry(samples[0]['urdf'])
    observations = []
    for sample in samples:
        if sample['urdf'] != samples[0]['urdf']:
            raise ValueError('Use the same robot description for every sample.')
        k = np.asarray(sample['k']).reshape(3, 3)
        d = np.asarray(sample['d'])
        image_points = np.asarray(sample['reference_px'], dtype=float)
        count, rotations, translations, errors = cv2.solvePnPGeneric(
            reference, image_points, k, d, flags=cv2.SOLVEPNP_IPPE_SQUARE)
        if not count or not np.isfinite(errors[0, 0]) or errors[0, 0] > 1.5:
            raise ValueError('Reference marker pose is unreliable. Recapture this sample.')
        if count > 1 and errors[1, 0] - errors[0, 0] < .15:
            divergence = cv2.Rodrigues(rotations[0])[0].T @ cv2.Rodrigues(rotations[1])[0]
            if Rotation.from_matrix(divergence).magnitude() > np.deg2rad(3):
                raise ValueError('Reference marker pose is ambiguous. Tilt the camera and recapture.')
        camera_reference = transform(translations[0].ravel(), cv2.Rodrigues(rotations[0])[0])
        if translations[0].ravel()[2] <= 0:
            raise ValueError('Reference marker pose is behind the camera.')
        camera_base = camera_reference @ np.linalg.inv(base_reference)
        observations.append((np.asarray(sample['q_rad']), camera_base, k, d,
                             np.asarray(sample['tool_px'])))
    return geometry, tool, link_tool, observations


def residual(offset, geometry, tool, link_tool, observations):
    errors = []
    for q, camera_base, k, d, measured in observations:
        camera_tool = camera_base @ geometry.tool_transform(q + offset) @ link_tool
        rotation, _ = cv2.Rodrigues(camera_tool[:3, :3])
        projected, _ = cv2.projectPoints(tool, rotation, camera_tool[:3, 3], k, d)
        errors.extend((projected.reshape(4, 2) - measured).ravel())
    return np.asarray(errors)


def fit(config, training, validation):
    if len(training) < 8 or len(validation) < 3:
        raise ValueError('Capture at least eight fit poses and three separate validation poses.')
    training_q = np.array([sample['q_rad'] for sample in training])
    validation_q = np.array([sample['q_rad'] for sample in validation])
    if np.any(np.min(np.linalg.norm(validation_q[:, None] - training_q, axis=2), axis=1) < .02):
        raise ValueError('Validation poses must differ from the fit poses.')
    observations = load_observations(config, training + validation)
    inputs = observations[:3]
    fit_inputs = (*inputs, observations[3][:len(training)])
    test_inputs = (*inputs, observations[3][len(training):])
    result = least_squares(residual, np.zeros(5), args=fit_inputs, bounds=(-.15, .15),
                           loss='soft_l1', f_scale=2)
    singular = np.linalg.svd(result.jac, compute_uv=False)
    if not result.success or singular[-1] < 1 or singular[0] / singular[-1] > 1000:
        raise ValueError('Joint offsets are poorly observable. Capture more diverse poses.')
    if np.max(np.abs(result.x)) >= .149:
        raise ValueError('Estimated offset hits the fit limit. Check marker mounting and transforms.')
    def rms(offset, data):
        return float(np.sqrt(np.mean(np.sum(residual(offset, *data).reshape(-1, 2)**2, axis=1))))
    validation_angles = [
        {'encoder_rad': q.tolist(), 'corrected_rad': (q + result.x).tolist()}
        for q in validation_q
    ]
    before = rms(np.zeros(5), test_inputs)
    after = rms(result.x, test_inputs)
    return {'offset_rad': dict(zip(JOINTS[:5], result.x.tolist())), 'fit_rms_px': rms(result.x, fit_inputs),
            'validation_before_px': before, 'validation_after_px': after,
            'validation_improved': after < before, 'joint_order': list(JOINTS[:5]),
            'validation_angles': validation_angles, 'marker_config': config}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    commands = parser.add_subparsers(dest='command', required=True)
    for name in ('capture', 'fit'):
        command = commands.add_parser(name)
        command.add_argument('--config', type=Path, required=True)
        command.add_argument('--samples', type=Path, required=True)
        if name == 'capture':
            command.add_argument('--camera', default='camera1')
            command.add_argument('--validation', action='store_true')
        else:
            command.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    try:
        config = json.loads(args.config.read_text())
        if config['reference']['id'] == config['tool']['id']:
            raise ValueError('Reference and tool markers must have different IDs.')
        if args.command == 'capture':
            sample = capture(args.camera, config)
            sample.update(validation=args.validation, marker_config=config)
            with args.samples.open('a') as stream:
                stream.write(json.dumps(sample) + '\n')
            print('Saved validation pose.' if args.validation else 'Saved fit pose.')
        else:
            samples = [json.loads(line) for line in args.samples.read_text().splitlines() if line]
            if any(sample['marker_config'] != config for sample in samples):
                raise ValueError('All samples must use the selected marker configuration.')
            result = fit(config, [sample for sample in samples if not sample['validation']],
                         [sample for sample in samples if sample['validation']])
            with args.output.open('x') as stream:
                json.dump(result, stream, indent=2)
            print(f"Validation RMS: {result['validation_before_px']:.2f} → "
                  f"{result['validation_after_px']:.2f} px")
    except (AttributeError, KeyError, OSError, ValueError, cv2.error) as error:
        parser.exit(1, f'{error}\n')


if __name__ == '__main__':
    main()
