"""Offline checks using generated wrist-camera frames. No ROS node or hardware."""
from collections import deque
from pathlib import Path
from tempfile import TemporaryDirectory
from types import SimpleNamespace as NS
from unittest import TestCase
from unittest.mock import Mock, patch

import cv2
import numpy as np
from physical_ai_server import throw_controller as tc


class TestBallConfirmation(TestCase):
    def setUp(self):
        temp = TemporaryDirectory()
        self.addCleanup(temp.cleanup)
        self.clock = 10.
        self.timer = patch.object(tc.time, 'monotonic', lambda: self.clock)
        self.timer.start()
        self.addCleanup(self.timer.stop)
        c = self.c = tc.ThrowController.__new__(tc.ThrowController)
        c.grasp_frames = deque(maxlen=3)
        c.camera_frame = c.last_grasp_stamp = None
        c.settings = tc.DEFAULTS.copy()
        c.grasp_detector = tc.GraspDetector(Path(temp.name)/'ref.npz')
        image = np.zeros((240, 320), np.uint8)
        self.empty = cv2.imencode('.jpg', image)[1].tobytes()
        cv2.circle(image, (160,120), 38, 240, -1)
        self.ball = cv2.imencode('.jpg', image)[1].tobytes()
        c.grasp_detector.capture('empty', self.empty, .1)
        c.grasp_detector.capture('held', self.ball, .15)
        c.disarm_auto()
        c.act_running = c.act_ready = c.joint_state_ready = lambda: True
        c.claim_and_throw = Mock()
        c.arm_speed = 0.

    def frame(self, data, angle=.21):
        self.clock += .1
        stamp = NS(sec=10, nanosec=round((self.clock-10)*1e9))
        self.c.on_grasp_frame(NS(header=NS(stamp=stamp), data=data))
        self.c.state = self.clock, np.array([0.]*5 + [angle])

    def test_empty_then_held_outside_old_range(self):
        self.frame(self.empty, .92)
        self.c.watch_auto_grasp(self.clock)
        for _ in range(10):
            self.frame(self.empty)
            self.c.watch_auto_grasp(self.clock)
        self.c.claim_and_throw.assert_not_called()
        for _ in range(8):
            self.frame(self.ball)
            self.c.watch_auto_grasp(self.clock)
        self.c.claim_and_throw.assert_called_once()

    def test_shift_and_ambiguous_reference(self):
        detector = self.c.grasp_detector
        image = cv2.imdecode(np.frombuffer(self.ball, np.uint8), cv2.IMREAD_GRAYSCALE)
        shifted = cv2.imencode('.jpg', np.roll(image, 6, axis=1))[1].tobytes()
        raw = detector.distance(detector.crop(shifted), detector.references['held'][0])
        held, empty = detector.image_distances(shifted)
        self.assertLess(held, raw)
        self.assertTrue(detector.image_match(shifted))
        self.assertFalse(detector.image_match(self.empty, image_max=.30))
        self.assertFalse(detector.matches_distances(.15, .16, .30))
        self.assertFalse(detector.matches_distances(.15, .4, .14))
        self.assertTrue(detector.matches_distances(.15, .4, .16))

    def test_handoff_and_drop(self):
        for _ in range(3):
            self.frame(self.ball)
        self.c.require_ball()
        at = self.clock
        with self.assertRaises(RuntimeError):
            self.c.require_ball(after=at)
        for _ in range(3):
            self.frame(self.ball)
        self.c.require_ball(after=at)
        self.frame(self.empty)
        with self.assertRaises(RuntimeError):
            self.c.require_ball(after=at)

    def test_stale_invalid_and_no_reference(self):
        for _ in range(3):
            self.frame(self.ball)
        self.clock += .6
        with self.assertRaises(RuntimeError):
            self.c.require_ball()
        for _ in range(3):
            self.frame(b'broken')
        with self.assertRaises(ValueError):
            self.c.require_ball()
        self.c.grasp_detector.references.clear()
        with self.assertRaises(ValueError):
            self.c.require_ball()

    def test_gallery_legacy_append_delete_reload(self):
        detector = self.c.grasp_detector
        image = cv2.imdecode(np.frombuffer(self.ball, np.uint8), cv2.IMREAD_GRAYSCALE)
        shifted = cv2.imencode('.jpg', np.roll(image, 38, axis=1))[1].tobytes()
        detector = tc.GraspDetector(detector.file)
        self.assertEqual(detector.held_keys(), ['held'])
        self.assertFalse(detector.image_match(shifted))
        detector.capture('held', shifted, .18)
        self.assertTrue(detector.image_match(shifted))
        self.assertTrue(detector.image_match(self.ball))
        self.assertFalse(detector.image_match(self.empty))
        detector.remove_held('held')
        detector = tc.GraspDetector(detector.file)
        self.assertEqual([x['slot'] for x in detector.gallery()], [2])
        self.assertTrue(detector.image_match(shifted))
        detector.remove_held('held_2')
        with self.assertRaises(ValueError):
            detector.check_references()

    def test_gallery_rejects_duplicate_full_and_empty_like(self):
        detector = self.c.grasp_detector
        with self.assertRaises(ValueError):
            detector.capture('held', self.ball, .15)
        with self.assertRaises(ValueError):
            detector.capture('held', self.empty, .15)
        image = cv2.imdecode(np.frombuffer(self.ball, np.uint8), cv2.IMREAD_GRAYSCALE)
        for offset in range(1,8):
            detector.capture('held', cv2.imencode('.jpg', np.roll(image, offset*3, axis=0))[1].tobytes(), .15)
        saved = detector.file.read_bytes()
        with self.assertRaises(ValueError):
            detector.capture('held', self.ball, .15)
        self.assertEqual(saved, detector.file.read_bytes())
        self.assertEqual(len(tc.GraspDetector(detector.file).gallery()), 8)
        self.assertFalse(detector.image_match(self.empty))

    def prepare_auto_handoff(self):
        c = self.c
        self.frame(self.ball)
        c.auto_selected = c.auto_armed = True
        c.auto_executing = c.queued_throw = c.queued_auto_throw = False
        c.leader_mode = c.owns_control = c.action_busy = False
        c.recovery = c.plan = c.measure_start = None
        c.external_publishers = lambda: False
        c.stop_act = Mock()
        c.claim()
        self.assertTrue(c.auto_selected)
        self.assertFalse(c.auto_armed)
        self.assertNotEqual(c.auto_message, '수동 제어')
        c.queued_auto_throw = c.queued_throw = True
        c.handoff_grip = .21
        c.run = Mock()
        return c

    def test_auto_selection_through_completion(self):
        c = self.prepare_auto_handoff()
        c.advance_queued_throw(self.clock + .6)
        c.run.assert_called_once_with('throw')
        self.assertTrue(c.auto_executing)
        c.cancelled = False
        result = NS(status=tc.GoalStatus.STATUS_SUCCEEDED, result=NS(error_code=0))
        c.goal_finished(NS(result=lambda: result))
        self.assertTrue(c.auto_selected)
        self.assertFalse(c.auto_executing or c.auto_armed)
        self.assertIn('1회 완료', c.auto_message)

    def test_timeout_keeps_selection_without_retry(self):
        c = self.prepare_auto_handoff()
        c.advance_queued_throw(self.clock + 3.1)
        self.assertIn('투척 취소', c.auto_message)
        self.assertTrue(c.auto_selected)
        self.assertFalse(c.queued_throw or c.auto_executing or c.auto_armed)
        c.run.assert_not_called()
