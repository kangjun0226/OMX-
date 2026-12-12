"""Reference-image validation for the OMX wrist camera grasp region."""

import base64
import os
import tempfile
from pathlib import Path

import cv2
import numpy as np


REFERENCE_SIZE = (64, 64)       # grayscale thumbnail compared against the references
MAX_REFERENCE_ANGLE_GAP = .14   # rad; empty and held references must share a gripper angle
MIN_REFERENCE_DISTANCE = .055   # each held reference must differ from empty by at least this much
ANGLE_TOLERANCE = .10           # rad from the held reference angle for a grasp


class GraspDetector:
    HELD_KEYS = ('held',) + tuple(f'held_{i}' for i in range(2, 9))

    def __init__(self, file):
        self.file = file
        self.references = {}
        if file.is_file():
            try:
                with np.load(file, allow_pickle=False) as data:
                    for label in ('empty', *self.HELD_KEYS):
                        if label not in data:
                            continue
                        image = data[label]
                        angle = float(data[f'{label}_angle'])
                        if image.shape == REFERENCE_SIZE and image.dtype == np.uint8 and np.isfinite(angle):
                            self.references[label] = image, angle
            except (OSError, ValueError, KeyError):
                self.references.clear()

    @staticmethod
    def crop(data):
        try:
            gray = cv2.imdecode(np.frombuffer(data, np.uint8), cv2.IMREAD_GRAYSCALE)
        except cv2.error as error:
            raise ValueError('그리퍼 카메라 영상을 읽을 수 없습니다.') from error
        if gray is None:
            raise ValueError('그리퍼 카메라 영상을 읽을 수 없습니다.')
        height, width = gray.shape
        region = gray[height * 3 // 10:height * 7 // 10, width * 3 // 10:width * 7 // 10]
        return cv2.resize(region, REFERENCE_SIZE, interpolation=cv2.INTER_AREA)

    @staticmethod
    def distance(a, b):
        return float(cv2.absdiff(a, b).mean()) / 255

    def held_keys(self):
        return [key for key in self.HELD_KEYS if key in self.references]

    @staticmethod
    def validate_pair(empty, held):
        if abs(empty[1] - held[1]) > MAX_REFERENCE_ANGLE_GAP:
            raise ValueError('빈 상태와 파지 기준의 그리퍼 각도를 비슷하게 맞추세요.')
        if GraspDetector.distance(empty[0], held[0]) < MIN_REFERENCE_DISTANCE:
            raise ValueError('빈 상태와 너무 비슷합니다. 탁구공이 중앙에 보이도록 다시 저장하세요.')

    def check_references(self):
        if 'empty' not in self.references or not self.held_keys():
            raise ValueError('빈 그리퍼와 탁구공을 잡은 카메라 기준을 각각 저장하세요.')
        for key in self.held_keys():
            self.validate_pair(self.references['empty'], self.references[key])

    def capture(self, label, data, angle):
        image = self.crop(data)
        if label == 'held':
            label = next((k for k in self.HELD_KEYS if k not in self.references), None)
            if label is None:
                raise ValueError('파지 기준 8장이 모두 저장됐습니다. 기존 사진을 한 장 삭제하세요.')
            if any(np.array_equal(image, self.references[k][0]) for k in self.held_keys()):
                raise ValueError('동일한 사진입니다. 다른 위치에서 추가하세요.')
        elif label != 'empty':
            raise ValueError('알 수 없는 기준 사진입니다.')
        references = self.references | {label: (image, angle)}
        if 'empty' in references:
            for key in self.HELD_KEYS:
                if key in references:
                    self.validate_pair(references['empty'], references[key])
        self._save(references)

    def remove_held(self, key):
        if key not in self.HELD_KEYS or key not in self.references:
            raise ValueError('삭제할 파지 사진이 없습니다.')
        self._save({k: v for k, v in self.references.items() if k != key})

    def gallery(self):
        return [
            dict(slot=self.HELD_KEYS.index(key)+1, angle=float(self.references[key][1]),
                 png=base64.b64encode(cv2.imencode('.png', self.references[key][0])[1]).decode('ascii'))
            for key in self.held_keys()
        ]

    def _save(self, references):
        self.file.parent.mkdir(parents=True, exist_ok=True)
        with tempfile.NamedTemporaryFile(dir=self.file.parent, delete=False) as out:
            temporary = Path(out.name)
            try:
                values = {}
                for key, (reference, position) in references.items():
                    values[key] = reference
                    values[f'{key}_angle'] = position
                np.savez_compressed(out, **values)
                out.flush()
                os.replace(temporary, self.file)
            finally:
                temporary.unlink(missing_ok=True)
        self.references = references

    @staticmethod
    def matches_distances(held, empty, image_max=.14, empty_margin=.025):
        return held <= image_max and empty - held >= empty_margin and held < .65 * empty

    def image_distances(self, data):
        self.check_references()
        image = self.crop(data)
        # Compare equal-size windows and allow the same translations for both references.
        pad = 3
        padded = cv2.copyMakeBorder(image, pad, pad, pad, pad, cv2.BORDER_REPLICATE)
        windows = [padded[y:y+64, x:x+64] for y in range(2*pad+1) for x in range(2*pad+1)]
        # OpenCV computes all shifted L1 distances in one batch.
        keys = self.held_keys() + ['empty']
        samples = np.stack(windows).reshape(len(windows), -1)
        refs = np.stack([self.references[k][0] for k in keys]).reshape(len(keys), -1)
        distances, _ = cv2.batchDistance(refs, samples, cv2.CV_32S, normType=cv2.NORM_L1, K=1)
        scores = distances[:, 0] / (64 * 64 * 255)
        return float(min(scores[:-1])), float(scores[-1])

    def image_match(self, data, *, image_max=.14, empty_margin=.025):
        held, empty = self.image_distances(data)
        return self.matches_distances(held, empty, image_max, empty_margin)

    def classify(self, data, angle, *, image_max=.14, empty_margin=.025, angle_limit=.10):
        self.check_references()
        image = self.crop(data)
        held, held_angle = min((self.references[k] for k in self.held_keys()),
                               key=lambda item: self.distance(image, item[0]))
        positive = self.distance(image, held)
        negative = self.distance(image, self.references['empty'][0])
        angle_error = abs(angle - held_angle)
        matches = angle_error <= angle_limit and self.matches_distances(
            positive, negative, image_max, empty_margin,
        )
        detail = (
            f'영상 차이 · 파지 {positive:.3f}, 빈 상태 {negative:.3f} · '
            f'그리퍼 {angle:.3f}, 기준 {held_angle:.3f} rad '
            f'(차이 {angle_error:.3f} / 허용 {angle_limit:.3f})'
        )
        retry_candidate = (not matches and angle_error <= ANGLE_TOLERANCE
                           and positive <= .28 and negative - positive >= .10)
        return matches, retry_candidate, detail

    def evaluate(self, data, angle, **limits):
        matches, _, detail = self.classify(data, angle, **limits)
        return matches, detail

    def matches(self, data, angle, **limits):
        return self.evaluate(data, angle, **limits)[0]
