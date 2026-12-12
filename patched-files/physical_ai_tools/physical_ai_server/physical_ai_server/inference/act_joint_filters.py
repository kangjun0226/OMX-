"""Independent command filters for the six OMX ACT outputs."""

from collections import deque
import math
import time

import torch


def validate_joint_filters(settings):
    if not isinstance(settings, list) or len(settings) != 6:
        raise ValueError('J1~J5와 그리퍼의 필터 설정 6개가 필요합니다.')
    checked = []
    for index, setting in enumerate(settings, start=1):
        if not isinstance(setting, dict):
            raise ValueError(f'관절 {index} 필터 설정을 확인하세요.')
        mode, value = setting.get('mode'), setting.get('value')
        if mode == 'off':
            checked.append((mode, None))
            continue
        if type(value) not in (int, float) or not math.isfinite(value):
            raise ValueError(f'관절 {index}의 필터 수치를 확인하세요.')
        if mode == 'temporal' and -.08 <= value <= .10:
            checked.append((mode, float(value)))
        elif mode == 'lowpass' and .1 <= value <= 15:
            checked.append((mode, float(value)))
        elif mode == 'average' and value in range(2, 16):
            checked.append((mode, int(value)))
        else:
            raise ValueError(f'관절 {index} 필터의 종류 또는 수치가 범위를 벗어났습니다.')
    return tuple(checked)


class ActJointFilters:
    def __init__(self, settings, chunk_size):
        from lerobot.policies.act.modeling_act import ACTTemporalEnsembler

        self.settings = settings
        self.temporal = {
            index: ACTTemporalEnsembler(value, chunk_size)
            for index, (mode, value) in enumerate(settings) if mode == 'temporal'
        }
        self.average = {
            index: deque(maxlen=value)
            for index, (mode, value) in enumerate(settings) if mode == 'average'
        }
        self.lowpass = {}
        self.previous_at = None

    def apply(self, actions):
        if actions.ndim != 3 or actions.shape[-1] != len(self.settings):
            raise ValueError('ACT 필터는 OMX 관절 목표 6개를 필요로 합니다.')
        current = actions[:, 0, :].clone()
        now = time.monotonic()
        elapsed = now - self.previous_at if self.previous_at is not None else 0.0
        self.previous_at = now
        for index, (mode, value) in enumerate(self.settings):
            if mode == 'temporal':
                current[:, index] = self.temporal[index].update(actions[:, :, index:index + 1])[:, 0]
            elif mode == 'lowpass':
                target = current[:, index]
                if index in self.lowpass:
                    alpha = -math.expm1(-2 * math.pi * value * elapsed)
                    target = torch.lerp(self.lowpass[index], target, alpha)
                current[:, index] = target
                self.lowpass[index] = target.clone()
            elif mode == 'average':
                history = self.average[index]
                history.append(current[:, index].clone())
                current[:, index] = torch.stack(tuple(history)).mean(dim=0)
        return current
