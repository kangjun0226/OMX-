# 탁구공 ACT 030000 체크포인트

이 폴더에는 원본 `config.json`과 `train_config.json`이 있다. 추론에는 학습된 `model.safetensors`도 필요하다. 이 가중치는 GitHub에 게시 대기 중이다.

가중치가 있는 전체 `pretrained_model` 폴더를 호스트의 다음 위치에 둔다.

```text
~/physical_ai_tools/lerobot/outputs/train/Pingpong_ArUco_ACT_v01/checkpoints/030000/pretrained_model/
```

OMX 제어 패널에서 **추론 전용 OMX 실행** 후 **ACT 집기 추론 → 체크포인트 목록 새로고침**을 누르고 `Pingpong_ArUco_ACT_v01/checkpoints/030000/pretrained_model`을 선택한다. 작업 지시는 `pingpong_v01`, FPS는 `15`를 사용한다.
