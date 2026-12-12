# omx_place_cup_act_v1

컵 옮기기 ACT 학습 결과(15000스텝 체크포인트)를 두는 폴더다.

## 들어갈 파일

학습 PC의 아래 경로에 있는 `pretrained_model` 폴더 안 파일을 그대로 넣는다.

```
/root/ros2_ws/src/physical_ai_tools/lerobot/outputs/train/omx_place_cup_act_v1/checkpoints/015000/pretrained_model/
```

- `config.json`
- `model.safetensors`
- `train_config.json`
- 그 밖에 같은 폴더에 있는 전처리·후처리 설정 파일

`training_state` 폴더(옵티마이저 상태)는 추론에 필요 없고 용량이 커서 넣지 않는다.

## 대용량 파일

`model.safetensors`는 100MB를 넘을 수 있어 Git LFS로 관리한다. 저장소 루트의 `.gitattributes`에 `*.safetensors` 규칙이 들어 있다.

## 사용

Physical AI Manager의 Inference 화면에서 Policy Path로 이 폴더를 지정한다. FPS는 녹화와 같은 15로 맞춘다.
