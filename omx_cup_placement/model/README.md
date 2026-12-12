# omx_place_cup_act_v1

OMX-F 팔로워가 컵을 집어 ArUco 마커 위로 옮겨 놓는 동작을 학습한 ACT 모델이다(15000스텝 체크포인트).

| 항목 | 값 |
|---|---|
| 정책 | ACT (ResNet18 백본, chunk_size 100) |
| 데이터셋 | `byeol/omx_f_place_cup_on_marker2` |
| 학습 스텝 | 15,000 (batch 8, lr 1e-5) |
| 입력 | camera1 (640×480), camera2 (320×240), 관절 상태 6개 |
| 출력 | 관절 목표값 6개 |

## 들어 있는 파일

- `config.json`, `train_config.json`: 학습 PC의 `lerobot/outputs/train/omx_place_cup_act_v1/checkpoints/015000/pretrained_model/`에서 가져온 설정
- `model.safetensors`(207MB): GitHub 파일 크기 한도(100MB)를 넘어서 이 폴더 대신 **Release**에 있다.
  - Release: [omx_place_cup_act_v1](https://github.com/hanbyeol619/OMX-/releases/tag/omx_place_cup_act_v1)
  - SHA-256: `87dbecf8c6aad96b2638648ead4c2b47f2b66d5914a0c7b6ee3ec8a15b44a5a2`

`training_state` 폴더(옵티마이저 상태)는 추론에 필요 없고 용량이 커서 넣지 않는다. 앞으로 가중치를 저장소에 직접 넣을 때는 저장소 루트 `.gitattributes`의 `*.safetensors` Git LFS 규칙을 따른다.

## 가중치 받기

저장소 루트에서 실행한다.

```bash
gh release download omx_place_cup_act_v1 -R hanbyeol619/OMX- -p model.safetensors -D omx_cup_placement/model
sha256sum omx_cup_placement/model/model.safetensors
```

## 추론에 쓰기

`config.json`, `train_config.json`, `model.safetensors` 세 파일을 한 폴더에 두면 LeRobot `pretrained_model` 폴더가 된다. 예를 들면 `~/physical_ai_tools/lerobot/outputs/train/omx_place_cup_act_v1/checkpoints/015000/pretrained_model/`에 두고, Physical AI Manager 추론 화면의 Policy Path로 이 경로를 고른다. FPS는 녹화와 같은 15로 맞춘다.
