# OMX 탁구공 집기·투척

OMX-L로 자세를 교시하고, OMX-F가 ACT로 탁구공을 집은 뒤 ROS 2 직접 제어로 던진다. ROS 2 Jazzy, Fast DDS, ROS 도메인 3, NVIDIA Docker 환경을 사용한다.

[실물 투척 절차](docs/REAL_THROW.md) · [설치 및 패치 적용](omx-github-handoff/README.md) · [ArUco 각도 보정](docs/ARUCO_JOINT_CALIBRATION.md) · [030000 체크포인트](models/Pingpong_ArUco_ACT_v01/checkpoints/030000/pretrained_model/README.md)

## 실행 명령

기존 OMX·매니저 실행을 종료하고 아래에서 목적에 맞는 명령 하나를 실행한다. [OMX 투척 제어 패널](http://localhost/omx-throw/)

```bash
# 패널 + Dry Run
~/physical_ai_tools/docker/start_omx_manager.sh --with-throw

# 공 없이 저속 실물 동작 확인
~/physical_ai_tools/docker/start_omx_manager.sh --hardware-test

# 실물 투척
OMX_THROW_ENABLE_HARDWARE=1 OMX_THROW_ENABLE_RELEASE=1 OMX_RAISED_TEST_HOME=1 \
  ~/physical_ai_tools/docker/start_omx_manager.sh --with-throw
```

고정 카메라와 그리퍼 카메라는 ACT 입력이다. 추가 USB 카메라는 미리보기로 자동 선택한다. 추가 장치가 여러 대라면 환경변수 `OMX_CAMERA3_DEVICE=/dev/v4l/by-id/실제-장치-video-index0`로 지정한다.

## 패널 순서

1. **리더 연동 OMX 실행 → 저장 잠금 해제**에서 준비 자세, 스윙 끝 자세, 투척 후 복귀 자세와 그리퍼 열림값을 저장한다. 작업면 높이는 로봇 베이스 기준으로 설정한다.
2. **추론 전용 OMX 실행**을 누르면 팔이 탁구공 ACT 학습 시작 자세로 자동 이동한다. 실측 관절 도달을 확인한 뒤 추론 시작이 활성화된다. **동작 테스트**에서 **스윙 끝 자세 이동**과 **추론 모드 초기 자세 복귀**를 확인할 수 있다. 실제 명령은 제어권과 실물 모드가 활성화된 상태에서만 발행한다.
3. **ACT에 제어권 반환 → ACT 집기 추론**에서 원본 `Pingpong_ArUco_ACT_v01/checkpoints/030000/pretrained_model`을 선택한다. 사용한 설정은 고정 카메라 640×480, 그리퍼 카메라 320×240, 작업 지시 `pingpong_v01`, 15 FPS다.
4. ACT는 작업면 위 5 cm를 넘는 위치에서 먼저 그리퍼를 열고 열린 채 접근한다. 5 cm 이하에서는 ACT의 닫기 요청을 적용하고 열기는 제한한다. 닫힘 시간 기본값은 0.60초이고 0~5초로 조절할 수 있다. 즉시 개폐 목표 선택은 별도 옵션이다.
5. **수동 제어**에서는 공을 잡은 뒤 제어권을 가져온다. **자동 제어**에서는 그리퍼가 열렸다 닫힌 뒤 고정 각도 제한 없이 설정 시간 동안 위치가 안정되고 camera2 영상이 파지 기준과 일치해야 제어권을 전환한다. 빈 상태와 파지 상태의 기준 영상을 모두 등록한다. 수동·자동 실물 투척 직전에 최근 3프레임을 확인하며, 영상이 오래됐거나 판정이 불확실하면 투척하지 않는다. 영상 비교는 오인식할 수 있다. 직접 제어 절차와 조건은 [실물 투척 절차](docs/REAL_THROW.md)에서 확인한다.
6. ACT를 멈추려면 **ACT 추론 정지**, 직접 제어를 취소하려면 **정지 요청**을 누른다.

## 진단

- 로봇과 카메라 탐색만 하려면 `~/omx_ball_catch/start_omx.sh --detect-only`를 실행한다.
- 호스트 Bringup 로그는 `~/omx_ball_catch/log/panel-bringup.log`에 있다. 패널에서 관절 제한, 작업면 여유, 자동 파지 판정 결과를 확인할 수 있다.
- 오프라인 시험은 `source ~/open_manipulator/install/setup.bash` 후 `/usr/bin/python3 ~/omx_ball_catch/verify_throw_dry_run.py`로 실행한다.

녹화 데이터, 카메라 기준 영상과 현장 자세 설정은 로컬에 보관한다. 예상 궤적의 실제 착지 위치는 현장에서 확인한다.
