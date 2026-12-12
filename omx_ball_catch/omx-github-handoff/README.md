# 설치 및 패치 적용

ROS 2 Jazzy 호스트, Docker Compose, NVIDIA Container Toolkit, 카메라용 `ros-jazzy-usb-cam`과 압축 이미지 전송 플러그인을 준비한다. 실행 계정은 OMX 시리얼 포트와 Docker 소켓에 접근할 수 있어야 한다.

처음 설치할 때 프로젝트를 복사하고, 아래 기준 커밋으로 업스트림을 설치한다. 기존 작업 공간이 있다면 별도 디렉터리에 보관한 뒤 진행한다.

```bash
cd "$HOME"
git clone https://github.com/kangjun0226/OMX-.git OMX-release
cp -a OMX-release/omx_ball_catch "$HOME/omx_ball_catch"
git clone https://github.com/ROBOTIS-GIT/open_manipulator.git
git -C open_manipulator checkout 1938884c7697fb3e9e5aefaea307f5b570dd6fa0
git clone https://github.com/ROBOTIS-GIT/physical_ai_tools.git
git -C physical_ai_tools checkout 83f8261e46b70884e4bbb692108d48f7fb36ca40
git -C physical_ai_tools submodule update --init --recursive
git -C open_manipulator apply ~/omx_ball_catch/omx-github-handoff/omx-launch.patch
git -C physical_ai_tools apply ~/omx_ball_catch/omx-github-handoff/physical-ai-fastdds.patch
source /opt/ros/jazzy/setup.bash
cd ~/open_manipulator
rosdep install --from-paths . --ignore-src --rosdistro jazzy
```

`start_omx.sh`가 OMX 시작 시 워크스페이스를 빌드한다. 호스트와 컨테이너는 Fast DDS와 ROS 도메인 3을 사용한다. 030000 모델 설치 경로와 실행 순서는 [체크포인트 안내](../models/Pingpong_ArUco_ACT_v01/checkpoints/030000/pretrained_model/README.md) 및 [프로젝트 사용법](../README.md)을 참고한다.

## 최적화 변경분 (`omx-optimize.patch`)

투척 궤적 계획과 스윙 시뮬레이션을 numpy 배열 연산으로 바꾼 변경분이다. 판정 기준값(관절값 0.35 s, 카메라 0.5 s, 인계 대기 0.55 s, 팔 속도 0.12 rad/s, 그리퍼 여유 0.06 rad 등)에는 이름만 붙였고 값은 그대로다. 투척 계획 1회가 18.0 ms에서 1.8 ms로, 스윙 시뮬레이션이 26.9 ms에서 3.0 ms로 줄었다. 원본과 무작위 자세·설정 5,400회 계획을 비교해 궤적과 오류 메시지가 같음을 확인했다.

`physical-ai-fastdds.patch`에는 이미 들어 있으므로 새로 설치할 때는 적용하지 않는다. 최적화 전 상태(2026-12-12 오전, 파지 사진 8장·ACT 그리퍼 스냅이 들어간 버전)의 PC에만 아래처럼 덧붙인다.

```bash
git -C ~/physical_ai_tools apply --check ~/omx_ball_catch/omx-github-handoff/omx-optimize.patch
git -C ~/physical_ai_tools apply ~/omx_ball_catch/omx-github-handoff/omx-optimize.patch
```

`--check`가 실패하면 PC 파일이 패치 기준과 다르다는 뜻이므로 적용하지 않는다. 서버 컨테이너가 `~/physical_ai_tools`를 마운트해 소스를 바로 실행하므로 이미지를 다시 빌드할 필요는 없다. 매니저를 종료하고 `start_omx_manager.sh --hardware-test`로 다시 시작해 Dry Run, 시뮬레이션, 저속 동작을 확인한다.
