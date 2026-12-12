# OMX-

ROS 2 Jazzy와 Physical AI Tools로 만든 OMX 프로젝트입니다. 두 작업이 들어 있습니다.

| 작업 | 내용 | 폴더 |
|---|---|---|
| **탁구공 집기·투척** | OMX-F가 ACT 모델로 탁구공을 집고, ROS 2 직접 제어로 던집니다 | [`omx_ball_catch/`](omx_ball_catch/README.md) |
| **컵 옮기기** | OMX-F가 ACT 모델로 컵을 집어 ArUco 마커 위에 내려놓습니다 | [`omx_cup_placement/`](omx_cup_placement/README.md) |

아래 실행 명령과 파일 목록은 탁구공 집기·투척 기준입니다. 컵 옮기기는 [맨 아래](#컵-옮기기-act)를 보세요.

**탁구공 작업이 처음이라면** [실행 가이드 PDF](docs/OMX-Run-Guide.pdf)부터 보세요. 실행 명령, 패널 사용 순서, 파일 위치가 한 문서에 있습니다.

## 실행 명령

기존 OMX와 매니저를 종료하고, 목적에 맞는 명령 하나만 실행합니다. 패널은 브라우저에서 `http://localhost/omx-throw/`로 자동으로 열립니다.

| 목적 | 명령 |
|---|---|
| 실물 투척 (평소) | `OMX_THROW_ENABLE_HARDWARE=1 OMX_THROW_ENABLE_RELEASE=1 OMX_RAISED_TEST_HOME=1 ~/physical_ai_tools/docker/start_omx_manager.sh --with-throw` |
| 공 없이 저속 확인 | `~/physical_ai_tools/docker/start_omx_manager.sh --hardware-test` |
| 패널과 Dry Run만 | `~/physical_ai_tools/docker/start_omx_manager.sh --with-throw` |
| 로봇·카메라 인식만 확인 | `~/omx_ball_catch/start_omx.sh --detect-only` |

## 폴더 지도

```
OMX-/
├── README.md                  ← 지금 보는 안내
├── docs/
│   ├── OMX-Run-Guide.pdf      ← 실행 가이드 (명령, 패널 순서, 파일 위치)
│   └── src/                   ← PDF 원본 HTML과 다시 만드는 build.sh
├── CLAUDE.md                  ← 터미널 Claude가 자동으로 읽는 프로젝트 안내
├── omx_ball_catch/            ← [탁구공] PC의 ~/omx_ball_catch 그대로. 실행에 직접 쓰임
│   ├── start_omx.sh, panel_bringup.py, omx_ball_catch/discover_hardware.py
│   ├── config/waypoint_interpolation.json
│   ├── docs/                  ← UI 가이드 PDF, 실물 투척 절차, ArUco 관절 보정
│   ├── models/                ← ACT 030000 체크포인트 설정 (가중치는 저장소에 없음)
│   └── omx-github-handoff/    ← 원본 저장소 2개에 적용하는 패치 (설치 기준)
├── patched-files/             ← [탁구공] 패치를 적용한 결과 코드 모아보기 (읽기 전용)
│   ├── physical_ai_tools/     ← PC의 ~/physical_ai_tools와 같은 경로
│   └── open_manipulator/      ← PC의 ~/open_manipulator와 같은 경로
├── omx_cup_placement/         ← [컵 옮기기] 작업 기록, ACT 모델 설정
│   ├── README.md              ← 데이터 수집·학습·추론 기록
│   ├── model/                 ← config.json, train_config.json (가중치는 Release)
│   └── media/                 ← 시연 영상 자리
└── omx-setup/                 ← 리더·팔로워 초기 설정 기록 (컵 옮기기가 따름)
```

**코드가 세 군데에 있는 이유:** 이 프로젝트는 ROBOTIS 원본 저장소 2개(`open_manipulator`, `physical_ai_tools`)를 고쳐서 씁니다. 그래서 고친 부분은 `omx-github-handoff/`에 패치로 보관합니다. 패치만으로는 코드를 읽기 어려워서, 적용한 결과를 `patched-files/`에 같은 경로로 모아 두었습니다. `omx_ball_catch/`는 원본 저장소에 속하지 않는 이 프로젝트만의 코드입니다.

## 실행에 쓰이는 파일

실행 순서대로 나열했습니다. 위치는 PC 기준이고, 저장소에서 보려면 오른쪽 링크를 누르세요.

### 1. 시작과 실행 모드

| PC 위치 | 하는 일 | 저장소에서 보기 |
|---|---|---|
| `~/physical_ai_tools/docker/start_omx_manager.sh` | 투척 제어 시작 명령. 컨테이너를 올리고 모드 전환 서버를 띄운 뒤 패널을 엶 | [patched-files](patched-files/physical_ai_tools/docker/start_omx_manager.sh) |
| `~/physical_ai_tools/docker/compose.throw.yml`, `throw-runtime/Dockerfile` | `--with-throw`에서 더하는 컨테이너 설정과 투척용 서버 이미지 | [patched-files](patched-files/physical_ai_tools/docker/) |
| `~/omx_ball_catch/panel_bringup.py` | 패널의 **리더 연동 / 추론 전용 / OMX 종료** 버튼을 받아 OMX를 다시 띄움 (127.0.0.1:18763) | [omx_ball_catch](omx_ball_catch/panel_bringup.py) |
| `~/omx_ball_catch/start_omx.sh` | 장비를 찾고 빌드한 뒤 통합 Launch 실행 | [omx_ball_catch](omx_ball_catch/start_omx.sh) |
| `~/omx_ball_catch/omx_ball_catch/discover_hardware.py` | 모터 ID로 OMX-F(11–16)와 OMX-L(1–6) 포트를 구분하고 카메라 장치를 찾음 | [omx_ball_catch](omx_ball_catch/omx_ball_catch/discover_hardware.py) |

### 2. OMX 구동과 카메라

| PC 위치 | 하는 일 | 저장소에서 보기 |
|---|---|---|
| `~/open_manipulator/.../launch/omx_ai.launch.py` | OMX-F·OMX-L·카메라(최대 3대)를 한 번에 띄우는 통합 Launch | [patched-files](patched-files/open_manipulator/open_manipulator_bringup/launch/omx_ai.launch.py) |
| `~/open_manipulator/.../camera_reconnect.py` | 카메라가 빠지거나 프레임이 끊기면 다시 띄움 | [patched-files](patched-files/open_manipulator/open_manipulator_bringup/open_manipulator_bringup/camera_reconnect.py) |

### 3. 패널 화면

| PC 위치 | 하는 일 | 저장소에서 보기 |
|---|---|---|
| `~/physical_ai_tools/physical_ai_manager/omx-throw/` | 패널 화면(`index.html`)과 동작(`panel.js`), 스윙 시뮬레이션(`swing-preview.js`) | [patched-files](patched-files/physical_ai_tools/physical_ai_manager/omx-throw/) |
| `~/physical_ai_tools/physical_ai_manager/nginx.conf` | 패널, rosbridge, 카메라 영상, 모드 전환 경로 연결 | [patched-files](patched-files/physical_ai_tools/physical_ai_manager/nginx.conf) |

### 4. 서버 (컨테이너 안에서 실행)

| PC 위치 | 하는 일 | 저장소에서 보기 |
|---|---|---|
| `.../physical_ai_server/throw_controller.py` | **투척 제어의 핵심.** 제어권, 궤적 계획·안전 검사, 자동 투척, 재집기 | [patched-files](patched-files/physical_ai_tools/physical_ai_server/physical_ai_server/throw_controller.py) |
| `.../physical_ai_server/grasp_detection.py` | 그리퍼 카메라 기준 영상으로 파지 판정 | [patched-files](patched-files/physical_ai_tools/physical_ai_server/physical_ai_server/grasp_detection.py) |
| `.../physical_ai_server/physical_ai_server.py` | 서버 본체. 투척 컨트롤러 연결, ACT 시작·정지 | [patched-files](patched-files/physical_ai_tools/physical_ai_server/physical_ai_server/physical_ai_server.py) |
| `.../inference/omx_waypoint_trajectory.py` | ACT 출력을 부드러운 짧은 궤적으로 연결 | [patched-files](patched-files/physical_ai_tools/physical_ai_server/physical_ai_server/inference/omx_waypoint_trajectory.py) |
| `.../inference/act_joint_filters.py` | ACT 출력 6개(J1~J5, 그리퍼)에 관절별로 거는 명령 필터 | [patched-files](patched-files/physical_ai_tools/physical_ai_server/physical_ai_server/inference/act_joint_filters.py) |

### 5. 모델과 현장 설정

| PC 위치 | 하는 일 | 저장소에서 보기 |
|---|---|---|
| `~/physical_ai_tools/lerobot/outputs/train/.../pretrained_model/` | ACT 체크포인트 (가중치는 저장소에 없음) | — |
| `.../pretrained_model/waypoint_interpolation.json` | ACT 시작 프로필. 그리퍼 0.676 rad로 열고 1초 유지 | [omx_ball_catch](omx_ball_catch/config/waypoint_interpolation.json) |
| `~/physical_ai_tools/docker/workspace/omx_throw_settings.json` | 패널에서 저장한 자세와 속도·릴리스 설정 (현장 파일) | — |
| `~/physical_ai_tools/docker/workspace/omx_grasp_references.npz` | 자동 파지 판정 기준 영상 (현장 파일) | — |
| ACT 030000 체크포인트 설정과 설치 위치 | `config.json`, `train_config.json` | [models](omx_ball_catch/models/Pingpong_ArUco_ACT_v01/checkpoints/030000/pretrained_model/README.md) |

### 6. 진단과 오프라인 도구

| PC 위치 | 하는 일 |
|---|---|
| `~/omx_ball_catch/verify_throw_dry_run.py` | 로봇 없이 투척 컨트롤러 Dry Run 시험 |
| `~/physical_ai_tools/physical_ai_server/test/test_ball_confirmation.py` | 생성한 카메라 영상으로 파지 확인·자동 투척 흐름 오프라인 테스트 |
| `~/omx_ball_catch/calibrate_aruco_joints.py` | ArUco 마커로 관절 오프셋 보정 ([안내](omx_ball_catch/docs/ARUCO_JOINT_CALIBRATION.md)) |
| `~/omx_ball_catch/omx-github-handoff/omx_read_joint1.py` | OMX를 끈 뒤 모터 오류·전압·토크·위치 읽기 |
| `~/omx_ball_catch/align_camera.py` | 학습 영상과 지금 고정 카메라의 ArUco 위치 비교 |
| `~/omx_ball_catch/plan_ball_throw.py`, `preview_ball_throw.py` | 현재 자세에서 투척 가능성을 계산하는 읽기 전용 도구 |
| `~/omx_ball_catch/prepare_pingpong.py` | 공개된 탁구공 ACT 모델 내려받기 |
| `~/omx_ball_catch/omx_ball_catch/check_recording.py` | 녹화에 필요한 카메라·관절 토픽 수신 확인 |
| `~/omx_ball_catch/log/panel-bringup.log` | 패널에서 띄운 OMX 실행 로그 |

## 문서

- [실행 가이드 PDF](docs/OMX-Run-Guide.pdf) — 실행 명령, 패널 순서, 파일 위치
- [OMX 탁구공 집기·투척 README](omx_ball_catch/README.md) — 패널 순서와 진단
- [실물 탁구공 투척 절차](omx_ball_catch/docs/REAL_THROW.md)
- [ArUco 기반 관절 보정](omx_ball_catch/docs/ARUCO_JOINT_CALIBRATION.md)
- [OMX 제어 UI 실행 가이드 PDF](omx_ball_catch/docs/OMX-Control-UI-Guide.pdf)
- [설치와 패치 적용](omx_ball_catch/omx-github-handoff/README.md)
- [패치 적용 결과 모아보기](patched-files/README.md)

## 컵 옮기기 (ACT)

OMX-L로 시연을 녹화하고 Physical AI Manager에서 ACT를 학습해, OMX-F가 컵을 집어 ArUco 마커 위에 내려놓게 한 작업입니다. 투척 제어 패치 없이 Physical AI Manager의 기본 녹화·학습·추론 화면을 씁니다.

| 항목 | 내용 |
|---|---|
| 작업 기록 | [omx_cup_placement/README.md](omx_cup_placement/README.md) — 작업 구성, 시연 순서, 녹화·학습 설정, 진행하며 확인한 점 |
| 모델 | [omx_cup_placement/model/](omx_cup_placement/model/README.md) — `omx_place_cup_act_v1`, 15,000스텝 |
| 데이터셋 | `byeol/omx_f_place_cup_on_marker2` (30 에피소드, 15 FPS, 저장소에 없음) |
| 리더·팔로워 설정 | [omx-setup/](omx-setup/README.md) |
