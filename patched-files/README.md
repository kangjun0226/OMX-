# 패치 적용 결과 모아보기

OMX 투척 제어 코드의 대부분은 ROBOTIS 원본 저장소 2개(`open_manipulator`, `physical_ai_tools`)에 패치로 들어갑니다. 패치 파일만 봐서는 코드를 읽기 어려워서, 패치를 적용한 결과 파일을 PC와 같은 경로로 여기에 모았습니다.

**읽기 전용입니다.** 실제로 실행되는 것은 PC의 `~/open_manipulator`, `~/physical_ai_tools`이고, 설치 기준은 [`omx_ball_catch/omx-github-handoff/`](../omx_ball_catch/omx-github-handoff/)의 패치입니다. 여기 파일을 고쳐도 로봇에는 반영되지 않습니다.

## 들어 있는 파일

새 파일은 이 프로젝트에서 만든 것이고, 수정은 원본 파일에 변경을 더한 것입니다.

### `physical_ai_tools/` → PC의 `~/physical_ai_tools/`

| 파일 | 구분 | 하는 일 |
|---|---|---|
| `docker/start_omx_manager.sh` | 새 파일 | 투척 제어를 시작하는 명령. 컨테이너를 올리고 패널을 엽니다 |
| `docker/compose.throw.yml` | 새 파일 | `--with-throw`일 때 더하는 설정. 패널 마운트와 투척용 서버 이미지 |
| `docker/throw-runtime/Dockerfile` | 새 파일 | 투척용 서버 이미지 (`control_msgs` 추가) |
| `docker/docker-compose.yml` | 수정 | Fast DDS, ROS 도메인 3, 실물·릴리스 환경 변수 전달 |
| `docker/container.sh` | 수정 | 이미지 받기에 실패하면 멈추도록 수정 |
| `physical_ai_manager/nginx.conf` | 수정 | 패널, rosbridge, 카메라 영상, 모드 전환 경로. localhost만 허용 |
| `physical_ai_manager/omx-throw/index.html` | 새 파일 | 투척 제어 패널 화면 |
| `physical_ai_manager/omx-throw/panel.js` | 새 파일 | 패널 동작. 상태 조회, 버튼 활성화 조건, ROS 서비스 호출 |
| `physical_ai_manager/omx-throw/swing-preview.js` | 새 파일 | 스윙·릴리스 시뮬레이션 그림 |
| `physical_ai_manager/omx-throw/encoder-graph.js` | 새 파일 | 관절 엔코더 값 그래프 |
| `physical_ai_manager/omx-throw/panel.css` | 새 파일 | 패널 스타일 |
| `physical_ai_server/physical_ai_server/throw_controller.py` | 새 파일 | **투척 제어의 핵심.** 제어권, 궤적 계획·검사, 자동 투척, 재집기, `/omx_throw/*` 서비스 |
| `physical_ai_server/physical_ai_server/grasp_detection.py` | 새 파일 | 그리퍼 카메라 기준 영상(빈 상태 1장, 파지 사진 최대 8장)으로 파지 판정 |
| `physical_ai_server/physical_ai_server/inference/omx_waypoint_trajectory.py` | 새 파일 | ACT 출력을 속도·가속 제한이 있는 짧은 궤적으로 연결 |
| `physical_ai_server/physical_ai_server/physical_ai_server.py` | 수정 | 서버에 투척 컨트롤러 연결, ACT 시작·정지·재시작, 리더 모드 |
| `physical_ai_server/physical_ai_server/inference/act_joint_filters.py` | 새 파일 | ACT 출력 6개(J1~J5, 그리퍼)에 관절별로 따로 거는 명령 필터 |
| `physical_ai_server/physical_ai_server/communication/communicator.py` | 수정 | 설정한 카메라와 함께 실제로 발행 중인 미리보기 카메라도 영상 목록에 넣음 |
| `physical_ai_server/launch/physical_ai_server.launch.py` | 수정 | 설정 폴더를 설치 경로 대신 소스 옆에서 찾도록 수정 (마운트한 소스를 바로 실행) |
| `physical_ai_server/launch/physical_ai_server_bringup.launch.py` | 수정 | 서버 Launch를 소스 옆에서 찾도록 수정 |
| `physical_ai_server/config/omx_f_config.yaml` | 수정 | 그리퍼 카메라 camera2를 ACT 입력에 추가 |
| `physical_ai_server/package.xml` | 수정 | 투척 컨트롤러가 쓰는 메시지 패키지 의존성 추가 |
| `physical_ai_server/test/test_ball_confirmation.py` | 새 파일 | 생성한 카메라 영상으로 파지 확인·자동 투척 흐름을 검사하는 오프라인 테스트 (ROS·로봇 없음) |

### `open_manipulator/` → PC의 `~/open_manipulator/`

| 파일 | 구분 | 하는 일 |
|---|---|---|
| `open_manipulator_bringup/launch/omx_ai.launch.py` | 수정 | OMX-F·OMX-L·카메라를 한 번에 띄우는 통합 Launch. 높은 시작 자세 옵션 |
| `open_manipulator_bringup/launch/omx_f_follower_ai.launch.py` | 수정 | 팔로워 기본 포트를 이 장비의 USB 시리얼 경로로 지정 |
| `open_manipulator_bringup/launch/omx_l_leader_ai.launch.py` | 수정 | 리더 기본 포트를 이 장비의 USB 시리얼 경로로 지정 |
| `open_manipulator_bringup/launch/camera_usb_cam.launch.py` | 수정 | 해상도·픽셀 형식·FPS를 인자로 받음. camera3은 320×240 미리보기 기본값 |
| `open_manipulator_bringup/open_manipulator_bringup/camera_reconnect.py` | 새 파일 | 카메라가 빠지거나 프레임이 6초 끊기면 다시 띄움 |
| `open_manipulator_bringup/open_manipulator_bringup/joint_trajectory_executor.py` | 수정 | 관절 궤적 실행기 |
| `open_manipulator_bringup/config/omx_f_follower_ai/*_initial_positions.yaml` | 새 파일 | 높은 시작 자세, pingpong ACT 시작 자세 |
| `open_manipulator_bringup/setup.py`, `package.xml` | 수정 | `camera_reconnect` 등록 |

## 패치를 바꾼 뒤 다시 만들기

패치를 고쳤으면 이 폴더도 다시 만들어 주세요. 원본 저장소를 기준 커밋으로 받아 패치를 적용한 뒤, 바뀐 파일만 복사합니다.

```bash
./patched-files/update.sh
```
