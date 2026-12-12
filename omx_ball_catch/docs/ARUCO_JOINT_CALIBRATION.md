# OMX-F ArUco 관절 각도 보정 설계

목표는 ACT 시작 직전의 자세 오차를 계측하고, 반복되는 관절 영점 오차를 추정하는 것이다. 먼저 읽기 전용으로 검증한다.

## 마커와 카메라

- 고정 카메라 `camera1`에서 기존 바닥 마커와 로봇에 추가한 마커를 함께 관측한다. 바닥 마커는 베이스에 대해 움직이지 않도록 부착하고, 베이스 원점 기준 위치와 마커 축 방향을 측정한다.
- 그리퍼 손가락이 아닌 손목의 고정 링크에 별도 ID의 마커를 단단히 붙인다. 해당 링크 기준 마커의 위치와 방향을 기록한다. 기존 감지 도구의 사전은 `DICT_5X5_50`이다. 실제 인쇄본의 사전과 ID를 감지 결과로 확인하고 각 마커 검정 테두리 바깥 모서리 사이의 한 변을 미터로 기록한다.
- 현재 해상도에서 보정한 `/camera1/camera_info`의 내부 파라미터와 왜곡 계수를 사용한다. 캘리브레이션 중 마커가 정면에서만 보이거나 모서리가 가려지면 다른 각도에서 다시 관측한다. 검출 자세가 서로 뒤집히거나 재투영 오차가 큰 프레임은 제외한다.

## 오차 추정

1. 카메라 프레임과 `/joint_states`를 타임스탬프로 짝짓는다. 첫 수집은 멈춘 자세에서 여러 프레임을 저장해 지연과 프레임별 잡음의 영향을 줄인다.
2. 두 마커의 자세로 손목 마커의 베이스 기준 위치와 방향을 계산한다. `T_base_wrist_tag = T_base_reference × inverse(T_camera_reference) × T_camera_wrist_tag`. 고정 기준이 유지되면 카메라를 옮긴 뒤에도 이 변환을 갱신할 수 있다.
3. 여러 자세에서 OMX-F URDF의 순기구학으로 예측한 마커 자세 `FK_base_link(q_raw + offset) × T_link_wrist_tag`와 관측을 비교한다. 위치·회전 잔차를 각각의 측정 불확실성으로 가중해 관절별 상수 오프셋을 추정한다. 각 관절을 안전 범위에서 따로 움직인 자세와 복합 자세를 둘 다 수집한다.
4. 자세 잔차에 대한 관절별 민감도 행렬의 랭크와 특이값을 확인한다. 관절별 오차를 구분할 수 없는 축은 미확정으로 표시하고, 중간 링크에 마커를 추가하거나 자세 범위를 넓혀 다시 수집한다. 손목의 고정 마커로는 그리퍼 개방각을 추정할 수 없다. 그리퍼 각도가 필요하면 움직이는 손가락을 따로 관측하는 계측을 설계한다.
5. 추정에 쓰지 않은 자세에서 보정 전후 위치·회전 잔차를 비교하고, 카메라를 다시 배치한 뒤에도 반복되는지 확인한다. 마커 크기나 부착 위치 오차도 관절 오프셋처럼 보일 수 있으므로, 보정값은 로봇과 마커 장착 상태를 식별할 수 있는 정보와 함께 저장한다.

## ACT 시작과 UI

- UI에 관절별 엔코더 원본, 영점 오프셋, 보정 각도, 학습 시작 각도와의 차이, 측정 유효 여부를 표시한다. 마커가 사라지거나 관절값이 오래되면 최근 보정 결과를 현재 측정으로 표시하지 않는다.
- 학습 시작 자세를 비교할 때는 학습 녹화와 현재 값에 같은 각도 기준을 사용한다. 같은 장비에서 기록한 기존 엔코더 데이터라면 비교 양쪽에 동일한 상수 보정을 적용해도 각도 차이는 그대로다. 기존 녹화는 원본 각도로 자세를 비교하고, ArUco는 물리적인 손목 정렬과 장비 교체 전후 편차를 검증하는 데 사용한다.
- 첫 단계에서는 `/joint_states`, ACT 입력, 제어기 명령과 관절 제한을 그대로 두고, 현재 자세와 학습 시작 자세의 비교 결과만 출력한다. 보정값을 제어에 적용하는 단계는 별도로 검증한다.
- 각도 보정과 ACT 카메라 영상 정렬은 별개다. 카메라 이동으로 생기는 ACT 입력 구도 변화는 학습 당시 구도를 재현하거나, 동일한 영상 정렬을 녹화와 추론 양쪽에 적용해 검증한다.

## 구현된 도구 실행

`calibrate_aruco_joints.py`는 프레임을 구독해 정지 자세를 수집하고, 바닥 마커로 얻은 카메라 변환과 URDF에서 예측한 손목 마커의 모서리를 비교한다. 결과 JSON에 J1~J5 오프셋, 검증 자세 원본·보정 각도, 검증 재투영 오차(px)를 저장한다.

1. 예제 설정을 복사하고 실제 마커의 ID와 크기, 위치 `[x,y,z]`, 회전 `[roll,pitch,yaw]`를 입력한다. 바닥 마커 변환은 URDF의 `link0` 기준이며, 손목 쪽 마커 변환은 `end_effector_link` 기준이다. 마커 좌표 원점은 검정 테두리 가운데, +X는 마커 정방향의 오른쪽, +Y는 위쪽, +Z는 인쇄면 바깥 방향이다. 길이는 미터, 각도는 rad를 사용한다. 예제 ID는 인쇄물과 일치하는지 확인한다.
2. 카메라를 고정하고 실제 해상도로 보정한 `/camera1/camera_info`를 발행한다. 두 마커가 모두 보이도록 한 뒤, 팔을 각 자세에서 완전히 멈추고 `capture`를 반복한다. 피팅용 8개 이상과 서로 다른 검증용 3개 이상을 수집한다.
3. `fit`을 실행한다. 검증 자세에서 오차가 줄었는지와 `validation_angles`를 확인한다. 수치가 개선돼도 장착 상태가 바뀌면 다시 측정한다.

```bash
cd ~/omx_ball_catch
source ~/open_manipulator/install/setup.bash
cp -n config/aruco_joint_calibration.example.json aruco_joint_calibration.json
# aruco_joint_calibration.json에 실측값 입력 후 실행
/usr/bin/python3 calibrate_aruco_joints.py capture --config aruco_joint_calibration.json --samples aruco_samples.jsonl
/usr/bin/python3 calibrate_aruco_joints.py capture --config aruco_joint_calibration.json --samples aruco_samples.jsonl --validation
/usr/bin/python3 calibrate_aruco_joints.py fit --config aruco_joint_calibration.json --samples aruco_samples.jsonl --output aruco_offsets.json
```
