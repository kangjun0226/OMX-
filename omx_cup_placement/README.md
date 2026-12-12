# OMX 컵 옮기기 (ACT)

OMX-F가 작업대 위의 컵을 집어 아루코 마커 위에 내려놓는다. OMX-L로 시연을 녹화하고, Physical AI Tools 웹 UI(Physical AI Manager)에서 ACT 정책을 학습했다.

리더·팔로워 설정과 실행 환경은 팀 저장소의 [omx-setup](../omx-setup/README.md)을 따른다.

## 작업 구성

- 로봇: OMX-L(리더), OMX-F(팔로워), Robot Type `omx_f`
- 카메라: camera1 고정 상단 카메라(`/camera1/image_raw`), camera2 그리퍼 카메라(`/camera2/image_raw`)
- 목표 위치: 팔로워에 가까운 아루코 마커. 투명 컵이라 놓은 뒤에도 컵 안으로 마커가 보이며, 컵 중심과 마커 중심이 맞으면 성공으로 본다.
- 컵 시작 위치: camera1 화면 안, 팔이 닿는 범위에서 5곳 안팎을 정해 그 주변에 골고루 배치했다.

## 시연 동작 순서

1. 홈 자세에서 대기
2. 그리퍼를 연 채로 컵 위로 이동
3. 내려가서 컵을 잡음
4. 컵을 들어 마커 위로 이동
5. 컵 중심을 마커 중심에 맞춰 내려놓고 그리퍼를 엶
6. 팔을 위로 빼서 홈 자세로 복귀

리셋 시간에 사람이 컵을 새 시작 위치로 옮기고 리더를 홈 자세로 되돌린다. 리셋 구간은 저장되지 않는다.

## 데이터 수집 (Record)

| 항목 | 값 |
|---|---|
| 데이터셋 | `byeol/omx_f_place_cup_on_marker2` |
| 에피소드 수 | 30 |
| FPS | 15 |
| Warmup / Episode / Reset Time | 5초 / 20초 / 10초 |
| Optimized Save | 사용 |
| Push to Hub | 사용 안 함 (로컬 저장) |

- 로컬 경로(컨테이너 내부): `/root/.cache/huggingface/lerobot/byeol/omx_f_place_cup_on_marker2`
- 30개 중 약 6개는 집기에 한 번 실패한 뒤 다시 잡아 성공한 회복 시연이다.

## 학습 (Training)

| 항목 | 값 |
|---|---|
| 정책 | ACT |
| 장치 | cuda |
| 출력 폴더 | `omx_place_cup_act_v1` |
| Steps | 15000 |
| Batch Size | 8 |
| Num Workers | 4 |
| Seed | 1000 |
| Save / Eval Frequency | 5000 |
| Log Frequency | 200 |

- 노트북 GPU 기준 학습 시간은 약 1시간 10분이었다.
- 12,561스텝에서 Training Loss는 0.1292였다.
- 5000, 10000, 15000스텝 체크포인트가 저장된다.

## 추론 (Inference)

- 학습이 끝난 뒤 15000스텝 체크포인트로 실행한다.
- 추론 FPS는 녹화와 같은 15로 맞춘다.
- 컵은 녹화 때 배치했던 범위 안에 둔다.

### 결과

| 체크포인트 | 시도 | 성공 | 비고 |
|---|---|---|---|
| 15000 | - | - | |

<!-- 시연 영상을 media/demo.gif로 올린 뒤 아래 줄의 주석을 푼다. -->
<!-- ![컵 옮기기 시연](media/demo.gif) -->

## 진행하며 확인한 점

- 학습 도중 10000스텝 체크포인트로 추론을 돌리자 팔로워가 심하게 떨렸다. 학습과 추론이 GPU를 함께 쓰면서 동작 계산이 늦어진 것이 원인으로 보인다. 학습을 마친 뒤 추론해야 한다.
- 녹화를 마치면 자동으로 저장되므로, 이후 Finish를 누르면 `Not currently recording` 메시지가 뜬다. 데이터에는 영향이 없다.
- Hugging Face 토큰이 없으면 User ID를 불러올 수 없다. 업로드하지 않을 때는 Push to Hub를 끄고 User ID를 직접 입력한다.

## 모델·데이터셋

- 모델: [model](model/) 폴더 (`omx_place_cup_act_v1`, 15000스텝, Git LFS)
- 데이터셋: 용량 때문에 저장소에 넣지 않는다. Hugging Face 업로드 후 링크를 추가한다.
