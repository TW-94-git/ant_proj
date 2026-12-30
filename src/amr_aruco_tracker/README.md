# `amr_aruco_tracker`

로봇이 작업자 앞 `1.0 m`에서 정지한 뒤 `band_detector`가 촬영·Crop해 보내는 **`5장 × 각반 ROI(JPEG q95)`** 묶음을 받아, **ArUco 마커 ID를 판독하고 1회 응답**하는 ROS 2 Jazzy 노드입니다.

---

## 1. 역할 · 인터페이스 요약

| 방향 | 토픽명 | 메시지 타입 | QoS | 비고 |
| :--- | :--- | :--- | :--- | :--- |
| **IN** | `/robot{4,5}/aruco/shots` | `ant_interfaces/msg/ArucoShotArray` | `RELIABLE · KEEP_LAST(1)` | 정지 후 1회 (재촬영 시 `shot_set=2`) |
| **OUT** | `/robot{4,5}/aruco/result` | `ant_interfaces/msg/ArucoResult` | `RELIABLE · KEEP_LAST(1)` | `mission_id` · `shot_set` 에코, 1회 응답 |

- **판정 우선순위:**
  1. `TARGET_FOUND = 1`: `is_target_person` 무관, 목표 ID 1번 이상 검출 시 즉시 중단(Early Exit), `matched_count=1`
  2. `OTHER_ID = 2`: 추종 대상(`is_target_person=true`) ROI에서 타/탈락 ID 검출 (`matched_count=0`)
  3. `NOT_FOUND = 3`: 미검출, 빈 배열(`shots=[]`/`rois=[]`), 옆 사람 ROI 타 ID만 검출 (`matched_count=0`)
- **DB 기록:** `mission` 표는 충돌 방지를 위해 임무 노드(`follow_and_verify`)에서 단일 처리 (본 노드는 직접 쓰지 않음)
- **마커 규격:** `DICT_4X4_50` · 검정 본체 `80×80 mm` (흰 여백 `12.5 mm` → 판 `105×105 mm`) · `min_marker_px = 20.0`

---

## 2. 빌드 및 실행

```bash
# 빌드 (워크스페이스 루트)
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install --packages-select ant_interfaces amr_aruco_tracker
source install/setup.bash

# 4번 로봇 실행 (기본값)
ros2 launch amr_aruco_tracker aruco_tracker.launch.py robot_ns:=robot4

# 5번 로봇 실행
ros2 launch amr_aruco_tracker aruco_tracker.launch.py robot_ns:=robot5
```

---

## 3. 테스트 방법

### ① 단위 테스트 (`pytest`, 로봇 없이 실행)
```bash
pytest src/amr_aruco_tracker/test/test_aruco_evaluator.py -v
```
- Early Exit, `OTHER_ID`, 탈락 ID, 옆 사람 무시, 우선순위, 빈 배열/깨진 JPEG, 중복 제거·상태 초기화, `min_marker_px(20px)` 필터 총 **8개 케이스**

### ② ROS 2 토픽 통합 테스트 (가짜 요청 발행)
```bash
# 터미널 1: 노드 실행
ros2 launch amr_aruco_tracker aruco_tracker.launch.py robot_ns:=robot4

# 터미널 2: 가짜 aruco/shots 발행 (3개 시나리오 자동 검증)
python3 src/amr_aruco_tracker/test/mock_shots_publisher.py
```

### ③ 로봇 카메라 실물 ArUco 확인 (단독 테스트)
```bash
python3 src/amr_aruco_tracker/test/live_oakd_aruco_check.py --ros-args -r __ns:=/robot4
```
- 조작 키: `s`(수동 저장) / `r`(통계 리셋) / `q`(요약 저장 후 종료)

---

## 4. 관련 문서
- 설계도: [`docs/aruco/ArUco_플로우차트_v2.drawio`](../../docs/aruco/ArUco_플로우차트_v2.drawio) · [미리보기 PNG](../../docs/aruco/ArUco_플로우차트_v2.png)
- 인쇄용 마커: [`docs/aruco/ArUco_인쇄용_ID1-5_80mm_A4.pdf`](../../docs/aruco/ArUco_인쇄용_ID1-5_80mm_A4.pdf)
- 실물 360° 테스트 결과 보고서: [`docs/aruco/aruco_test_result/ArUco_실물테스트_결과보고서.md`](../../docs/aruco/aruco_test_result/ArUco_실물테스트_결과보고서.md)

---

## 5. 변경 메모
- `2026-12-30`: `ant_interfaces`(`mission_id: string`, `RELIABLE · KEEP_LAST(1)`), `amr_aruco_tracker_node` + `launch`, 단위 테스트 `8/8`, 토픽 통합 테스트 `3/3` (`2.6~7.2 ms`), `min_marker_px=20.0` 노이즈 필터 반영
