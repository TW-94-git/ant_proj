# `amr_aruco_tracker`

로봇이 작업자 앞 `1.0 m`에서 정지한 뒤 `band_detector`가 촬영·Crop해 보내는 **`5장 × 각반 ROI(JPEG q95)`** 묶음을 받아, **ArUco 마커 ID를 판독하고 1회 응답**하는 ROS 2 Jazzy 패키지입니다.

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
- **`read_ids[]` 규칙:** 추종 대상(`is_target_person=true`) ROI의 유효 ID만 포함 (`TARGET_FOUND` Early Exit 시 `target_marker_id` 포함). 옆 사람(`is_target_person=false`) ROI의 타 ID는 `read_ids[]`에서 제외하고 노드 로그(`bystander_ids`)에만 기록
- **DB 기록:** `mission` 표는 충돌 방지를 위해 임무 노드(`follow_and_verify`)에서 단일 처리 (본 노드는 직접 쓰지 않음)
- **마커 규격:** `DICT_4X4_50` · 검정 본체 `80×80 mm` (흰 여백 `12.5 mm` → 판 `105×105 mm`) · `min_marker_px = 20.0`

---

## 2. 패키지 디렉토리 구조 · 설계도 매칭

```text
amr_aruco_tracker/
├── README.md                            # 본 패키지 안내 문서
├── package.xml                          # 의존성(rclpy, ant_interfaces, python3-opencv 등)
├── setup.py / setup.cfg                 # 빌드 및 console_scripts 등록
├── resource/amr_aruco_tracker           # ament 인덱스 마커 파일
├── launch/
│   └── aruco_tracker.launch.py          # robot_ns:=robot4|robot5 실행 런치
├── amr_aruco_tracker/                   # [실제 솔루션 코드 전용]
│   ├── __init__.py
│   ├── aruco_evaluator.py               # 순수 ArUco 판독·필터·우선순위 로직 (ROS 비의존)
│   └── amr_aruco_tracker_node.py        # ROS 2 토픽 입출력 래퍼 노드 (1개)
└── test/                                # [테스트 전용 코드 — 프로덕션 미포함]
    ├── test_helpers.py                  # 합성 ArUco JPEG 생성 공용 도우미
    ├── test_aruco_evaluator.py          # 단위 테스트 (pytest 8개)
    ├── mock_shots_publisher.py          # 가짜 shots 발행 통합 테스트 (3개)
    └── live_oakd_aruco_check.py         # OAK-D 카메라 실물 확인·로그 저장
```

| 설계도 구역 / 블록 (`ArUco_플로우차트_v2.png`) | 파일 | 클래스 / 메서드 |
| :--- | :--- | :--- |
| 시작 (노드 기동 · 사전 초기화) | `amr_aruco_tracker_node.py`<br>`aruco_evaluator.py` | `AmrArucoTrackerNode.__init__()`<br>`ArucoRoiEvaluator.__init__()` |
| `[이벤트 트리거]` · 결과 발행 | `amr_aruco_tracker_node.py` | `AmrArucoTrackerNode.on_shots_received()` |
| `C3-1` 상태 초기화 · 이중 루프 · Early Exit | `aruco_evaluator.py` | `ArucoRoiEvaluator.evaluate_shots()` |
| `C3-1` JPEG → 흑백 디코딩 | `aruco_evaluator.py` | `ArucoRoiEvaluator.decode_to_gray()` |
| `C3-1` ArUco 검출 + `min_marker_px` 필터 | `aruco_evaluator.py` | `ArucoRoiEvaluator.detect_ids()` |
| `C3-2` 타/탈락 ID 기록 · 최종 판정 반환 | `aruco_evaluator.py` | `ArucoRoiEvaluator.evaluate_shots()` → `EvaluationResult` |

---

## 3. 빌드 및 실행

```bash
# 빌드 (워크스페이스 루트 ~/ant_proj)
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install --packages-select ant_interfaces amr_aruco_tracker
source install/setup.bash

# 4번 로봇 실행 (기본값)
ros2 launch amr_aruco_tracker aruco_tracker.launch.py robot_ns:=robot4

# 5번 로봇 실행
ros2 launch amr_aruco_tracker aruco_tracker.launch.py robot_ns:=robot5
```

---

## 4. 테스트 방법 및 검증 결과

### ① 단위 테스트 (`pytest`, 로봇 없이 실행) — `8/8 PASSED`
```bash
pytest src/amr_aruco_tracker/test/test_aruco_evaluator.py -v
```
- Early Exit, `OTHER_ID`, 탈락 ID, 옆 사람 무시, 우선순위, 빈 배열/깨진 JPEG, 중복 제거·상태 초기화, `min_marker_px(20.0 px)` 필터 총 **8개 케이스**

### ② ROS 2 토픽 통합 테스트 (가짜 요청 발행) — `3/3 PASS`
```bash
# 터미널 1: 노드 실행
ros2 launch amr_aruco_tracker aruco_tracker.launch.py robot_ns:=robot4

# 터미널 2: 가짜 aruco/shots 발행 (3개 시나리오 자동 검증)
python3 src/amr_aruco_tracker/test/mock_shots_publisher.py --ros-args -r __ns:=/robot4
```

### ③ 로봇 카메라 실물 ArUco 확인 (단독 테스트)
```bash
python3 src/amr_aruco_tracker/test/live_oakd_aruco_check.py --ros-args -r __ns:=/robot4
```
- 조작 키: `s`(수동 저장) / `r`(통계 리셋) / `q`(요약 저장 후 종료)

### ④ `rosbag` 단독 재생 검증 (`mock` 퍼블리셔 없이 노드 구동) — `3/3 PASS`
```bash
# 터미널 1: 노드 실행
ros2 launch amr_aruco_tracker aruco_tracker.launch.py robot_ns:=robot4

# 터미널 2: 응답 토픽 확인
ros2 topic echo /robot4/aruco/result --qos-reliability reliable --qos-durability volatile

# 터미널 3: 저장된 bag 단독 재생 (로컬 bags/는 .gitignore 제외)
ros2 bag play bags/aruco_shots_demo --disable-keyboard-controls --delay 1.5 --rate 0.05 --wait-for-all-acked 2000
```

---

## 5. 관련 문서
- 설계도: [`docs/aruco/ArUco_플로우차트_v2.drawio`](../../docs/aruco/ArUco_플로우차트_v2.drawio) · [미리보기 PNG](../../docs/aruco/ArUco_플로우차트_v2.png)
- 코드리뷰 발표 가이드: [`docs/aruco/CODE_REVIEW_GUIDE.md`](../../docs/aruco/CODE_REVIEW_GUIDE.md)
- 코드리뷰 정적 검증 자료: [`docs/aruco/code_review_evidence/`](../../docs/aruco/code_review_evidence/)
- 인쇄용 마커: [`docs/aruco/ArUco_인쇄용_ID1-5_80mm_A4.pdf`](../../docs/aruco/ArUco_인쇄용_ID1-5_80mm_A4.pdf)
- 실물 360° 테스트 결과 보고서: [`docs/aruco/aruco_test_result/ArUco_실물테스트_결과보고서.md`](../../docs/aruco/aruco_test_result/ArUco_실물테스트_결과보고서.md)

---

## 6. 변경 메모
- `2026-12-31`: 테스트 헬퍼(`make_synthetic_marker_jpeg`)를 `test/test_helpers.py`로 분리, 주석 용어를 `C3-1/C3-2`로 통일, `setup.py` `extras_require` 적용(`colcon` 경고 제거), `read_ids[]`에서 옆 사람 타 ID 제외(`bystander_ids` 로그 분리), `rosbag` 단독 재생 검증(`3/3 PASS`) 및 코드리뷰 문서·정적 증거 정리
- `2026-12-30`: `ant_interfaces`(`mission_id: string`, `RELIABLE · KEEP_LAST(1)`), `amr_aruco_tracker_node` + `launch`, 단위 테스트 `8/8`, 토픽 통합 테스트 `3/3`, `min_marker_px=20.0` 노이즈 필터 반영
