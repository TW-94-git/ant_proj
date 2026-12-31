# Detection 파트 코드리뷰 발표 가이드 — ArUco 마커 판독 (장태원)

> 노션 **Code Review 안내** 기준 준수: **PPT 작성 금지**, **리뷰 중 코드 실행 금지**, **설계도 → 코드 → 테스트 결과 → Q&A** 순서 진행.  
> 모든 테스트·수치 자료는 사전 저장된 정적 증거([code_review_evidence/](./code_review_evidence/), [aruco_test_result/](./aruco_test_result/))로만 제시합니다.

---

## 0. 사전 세팅 체크리스트 (발표 전 완료)

- [ ] 발표용 PC **1대**에 HDMI 연결 사전 확인 (발표 중 PC 교체 금지)
- [ ] 노트북 로그인 시 톱니바퀴 → **Ubuntu on Xorg** 선택 (또는 Wayland 호환 확인)
- [ ] 발표 PC에서 최신 코드 동기화: `git pull origin feat/aruco-tracker` (발표 중 **코드 실행 금지**)
- [ ] 열려 있어야 할 창/탭 (브라우저 또는 로컬 뷰어)
  1. [ArUco_플로우차트_v2.png](./ArUco_플로우차트_v2.png) (설계도)
  2. VS Code — `src/ant_interfaces/`, `src/amr_aruco_tracker/` 디렉토리 트리 및 핵심 파일
  3. [code_review_evidence/03_before_after_comparison.png](./code_review_evidence/03_before_after_comparison.png) (개선 전/후)
  4. [code_review_evidence/01_unit_test_pytest.txt](./code_review_evidence/01_unit_test_pytest.txt), [code_review_evidence/02_ros2_topic_integration_test.txt](./code_review_evidence/02_ros2_topic_integration_test.txt), [code_review_evidence/04_rosbag_record_and_play_test.txt](./code_review_evidence/04_rosbag_record_and_play_test.txt)
  5. [aruco_test_result/ArUco_실물테스트_결과보고서.md](./aruco_test_result/ArUco_실물테스트_결과보고서.md)
- [ ] **팀 Detection 파트 30분 시간 배분 (예시)**
  - 김용수 (메인, 각반 검출·추종·정지·촬영): 약 **12분**
  - 장태원 (서포터/발표, ArUco 판독): 약 **6~8분**
  - Q&A: 약 **10분**

---

## 1. 설계 설명 (약 2분)

띄울 자료: [ArUco_플로우차트_v2.png](./ArUco_플로우차트_v2.png)

- **담당 범위 (`C3-3. 인식 — ArUco 판독`):** `marker_node(구 band_detector)`(김용수) → **`amr_aruco_tracker_node`(장태원)** → `marker_node` → `follow_and_verify`(김태호, DB `aruco_log` 표 단일 기록)
- **입출력 계약 (PC 내부 전용, `RELIABLE · KEEP_LAST(1)`):**
  - **IN:** `/robot{4,5}/aruco/shots` (`ArucoShotArray` — 정지 후 `0.2 s` 간격 `5장 × 모든 각반 ROI`)
  - **OUT:** `/robot{4,5}/aruco/result` (`ArucoResult` — 요청당 `1회` 응답, `mission_id`·`shot_set` 에코)
  - **타임아웃:** 김용수님 노드에서 `2.0 s`(`result_wait_s`, 구 `result_timeout`) 초과 시 `NOT_FOUND(3)` 처리
- **판정 우선순위:**
  1. **`TARGET_FOUND (1)`**: `is_target_person` 무관, 목표 ID가 어느 사진·ROI에서든 `1번`이라도 검출되면 **즉시 중단(Early Exit)**
  2. **`OTHER_ID (2)`**: 전체를 다 검사했는데 목표 ID는 없고, **추종 대상(`is_target_person=True`)**에서 타/탈락 ID가 읽힌 경우
  3. **`NOT_FOUND (3)`**: 미검출, 빈 배열(`shots=[]`/`rois=[]`), 옆 사람 타 ID만 보인 경우
- **최근 설계 반영 사항:**
  - `min_marker_px = 20.0` 필터로 초소형 노이즈 오인식 제외
  - 옆 사람(`is_target_person=False`) 타 ID는 **`read_ids`에서 제외**하고 **`bystander_ids` 로그**로만 분리 (김용수님 노드 오탈락 방지)

---

## 2. 코드 구조 및 설계도 매칭 (약 2~3분, line-by-line X)

**사용 노드:** **`1개`** (`amr_aruco_tracker_node`, `/robot4`·`/robot5` 네임스페이스별로 각각 실행)

### 2-1. 패키지 디렉토리 구성

```text
src/
├── ant_interfaces/msg/
│   ├── ArucoRoi.msg               # 개별 ROI (JPEG q95, roi[4], is_target_person)
│   ├── ArucoShot.msg              # 1프레임 내 각반 ROI 목록
│   ├── ArucoShotArray.msg         # IN:  /robot{4,5}/aruco/shots
│   └── ArucoResult.msg            # OUT: /robot{4,5}/aruco/result
└── amr_aruco_tracker/
    ├── README.md
    ├── amr_aruco_tracker/
    │   ├── aruco_evaluator.py     # 순수 판독·필터·우선순위 로직 (ROS 비의존)
    │   └── amr_aruco_tracker_node.py  # ROS 2 토픽 입출력 래퍼 노드
    ├── launch/
    │   └── aruco_tracker.launch.py    # robot_ns:=robot4|robot5 런치
    └── test/
        ├── test_helpers.py            # 합성 ArUco JPEG 생성 공용 도우미 (테스트 전용)
        ├── test_aruco_evaluator.py    # 단위 테스트 (pytest 8개)
        ├── mock_shots_publisher.py    # 가짜 shots 발행 통합 테스트 (3개)
        └── live_oakd_aruco_check.py   # 실물 OAK-D 측정·로그 저장 스크립트
```

### 2-2. 설계도 블록 ↔ 코드 매칭표

| 설계도 블록 (`C3`) | 파일 | 클래스 / 메서드 |
| :--- | :--- | :--- |
| 시작 (노드 기동 · 사전 초기화) | `amr_aruco_tracker_node.py`<br>`aruco_evaluator.py` | `AmrArucoTrackerNode.__init__()`<br>`ArucoRoiEvaluator.__init__()` |
| `[이벤트 트리거]` · 결과 발행 | `amr_aruco_tracker_node.py` | `AmrArucoTrackerNode.on_shots_received()` |
| 내부 상태 초기화 · 이중 루프 · 우선순위 · Early Exit | `aruco_evaluator.py` | `ArucoRoiEvaluator.evaluate_shots()` |
| JPEG → 흑백 디코딩 | `aruco_evaluator.py` | `ArucoRoiEvaluator.decode_to_gray()` |
| ArUco 검출 + `min_marker_px` 필터 | `aruco_evaluator.py` | `ArucoRoiEvaluator.detect_ids()` |
| 판정 결과 반환 컨테이너 | `aruco_evaluator.py` | `EvaluationResult` (`read_ids`, `bystander_ids`) |

### 2-3. 핵심 구현 포인트 4가지 (코드 화면에서 짚을 부분)

1. **요청 단위 상태 초기화:** `evaluate_shots()` 진입 시마다 `read_ids`, `bystander_ids`, `other_id_found`를 지역 변수로 새로 생성해 이전 임무(`M-101`) 상태가 다음 요청(`M-102`)에 절대 섞이지 않음
2. **흑백 직접 디코딩 & 예외 방어:** `cv2.imdecode(..., cv2.IMREAD_GRAYSCALE)`로 컬러 변환을 생략하고, 손상 이미지(`None`)가 들어와도 노드 중단 없이 경고 로그 후 다음 ROI로 진행
3. **`min_marker_px = 20.0` 필터:** 4개 변 평균 길이가 `20.0 px` 미만인 초소형 오인식(1차 실측 `6.7~14.7 px`)을 제거
4. **`bystander_ids` 분리 + Early Exit + 에코:** 목표 ID 검출 시 즉시 종료(`matched_count=1`), 옆 사람 타 ID는 `read_ids`에서 제외하고 노드 로그로만 기록, `mission_id`·`shot_set`은 요청 값 그대로 에코 (DB `aruco_log` 표 직접 쓰기 없음)

> **로직 분리 이유:** ROS 통신(`amr_aruco_tracker_node.py`)과 판독 로직(`aruco_evaluator.py`)을 분리해, 로봇 없이도 `pytest`로 8개 엣지 케이스를 `0.16 s` 안에 검증 가능.

---

## 3. Detection 수치 비교·분석 및 검증 결과 (약 2~3분, 정적 자료만 제시)

### 3-1. 비교표 1 — ArUco 사전 선택 (`DICT_4X4_50` vs `5X5_50` vs `6X6_50`)

OpenCV 4.9 `cv2.aruco.getPredefinedDictionary` 기준 실측 속성:

| 사전 | 내부 비트 | 전체 격자 (테두리 포함) | `maxCorrectionBits` | `640×640` `1.0 m` 셀 크기 (`~37 px`) | `704×704` `1.0 m` 셀 크기 (`64.2 px`) | `704×704` `2.0 m` 셀 크기 (`30.6 px`) | 비고 |
| :--- | :---: | :---: | :---: | :---: | :---: | :---: | :--- |
| **`DICT_4X4_50` (채택)** | `4×4` | **`6×6`** | `1` | **`6.2 px/cell`** | **`10.7 px/cell`** | **`5.1 px/cell`** | **셀당 픽셀 최대 → `1~2 m` 검출 유리** |
| `DICT_5X5_50` | `5×5` | `7×7` | `3` | `5.3 px/cell` | `9.2 px/cell` | `4.4 px/cell` | 셀 크기 축소 |
| `DICT_6X6_50` | `6×6` | `8×8` | `6` | `4.6 px/cell` | `8.0 px/cell` | `3.8 px/cell` | 오류 정정은 강하나 원거리 불리 |

- **선택 근거:** 현장 작업자 구분은 `50`개 ID면 충분하고, 저해상도 ROI(`640×640` / `704×704`)에서 `1.0~2.0 m` 판독 안정성을 높이려면 **셀당 픽셀 수가 가장 큰 `DICT_4X4_50`**이 유리함.
- **트레이드오프 보완:** `maxCorrectionBits=1` 특성상 작은 패턴을 오인식할 수 있는 약점은 **`min_marker_px=20.0` 필터 + 평면 보드롱 부착 + 5장 묶음 Early Exit**로 해소함.

### 3-2. 비교표 2 — 실물 개선 전 vs 개선 후 (`robot4` · OAK-D Pro `704×704` · `10.0 FPS`)

시각 자료: [code_review_evidence/03_before_after_comparison.png](./code_review_evidence/03_before_after_comparison.png)

| 구분 | 마커 부착 · 필터 | 거리 | 검출 / 전체 프레임 | 검출률 | 평균 크기 (범위) | 오인식 |
| :--- | :--- | :---: | :---: | :---: | :---: | :---: |
| **개선 전 (1차)** | 곡면 종이 · 필터 없음 | 근~중거리 혼합 | `1,984 / 5,784` | `34.3%` | `41.3 px` (오인식 `6.7 px` ID 24 등) | **`7종` 발생** (`10, 17, 24, 34, 37, 42, 49`) |
| **개선 후 (2차)** | **평면 보드롱(`105×105 mm`) + `min_marker_px=20.0`** | **`1.0 m`** | `165 / 166` | **`99.4%`** | **`64.2 px`** (`34.8~134.6`) | **`0건`** |
| **개선 후 (2차)** | **평면 보드롱 + `min_marker_px=20.0`** | **`2.0 m`** | `160 / 160` | **`100.0%`** | **`30.6 px`** (`20.1~36.4`) | **`0건`** |
| **개선 후 (2차)** | 평면 보드롱 + `min_marker_px=20.0` | `3.0 m` | `123 / 196` | `62.8%` | `22.0 px` (`20.0~24.3`) | **`0건`** |

- **상세 보고서 및 매칭 로그(94행):** [aruco_test_result/ArUco_실물테스트_결과보고서.md](./aruco_test_result/ArUco_실물테스트_결과보고서.md)
- **팀 연동 결론:** `3.0 m`부터는 `20~24 px` 경계에 가까워 검출률이 `62.8%`로 하락 → `marker_node(구 band_detector)` 정지·촬영 거리는 **`1.0 ~ 2.0 m` 이내(권장 `1.0 ~ 1.5 m`)**로 제안.

### 3-3. 비교표 3 — 기능 테스트 및 응답 시간 검증 (정적 로그)

| 테스트 종류 | 검증 내용 | 결과 | 처리/왕복 시간 | 타임아웃 대비 | 증거 파일 |
| :--- | :--- | :---: | :---: | :---: | :--- |
| **단위 테스트 (`pytest`)** | Early Exit, 타/탈락 ID, 옆 사람 무시, 목표 우선, 빈/손상 입력, 중복 제거·상태 초기화, `20 px` 필터 | **`8 / 8 PASSED`** | `0.16 s` (전체) | - | [01_unit_test_pytest.txt](./code_review_evidence/01_unit_test_pytest.txt) |
| **ROS 2 토픽 통합 테스트** (`M-101`, `shot_set=1`) | `TARGET_FOUND(1)`, `read_ids=[3]`, `bystander_ids=[7]`, `검사ROI=4/6` (Early Exit) | **`PASS`** | 처리 **`7.3 ms`** / 왕복 **`10.0 ms`** | `2,000 ms` 대비 **0.5%** | [02_ros2_topic_integration_test.txt](./code_review_evidence/02_ros2_topic_integration_test.txt) |
| **ROS 2 토픽 통합 테스트** (`M-102`, `shot_set=1`) | `OTHER_ID(2)`, `read_ids=[7]`, `bystander_ids=[]`, `검사ROI=5/5` | **`PASS`** | 처리 **`4.1 ms`** / 왕복 **`5.7 ms`** | `2,000 ms` 대비 **0.3%** | [02_ros2_topic_integration_test.txt](./code_review_evidence/02_ros2_topic_integration_test.txt) |
| **ROS 2 토픽 통합 테스트** (`M-103`, `shot_set=2`) | `NOT_FOUND(3)`, `read_ids=[]`, `bystander_ids=[7]`, `검사ROI=10/10` | **`PASS`** | 처리 **`5.5 ms`** / 왕복 **`7.1 ms`** | `2,000 ms` 대비 **0.4%** | [02_ros2_topic_integration_test.txt](./code_review_evidence/02_ros2_topic_integration_test.txt) |
| **`rosbag` 녹화·재생 테스트** (`aruco_shots_demo`) | mock 없이 `ros2 bag play` 단독 재생 → `M-101/102/103` 응답 `3/3` 수신 (`topic echo`) | **`3 / 3 PASS`** | 처리 **`6.0~9.8 ms`** | `2,000 ms` 대비 **0.5%** | [04_rosbag_record_and_play_test.txt](./code_review_evidence/04_rosbag_record_and_play_test.txt) |

> **rosbag 검증 완료 (`~/ant_proj/bags/aruco_shots_demo`):** `.gitignore`로 추적 제외된 `mcap` bag(`54.9 KiB`, `Count: 3`)에 저장·단독 재생 검증을 마쳤습니다. 필요 시 리뷰 전에 재생 화면을 10~20초 녹화 영상으로 찍어두면 활용 가능합니다. *(코드리뷰 중에는 터미널 실행 없이 정적 자료·녹화 영상만 제시)*

---

## 4. 예상 Q&A (5문항)

1. **Q. 왜 `DICT_4X4_50`을 선택했나요? 오인식에 더 취약하지 않나요?**  
   **A.** `1.0~2.0 m`에서 마커가 `30~64 px`로 작기 때문에 격자가 `6×6`으로 가장 단순해 셀당 픽셀 수가 최대(`10.7 px/cell` @ 1.0 m)인 `DICT_4X4_50`이 검출률에 유리합니다. `maxCorrectionBits=1`의 오인식 취약점은 **평면 보드롱 부착 + `min_marker_px=20.0` 필터**로 실측 오인식 `0건`까지 낮췄습니다.

2. **Q. `min_marker_px = 20.0`이라는 기준값은 어떻게 정했나요?**  
   **A.** 1차 실측에서 오인식된 마커가 대부분 `6.7~14.7 px`의 초소형 노이즈였고, 정상 마커는 `2.0 m`에서도 `20.1~36.4 px`, `1.0 m`에서 `34.8~134.6 px`로 측정됐습니다. 경계값 `20.0 px`로 자르자 2차 3개 거리 전체(`522`프레임)에서 오인식이 **`0건`**이 됐습니다.

3. **Q. 옆 사람 각반의 ID가 `read_ids`에 들어가면 어떤 문제가 생기나요?**  
   **A.** `marker_node(구 band_detector)`(김용수님 노드)는 `read_ids`에 목표가 아닌 번호가 있으면 `WRONG_MARKER`로 탈락 처리합니다. 따라서 `is_target_person=False`인 ROI의 타 ID는 **`read_ids`에서 제외하고 `bystander_ids` 로그로만 남겨** 오탈락을 막았습니다. (단, 옆 사람 ROI에서 목표 ID가 읽힌 경우는 Early Exit로 `TARGET_FOUND` 성공 처리)

4. **Q. 5장 × 다수 ROI를 처리하는데 `2.0 s` 타임아웃 안에 끝나나요?**  
   **A.** JPEG를 컬러로 풀지 않고 `IMREAD_GRAYSCALE`로 바로 디코딩하며, 목표 ID를 찾으면 즉시 중단(Early Exit)합니다. 로컬 ROS 2 토픽 통합 테스트 실측 **처리 `4.1~7.3 ms`, 왕복 `5.7~10.0 ms`**로 `2,000 ms` 타임아웃 대비 `0.5%` 수준입니다. (`ros2 bag play` 단독 재생 처리 시간도 `6.0~9.8 ms`)

5. **Q. `aruco_log` DB에는 왜 이 노드가 직접 기록하지 않나요?**  
   **A.** PC3 MongoDB의 `aruco_log` 테이블은 임무 제어 노드(`follow_and_verify`, 김태호님 `mission_node`)가 단일 지점으로 기록해 중복·충돌을 방지합니다. ArUco 노드는 `mission_id`·`shot_set`을 그대로 에코해 판정 결과만 돌려주는 순수 판독 서비스 역할을 합니다.
