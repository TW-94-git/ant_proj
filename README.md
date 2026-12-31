# ant_proj

**ANT_PROJECT** — 건설현장 소형 AMR(TurtleBot 4) 2대 자재 전달 시스템 (ROS 2 Jazzy)

---

## 폴더 구성

```text
ant_proj/
├── .gitignore                                           # build/, install/, log/, bags/, test_logs/, 캐시, *.zip 제외
├── README.md                                            # 저장소 전체 안내 (현재 문서)
├── src/
│   ├── ant_interfaces/                                  # 공용 ROS 2 인터페이스 패키지 (ament_cmake)
│   │   ├── CMakeLists.txt
│   │   ├── package.xml
│   │   ├── README.md                                    # 액션 1종 + 메시지 6종 요약 안내
│   │   ├── action/
│   │   │   └── FollowAndVerify.action                   # 임무 -> 추종·검증 액션
│   │   └── msg/
│   │       ├── BandCandidate.msg                        # 개별 각반 후보 (640x640, 방향)
│   │       ├── BandCandidateArray.msg                   # 진단용 각반 후보 목록
│   │       ├── ArucoRoi.msg                             # 개별 각반 ROI (JPEG q95, is_target_person)
│   │       ├── ArucoShot.msg                            # 1프레임 내 각반 ROI 목록
│   │       ├── ArucoShotArray.msg                       # IN: /robot{4,5}/aruco/shots (5장 × ROI 묶음)
│   │       └── ArucoResult.msg                          # OUT: /robot{4,5}/aruco/result (판정 결과)
│   └── ant_detection/                                   # Detection 통합 패키지 (ament_python)
│       ├── README.md                                    # 모듈·실행·안전 안내
│       ├── package.xml
│       ├── setup.py
│       ├── setup.cfg
│       ├── resource/
│       │   └── ant_detection
│       ├── config/
│       │   └── params.yaml                              # 검출·추종·촬영 파라미터
│       ├── weights/
│       │   ├── ant_pose_11n.pt                          # Pose 가중치
│       │   └── ant_gaiter_11n.pt                        # 각반 YOLO 가중치
│       ├── ant_detection/
│       │   ├── __init__.py
│       │   ├── defaults.py                              # 공통 상수 · QoS · 기본 파라미터
│       │   ├── geometry.py                              # 640 정규화 · 원본 크롭 · 방위각 계산
│       │   ├── detectors.py                             # 발목 영역 추출 · 각반 검출기(YOLO/HSV/LAB)
│       │   ├── follower.py                              # 추종 · 재탐색 · 정지 · 촬영 상태기계
│       │   ├── detector_node.py                         # 3-1 노드 (gaiter_detector_node)
│       │   ├── follower_node.py                         # 3-2 노드 (gaiter_follower_node)
│       │   ├── aruco_evaluator.py                       # 순수 ArUco 판독 · 우선순위 로직
│       │   └── amr_aruco_tracker_node.py                # ArUco 판독 노드 (amr_aruco_tracker_node)
│       ├── launch/
│       │   ├── detection.launch.py                      # 통합 launch (3개 노드 동시 실행, robot:=robot4/5)
│       │   ├── marker.launch.py                         # 개별 launch (검출 + 추종)
│       │   └── aruco_tracker.launch.py                  # 개별 launch (ArUco 판독, robot:=robot4/5)
│       ├── test/
│       │   ├── sim.py / test_follower.py / test_vision.py / test_two_nodes.py
│       │   ├── test_helpers.py / test_aruco_evaluator.py
│       │   ├── mock_shots_publisher.py                  # 가짜 aruco/shots 발행 통합 테스트
│       │   └── live_oakd_aruco_check.py                 # OAK-D 카메라 실물 ArUco 확인 및 자동 저장
│       └── tools/
│           ├── fake_world.py                            # 가상 로봇 · 카메라 · ArUco 응답기
│           └── e2e_check.py                             # 로컬 격리 E2E 시나리오 확인 도구
└── docs/
    └── aruco/                                           # ArUco 설계도 · 코드리뷰 증빙 · 실측 결과
```

---

## 주요 문서 바로가기

- 공용 인터페이스 안내: [src/ant_interfaces/README.md](./src/ant_interfaces/README.md)
- Detection 통합 패키지 안내: [src/ant_detection/README.md](./src/ant_detection/README.md)
- Detection 코드리뷰 발표 가이드: [docs/aruco/CODE_REVIEW_GUIDE.md](./docs/aruco/CODE_REVIEW_GUIDE.md)
- 실물 360° 테스트 결과 보고서: [docs/aruco/aruco_test_result/ArUco_실물테스트_결과보고서.md](./docs/aruco/aruco_test_result/ArUco_실물테스트_결과보고서.md)

---

## 빠른 시작

```bash
# 빌드
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install --packages-select ant_interfaces ant_detection
source install/setup.bash

# 통합 실행 (3개 노드 동시: 5번 로봇은 robot:=robot5)
ros2 launch ant_detection detection.launch.py robot:=robot4

# 단위 테스트 (격리 환경 권장)
unset ROS_DISCOVERY_SERVER
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
export ROS_DOMAIN_ID=99
~/venvs/rokey_venv/bin/pytest \
  src/ant_detection/test/test_aruco_evaluator.py \
  src/ant_detection/test/test_follower.py \
  src/ant_detection/test/test_vision.py \
  src/ant_detection/test/test_two_nodes.py -v
```
