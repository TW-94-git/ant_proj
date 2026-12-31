# ant_proj

**ANT_PROJECT** — 건설현장 소형 AMR(TurtleBot 4) 2대 자재 전달 시스템 (ROS 2 Jazzy)

---

## 폴더 구성

```text
ant_proj/
├── .gitignore                                           # build/, install/, log/, bags/, test_logs/, 캐시, *.zip 제외
├── README.md                                            # 저장소 전체 안내 (현재 문서)
├── src/
│   ├── ant_interfaces/                                  # 공용 ROS 2 메시지 패키지 (ament_cmake)
│   │   ├── CMakeLists.txt
│   │   ├── package.xml
│   │   ├── README.md                                    # 메시지 4종 요약 안내
│   │   └── msg/
│   │       ├── ArucoRoi.msg                             # 개별 각반 ROI (JPEG q95, is_target_person)
│   │       ├── ArucoShot.msg                            # 1프레임 내 각반 ROI 목록
│   │       ├── ArucoShotArray.msg                       # IN: /robot{4,5}/aruco/shots (5장 × ROI 묶음)
│   │       └── ArucoResult.msg                          # OUT: /robot{4,5}/aruco/result (판정 결과)
│   └── amr_aruco_tracker/                               # ArUco ID 판독 노드 패키지 (ament_python)
│       ├── README.md                                    # 모듈별 상세 안내
│       ├── package.xml
│       ├── setup.py
│       ├── setup.cfg
│       ├── resource/
│       │   └── amr_aruco_tracker
│       ├── amr_aruco_tracker/
│       │   ├── __init__.py
│       │   ├── aruco_evaluator.py                       # 순수 ArUco 판독·우선순위 로직 (min_marker_px=20.0)
│       │   └── amr_aruco_tracker_node.py                # ROS 2 노드 (RELIABLE · KEEP_LAST(1))
│       ├── launch/
│       │   └── aruco_tracker.launch.py                  # robot_ns:=robot4/robot5 실행 launch
│       └── test/
│           ├── test_helpers.py                          # 테스트 전용 합성 ArUco JPEG 생성 도우미
│           ├── test_aruco_evaluator.py                  # 단위 테스트 (pytest 8개 케이스)
│           ├── mock_shots_publisher.py                  # 가짜 aruco/shots 발행 통합 테스트
│           └── live_oakd_aruco_check.py                 # OAK-D 카메라 실물 ArUco 확인 및 자동 저장
└── docs/
    └── aruco/
        ├── ArUco_플로우차트_v2.drawio                    # ArUco 판독 플로우차트 원본
        ├── ArUco_플로우차트_v2.png                       # 플로우차트 미리보기 이미지
        ├── ArUco_인쇄용_ID1-5_80mm_A4.pdf                # 인쇄용 DICT_4X4_50 마커 (80×80 mm, 절단선 105×105 mm)
        ├── CODE_REVIEW_GUIDE.md                         # Detection 파트 ArUco 코드리뷰 발표 가이드
        ├── code_review_evidence/                        # 코드리뷰용 정적 테스트 증거 자료
        │   ├── 01_unit_test_pytest.txt                  # 단위 테스트 결과 (8/8 passed)
        │   ├── 02_ros2_topic_integration_test.txt       # 로컬 ROS 2 토픽 통합 테스트 로그 + .msg 구조
        │   ├── 03_before_after_comparison.png           # 1차(곡면 종이) vs 2차(평면 보드롱 + 20 px 필터) 비교
        │   └── 04_rosbag_record_and_play_test.txt       # rosbag 녹화·단독 재생 검증 로그 (3/3 응답)
        └── aruco_test_result/                           # 2차 평면 보드롱 1.0/2.0/3.0 m 360° 실측 결과
            ├── ArUco_실물테스트_결과보고서.md             # 거리별 검출률·오인식 분석 보고서
            ├── 실물테스트_1m_2m_3m_사진매칭로그.csv       # 3개 거리 통합 사진 매칭 로그 (94행)
            ├── 1.0m/                                    # 사진 30장 + photo_matched_log.csv + summary.txt
            ├── 2.0m/                                    # 사진 35장 + photo_matched_log.csv + summary.txt
            └── 3.0m/                                    # 사진 29장 + photo_matched_log.csv + summary.txt
```

---

## 주요 문서 바로가기

- Detection 코드리뷰 발표 가이드: [docs/aruco/CODE_REVIEW_GUIDE.md](./docs/aruco/CODE_REVIEW_GUIDE.md)
- 코드리뷰 정적 검증 자료: [docs/aruco/code_review_evidence/](./docs/aruco/code_review_evidence/)
- ArUco 모듈 상세 가이드: [src/amr_aruco_tracker/README.md](./src/amr_aruco_tracker/README.md)
- 실물 360° 테스트 결과 보고서: [docs/aruco/aruco_test_result/ArUco_실물테스트_결과보고서.md](./docs/aruco/aruco_test_result/ArUco_실물테스트_결과보고서.md)
- ArUco 플로우차트 미리보기: [docs/aruco/ArUco_플로우차트_v2.png](./docs/aruco/ArUco_플로우차트_v2.png)

---

## 빠른 시작

```bash
# 빌드
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install --packages-select ant_interfaces amr_aruco_tracker
source install/setup.bash

# ArUco 판독 노드 실행 (5번 로봇은 robot_ns:=robot5)
ros2 launch amr_aruco_tracker aruco_tracker.launch.py robot_ns:=robot4

# 단위 테스트
pytest src/amr_aruco_tracker/test/test_aruco_evaluator.py -v
```
