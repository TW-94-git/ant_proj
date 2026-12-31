# `ant_interfaces`

**ANT_PROJECT** 공용 ROS 2 메시지(`.msg`) 정의 패키지입니다 (`ament_cmake` / ROS 2 Jazzy).  
`band_detector`(김용수) ↔ `amr_aruco_tracker_node`(장태원) 간 ArUco 판독 요청/응답 인터페이스를 정의합니다.

---

## 1. 패키지 구조

```text
ant_interfaces/
├── CMakeLists.txt
├── package.xml
├── README.md
└── msg/
    ├── ArucoRoi.msg          # 개별 각반 ROI (JPEG q95, is_target_person)
    ├── ArucoShot.msg         # 1프레임 내 각반 ROI 목록
    ├── ArucoShotArray.msg    # IN:  /robot{4,5}/aruco/shots
    └── ArucoResult.msg       # OUT: /robot{4,5}/aruco/result
```

---

## 2. 메시지 요약 · QoS 규격

| 메시지 | 용도 / 토픽 | 핵심 필드 | QoS |
| :--- | :--- | :--- | :--- |
| `ArucoShotArray.msg` | **IN** `/robot{4,5}/aruco/shots` | `header`, `mission_id (string)`, `shot_set (uint8)`, `target_marker_id (int32)`, `rejected_marker_ids (int32[])`, `shots (ArucoShot[])` | `RELIABLE · KEEP_LAST(1)` |
| `ArucoShot.msg` | `shots[]` 요소 | `stamp (Time)`, `rois (ArucoRoi[])` | - |
| `ArucoRoi.msg` | `rois[]` 요소 | `candidate_index (uint8)`, `roi (int32[4])`, `image (CompressedImage, JPEG q95)`, `is_target_person (bool)` | - |
| `ArucoResult.msg` | **OUT** `/robot{4,5}/aruco/result` | `header`, `mission_id (string 에코)`, `shot_set (uint8 에코)`, `status (TARGET_FOUND=1 / OTHER_ID=2 / NOT_FOUND=3)`, `read_ids (int32[] — 추종 대상만)`, `matched_count (uint8)` | `RELIABLE · KEEP_LAST(1)` |

---

## 3. 빌드 및 확인 명령

```bash
# 빌드 (워크스페이스 루트 ~/ant_proj)
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install --packages-select ant_interfaces
source install/setup.bash

# 메시지 구조 확인
ros2 interface show ant_interfaces/msg/ArucoShotArray
ros2 interface show ant_interfaces/msg/ArucoResult
```
