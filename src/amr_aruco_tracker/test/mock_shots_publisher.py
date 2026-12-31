"""
mock_shots_publisher.py
================================================================================
역할:
    김용수님(band_detector)이 실제 로봇으로 붙기 전에, 우리 노드를 혼자
    ROS 2 토픽 레벨에서 통합 테스트하기 위한 "가짜 aruco/shots 발행기"입니다.

검증 항목:
    1. /robot{4,5}/aruco/shots 에 실제 JPEG q95로 압축된 5장 × 다중 ROI 발행
    2. /robot{4,5}/aruco/result 수신 및 mission_id / shot_set 에코 검증
    3. 3가지 시나리오(TARGET_FOUND, OTHER_ID, NOT_FOUND) 모두 확인
    4. 요청 발행 -> 응답 수신까지 왕복 지연 시간(ms) 측정 (2초 타임아웃 대비 확인)

실행 예시:
    # 터미널 1
    source ~/ant_proj/install/setup.bash
    ros2 launch amr_aruco_tracker aruco_tracker.launch.py robot_ns:=robot4

    # 터미널 2
    source ~/ant_proj/install/setup.bash
    python3 ~/ant_proj/src/amr_aruco_tracker/test/mock_shots_publisher.py
================================================================================
"""

import sys
import time
from pathlib import Path

import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy

from ant_interfaces.msg import ArucoResult, ArucoRoi, ArucoShot, ArucoShotArray

sys.path.insert(0, str(Path(__file__).resolve().parent))
from test_helpers import make_synthetic_marker_jpeg


def make_blank_jpeg() -> bytes:
    """마커가 없는 흰색 ROI(JPEG q95) 바이트를 생성합니다."""
    blank = np.full((160, 160), 255, dtype=np.uint8)
    ok, encoded = cv2.imencode(".jpg", blank, [int(cv2.IMWRITE_JPEG_QUALITY), 95])
    if not ok:
        raise RuntimeError("빈 JPEG 생성 실패")
    return encoded.tobytes()


class MockShotsPublisher(Node):
    """3가지 시나리오를 순서대로 발행하고 응답을 자동 검증하는 테스트 노드"""

    def __init__(self) -> None:
        super().__init__("mock_shots_publisher")

        self.declare_parameter("robot_ns", "robot4")
        robot_ns = str(self.get_parameter("robot_ns").value).strip("/")

        qos_profile = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
        )

        self.shots_pub = self.create_publisher(
            ArucoShotArray, f"/{robot_ns}/aruco/shots", qos_profile
        )
        self.result_sub = self.create_subscription(
            ArucoResult, f"/{robot_ns}/aruco/result", self.on_result, qos_profile
        )

        # 테스트 응답 대기용 변수
        self.latest_result = None

    def on_result(self, msg: ArucoResult) -> None:
        self.latest_result = msg

    def build_roi(self, jpeg_bytes: bytes, is_target_person: bool, idx: int) -> ArucoRoi:
        roi = ArucoRoi()
        roi.candidate_index = idx
        roi.roi = [100, 200, 160, 160]
        roi.image.format = "jpeg"
        roi.image.data = jpeg_bytes
        roi.is_target_person = is_target_person
        return roi

    def build_shots_msg(
        self,
        mission_id: str,
        shot_set: int,
        target_id: int,
        rejected_ids,
        shot_rois_list,
    ) -> ArucoShotArray:
        msg = ArucoShotArray()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = "oakd_rgb_camera_optical_frame"
        msg.mission_id = mission_id
        msg.shot_set = shot_set
        msg.target_marker_id = target_id
        msg.rejected_marker_ids = list(rejected_ids)

        for rois in shot_rois_list:
            shot = ArucoShot()
            shot.stamp = self.get_clock().now().to_msg()
            shot.rois = rois
            msg.shots.append(shot)

        return msg

    def wait_for_subscriber(self, timeout_sec: float = 5.0) -> None:
        """amr_aruco_tracker_node가 구독 준비될 때까지 대기합니다."""
        deadline = time.time() + timeout_sec
        while self.shots_pub.get_subscription_count() < 1 and time.time() < deadline:
            rclpy.spin_once(self, timeout_sec=0.1)
        if self.shots_pub.get_subscription_count() < 1:
            raise RuntimeError("amr_aruco_tracker_node 구독자를 찾지 못했습니다.")

    def send_and_verify(
        self,
        name: str,
        msg: ArucoShotArray,
        expected_status: int,
        expected_matched: int,
        expected_read_ids,
        timeout_sec: float = 2.0,
    ) -> None:
        """요청 1건 발행 -> 최대 2초(확정 타임아웃) 안에 응답 수신 및 자동 검증"""
        self.latest_result = None
        t0 = time.perf_counter()
        self.shots_pub.publish(msg)

        deadline = time.time() + timeout_sec
        while self.latest_result is None and time.time() < deadline:
            rclpy.spin_once(self, timeout_sec=0.01)

        assert self.latest_result is not None, f"[{name}] 2초 타임아웃 발생!"
        rtt_ms = (time.perf_counter() - t0) * 1000.0
        res = self.latest_result

        # 에코 및 판정 결과 검증
        assert res.mission_id == msg.mission_id, f"[{name}] mission_id 에코 불일치"
        assert res.shot_set == msg.shot_set, f"[{name}] shot_set 에코 불일치"
        assert res.status == expected_status, (
            f"[{name}] status 불일치: 기대={expected_status}, 실제={res.status}"
        )
        assert res.matched_count == expected_matched, (
            f"[{name}] matched_count 불일치: 기대={expected_matched}, 실제={res.matched_count}"
        )
        assert list(res.read_ids) == expected_read_ids, (
            f"[{name}] read_ids 불일치: 기대={expected_read_ids}, 실제={list(res.read_ids)}"
        )

        self.get_logger().info(
            f"[PASS] {name} | mission={res.mission_id}, shot_set={res.shot_set}, "
            f"status={res.status}, read_ids={list(res.read_ids)}, "
            f"matched={res.matched_count}, 왕복시간={rtt_ms:.1f}ms (< 2000ms)"
        )


def main() -> None:
    rclpy.init()
    node = MockShotsPublisher()
    try:
        node.wait_for_subscriber(timeout_sec=5.0)

        id3 = make_synthetic_marker_jpeg(3)
        id7 = make_synthetic_marker_jpeg(7)
        blank = make_blank_jpeg()

        # 시나리오 1: TARGET_FOUND(1) — 3번째 사진에서 목표 ID(3) 발견
        msg1 = node.build_shots_msg(
            mission_id="M-101",
            shot_set=1,
            target_id=3,
            rejected_ids=[5],
            shot_rois_list=[
                [node.build_roi(blank, True, 0), node.build_roi(id7, False, 1)],
                [node.build_roi(blank, True, 0)],
                [node.build_roi(id3, True, 0)],
                [node.build_roi(blank, True, 0)],
                [node.build_roi(blank, True, 0)],
            ],
        )
        node.send_and_verify("TARGET_FOUND", msg1, ArucoResult.TARGET_FOUND, 1, [3])

        # 시나리오 2: OTHER_ID(2) — 추종 대상 각반에서 타 ID(7) 검출
        msg2 = node.build_shots_msg(
            mission_id="M-102",
            shot_set=1,
            target_id=3,
            rejected_ids=[5],
            shot_rois_list=[
                [node.build_roi(id7, True, 0)] for _ in range(5)
            ],
        )
        node.send_and_verify("OTHER_ID", msg2, ArucoResult.OTHER_ID, 0, [7])

        # 시나리오 3: NOT_FOUND(3) — 옆 사람 각반의 타 ID(7)는 무시 (read_ids에서도 제외)
        msg3 = node.build_shots_msg(
            mission_id="M-103",
            shot_set=2,
            target_id=3,
            rejected_ids=[5],
            shot_rois_list=[
                [node.build_roi(blank, True, 0), node.build_roi(id7, False, 1)]
                for _ in range(5)
            ],
        )
        node.send_and_verify("NOT_FOUND (bystander ignored)", msg3, ArucoResult.NOT_FOUND, 0, [])

        node.get_logger().info("모든 ROS 2 토픽 통합 테스트(3/3) 통과!")
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
