# 파일 역할: 분리된 검출 노드(3-1)와 추종·촬영 노드(3-2) 사이의 ROS 2 토픽·액션 연동을 실제로 검증하는 통합 단위 테스트.
import os
import time

os.environ.pop('ROS_DISCOVERY_SERVER', None)
os.environ.pop('ROS_SUPER_CLIENT', None)
os.environ.update(ROS_DOMAIN_ID='77', ROS_AUTOMATIC_DISCOVERY_RANGE='LOCALHOST')

from action_msgs.msg import GoalStatus  # noqa: E402
import cv2  # noqa: E402
import numpy as np  # noqa: E402
import pytest  # noqa: E402
import rclpy  # noqa: E402
from rclpy.action import ActionClient  # noqa: E402
from rclpy.executors import SingleThreadedExecutor  # noqa: E402
from rclpy.parameter import Parameter  # noqa: E402
from sensor_msgs.msg import CameraInfo, CompressedImage  # noqa: E402

from ant_interfaces.action import FollowAndVerify  # noqa: E402
from ant_interfaces.msg import ArucoResult, ArucoShotArray, BandCandidateArray  # noqa: E402
from ant_detection.defaults import RELIABLE, SIZE, STREAM  # noqa: E402
from ant_detection.detector_node import GaiterDetectorNode  # noqa: E402
from ant_detection.follower_node import GaiterFollowerNode  # noqa: E402
from geometry_msgs.msg import TwistStamped  # noqa: E402


class StubAnkles:
    """모델 파일 로드 없이 전체 화면(640x640)을 발목 탐색 영역으로 반환하는 테스트 대역."""
    def regions(self, _img):
        return [(0, 0, SIZE, SIZE)]


@pytest.fixture(scope='module')
def ros_ctx():
    rclpy.init()
    yield
    rclpy.try_shutdown()


def make_pair(fast_follow_overrides=None):
    det = GaiterDetectorNode(ankle_finder=StubAnkles())
    fol = GaiterFollowerNode()
    if fast_follow_overrides:
        fol.p.update(fast_follow_overrides)
        fol.f.p.update({k: v for k, v in fast_follow_overrides.items() if k in fol.f.p})
    probe = rclpy.create_node('two_node_probe')
    ex = SingleThreadedExecutor()
    for n in (det, fol, probe):
        ex.add_node(n)
    return det, fol, probe, ex


def spin_until(ex, timeout_s: float, pred=lambda: False, step_fn=None):
    t0 = time.monotonic()
    while time.monotonic() - t0 < timeout_s:
        if step_fn is not None:
            step_fn()
        ex.spin_once(timeout_sec=0.01)
        if pred():
            return True
    return pred()


def make_704_frame(probe, box_h_704: int):
    img = np.full((704, 704, 3), 90, dtype=np.uint8)
    # 704x704 중심 부근에 형광 연두 각반 사각형 생성
    y0 = 380
    img[y0:y0 + box_h_704, 320:380] = (40, 255, 200)
    stamp = probe.get_clock().now().to_msg()
    cm = CompressedImage()
    cm.header.stamp = stamp
    cm.header.frame_id = 'oakd_rgb_camera_optical_frame'
    cm.format = 'jpeg'
    cm.data = cv2.imencode('.jpg', img)[1].tobytes()

    info = CameraInfo()
    info.header = cm.header
    info.width = 704
    info.height = 704
    info.k = [570.0, 0.0, 352.0, 0.0, 570.0, 352.0, 0.0, 0.0, 1.0]
    return cm, info


def test_detector_activates_only_during_goal_and_stops_on_cancel(ros_ctx):
    det, fol, probe, ex = make_pair()
    cli = ActionClient(probe, FollowAndVerify, 'follow_and_verify')
    cmds = []
    probe.create_subscription(TwistStamped, 'cmd_vel_nav', cmds.append, RELIABLE)
    img_pub = probe.create_publisher(CompressedImage, 'oakd/rgb/image_raw/compressed', STREAM)
    info_pub = probe.create_publisher(CameraInfo, 'oakd/rgb/camera_info', STREAM)

    try:
        spin_until(ex, 0.2)
        assert not det.active and det.camera_subs == []

        assert cli.wait_for_server(timeout_sec=2.0)
        fut_g = cli.send_goal_async(FollowAndVerify.Goal(mission_id='cancel_chk', marker_id=3))
        assert spin_until(ex, 2.0, fut_g.done)
        gh = fut_g.result()
        assert gh.accepted

        assert spin_until(ex, 1.0, lambda: det.active and len(det.camera_subs) == 2)

        # 원거리 각반 프레임 공급 -> 전진 속도 발생 확인
        def feed():
            cm, info = make_704_frame(probe, 36)
            info_pub.publish(info)
            img_pub.publish(cm)

        assert spin_until(ex, 1.5, lambda: any(c.twist.linear.x > 0 for c in cmds), step_fn=feed)

        # 취소 시 정지 (0, 0) 발행 및 검출 노드 비활성화 확인
        fut_res = gh.get_result_async()
        gh.cancel_goal_async()
        assert spin_until(ex, 2.0, fut_res.done)
        spin_until(ex, 0.1)  # SingleThreadedExecutor 내 정지 토픽 콜백 수신 처리
        res = fut_res.result()
        assert res.status == GoalStatus.STATUS_CANCELED
        assert res.result.reason == 'CANCELED' and not res.result.success
        assert cmds[-1].twist.linear.x == 0.0 and cmds[-1].twist.angular.z == 0.0

        assert spin_until(ex, 1.0, lambda: not det.active and det.camera_subs == [])
    finally:
        det.shutdown()
        fol.shutdown()
        for n in (probe, fol, det):
            n.destroy_node()


def test_two_nodes_follow_stop_capture_original_704_crop_and_arrived(ros_ctx):
    det, fol, probe, ex = make_pair({
        'follow_settle_s': 0.05,
        'shot_interval_s': 0.05,
    })
    cli = ActionClient(probe, FollowAndVerify, 'follow_and_verify')
    img_pub = probe.create_publisher(CompressedImage, 'oakd/rgb/image_raw/compressed', STREAM)
    info_pub = probe.create_publisher(CameraInfo, 'oakd/rgb/camera_info', STREAM)
    res_pub = probe.create_publisher(ArucoResult, 'aruco/result', RELIABLE)

    bands, shots, cmds = [], [], []
    probe.create_subscription(BandCandidateArray, 'band_candidates', bands.append, RELIABLE)
    probe.create_subscription(ArucoShotArray, 'aruco/shots', shots.append, RELIABLE)
    probe.create_subscription(TwistStamped, 'cmd_vel_nav', cmds.append, RELIABLE)

    try:
        assert cli.wait_for_server(timeout_sec=2.0)
        fut_g = cli.send_goal_async(FollowAndVerify.Goal(mission_id='m_ok', marker_id=7))
        assert spin_until(ex, 2.0, fut_g.done)
        gh = fut_g.result()
        fut_res = gh.get_result_async()

        last_feed = [0.0]

        def feed_close():
            now = time.monotonic()
            if now - last_feed[0] >= 0.06:
                last_feed[0] = now
                # 704 화면 높이 66 px -> 640 화면 약 60 px (>= follow_stop_px 48)
                cm, info = make_704_frame(probe, 66)
                info_pub.publish(info)
                img_pub.publish(cm)

        assert spin_until(ex, 4.0, lambda: len(shots) == 1, step_fn=feed_close)
        assert len(bands) >= 5
        shot_arr = shots[0]
        assert shot_arr.mission_id == 'm_ok' and shot_arr.shot_set == 1 and len(shot_arr.shots) == 5

        # 원본(704x704) 해상도에서 잘랐는지 확인: 60x66 박스 + 사방 20% 여백 ≈ 84x93 px (> 640 축소본 76x84 px)
        crop = cv2.imdecode(np.frombuffer(shot_arr.shots[0].rois[0].image.data, np.uint8), cv2.IMREAD_COLOR)
        assert crop is not None and crop.shape[0] >= 88

        # 판독 성공 응답 발행 -> ARRIVED 완료 확인
        ar = ArucoResult(mission_id='m_ok', shot_set=1, status=ArucoResult.TARGET_FOUND, read_ids=[7], matched_count=5)
        res_pub.publish(ar)
        assert spin_until(ex, 2.0, fut_res.done)
        out = fut_res.result()
        assert out.status == GoalStatus.STATUS_SUCCEEDED
        assert out.result.success and out.result.reason == 'ARRIVED'
        assert cmds[-1].twist.linear.x == 0.0 and cmds[-1].twist.angular.z == 0.0
    finally:
        det.shutdown()
        fol.shutdown()
        for n in (probe, fol, det):
            n.destroy_node()


def test_two_nodes_abort_when_camera_info_missing(ros_ctx):
    det, fol, probe, ex = make_pair({'first_frame_wait_s': 0.35})
    cli = ActionClient(probe, FollowAndVerify, 'follow_and_verify')
    img_pub = probe.create_publisher(CompressedImage, 'oakd/rgb/image_raw/compressed', STREAM)

    try:
        assert cli.wait_for_server(timeout_sec=2.0)
        fut_g = cli.send_goal_async(FollowAndVerify.Goal(mission_id='m_noinfo', marker_id=1))
        assert spin_until(ex, 2.0, fut_g.done)
        fut_res = fut_g.result().get_result_async()

        def feed_img_only():
            cm, _ = make_704_frame(probe, 50)
            img_pub.publish(cm)

        assert spin_until(ex, 2.0, fut_res.done, step_fn=feed_img_only)
        out = fut_res.result()
        assert out.status == GoalStatus.STATUS_ABORTED
        assert not out.result.success and out.result.reason == ''
    finally:
        det.shutdown()
        fol.shutdown()
        for n in (probe, fol, det):
            n.destroy_node()
