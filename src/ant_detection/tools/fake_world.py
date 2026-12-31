# 파일 역할: 실물 대신 가짜 카메라와 로봇 방향 정보를 보내고, 받은 이동 명령과 판독 요청에 응답하는 시험용 프로그램.
"""로봇 없이 marker_node 를 돌려 보는 가짜 세계: 카메라, camera_info, odom, 태원님 ArUco 노드 대역.

흐름 확인용이다. 그림이 단순하므로 검출 성능 판단이나 색 범위 튜닝에는 쓰지 않는다.
  ros2 run 대신: python3 tools/fake_world.py --ros-args -r __ns:=/robot4 -p people:="[1.9,0.1,7.0]"
people 은 [x, y, 번호, x, y, 번호, ...] (m). 로봇은 원점에서 +x 를 본다.
"""
import math

import cv2
import numpy as np
import rclpy
from ant_interfaces.msg import ArucoResult, ArucoShotArray
from geometry_msgs.msg import TwistStamped
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import CameraInfo, CompressedImage

REL, BE = (QoSProfile(depth=1, reliability=r) for r in (ReliabilityPolicy.RELIABLE, ReliabilityPolicy.BEST_EFFORT))
FX, CX, CAM_H = 514.0, 320.0, 0.25
DICT = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50)
DETECTOR = cv2.aruco.ArucoDetector(DICT, cv2.aruco.DetectorParameters()) if hasattr(cv2.aruco, 'ArucoDetector') else None


def marker(i):
    f = getattr(cv2.aruco, 'generateImageMarker', None) or cv2.aruco.drawMarker
    return cv2.cvtColor(f(DICT, int(i), 120), cv2.COLOR_GRAY2BGR)


class World(Node):
    def __init__(self):
        super().__init__('fake_world')
        v = self.declare_parameter('people', [1.9, 0.1, 7.0]).value
        self.aruco = self.declare_parameter('aruco', True).value
        self.people = [(v[i], v[i + 1], int(v[i + 2])) for i in range(0, len(v) - 2, 3)]
        self.x = self.y = self.th = 0.0
        self.v = self.w = 0.0
        self.t_cmd = 0.0
        self.img_pub = self.create_publisher(CompressedImage, 'oakd/rgb/image_raw/compressed', BE)
        self.info_pub = self.create_publisher(CameraInfo, 'oakd/rgb/camera_info', BE)
        self.odom_pub = self.create_publisher(Odometry, 'odom', BE)
        self.res_pub = self.create_publisher(ArucoResult, 'aruco/result', REL)
        self.create_subscription(TwistStamped, 'cmd_vel_nav', self.on_cmd, REL)
        self.create_subscription(ArucoShotArray, 'aruco/shots', self.on_shots, REL)
        self.create_timer(0.05, self.step)
        self.create_timer(1 / 15, self.camera)

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def on_cmd(self, m):
        self.v, self.w, self.t_cmd = m.twist.linear.x, m.twist.angular.z, self.now()

    # 받은 명령으로 가상 로봇의 위치와 방향만 바꾼다. 1초 동안 명령이 없으면 멈춘다는 시험용 규칙을 적용한다.
    def step(self):
        if self.now() - self.t_cmd > 1.0:
            self.v = self.w = 0.0
        self.th += self.w * 0.05
        self.x += self.v * math.cos(self.th) * 0.05
        self.y += self.v * math.sin(self.th) * 0.05
        o = Odometry()
        o.header.stamp = self.get_clock().now().to_msg()
        o.pose.pose.orientation.z, o.pose.pose.orientation.w = math.sin(self.th / 2), math.cos(self.th / 2)
        self.odom_pub.publish(o)

    def render(self):
        img = np.full((640, 640, 3), 110, np.uint8)
        img[330:] = 70
        for px, py, pid in sorted(self.people, key=lambda p: -math.hypot(p[0] - self.x, p[1] - self.y)):
            dx, dy = px - self.x, py - self.y
            z = dx * math.cos(self.th) + dy * math.sin(self.th)
            s = -dx * math.sin(self.th) + dy * math.cos(self.th)
            if z < 0.3:
                continue
            for leg in (-0.12, 0.12):
                def rect(w, lo, hi, color):
                    u, k = CX - FX * (s + leg) / z, FX / z
                    a = (int(round(u - w / 2 * k)), int(round(320 + (CAM_H - hi) * k)))
                    b = (int(round(u + w / 2 * k)), int(round(320 + (CAM_H - lo) * k)))
                    if color is not None:
                        cv2.rectangle(img, a, b, color, -1)
                    return a, b
                rect(0.11, 0.0, 0.8, (60, 45, 40))
                rect(0.14, 0.10, 0.20, (40, 235, 200))
                rect(0.105, 0.0975, 0.2025, (250, 250, 250))       # 정면을 가리는 흰 판 (가장 불리한 방향)
                (x0, y0), (x1, y1) = rect(0.08, 0.11, 0.19, None)
                if 0 <= x0 and x1 < 640 and 0 <= y0 and y1 < 640 and x1 - x0 > 4:
                    img[y0:y1, x0:x1] = cv2.resize(marker(pid), (x1 - x0, y1 - y0), interpolation=cv2.INTER_AREA)
        return cv2.GaussianBlur(img, (3, 3), 0)

    def camera(self):
        stamp = self.get_clock().now().to_msg()
        m = CompressedImage(format='jpeg', data=cv2.imencode('.jpg', self.render())[1].tobytes())
        m.header.stamp, m.header.frame_id = stamp, 'oakd_rgb_camera_optical_frame'
        self.img_pub.publish(m)
        i = CameraInfo(header=m.header, width=640, height=640)
        i.k = [FX, 0.0, CX, 0.0, FX, 320.0, 0.0, 0.0, 1.0]
        self.info_pub.publish(i)

    # 판독 노드의 대역으로, 사진 조각에서 읽힌 번호를 모아 원래 작업 번호와 촬영 차수를 붙여 돌려준다.
    def on_shots(self, m):
        """태원님 판정 순서: 목표 -> 추종 대상의 다른 번호 -> 미검출."""
        n = [len(s.rois) for s in m.shots]
        size = sum(len(r.image.data) for s in m.shots for r in s.rois) / 1024
        read, found, other = [], False, False
        for s in m.shots:
            for r in s.rois:
                g = cv2.imdecode(np.frombuffer(r.image.data, np.uint8), cv2.IMREAD_GRAYSCALE)
                ids = [] if g is None else (DETECTOR.detectMarkers(g)[1] if DETECTOR is not None else cv2.aruco.detectMarkers(g, DICT)[1])
                for i in ([] if ids is None else np.ravel(ids).tolist()):
                    read += [i] if i not in read else []
                    found |= i == m.target_marker_id
                    other |= r.is_target_person and i != m.target_marker_id
        res = ArucoResult(mission_id=m.mission_id, shot_set=m.shot_set, read_ids=read, matched_count=int(found))
        res.status = 1 if found else 2 if other else 3
        self.get_logger().info(f'shots set={m.shot_set} ROI={n} {size:.0f}KB 탈락={list(m.rejected_marker_ids)} '
                               f'-> status={res.status} ids={read}')
        if self.aruco:
            self.res_pub.publish(res)


if __name__ == '__main__':
    rclpy.init()
    w = World()
    try:
        rclpy.spin(w)
    except KeyboardInterrupt:
        pass
