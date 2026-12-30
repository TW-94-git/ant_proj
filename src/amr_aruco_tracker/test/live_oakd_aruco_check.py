"""
live_oakd_aruco_check.py
================================================================================
역할:
    출력해 온 실물 ArUco 마커(DICT_4X4_50, 8×8 cm)를 로봇 카메라
    (/robot{4,5}/oakd/rgb/image_raw/compressed)에 바로 비춰서
    OpenCV 검출 결과(테두리 박스 + ID 번호 + 마커 픽셀 크기 + 검출률 + FPS)를
    실시간 화면으로 확인하고, 검출된 화면과 로그를 전용 폴더에 자동 저장합니다.

자동 저장 구조:
    ~/Desktop/project4/detector/test_logs/<robot_ns>_<YYYYMMDD_HHMMSS>/
    ├── detection_log.csv   # 검출 발생 프레임별 시간, ID, 픽셀 크기(px), FPS, 누적 검출률
    ├── summary.txt         # 종료 시 전체 테스트 요약 (총 프레임, 검출률, 평균 px 등)
    └── frames/             # 마커가 검출된 오버레이 화면 JPEG (기본 0.5초 간격 자동 저장)

실행 예시:
    source /etc/turtlebot4_discovery/setup.bash
    source ~/ant_ws/install/setup.bash

    # 4번 로봇 카메라 (기본값: robot4)
    python3 ~/ant_ws/src/amr_aruco_tracker/test/live_oakd_aruco_check.py --ros-args -r __ns:=/robot4

    # 5번 로봇 카메라
    python3 ~/ant_ws/src/amr_aruco_tracker/test/live_oakd_aruco_check.py --ros-args -r __ns:=/robot5

조작 키:
    - s : 현재 화면을 즉시 frames/ 폴더에 수동 저장
    - r : 검출률 통계(검출 프레임 / 전체 프레임) 초기화
    - q : summary.txt 저장 후 종료
================================================================================
"""

import csv
import datetime
import os
import time

import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import CompressedImage


class LiveOakdArucoCheck(Node):
    """로봇 OAK-D 압축 RGB 토픽을 구독해 ArUco 마커/ID를 표시하고 화면·로그를 저장하는 노드"""

    def __init__(self) -> None:
        super().__init__("live_oakd_aruco_check")

        # ------------------------------------------------------------------
        # 1. 파라미터 선언 (로봇 네임스페이스, 카메라 토픽, 저장 간격)
        # ------------------------------------------------------------------
        self.declare_parameter("robot_ns", "robot4")
        self.declare_parameter("camera_topic", "oakd/rgb/image_raw/compressed")
        self.declare_parameter("save_interval_sec", 0.5)
        self.declare_parameter("min_marker_px", 20.0)
        self.declare_parameter(
            "log_root",
            os.path.expanduser("~/Desktop/project4/detector/test_logs"),
        )

        ros_ns = self.get_namespace().strip("/")
        self.robot_ns = ros_ns if ros_ns else str(self.get_parameter("robot_ns").value).strip("/")
        cam_topic = str(self.get_parameter("camera_topic").value).strip("/")
        self.save_interval = float(self.get_parameter("save_interval_sec").value)
        self.min_marker_px = float(self.get_parameter("min_marker_px").value)
        log_root = str(self.get_parameter("log_root").value)

        self.rgb_topic = f"/{self.robot_ns}/{cam_topic}" if self.robot_ns else f"/{cam_topic}"

        # ------------------------------------------------------------------
        # 2. 이번 테스트 전용 저장 폴더 생성 (frames/ + detection_log.csv)
        # ------------------------------------------------------------------
        ts = datetime.datetime.now().strftime("%Y%m%d_%H%M%S")
        self.session_dir = os.path.join(log_root, f"{self.robot_ns}_{ts}")
        self.frames_dir = os.path.join(self.session_dir, "frames")
        os.makedirs(self.frames_dir, exist_ok=True)

        self.csv_path = os.path.join(self.session_dir, "detection_log.csv")
        self.summary_path = os.path.join(self.session_dir, "summary.txt")

        self.csv_file = open(self.csv_path, "w", newline="", encoding="utf-8")
        self.csv_writer = csv.writer(self.csv_file)
        self.csv_writer.writerow(
            ["timestamp", "frame_idx", "detected_ids", "marker_px", "fps", "detect_rate_pct", "saved_image"]
        )

        # ------------------------------------------------------------------
        # 3. 카메라 스트리밍용 QoS (최신 프레임 우선: BEST_EFFORT · KEEP_LAST(1))
        # ------------------------------------------------------------------
        cam_qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
        )

        # ------------------------------------------------------------------
        # 4. OpenCV ArUco 검출기 초기화 (DICT_4X4_50)
        # ------------------------------------------------------------------
        self.aruco_dict = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50)
        self.detector_params = cv2.aruco.DetectorParameters()
        self.use_new_api = hasattr(cv2.aruco, "ArucoDetector")
        self.detector = (
            cv2.aruco.ArucoDetector(self.aruco_dict, self.detector_params)
            if self.use_new_api
            else None
        )

        # 통계 및 저장 상태 변수
        self.latest_frame = None
        self.resolution = "unknown"
        self.total_frames = 0
        self.detected_frames = 0
        self.saved_count = 0
        self.all_seen_ids = set()
        self.all_px_samples = []
        self.last_save_time = 0.0
        self.prev_time = time.perf_counter()
        self.fps = 0.0

        self.sub = self.create_subscription(
            CompressedImage,
            self.rgb_topic,
            self.on_image,
            cam_qos,
        )

        self.get_logger().info(
            f"[실물 테스트 시작] 구독: {self.rgb_topic} | 사전: DICT_4X4_50"
        )
        self.get_logger().info(
            f"[저장 폴더] {self.session_dir} | 키: [s] 즉시 저장, [r] 통계 리셋, [q] 종료"
        )

    def save_snapshot(self, frame: np.ndarray, tag: str = "det") -> str:
        """현재 오버레이 화면을 frames/ 폴더에 JPEG q95로 저장하고 파일명을 반환합니다."""
        self.saved_count += 1
        fname = f"{tag}_{self.saved_count:04d}_f{self.total_frames:05d}.jpg"
        fpath = os.path.join(self.frames_dir, fname)
        cv2.imwrite(fpath, frame, [int(cv2.IMWRITE_JPEG_QUALITY), 95])
        return fname

    def on_image(self, msg: CompressedImage) -> None:
        """CompressedImage 수신 -> 디코딩 -> ArUco 검출 -> 표시 -> 자동 저장/로그 기록"""
        if not msg.data:
            return

        np_arr = np.frombuffer(bytes(msg.data), dtype=np.uint8)
        frame = cv2.imdecode(np_arr, cv2.IMREAD_COLOR)
        if frame is None:
            self.get_logger().warning("카메라 이미지 디코딩 실패 (프레임 건너뜀)")
            return

        h, w = frame.shape[:2]
        self.resolution = f"{w}x{h}"

        gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
        if self.use_new_api:
            corners, ids, _ = self.detector.detectMarkers(gray)
        else:
            corners, ids, _ = cv2.aruco.detectMarkers(
                gray, self.aruco_dict, parameters=self.detector_params
            )

        # FPS 계산
        now = time.perf_counter()
        dt = now - self.prev_time
        self.prev_time = now
        if dt > 0:
            self.fps = 0.8 * self.fps + 0.2 * (1.0 / dt) if self.fps > 0 else (1.0 / dt)

        self.total_frames += 1
        found_ids = []
        px_list = []

        if ids is not None and len(ids) > 0:
            # min_marker_px 미만인 초소형 노이즈 오인식(예: 6.7px ID=24) 제외
            valid_corners = []
            valid_ids = []
            valid_px = []
            for marker_corners, marker_id in zip(corners, ids.flatten()):
                pts = marker_corners.reshape((4, 2))
                w_px = float(np.linalg.norm(pts[1] - pts[0]))
                h_px = float(np.linalg.norm(pts[2] - pts[1]))
                avg_px = (w_px + h_px) / 2.0
                if avg_px < self.min_marker_px:
                    continue
                valid_corners.append(marker_corners)
                valid_ids.append(int(marker_id))
                valid_px.append(avg_px)

            if valid_ids:
                self.detected_frames += 1
                cv2.aruco.drawDetectedMarkers(
                    frame, valid_corners, np.array(valid_ids).reshape(-1, 1)
                )

                for marker_corners, mid, avg_px in zip(valid_corners, valid_ids, valid_px):
                    pts = marker_corners.reshape((4, 2))
                    found_ids.append(mid)
                    self.all_seen_ids.add(mid)
                    px_list.append(round(avg_px, 1))
                    self.all_px_samples.append(avg_px)

                    x0, y0 = int(pts[0][0]), max(25, int(pts[0][1]) - 10)
                    cv2.putText(
                        frame, f"ID: {mid} ({avg_px:.0f}px)", (x0, y0),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.75, (0, 255, 0), 2, cv2.LINE_AA
                    )

        # 상단 HUD 오버레이
        rate = (self.detected_frames / self.total_frames * 100.0) if self.total_frames > 0 else 0.0
        hud = f"{self.resolution} | {self.fps:.1f} FPS | Detect: {self.detected_frames}/{self.total_frames} ({rate:.1f}%)"
        cv2.putText(
            frame, hud, (12, 28),
            cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 255, 255), 2, cv2.LINE_AA
        )

        # 검출된 프레임은 CSV 로그 기록 + save_interval 간격으로 이미지 자동 저장
        if found_ids:
            saved_name = ""
            if now - self.last_save_time >= self.save_interval:
                saved_name = self.save_snapshot(frame, tag=f"id{'_'.join(map(str, sorted(set(found_ids))))}")
                self.last_save_time = now

            now_str = datetime.datetime.now().strftime("%Y-%m-%d %H:%M:%S.%f")[:-3]
            self.csv_writer.writerow([
                now_str,
                self.total_frames,
                sorted(set(found_ids)),
                px_list,
                round(self.fps, 1),
                round(rate, 1),
                saved_name,
            ])
            self.csv_file.flush()
            self.get_logger().info(
                f"검출! IDs={sorted(set(found_ids))} px={px_list} 누적검출률={rate:.1f}%"
                + (f" [저장: {saved_name}]" if saved_name else "")
            )

        self.latest_frame = frame

    def write_summary(self) -> None:
        """테스트 종료 시 전체 요약 파일(summary.txt)을 기록합니다."""
        rate = (self.detected_frames / self.total_frames * 100.0) if self.total_frames > 0 else 0.0
        avg_px = (sum(self.all_px_samples) / len(self.all_px_samples)) if self.all_px_samples else 0.0
        lines = [
            f"robot_ns: {self.robot_ns}",
            f"topic: {self.rgb_topic}",
            f"resolution: {self.resolution}",
            f"total_frames: {self.total_frames}",
            f"detected_frames: {self.detected_frames}",
            f"detection_rate_pct: {rate:.1f}",
            f"seen_marker_ids: {sorted(self.all_seen_ids)}",
            f"avg_marker_px: {avg_px:.1f}",
            f"saved_images: {self.saved_count}",
            f"session_dir: {self.session_dir}",
        ]
        with open(self.summary_path, "w", encoding="utf-8") as f:
            f.write("\n".join(lines) + "\n")
        self.csv_file.close()
        self.get_logger().info(
            f"[종료 요약] 검출률={rate:.1f}% ({self.detected_frames}/{self.total_frames}), "
            f"ID={sorted(self.all_seen_ids)}, 평균={avg_px:.1f}px, 저장={self.saved_count}장"
        )
        self.get_logger().info(f"[저장 완료] {self.session_dir}")


def main() -> None:
    rclpy.init()
    node = LiveOakdArucoCheck()
    window_name = "OAK-D Live ArUco Check (DICT_4X4_50)"

    try:
        while rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0.05)

            if node.latest_frame is not None:
                cv2.imshow(window_name, node.latest_frame)
                key = cv2.waitKey(1) & 0xFF
                if key == ord("q"):
                    break
                elif key == ord("r"):
                    node.total_frames = 0
                    node.detected_frames = 0
                    node.get_logger().info("검출률 통계를 초기화했습니다.")
                elif key == ord("s"):
                    fname = node.save_snapshot(node.latest_frame, tag="manual")
                    node.get_logger().info(f"[수동 저장] {fname}")
    except KeyboardInterrupt:
        pass
    finally:
        node.write_summary()
        node.destroy_node()
        cv2.destroyAllWindows()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
