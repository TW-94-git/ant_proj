"""
test_helpers.py
================================================================================
역할:
    단위 테스트(test_aruco_evaluator.py) 및 ROS 2 토픽 통합 테스트
    (mock_shots_publisher.py)에서 공통으로 사용하는 테스트 전용 도우미 모듈입니다.

※ 실제 솔루션 패키지(amr_aruco_tracker/)에는 포함되지 않으며, test/ 아래에서만 사용합니다.
================================================================================
"""

import cv2
import numpy as np


def make_synthetic_marker_jpeg(
    marker_id: int,
    marker_size_px: int = 160,
    border_px: int = 40,
    jpeg_quality: int = 95,
    dict_id: int = cv2.aruco.DICT_4X4_50,
) -> bytes:
    """
    단위 테스트 및 토픽 통합 테스트용 합성 ArUco JPEG 바이트를 생성합니다.

    구성:
        - 흰색 배경(Quiet Zone 여백 border_px)을 사방에 둘러 실제 무광 흰색 판과 유사하게 만듭니다.
        - 확정 규격과 동일하게 JPEG 품질 95(q95)로 압축해 반환합니다.
    """
    aruco_dict = cv2.aruco.getPredefinedDictionary(dict_id)

    # 흰색 캔버스 생성 (여백 포함)
    canvas_size = marker_size_px + border_px * 2
    canvas = np.full((canvas_size, canvas_size), 255, dtype=np.uint8)

    # 정사각형 ArUco 마커 이미지를 생성해 캔버스 중앙에 배치
    marker_img = cv2.aruco.generateImageMarker(aruco_dict, int(marker_id), marker_size_px)
    canvas[border_px:border_px + marker_size_px, border_px:border_px + marker_size_px] = marker_img

    # JPEG 품질 95로 압축
    ok, encoded = cv2.imencode(".jpg", canvas, [int(cv2.IMWRITE_JPEG_QUALITY), int(jpeg_quality)])
    if not ok:
        raise RuntimeError(f"합성 ArUco 마커(id={marker_id}) JPEG 인코딩 실패")

    return encoded.tobytes()
