# 파일 역할: 시험 영상과 가짜 모델을 사용해 각반 검출 범위, 좌표 변환, 원본 사진 자르기를 확인하는 테스트.
import os
import sys

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.dirname(__file__)))
from ant_detection import Det, GaiterDetector, bearing, crop_original, make_roi, to_square  # noqa: E402

P = dict(method='hsv', hsv_lower=[30, 80, 80], hsv_upper=[50, 255, 255], lab_lower=[0, 0, 150],
         lab_upper=[255, 115, 255], morph_kernel=3,
         min_area=120, max_area=60000, aspect_min=0.15, aspect_max=4.5)
GREEN = (40, 255, 200)   # BGR, 형광 연두


# 회색 바탕 640 화면에 형광 연두 사각형(폭 52, 높이 48) 하나를 그린 시험 영상.
def scene():
    img = np.full((640, 640, 3), 90, np.uint8)
    img[380:428, 300:352] = GREEN
    return img


# 단순한 색 사각형으로 색 검출과 좌표 계산을 확인한다. 실제 촬영 영상에서의 인식률은 이 시험에 포함되지 않는다.
def test_color_methods_find_box():
    for m in ('hsv', 'lab'):
        d = GaiterDetector({**P, 'method': m}).detect(scene())
        assert len(d) == 1 and abs(d[0].box[3] - 48) <= 2


# 일부 범위만 잘라 찾아도 결과 좌표가 화면 전체에서 찾은 것과 같아야 한다 (시작점 더하기 확인).
def test_region_coordinates():
    a = GaiterDetector(P).detect(scene())[0].box
    assert GaiterDetector(P).detect(scene(), (250, 350, 200, 150))[0].box == a


# 판독용 범위는 사방 20% 넓어지고, 화면 가장자리에서는 화면 안으로 잘려야 한다.
def test_roi_margin_20_percent():
    assert make_roi((300, 380, 50, 50), 0.2) == (290, 370, 70, 70)
    assert make_roi((0, 600, 50, 40), 0.2) == (0, 592, 60, 48)


# 판독용 사진은 640 영상에서 다시 확대하는 대신 대응하는 원본 픽셀을 잘라 쓰는지 확인한다.
def test_crop_keeps_original_pixels():
    img = np.random.default_rng(0).integers(0, 255, (720, 1280, 3), np.uint8)
    _, sq = to_square(img)
    c = crop_original(img, (320, 320, 50, 50), sq)
    assert c.shape == (100, 100, 3) and (c == img[360:460, 640:740]).all()
    assert crop_original(img, (0, 0, 50, 50), sq) is None      # 레터박스 여백


# 화면 왼쪽 각반은 양수 각도, 오른쪽은 음수여야 한다 (회전 방향 약속).
def test_bearing_left_positive():
    assert bearing(100, 514, 320) > 0 > bearing(500, 514, 320)  # 카메라 왼쪽을 양수로 보내는 약속을 확인한다.


# 검출 모델을 흉내 내서 전체 화면을 한 번만 검사하는지, 겹치는 탐색 범위에서 각반을 한 번만 내보내는지 확인한다.
class FakeYolo:
    """화면 전체 좌표로 박스를 돌려주는 가짜 YOLO. 받은 영상 크기와 호출 수를 기록한다."""
    def __init__(self, boxes):
        self.boxes, self.calls = boxes, []

    def detect(self, img):
        self.calls.append(img.shape[:2])
        return [Det(b, 0.9) for b in self.boxes]


# 진짜 모델 대신 가짜 YOLO 를 넣은 검출기를 만든다 (모델 파일 없이 흐름만 확인).
def yolo_detector(boxes):
    g = GaiterDetector(P)
    g.name, g.core = 'yolo', FakeYolo(boxes)
    return g


# 범위가 3개여도 YOLO 는 화면 전체에서 1번만 돌고, 중심이 범위 안인 각반만 한 번씩 남아야 한다.
def test_yolo_runs_once_on_full_image_and_keeps_centers_in_regions():
    a, b, far = (100, 400, 40, 50), (300, 410, 40, 50), (560, 100, 40, 50)
    g = yolo_detector([a, b, far])
    regions = [(80, 380, 100, 100), (280, 390, 100, 100), (90, 390, 120, 120)]   # 1, 3번은 겹침
    d = g.detect_regions(np.zeros((640, 640, 3), np.uint8), regions)
    assert g.core.calls == [(640, 640)]                       # 영역이 3개여도 화면 전체 1번
    assert [x.box for x in d] == [a, b]                       # 좌표 그대로, 겹쳐도 한 번만, 영역 밖 제외


# 발목을 못 찾아 살필 범위가 없으면 YOLO 를 돌리지 않아야 한다 (괜한 계산을 하지 않는다).
def test_yolo_no_regions_no_inference():
    g = yolo_detector([(100, 400, 40, 50)])
    assert g.detect_regions(np.zeros((640, 640, 3), np.uint8), []) == []
    assert g.core.calls == []  # 살필 범위가 없으면 모델도 부르지 않는다.


# 범위 경계에 걸친 각반도 중심이 안에 있으면 잘리지 않고 원래 크기 그대로 남아야 한다.
def test_yolo_box_crossing_region_edge_is_kept_whole():
    box = (150, 400, 60, 50)                                   # 중심 (180, 425), 영역 오른쪽 끝을 넘음
    g = yolo_detector([box])
    assert [x.box for x in g.detect_regions(np.zeros((640, 640, 3), np.uint8), [(100, 380, 100, 100)])] == [box]


# 너무 작은 상자, 너무 납작한 상자는 YOLO 가 찾아도 버려야 한다.
def test_yolo_area_and_aspect_filter():
    g = yolo_detector([(100, 400, 5, 5), (100, 400, 200, 20)])   # 면적 25 < 120, 가로세로 10 > 4.5
    assert g.detect(np.zeros((640, 640, 3), np.uint8)) == []


# 색 방식은 여러 범위를 한 번에 넘겨도 하나씩 따로 찾은 결과와 같아야 한다.
def test_color_regions_same_as_one_by_one():
    g, img = GaiterDetector(P), scene()
    regions = [(250, 350, 200, 150), (0, 0, 100, 100)]
    assert g.detect_regions(img, regions) == [d for r in regions for d in g.detect(img, r)]
