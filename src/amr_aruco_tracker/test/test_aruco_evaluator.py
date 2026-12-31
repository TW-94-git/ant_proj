"""
test_aruco_evaluator.py
================================================================================
역할:
    ROS 2 토픽을 띄우지 않고 ArucoRoiEvaluator(순수 판독 로직)만 빠르게
    검증하는 pytest 단위 테스트 모음입니다.

테스트 대상 8개 케이스:
    1. 목표 ID(3) 검출 성공 + Early Exit 동작 확인
    2. 추종 대상(is_target_person=True) ROI에서 타 ID(7) 검출 -> OTHER_ID(2)
    3. 추종 대상(is_target_person=True) ROI에서 탈락 ID(5) 검출 -> OTHER_ID(2)
    4. 옆 사람(is_target_person=False) ROI의 타 ID(7) 무시 -> NOT_FOUND(3)
    5. 우선순위 검증: 앞 사진 타 ID(7) + 뒤 사진 목표 ID(3) -> TARGET_FOUND(1)
    6. 예외 처리: 빈 배열(shots=[], rois=[]) 및 깨진 JPEG 바이트 건너뛰기
    7. read_ids 중복 제거 + 연속 2회 호출 시 내부 상태 초기화 검증
    8. min_marker_px(20.0 px) 미만 초소형 노이즈 오인식 필터링 검증

실행 방법:
    pytest ~/ant_proj/src/amr_aruco_tracker/test/test_aruco_evaluator.py -v
================================================================================
"""

import sys
from pathlib import Path
from types import SimpleNamespace
from typing import List

import cv2
import numpy as np
import pytest

from amr_aruco_tracker.aruco_evaluator import (
    NOT_FOUND,
    OTHER_ID,
    TARGET_FOUND,
    ArucoRoiEvaluator,
)

sys.path.insert(0, str(Path(__file__).resolve().parent))
from test_helpers import make_synthetic_marker_jpeg


# ------------------------------------------------------------------------------
# 테스트용 가벼운 더미 메시지 생성 도우미 함수
# (ROS 2 ArucoShot/ArucoRoi와 똑같은 속성 이름 .rois, .image.data, .is_target_person 사용)
# ------------------------------------------------------------------------------
def make_blank_jpeg(size: int = 160) -> bytes:
    """마커가 없는 순수 흰색 이미지(JPEG q95) 바이트를 생성합니다."""
    blank = np.full((size, size), 255, dtype=np.uint8)
    ok, encoded = cv2.imencode(".jpg", blank, [int(cv2.IMWRITE_JPEG_QUALITY), 95])
    assert ok
    return encoded.tobytes()


def make_roi(jpeg_bytes: bytes, is_target_person: bool, idx: int = 0) -> SimpleNamespace:
    """ArucoRoi 구조를 흉내 내는 테스트용 객체를 만듭니다."""
    return SimpleNamespace(
        candidate_index=idx,
        roi=[0, 0, 160, 160],
        image=SimpleNamespace(data=jpeg_bytes),
        is_target_person=is_target_person,
    )


def make_shot(rois: List[SimpleNamespace]) -> SimpleNamespace:
    """ArucoShot 구조를 흉내 내는 테스트용 객체를 만듭니다."""
    return SimpleNamespace(rois=rois)


# ------------------------------------------------------------------------------
# pytest 픽스처: 모든 테스트에서 공통으로 쓸 판독기와 합성 JPEG q95 이미지
# ------------------------------------------------------------------------------
@pytest.fixture(scope="module")
def evaluator() -> ArucoRoiEvaluator:
    return ArucoRoiEvaluator()


@pytest.fixture(scope="module")
def imgs():
    return {
        "id3": make_synthetic_marker_jpeg(3),   # 목표 ID
        "id5": make_synthetic_marker_jpeg(5),   # 이미 탈락한 ID
        "id7": make_synthetic_marker_jpeg(7),   # 타인 ID
        "blank": make_blank_jpeg(),             # 마커 없음
        "broken": b"this_is_not_a_valid_jpeg",  # 깨진 JPEG 바이트
    }


def test_1_target_found_early_exit(evaluator: ArucoRoiEvaluator, imgs):
    """케이스 1: 목표 ID(3)가 1번이라도 검출되면 즉시 중단(Early Exit)하고 status=1 반환"""
    shots = [
        make_shot([
            make_roi(imgs["blank"], is_target_person=True, idx=0),
            make_roi(imgs["id3"], is_target_person=False, idx=1),  # 옆 사람 ROI여도 목표 ID면 성공!
        ]),
        make_shot([
            make_roi(imgs["id7"], is_target_person=True, idx=0),   # Early Exit 때문에 검사되면 안 됨
        ]),
    ]

    res = evaluator.evaluate_shots(shots=shots, target_marker_id=3, rejected_marker_ids=[5])

    assert res.status == TARGET_FOUND
    assert res.matched_count == 1
    assert res.read_ids == [3]
    # Early Exit 확인: 총 3개 ROI 중 앞의 2개만 검사하고 즉시 종료해야 함
    assert res.inspected_rois == 2
    assert 7 not in res.read_ids


def test_2_other_id_on_target_person(evaluator: ArucoRoiEvaluator, imgs):
    """케이스 2: 추종 대상 ROI(is_target_person=True)에서 타 ID(7) 검출 시 OTHER_ID(2)"""
    shots = [
        make_shot([make_roi(imgs["id7"], is_target_person=True)]),
        make_shot([make_roi(imgs["blank"], is_target_person=True)]),
    ]

    res = evaluator.evaluate_shots(shots=shots, target_marker_id=3, rejected_marker_ids=[5])

    assert res.status == OTHER_ID
    assert res.matched_count == 0
    assert res.read_ids == [7]


def test_3_rejected_id_on_target_person(evaluator: ArucoRoiEvaluator, imgs):
    """케이스 3: 추종 대상 ROI에서 이미 탈락한 ID(5) 검출 시 OTHER_ID(2)"""
    shots = [
        make_shot([make_roi(imgs["id5"], is_target_person=True)]),
    ]

    res = evaluator.evaluate_shots(shots=shots, target_marker_id=3, rejected_marker_ids=[5])

    assert res.status == OTHER_ID
    assert res.matched_count == 0
    assert res.read_ids == [5]


def test_4_bystander_other_id_ignored(evaluator: ArucoRoiEvaluator, imgs):
    """케이스 4: 옆 사람 ROI(is_target_person=False)에서만 타 ID(7)가 읽히면 무시 -> NOT_FOUND(3)"""
    shots = [
        make_shot([
            make_roi(imgs["blank"], is_target_person=True, idx=0),
            make_roi(imgs["id7"], is_target_person=False, idx=1),  # 무시되어야 함
        ]),
    ]

    res = evaluator.evaluate_shots(shots=shots, target_marker_id=3, rejected_marker_ids=[5])

    assert res.status == NOT_FOUND
    assert res.matched_count == 0
    assert res.read_ids == []
    assert res.bystander_ids == [7]


def test_5_priority_target_over_other(evaluator: ArucoRoiEvaluator, imgs):
    """케이스 5: 앞 사진에서 추종 대상 타 ID(7)가 먼저 나와도 뒤 사진에 목표 ID(3)가 있으면 TARGET_FOUND(1)"""
    shots = [
        make_shot([make_roi(imgs["id7"], is_target_person=True)]),   # other_id_found=True 기록됨
        make_shot([make_roi(imgs["blank"], is_target_person=True)]),
        make_shot([make_roi(imgs["id3"], is_target_person=True)]),   # 1순위이므로 성공!
    ]

    res = evaluator.evaluate_shots(shots=shots, target_marker_id=3, rejected_marker_ids=[5])

    assert res.status == TARGET_FOUND
    assert res.matched_count == 1
    assert res.read_ids == [3, 7]


def test_6_empty_and_corrupted_inputs(evaluator: ArucoRoiEvaluator, imgs):
    """케이스 6: 빈 배열(shots=[], rois=[]) 및 깨진 JPEG가 섞여도 에러 없이 정상 처리"""
    # 6-1) 빈 shots
    res_empty_shots = evaluator.evaluate_shots(shots=[], target_marker_id=3)
    assert res_empty_shots.status == NOT_FOUND
    assert res_empty_shots.matched_count == 0
    assert res_empty_shots.read_ids == []

    # 6-2) 빈 rois
    res_empty_rois = evaluator.evaluate_shots(shots=[make_shot([])], target_marker_id=3)
    assert res_empty_rois.status == NOT_FOUND
    assert res_empty_rois.read_ids == []

    # 6-3) 깨진 JPEG + 정상 목표 ID(3) 혼합 -> 경고만 남기고 건너뛴 뒤 정상 판독
    warnings: List[str] = []
    shots = [
        make_shot([
            make_roi(imgs["broken"], is_target_person=True, idx=0),
            make_roi(imgs["id3"], is_target_person=True, idx=1),
        ]),
    ]
    res_mixed = evaluator.evaluate_shots(
        shots=shots,
        target_marker_id=3,
        warn_fn=warnings.append,
    )
    assert res_mixed.status == TARGET_FOUND
    assert len(warnings) == 1


def test_7_dedup_and_state_reset_across_calls(evaluator: ArucoRoiEvaluator, imgs):
    """케이스 7: read_ids 중복 제거 + 연속 2회 호출 시 이전 상태가 남지 않는지 검증"""
    # 1회차: 5장 모두에서 타 ID(7) 검출 -> OTHER_ID(2), read_ids는 [7] 한 개만 남아야 함
    shots_call1 = [
        make_shot([make_roi(imgs["id7"], is_target_person=True)]) for _ in range(5)
    ]
    res1 = evaluator.evaluate_shots(shots=shots_call1, target_marker_id=3, rejected_marker_ids=[5])
    assert res1.status == OTHER_ID
    assert res1.read_ids == [7]

    # 2회차: 마커 없음 -> 이전 호출의 other_id_found=True 나 read_ids=[7]이 절대 남으면 안 됨
    shots_call2 = [
        make_shot([make_roi(imgs["blank"], is_target_person=True)]) for _ in range(5)
    ]
    res2 = evaluator.evaluate_shots(shots=shots_call2, target_marker_id=3, rejected_marker_ids=[5])
    assert res2.status == NOT_FOUND
    assert res2.matched_count == 0
    assert res2.read_ids == []


def test_8_min_marker_px_filter(evaluator: ArucoRoiEvaluator):
    """케이스 8: min_marker_px(20px) 미만의 초소형 마커(노이즈 오인식)는 무시되는지 검증"""
    # 12px 초소형 마커 생성 (실측 오인식 ID=24 6.7px 상황 재현)
    tiny_id7 = make_synthetic_marker_jpeg(7, marker_size_px=12, border_px=20)
    shots_tiny = [make_shot([make_roi(tiny_id7, is_target_person=True)])]

    res_tiny = evaluator.evaluate_shots(shots=shots_tiny, target_marker_id=3, rejected_marker_ids=[5])
    assert res_tiny.status == NOT_FOUND
    assert res_tiny.read_ids == []

    # 정상 크기(40px) 마커는 그대로 통과해야 함
    normal_id3 = make_synthetic_marker_jpeg(3, marker_size_px=40, border_px=20)
    shots_normal = [make_shot([make_roi(normal_id3, is_target_person=True)])]

    res_normal = evaluator.evaluate_shots(shots=shots_normal, target_marker_id=3, rejected_marker_ids=[5])
    assert res_normal.status == TARGET_FOUND
    assert res_normal.read_ids == [3]
