# 파일 역할: 가상의 사람과 로봇을 사용해 접근·정지·재탐색·촬영·판독 결과 처리를 확인하는 테스트.
import math
import os
import sys

sys.path[:0] = [os.path.dirname(__file__), os.path.dirname(os.path.dirname(__file__))]
import ant_detection as F  # noqa: E402
from sim import Person, Sim  # noqa: E402


# 전진이나 회전 명령이 0 이 아니었던 순간만 골라낸다 (로봇이 움직였는지 확인용).
def moving(s):
    return [x for x in s.trace if x[2] or x[3]]


# 가상의 사람 위치와 판독 결과를 주고, 요청한 사람에게 도착하는 과정과 속도 상한을 확인한다.
def test_caller_in_front():
    s = Sim([Person(1.9, 0.1, 7)], 7)
    assert s.run() == F.ARRIVED
    assert 0.9 < s.dist(s.people[0]) < 1.25          # 48 px 근처에서 정지
    assert s.vmax <= 0.15 and s.vmin >= 0 and s.wmax <= 0.6
    assert s.t < 25 and s.sets == [1] and s.odom_time == 0


# 정지한 뒤 촬영하고 판독을 기다리는 동안 전진·회전 명령이 모두 0이어야 한다.
def test_no_motion_while_capturing():
    s = Sim([Person(1.9, 0.1, 7)], 7)
    s.run()
    assert all(v == 0 and w == 0 for _, st, v, w in s.trace if st in ('STOP', 'CAPTURE', 'WAIT_RESULT'))
    cap = next(t for t, st, *_ in s.trace if st == 'CAPTURE') - next(t for t, st, *_ in s.trace if st == 'STOP')
    assert cap >= 0.5


# 앞사람(3번)은 아니고 옆 사람(7번)이 호출자일 때: 3번을 제외하고 7번에게 도착해야 한다.
def test_second_person_is_caller():
    s = Sim([Person(1.9, 0.0, 3), Person(2.2, 1.3, 7)], 7)
    assert s.run() == F.ARRIVED
    assert s.dist(s.people[1]) < 1.6 and s.f.rejected_ids == [3]


# 호출자가 로봇 뒤에 있을 때: 처음엔 안 보이므로 제자리에서 돌며 찾아 도착해야 한다.
def test_caller_behind_found_by_rotation():
    s = Sim([Person(-2.0, 0.3, 7)], 7)
    assert s.run() == F.ARRIVED
    assert 'SCAN' in s.states() and s.odom_time > 0


# 아무도 없을 때: 한 바퀴만 돌고 NO_MARKER 로 끝나야 한다 (계속 돌지 않는다).
def test_nobody():
    s = Sim([], 7)
    assert s.run() == F.NO_MARKER
    assert abs(s.th - 2 * math.pi) < 0.15 and s.t < 20


# 4명 모두 다른 번호일 때: 3명까지만 확인하고 WRONG_MARKER 로 끝나야 한다.
def test_all_others_stops_after_three():
    s = Sim([Person(1.9, 0, 1), Person(0.5, 2.5, 2), Person(-2, 0.5, 3), Person(0, -2.5, 4)], 7)
    assert s.run() == F.WRONG_MARKER
    assert s.f.checked == 3 and len(s.f.rejected_ids) >= 3 and s.t < 250


# 다른 번호인 사람 1명뿐일 때: 같은 사람을 다시 확인하지 않고 WRONG_MARKER 로 끝나야 한다.
def test_one_other_only():
    s = Sim([Person(1.9, 0, 1)], 7)
    assert s.run() == F.WRONG_MARKER
    assert s.f.checked == 1                          # 같은 사람을 다시 확인하지 않는다


# 번호를 읽지 못한 경우에는 한 번만 더 촬영하고, 두 번째도 실패하면 다음 후보로 넘어간다.
def test_unreadable_retakes_once():
    s = Sim([Person(1.9, 0, 7, readable=False)], 7)
    assert s.run() == F.NO_MARKER
    assert s.sets == [1, 2]


# 판독 노드가 꺼져 답이 안 올 때: 2초 기다리고 한 번 더 찍은 뒤 NO_MARKER 로 끝나야 한다 (무한정 기다리지 않는다).
def test_aruco_node_down():
    s = Sim([Person(1.9, 0, 7)], 7, aruco=False)
    assert s.run() == F.NO_MARKER
    assert s.sets == [1, 2]


# 따라가던 사람이 4초 뒤 사라질 때: 기다림 → 한쪽 → 반대쪽 다시 찾기를 거쳐 MARKER_LOST 로 끝나야 한다.
def test_lost_then_marker_lost():
    s = Sim([Person(1.9, 0.2, 7, visible=lambda t: t < 4)], 7)
    assert s.run() == F.MARKER_LOST
    assert s.states().count('LOST_SEARCH') == 2 and s.odom_time > 0  # 두 번 다시 찾고, 돌 때 방향 정보를 쓰는 시나리오다.


# 3~5초 사이 잠깐 가려질 때: 멈춰 기다리다 다시 보이면 돌지 않고 이어서 따라가야 한다.
def test_short_occlusion_recovers():
    s = Sim([Person(1.9, 0.0, 7, visible=lambda t: not 3 < t < 5)], 7)
    assert s.run() == F.ARRIVED
    assert 'LOST_WAIT' in s.states() and 'LOST_SEARCH' not in s.states()


# 영상이 중간에 끊기거나 처음부터 오지 않을 때와, 로봇 방향을 알 수 없을 때의 반응을 각각 확인한다.
def test_camera_freeze_stops_robot():
    s = Sim([Person(1.9, 0.0, 7)], 7, camera=lambda t: t < 3)
    assert s.run() == F.MARKER_LOST
    assert max(t for t, *_ in moving(s)) < 3.7        # 0.5초 안에 멈추고 다시 움직이지 않는다


# 처음부터 영상이 안 올 때: 움직이지 않고 3초 뒤 중단(빈 결과)으로 끝나야 한다.
def test_no_camera_at_all():
    s = Sim([Person(1.9, 0.0, 7)], 7, camera=lambda t: False)
    assert s.run() == ''                             # 빈 reason = 액션 중단(ABORTED)
    assert s.f.state == 'DONE' and not moving(s) and 3.0 < s.t < 3.2


# 로봇 방향 정보가 없을 때: 몇 도 돌았는지 모르므로 회전하지 않아야 한다.
def test_no_odom_does_not_rotate():
    s = Sim([], 7, odom=False)
    assert s.run() == F.NO_MARKER
    assert not moving(s)


# 사람이 로봇보다 빨리(0.3 m/s) 멀어질 때: 끝없이 따라가지 않고 120초 안에 포기해야 한다.
def test_walking_away_is_dropped():
    s = Sim([Person(1.9, 0.0, 7, speed=(0.3, 0))], 7)
    assert s.run() in (F.NO_MARKER, F.MARKER_LOST)
    assert s.t < 120


def test_small_gaiter_stalls_and_captures():
    """더 다가갈 수 없어 40~48 px 에 머물면 3초 뒤 그 자리에서 찍는다."""
    f = F.Follower()
    f.start(0.0, 7)
    t, st = 0.0, None
    while f.state in ('SELECT', 'FOLLOW') and t < 20:
        t += 0.066
        f.on_frame(t, [F.Det((300, 380, 48, 44), 0.9)], 514, 320)
        f.tick(t)
    assert f.state == 'STOP' and 3.0 <= t < 4.5


# 각반 크기가 계속 그대로일 때: 30초 동안 안 가까워지면 이 사람을 포기해야 한다.
def test_no_progress_30s():
    f = F.Follower()
    f.start(0.0, 7)
    t = 0.0
    while f.checked == 0 and t < 70:
        t += 0.066
        f.on_frame(t, [F.Det((305, 380, 30, 30), 0.9)], 514, 320)
        f.tick(t)
    assert 29.5 < t < 32


# 조금씩 커지지만 정지 기준에 못 미칠 때: 한 사람에게 60초 넘게 쓰지 않아야 한다.
def test_person_cap_60s():
    f = F.Follower(dict(follow_stop_px=200.0, follow_slow_px=150.0))
    f.start(0.0, 7)
    t = 0.0
    while f.checked == 0 and t < 90:
        t += 0.066
        f.on_frame(t, [F.Det((305, 380, 30, int(20 + t)), 0.9)], 514, 320)
        f.tick(t)
    assert 59.5 < t < 62


# 판독 쪽이 목표 번호를 읽었다고 답하면 ARRIVED 여야 한다.
def test_target_found_is_arrived():
    s = Sim([Person(1.9, 0, 7)], 7, aruco=False)
    while s.f.state != 'WAIT_RESULT':
        s.run(limit=s.t + 0.05)
    s.f.on_result(s.t, 1, F.TARGET_FOUND, [7])
    assert s.f.reason == F.ARRIVED


# 멈춘 뒤 영상이 안 와 사진을 못 찍을 때: 3초 뒤 한 번 다시 찍고, 또 실패하면 이 사람을 넘긴다.
def test_capture_without_camera_retakes_then_rejects():
    f = F.Follower()
    f.start(0.0, 7)
    f.on_frame(0.0, [F.Det((300, 380, 50, 50), 0.9)], 514, 320)
    f._go('STOP', 0.0)
    t, sets = 0.0, []
    while f.checked == 0 and t < 20:
        t += 0.05
        f.tick(t)
        if f.state == 'CAPTURE' and f.person.shot_set not in sets:
            sets.append(f.person.shot_set)
    assert sets == [1, 2]


# 다시 찾는 중 크기가 3배인 각반이 보이면 다른 사람이라 무시하고, 비슷한 크기의 각반을 따라가야 한다.
def test_lost_search_does_not_take_other_size():
    f = F.Follower()
    f.start(0.0, 7)
    f.on_frame(0.0, [F.Det((300, 380, 30, 30), 0.9)], 514, 320)
    f._start_lost_search(1.0)
    f.on_frame(1.1, [F.Det((500, 380, 90, 90), 0.9)], 514, 320)
    assert f.state == 'LOST_SEARCH'
    f.on_frame(1.2, [F.Det((500, 380, 90, 90), 0.9), F.Det((200, 380, 32, 32), 0.9)], 514, 320)
    assert f.state == 'FOLLOW' and f.person.box[3] == 32


# 테스트 준비: 각반 하나를 고르고 따라가기 시작한 상태를 만든다.
def following(box=(300, 380, 30, 30)):
    f = F.Follower()
    f.start(0.0, 7)
    f.on_frame(0.0, [F.Det(box, 0.9)], 514, 320)
    return f


# 다시 찾는 중 마지막 방향에서 0.60 rad(34°) 떨어진 각반은 무시하고, 0.45 rad(26°)면 같은 사람으로 따라가야 한다.
def test_lost_search_ignores_beyond_30_degrees():
    f = following()
    last = f.person.heading_at_seen + f.person.bearing
    f._start_lost_search(1.0)
    f.heading = last - 0.60                          # 화면 가운데(u=320)가 마지막 방향에서 0.60 rad
    f.on_frame(1.1, [F.Det((305, 380, 30, 30), 0.9)], 514, 320)
    assert f.state == 'LOST_SEARCH'
    f.heading = last - 0.45
    f.on_frame(1.2, [F.Det((305, 380, 30, 30), 0.9)], 514, 320)
    assert f.state == 'FOLLOW'


def test_wait_after_turn_compares_turned_position():
    """0.52 rad 돌고 난 뒤, 옛 화면 위치에 있는 사람은 다른 사람이다."""
    f = following()
    f.heading = 0.52
    f._go('LOST_WAIT', 1.0)
    f.on_frame(1.1, [F.Det((300, 380, 30, 30), 0.9)], 514, 320)
    assert f.state == 'LOST_WAIT'
    f.on_frame(1.2, [F.Det((585, 380, 30, 30), 0.9)], 514, 320)
    assert f.state == 'FOLLOW'


# 왼쪽 탐색 끝에서 반대쪽 탐색을 시작하면 그 사이 각도를 돌아야 한다.
# 두 번째 탐색 중 마지막 각반 방향과 가까운 후보가 나타나면 따라가기를 다시 시작한다.
def test_lost_search_sweeps_both_sides_within_30_deg():
    f = following((150, 380, 30, 30))                # 왼쪽에서 놓침
    last = f.person.heading_at_seen + f.person.bearing
    f._start_lost_search(1.0)
    assert f.rot.direction == 1 and abs(f.rot.goal - 0.52) < 1e-6  # 정면에서 왼쪽으로 약 30도가 첫 목표다.
    f.heading = 0.52
    f._lost_failed(3.0)                              # 1회차 실패 -> lost_fail=1
    f._start_lost_search(6.0)
    assert f.rot.direction == -1 and abs(f.rot.goal - 1.04) < 1e-6   # +30° -> -30° 반대쪽 탐색
    f.heading = last - 0.35                          # 반대쪽 ±30° 안에서 재발견
    f.on_frame(6.5, [F.Det((305, 380, 30, 30), 0.9)], 514, 320)
    assert f.state == 'FOLLOW'


# 설정을 잘못 넣어(느린 속도 음수) 후진 값이 나오거나 계산이 깨져도, 후진·비정상 값은 보내지 않아야 한다.
def test_velocity_clamped_non_negative_and_finite():
    f = F.Follower(dict(follow_max_vel=0.15, follow_slow_vel=-0.1))
    f.start(0.0, 7)
    f.on_frame(0.0, [F.Det((300, 380, 44, 44), 0.9)], 514, 320)
    v, w = f.tick(0.05)
    assert v >= 0.0 and math.isfinite(v) and math.isfinite(w)
    f.heading = float('nan')
    v, w = f.tick(0.10)
    assert (v, w) == (0.0, 0.0)  # 계산값이 깨져도 전진과 회전을 같이 멈춘다.


# 촬영 중에도 각반 위치를 갱신해서, 탈락시킬 때 마지막으로 본 방향이 기록돼야 한다.
def test_direction_updated_while_capturing():
    f = following((300, 380, 48, 48))
    f._begin_capture(1.0, 'test')
    f.on_frame(1.0, [F.Det((350, 380, 48, 48), 0.9)], 514, 320)
    f._reject(2.0, 'test')
    assert abs(f.rejected_dirs[0] - F.bearing(374, 514, 320)) < 1e-6


# 처음에 아무도 안 보여도 바로 돌지 않고 0.5초 기다린 뒤 둘러보기를 시작해야 한다.
def test_empty_view_waits_half_second_before_scan():
    f = F.Follower()
    f.start(0.0, 7)
    f.on_frame(0.1, [], 514, 320)
    f.on_frame(0.4, [], 514, 320)
    assert f.state == 'SELECT'
    f.on_frame(0.61, [], 514, 320)
    assert f.state == 'SCAN'


# 현재 기다리는 사진과 다른 차수의 판독 답변이 늦게 와도 작업을 완료 처리하지 않아야 한다.
def test_late_result_ignored():
    s = Sim([Person(1.9, 0, 7)], 7)
    s.run(limit=2.0)
    assert not s.f.on_result(s.t, 1, F.TARGET_FOUND, [7]) and s.f.active


# 앞사람(3번) 옆에 호출자(7번)가 함께 찍힐 때: 사진 어디서든 7번이 읽히면 도착으로 처리해야 한다.
def test_neighbour_id_does_not_reject_but_target_anywhere_succeeds():
    s = Sim([Person(1.9, 0, 3), Person(1.95, 0.55, 7)], 7)
    assert s.run() == F.ARRIVED


# 따라간 사람은 마커가 안 읽히고 옆 사람(3번) 마커만 읽힌 경우(NOT_FOUND): 탈락 번호에 넣지 않고 NO_MARKER 여야 한다.
def test_neighbour_id_on_unreadable_target_stays_no_marker():
    s = Sim([Person(1.9, 0.0, 5, readable=False), Person(1.95, 0.55, 3, readable=True)], 7,
            params=dict(follow_max_people=1))
    assert s.run() == F.NO_MARKER
    assert s.sets == [1, 2] and s.f.rejected_ids == []


def test_worst_case_within_action_limit():
    """3명 모두 60초를 채우고 매번 끝까지 돌아도 태호님 제한 270초 안."""
    p = F.FOLLOW_DEFAULTS
    judge = p['follow_settle_s'] + 2 * (p['shot_count'] * p['shot_interval_s'] + p['result_wait_s'])
    scan = p['scan_rad'] / p['scan_ang_vel']
    assert p['follow_max_people'] * (p['follow_person_s'] + judge + scan) < 270
