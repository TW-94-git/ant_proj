# 파일 역할: 비전 프로그램과 가상 로봇을 띄워 요청, 판독, 중복 호출, 취소, 종료 때 오가는 메시지를 확인하는 도구.
"""가짜 세계 + 검출/추종 노드를 띄워 시나리오를 확인한다. 이 PC 안에서만 통신한다 (실제 로봇에 영향 없음).
  source /opt/ros/jazzy/setup.bash && source ~/ant_proj/install/setup.bash && python3 src/ant_detection/tools/e2e_check.py
"""
import os
import signal
import subprocess
import sys
import time
from pathlib import Path

# 가상 로봇만 시험하도록 이 실행과 자식 프로세스에 별도 통신 영역과 로컬 탐색 범위를 적용한다.
# 여기서 받은 정지 명령은 시험 프로그램이 관측한 값이다. 실물 로봇의 정지 동작을 검증하지 않는다.
os.environ.update(ROS_DOMAIN_ID='77', ROS_AUTOMATIC_DISCOVERY_RANGE='LOCALHOST')
import rclpy  # noqa: E402
from ant_interfaces.action import FollowAndVerify  # noqa: E402
from ant_interfaces.msg import ArucoShotArray, BandCandidateArray  # noqa: E402
from geometry_msgs.msg import TwistStamped  # noqa: E402
from rclpy.action import ActionClient  # noqa: E402

HERE = Path(__file__).parent
rclpy.init()
node = rclpy.create_node('e2e', namespace='/robot4')
cli = ActionClient(node, FollowAndVerify, 'follow_and_verify')
cmds, bands, shots = [], [], []
band_t = []
node.create_subscription(TwistStamped, 'cmd_vel_nav', lambda m: cmds.append((time.time(), m)), 50)
node.create_subscription(BandCandidateArray, 'band_candidates', lambda m: (bands.append(m), band_t.append(time.time())),
                         rclpy.qos.qos_profile_sensor_data)
node.create_subscription(ArucoShotArray, 'aruco/shots', shots.append, 10)
fails = []


def spin(sec=0.0, until=lambda: False):
    t = time.time()
    while time.time() - t < sec and not until():
        rclpy.spin_once(node, timeout_sec=0.05)
    return until()


def run(cmd, log):
    return subprocess.Popen(cmd, stdout=log, stderr=subprocess.STDOUT, start_new_session=True)


def stop(p):
    if p.poll() is None:
        os.killpg(p.pid, signal.SIGINT)
        try:
            p.wait(8)
        except subprocess.TimeoutExpired:
            os.killpg(p.pid, signal.SIGKILL)
            print('  ! 강제 종료함')
            fails.append('shutdown')


def check(name, ok, info=''):
    print(('  OK   ' if ok else '  FAIL ') + name, info)
    if not ok:
        fails.append(name)


def goal(marker=7, mission='m1'):
    f = cli.send_goal_async(FollowAndVerify.Goal(mission_id=mission, marker_id=marker))
    spin(5, f.done)
    return f.result()


def result(h, sec):
    f = h.get_result_async()
    return f.result() if spin(sec, f.done) else None


def scenario(name, people, body, world_args=(), node_args=()):
    print(f'[{name}]')
    for x in (cmds, bands, shots, band_t):
        x.clear()
    with open(f'/tmp/ant_e2e_{os.getpid()}.log', 'w+') as log:
        w = run([sys.executable, str(HERE / 'fake_world.py'), '--ros-args', '-r', '__ns:=/robot4', '-p',
                 f'people:={[float(v) for v in people]}', *world_args], log)
        n = run(['ros2', 'launch', 'ant_detection', 'marker.launch.py', *node_args], log)
        try:
            check('노드 준비', cli.wait_for_server(40))
            spin(1)
            body(n)
        finally:
            stop(n)
            stop(w)
        log.seek(0)
        text = log.read()
        bad = [x for x in text.splitlines() if 'Traceback' in x or '오류' in x or 'Error' in x]
        check('로그에 오류 없음', not bad, bad[:3])
        if '-v' in sys.argv or bad:
            print(text)
    os.unlink(log.name)
    spin(1)


def expect(reason, sec=90, marker=7):
    def body(_):
        t = time.time()
        r = result(goal(marker), sec)
        check(f'결과 {reason}', bool(r) and r.result.reason == reason and r.result.success == (reason == 'ARRIVED'),
              f'{r.result.reason if r else None} {time.time() - t:.1f}s')
        spin(0.5)
        check('마지막 속도 0', cmds and cmds[-1][1].twist.linear.x == 0 and cmds[-1][1].twist.angular.z == 0)
        n = len(cmds)
        spin(1)
        check('끝난 뒤 발행 없음', len(cmds) == n)
        check('속도 한계', all(0 <= c.twist.linear.x <= 0.15 and abs(c.twist.angular.z) <= 0.6 for _, c in cmds))
    return body


# 작업 중 두 번째 요청을 거절하는지, 취소 뒤 멈추는지, 새 작업을 다시 받을 수 있는지 차례로 확인한다.
def cancel_and_busy(_):
    h = goal()
    spin(4)
    check('움직이는 중', cmds and cmds[-1][1].twist.linear.x > 0)
    check('처리 중 새 호출 거절', not goal(mission='m2').accepted)
    t = time.time()
    h.cancel_goal_async()
    r = result(h, 5)
    check('결과 CANCELED', bool(r) and r.result.reason == 'CANCELED' and r.status == 5, r and r.result)
    spin(0.3)
    last = max((ts for ts, c in cmds if c.twist.linear.x or c.twist.angular.z), default=t)
    check('취소 뒤 0.2초 안에 정지', last - t < 0.2, f'{last - t:.2f}s')
    r = result(goal(mission='m3'), 60)
    check('취소 뒤 다시 호출 가능', bool(r) and r.result.reason == 'ARRIVED')


def kill_mid(n):
    goal()
    spin(4)
    check('움직이는 중', cmds and cmds[-1][1].twist.linear.x > 0)
    os.killpg(n.pid, signal.SIGINT)
    spin(3)
    check('Ctrl+C 때 마지막 속도 0', cmds[-1][1].twist.linear.x == 0 and cmds[-1][1].twist.angular.z == 0)


scenario('호출자가 정면', [1.9, 0.1, 7], expect('ARRIVED'))
if shots:
    s = shots[0]
    check('사진 5장, 간격', len(s.shots) == 5, [round((b.stamp.sec - a.stamp.sec) + (b.stamp.nanosec - a.stamp.nanosec) * 1e-9, 2)
                                          for a, b in zip(s.shots, s.shots[1:])])
# 여기서 확인하는 속도는 가상 카메라의 15 Hz 기준이다. robot4 실측 영상 주기와는 별개다.
gap = max((b - a for a, b in zip(band_t, band_t[1:])), default=9)
hz = (len(band_t) - 1) / (band_t[-1] - band_t[0]) if len(band_t) > 1 else 0
check('영상 15 Hz 를 빠짐없이 처리', hz > 13 and gap < 0.3,
      f'{hz:.1f} Hz, 최대 간격 {gap:.2f}s, 처리 중앙값 {sorted(b.proc_time_ms for b in bands)[len(bands) // 2]:.1f} ms')
scenario('다른 사람 다음이 호출자', [1.9, 0.0, 3, 2.2, 1.3, 7], expect('ARRIVED'))
scenario('전부 다른 번호', [1.9, 0.0, 1, 0.5, 2.5, 2, -2.0, 0.5, 3], expect('WRONG_MARKER', 120))
scenario('아무도 없음', [-50.0, 0.0, 1], expect('NO_MARKER'))
scenario('ArUco 노드 응답 없음', [1.9, 0.0, 7], expect('NO_MARKER'), world_args=['-p', 'aruco:=false'])
scenario('취소, 중복 호출', [2.5, 0.0, 7], cancel_and_busy)
scenario('노드 강제 종료', [2.5, 0.0, 7], kill_mid)
print('\n실패:', fails or '없음')
sys.exit(bool(fails))
