# 파일 역할: 추종 판단을 시험할 가상 카메라·사람·로봇과 판독 응답을 제공하는 테스트 도우미.
"""시험용 2차원 가상 세계: 로봇, 사람(각반 2개), ArUco 판독을 흉내 낸다. 검출 정확도 시험이 아니라 흐름 시험용."""
import math

from ant_detection import Det, Follower, wrap

# 가상 카메라의 화면 기준이다. 테스트의 정지 거리와 판독 거리를 실제 로봇의 측정값으로 해석하면 안 된다.
FX, CX, GAITER_H, LEG = 514.0, 320.0, 0.10, 0.12


# 가상 사람: 위치(x, y m), 마커 번호, 걷는 속도, 언제 보이는지, 번호를 읽을 수 있는지, 각반 높이(m).
class Person:
    def __init__(self, x, y, pid, speed=(0, 0), visible=lambda t: True, readable=True, height=GAITER_H):
        self.x, self.y, self.id, self.speed = x, y, pid, speed
        self.visible, self.readable, self.height = visible, readable, height


# 가상 세계: 로봇을 0.05초씩 움직이며 카메라 영상(10장/초)·방향 정보·판독 답을 흉내 낸다.
# aruco=False 면 판독 노드가 꺼진 상황, odom=False 면 방향 정보가 없는 상황, camera 는 영상이 오는 시간대.
class Sim:
    def __init__(self, people, marker_id, params=None, aruco=True, delay=0.1, odom=True, camera=lambda t: True):
        self.people, self.aruco, self.delay, self.odom, self.camera = people, aruco, delay, odom, camera
        self.f = Follower(params)
        self.t, self.x, self.y, self.th = 0.0, 0.0, 0.0, 0.0
        self.pending, self.shots, self.sets, self.vmax, self.vmin, self.wmax = None, [], [], 0.0, 0.0, 0.0
        self.odom_time, self.owner = 0.0, {}
        self.f.start(0.0, marker_id)
        self.first_reads, self.trace = {}, []
        self.n = 0                                       # 카메라 주기 계산용 (run 을 여러 번 나눠 불러도 이어짐)

    # 로봇 카메라에 보이는 각반 상자들. 좌우 75° 안, 20 cm 보다 먼 사람만 보이고, 한 사람당 다리 2개(좌우 12 cm)를 그린다.
    def view(self):
        dets, self.owner = [], {}
        for p in self.people:
            if not p.visible(self.t):
                continue
            dx, dy = p.x - self.x, p.y - self.y
            r, b = math.hypot(dx, dy), wrap(math.atan2(dy, dx) - self.th)
            if r < 0.2 or abs(b) > math.radians(75):
                continue
            z, side = r * math.cos(b), r * math.sin(b)
            for s in (-LEG, LEG):
                u, h = CX - FX * (side + s) / z, FX * p.height / z
                if 0 < u < 640:
                    d = Det((round(u - 0.55 * h), round(400 - h / 2), round(1.1 * h), round(h)), 0.9)
                    dets.append(d)
                    self.owner[d.box] = p
        return dets

    def dist(self, p):
        return math.hypot(p.x - self.x, p.y - self.y)

    # 테스트에서 정한 거리 안이고 번호를 읽을 수 있게 만든 사람에게만 가짜 판독 결과를 준다.
    def judge(self, shots, rejected):
        """태원님 판정 순서: 목표 -> 추종 대상의 다른 번호 -> 미검출."""
        read, other = [], False
        for rois in shots:
            for person, is_target in rois:
                if not person.readable or self.dist(person) > 1.6:
                    continue
                if person.id not in read:
                    read.append(person.id)
                if person.id == self.f.marker_id:
                    return 1, read
                other |= is_target
        return (2 if other else 3), read

    # 판단이 끝나거나 limit 초가 될 때까지 시뮬레이션을 돌리고 결과(reason)를 돌려준다.
    def run(self, limit=400.0, cancel_at=None):
        dt = 0.05
        while self.f.active and self.t < limit:
            self.t += dt
            self.n += 1
            for p in self.people:
                p.x, p.y = p.x + p.speed[0] * dt, p.y + p.speed[1] * dt
            if self.camera(self.t) and self.n % 2 == 0:          # 10 Hz (실측 9~10)
                dets = self.view()
                out = self.f.on_frame(self.t, dets, FX, CX)
                if out.rois is not None:
                    if out.first:
                        self.shots = []
                    self.shots.append([(self.owner[dets[i].box], tgt) for i, _, tgt in out.rois])
                if out.last:
                    assert len(self.shots) == 5
                    self.sets.append(self.f.person.shot_set)
                    if self.aruco:
                        self.pending = (self.t + self.delay, self.f.person.shot_set,
                                        *self.judge(self.shots, self.f.rejected_ids))
            if self.pending and self.t >= self.pending[0]:
                _, s, status, read = self.pending
                self.pending = None
                self.f.on_result(self.t, s, status, read)
            use = self.f.wants_odom and self.odom
            self.odom_time += dt * use
            v, w = self.f.tick(self.t, wrap(self.th) if use else None)
            self.vmax, self.vmin, self.wmax = max(self.vmax, v), min(self.vmin, v), max(self.wmax, abs(w))
            self.trace.append((self.t, self.f.state, v, w))
            self.th += w * dt
            self.x += v * math.cos(self.th) * dt
            self.y += v * math.sin(self.th) * dt
        return self.f.reason

    # 거쳐 간 단계 이름 목록 (예: 'LOST_SEARCH' 가 몇 번 나왔는지 확인용).
    def states(self):
        return [b for _, _, b, _ in self.f.log]
