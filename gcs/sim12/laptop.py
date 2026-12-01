"""노트북 계층 (sim12 Task 5): 편대마다 하나. A* 경로, PathFollower, consensus, op 3 움직이는 목표.

모든 계산은 사용자 좌표. 태그에 보낼 때만 world.user_to_map 으로 지도 좌표로 바꾼다.
노트북이 아는 위치 = 태그가 보낸 TGOTO 의 (x, y). 각 메시지는 ble_loss 확률로 버린다 (처음에는 시동 자리).
ble_loss 0.46 의 출처: fcl.h v3.5 주석 "11-29: 답의 46 % 가 노트북에 못 닿았다" (11-29 3호기 비행 분석, 명령은 다 왔다).
"""
import math

import numpy as np

from swarm.collision_avoidance import Deadlock
from swarm.formation_control import PathFollower, formation_vel
from swarm.path_planning import inflate, plan
from ._tag import tm
from .world import R_A, map_to_user, user_to_map

# 펌웨어 op 3 은 벽에서 R_a + zeta_w 안쪽의 목표를 거절한다 (fcl.c case 3, TGD_FENCE). 명세의 R_a + 0.05 는 그래서 안 맞아서 0.55 로 둔다.
ZETA_W = tm.ROOM_PARAMS[8]        # TT-D-ERG zeta_w 0.3 m
MARGIN = R_A + ZETA_W          # 벽·장애물 여유 (목표 검사와 투영 모두): 0.55 m
RES = 0.2                      # A* 격자 간격 (m)
RESEND_M = 0.01                # 이만큼 넘게 움직였을 때만 op 3 을 다시 보낸다 (펌웨어 case 3 은 받을 때마다 도착 판정을 지움)
CLEAR_OBS = 0.5                # A* 장애물 부풀림 = 가장 먼 자리 + 이 값 (가정)


def why_outside(world, p, r_a):
    """벽 규칙 (구역 안쪽 r_a) 과 장애물 규칙 (반지름 + r_a 밖) 을 어기면 이유, 통과하면 None."""
    xmin, xmax, ymin, ymax = world.fence_user
    x, y = p
    if not (xmin + r_a <= x <= xmax - r_a and ymin + r_a <= y <= ymax - r_a):
        return "목표가 비행 구역 밖입니다"
    for ox, oy, r in world.obstacles:
        if math.hypot(x - ox, y - oy) < r + r_a:
            return "목표가 장애물 안입니다"
    return None


def is_inside(world, p, r_a):
    return why_outside(world, p, r_a) is None


def project_inside(world, p, r_a):
    """구역 직사각형으로 자르고, 장애물 원 안이면 바깥 반지름 방향으로 민다 (한 번)."""
    xmin, xmax, ymin, ymax = world.fence_user
    x = min(max(p[0], xmin + r_a), xmax - r_a)
    y = min(max(p[1], ymin + r_a), ymax - r_a)
    for ox, oy, r in world.obstacles:
        big = r + r_a + 1e-3
        d = math.hypot(x - ox, y - oy)
        if d < big:
            if d < 1e-9:
                x, y = ox + big, oy
            else:
                x, y = ox + (x - ox) * big / d, oy + (y - oy) * big / d
    return (x, y)


def goal_area(world, slots):
    """편대 중심 목표가 받아들여지는 직사각형 [xmin, xmax, ymin, ymax]: 구역을 (가장 먼 슬롯 반경 + MARGIN) 만큼 줄인 것.
    A* 격자의 벽 띠와 같은 폭이라서 중심이 이 안이면 슬롯이 벽 MARGIN 안으로 들어가지 않는다."""
    b = max(math.hypot(sx, sy) for sx, sy in slots) + MARGIN
    xmin, xmax, ymin, ymax = world.fence_user
    return [xmin + b, xmax - b, ymin + b, ymax - b]


def _grid(world, res, inflate_m, band=MARGIN):
    """구역 직사각형 격자 (행 = y, 열 = x, 원점 = 구역 왼쪽 아래). 장애물 원만 inflate_m 부풀리고, 벽 띠 (폭 band) 는 그대로 막는다.
    경로는 편대 중심이 지나므로 band = 가장 먼 슬롯 반경 + MARGIN 을 넣는다."""
    xmin, xmax, ymin, ymax = world.fence_user
    ncol = int(math.ceil((xmax - xmin) / res)) + 1
    nrow = int(math.ceil((ymax - ymin) / res)) + 1
    X, Y = np.meshgrid(np.arange(ncol) * res + xmin, np.arange(nrow) * res + ymin)
    obs = np.zeros((nrow, ncol), bool)
    for ox, oy, r in world.obstacles:
        obs |= np.hypot(X - ox, Y - oy) < r
    if obs.any():
        obs = inflate(obs, int(math.ceil(inflate_m / res)))
    wall = (X < xmin + band) | (X > xmax - band) | (Y < ymin + band) | (Y > ymax - band)
    return obs | wall


class FormationLaptop:
    def __init__(self, drones, slots_user, world, rng, starts_user, ble_loss=0.46, k_f=0.5, k_g=0.6,
                 reach=0.3, t_look=1.0, rate_hz=5.0, vmax=0.5, res=RES, deadlock=True):
        self.drones = drones
        self.slots = [tuple(s) for s in slots_user]
        self.world, self.rng = world, rng
        self.ble_loss, self.k_f, self.k_g, self.reach = ble_loss, k_f, k_g, reach
        self.t_look, self.vmax, self.res = t_look, vmax, res
        self.period_ms = 1000.0 / rate_hz
        self.inflate_m = max(math.hypot(sx, sy) for sx, sy in self.slots) + CLEAR_OBS
        self.p = [tuple(s) for s in starts_user]          # 노트북이 아는 위치 (사용자 좌표)
        self._seen = [0] * len(drones)                    # 드론별로 이미 읽은 ble 개수
        self._last_ms = None
        self.prev = [None] * len(drones)                  # 마지막으로 계산한 목표 (사용자 좌표, 이동 한계용)
        self.accepted = [None] * len(drones)              # 태그가 받은 마지막 목표 (거절되면 None)
        self.goal_user = None
        self.path_user = []
        self.pf = None
        self.fixed = None                                 # 드론마다 고정 목표 (goto_each). 있으면 경로 모드는 꺼진다
        self.goto_ms = 0
        self.c_ref_user = None
        self.rejects = []                                 # (ms, 드론 번호, 거절 이유)
        self.goal_log = []                                # (ms, [목표 ...], 고정 목표 여부)
        # 교착 풀기: 시뮬레이션 노트북 규칙 (실기 노트북은 3 s 뒤 경고만 한다, n6_goto.py TTD_STUCK_S).
        # hold 3 s = TTD_STUCK_S = 펌웨어 ttd_frozen. 나머지는 swarm/collision_avoidance.py Deadlock 기본 계열 값 (far 는 reach 와 같다)
        self.deadlock = deadlock
        self.dl = [Deadlock(hold=3.0, escape=2.0, angle_deg=60.0, v_min=0.05, far=reach) for _ in drones]
        self.v = [None] * len(drones)                     # TGOTO 의 속도 (사용자 좌표). 아직 못 받았으면 None
        self.escapes = []                                 # (ms, 드론 번호)

    def center(self):
        n = len(self.p)
        return (sum(q[0] for q in self.p) / n, sum(q[1] for q in self.p) / n)

    @property
    def finals_user(self):
        if self.fixed is not None:
            return list(self.fixed)
        if self.goal_user is None:
            return None
        return [(self.goal_user[0] + sx, self.goal_user[1] + sy) for sx, sy in self.slots]

    def final_ms(self, since=None, until=None):
        """마지막 목표 (경로 끝, 또는 고정 목표) 를 처음 보낸 시각. 경로 중간 목표의 도착은 세지 않으려고 쓴다. 없으면 None."""
        since = self.goto_ms if since is None else since
        for ms, _, fin in self.goal_log:
            if ms >= since and fin and (until is None or ms < until):
                return ms
        return None

    def arrivals(self, since=None, until=None):
        """드론마다 final_ms 이후 첫 ttd_arrived 시각 (ms). 못 찍었으면 None. 목표를 보낸 적이 없으면 모두 None."""
        fm = self.final_ms(since, until)
        out = []
        for d in self.drones:
            ev = [e[0] for e in d.ev("ttd_arrived", fm)] if fm is not None else []
            ev = [t for t in ev if until is None or t < until]
            out.append(ev[0] if ev else None)
        return out

    @property
    def arrived(self):
        if self.fixed is None and (self.goal_user is None or not self.pf.done(self.center())):
            return False
        return all(a is not None for a in self.arrivals())

    def plan(self, x, y):
        """목표 (x, y) 의 6개 최종 목표를 검사하고 A* 경로를 만든다. (이유 또는 None, 경로)"""
        for q in [(x + sx, y + sy) for sx, sy in self.slots]:
            why = why_outside(self.world, q, MARGIN)
            if why:
                return why, None
        gx0, gx1, gy0, gy1 = goal_area(self.world, self.slots)
        if not (gx0 <= x <= gx1 and gy0 <= y <= gy1):
            return "목표가 비행 구역 밖입니다 (편대가 벽에 닿습니다)", None
        xmin, _, ymin, _ = self.world.fence_user
        c = self.center()
        path = plan(_grid(self.world, self.res, self.inflate_m, gx0 - xmin), self.res, (c[0] - xmin, c[1] - ymin),
                    (x - xmin, y - ymin))
        if path is None:
            return "경로가 없습니다", None
        pts = [(px + xmin, py + ymin) for px, py in path]
        pts[-1] = (x, y)                                  # 마지막 경유점은 정확한 목표
        return None, pts

    def commit(self, path, goal):
        self.fixed = None
        self.goal_user = tuple(goal)
        self.path_user = path
        self.pf = PathFollower(path, reach=self.reach)
        self.goto_ms = self.drones[0].now

    def goto(self, x, y):
        why, path = self.plan(x, y)
        if why:
            return why
        self.commit(path, (x, y))
        return None

    def goto_each(self, goals):
        """드론마다 고정 목표 (돌아 바꾸기). 경로와 consensus 는 끈다. 거절이면 이유 문자열 (상태는 그대로)."""
        if len(goals) != len(self.drones):
            return "목표 수가 드론 수와 다릅니다"
        for q in goals:
            why = why_outside(self.world, tuple(q), MARGIN)
            if why:
                return why
        self.fixed = [tuple(q) for q in goals]
        self.goal_user = None
        self.path_user = []
        self.pf = None
        self.c_ref_user = None
        self.goto_ms = self.drones[0].now
        return None

    def _read_positions(self):
        for i, d in enumerate(self.drones):
            for _, m in d.ble[self._seen[i]:]:
                if m.get_type() == "DEBUG_FLOAT_ARRAY" and m.name.rstrip("\x00") == "TGOTO":
                    if self.rng.random() >= self.ble_loss:
                        self.p[i] = map_to_user((m.data[0], m.data[1]))
                        self.v[i] = map_to_user((m.data[2], m.data[3]))
            self._seen[i] = len(d.ble)

    def _safe_goal(self, i, raw):
        """투영 뒤 한 번 더 검사하고, 지난번 목표에서 vmax·t_look 보다 멀리 가지 않게 한다."""
        g = project_inside(self.world, raw, MARGIN)
        if not is_inside(self.world, g, MARGIN):
            g = self.p[i]                                 # 투영이 실패하면 지금 자리
        prev = self.prev[i]
        if prev is not None:
            lim = self.vmax * self.t_look
            dx, dy = g[0] - prev[0], g[1] - prev[1]
            dist = math.hypot(dx, dy)
            if dist > lim:
                g = (prev[0] + dx * lim / dist, prev[1] + dy * lim / dist)
            if not is_inside(self.world, g, MARGIN):
                g = project_inside(self.world, g, MARGIN)
        return g

    def _escape(self, i, g, target, now_ms):
        """target = 드론의 지금 목표 (고정·최종 목표, 또는 consensus 목표). 교착이면 (먼데 속도가 거의 0 인 채 3 s) 2 s 동안 목표 쪽 방향을 오른쪽으로 60 도 돌린 목표를 돌려준다. 아니면 g 그대로."""
        dl, p = self.dl[i], self.p[i]
        err = np.array([target[0] - p[0], target[1] - p[1]])
        dist = float(np.hypot(*err))
        v_des = err / dist * self.vmax if dist > 1e-9 else np.zeros(2)
        t, n0 = now_ms / 1000.0, dl.count
        v = dl.adjust(v_des, np.array(self.v[i]), dist, t, self.period_ms / 1000.0)
        if dl.count > n0:
            self.escapes.append((now_ms, i))
        if t >= dl.until:
            return g
        self.prev[i] = None                               # 한계는 지난 목표가 아니라 지금 자리 기준 (vmax·t_look 이면 이미 안쪽)
        return self._safe_goal(i, (p[0] + v[0] * self.t_look, p[1] + v[1] * self.t_look))

    def tick(self, now_ms):
        if self.goal_user is None and self.fixed is None:
            return
        if self._last_ms is not None and now_ms - self._last_ms < self.period_ms:
            return
        self._last_ms = now_ms
        self._read_positions()
        p, n = self.p, len(self.drones)
        center = self.center()
        fixed = self.fixed
        if fixed is None:
            final = self.pf.done(center)
            c_ref = self.pf.ref(center)
            self.c_ref_user = tuple(c_ref)
            finals = self.finals_user
        else:
            final = True
        goals = []
        for i, d in enumerate(self.drones):
            if fixed is not None:
                g = fixed[i]
            elif final:
                g = finals[i]
            else:
                nbrs = [(p[j], self.slots[j]) for j in range(n) if j != i]
                u = formation_vel(p[i], self.slots[i], nbrs, c_ref, self.k_f, self.k_g, self.vmax)
                g = self._safe_goal(i, (p[i][0] + u[0] * self.t_look, p[i][1] + u[1] * self.t_look))
            if self.deadlock and self.v[i] is not None:
                tgt = g if fixed is not None or final else (c_ref[0] + self.slots[i][0], c_ref[1] + self.slots[i][1])
                g = self._escape(i, g, tgt, now_ms)
            self.prev[i] = g
            goals.append(g)
            acc = self.accepted[i]
            if acc is not None and math.dist(g, acc) <= RESEND_M:
                continue                                  # 이미 받은 목표와 같으면 다시 보내지 않는다
            ack = d.tg(3, *user_to_map(g))
            if tm.ack_ok(ack):
                self.accepted[i] = g
            else:
                self.accepted[i] = None
                self.rejects.append((now_ms, i, tm.ack_why(ack)))   # 기록만 하고 다음 갱신에서 다시 계산
        self.goal_log.append((now_ms, goals, final))
