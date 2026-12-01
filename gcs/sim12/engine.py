"""12대 시뮬레이터 엔진 (sim12 Task 4): 시험장 + Swarm(태그 C 코드) + 편대별 노트북 (Task 5 에서 붙는다).

편대 f 의 태그 = 6f .. 6f+5. 편대 B 는 슬롯을 x -> -x 로 거울 (SLOTS_B_USER).
Swarm 은 prepare() 에서 만든다 (출발 자리가 거기서 정해지므로). DLL 은 (out_dir, 편대 수) 마다 한 번 빌드하고,
기체 복사본은 인스턴스마다 새 폴더에 둔다 (같은 파일 이름이면 Windows 가 같은 DLL 전역 변수를 돌려준다).
"""
import collections
import ctypes
import itertools
import math
import random
import tempfile
import time
from pathlib import Path

from ._tag import tm
from .laptop import MARGIN, FormationLaptop, goal_area
from .plant import load_plant, make_fc_factory
from .uwb import UwbModel, make_ranger
from .world import (SLOTS_A_USER, SLOTS_B_USER, default_centers, map_to_user, user_to_map)

HERE = Path(__file__).resolve().parent
PER_FORMATION = tm.TAGS
_run_ids = itertools.count()


class Sim12:
    dt = 0.02
    mode = "ttd"

    def __init__(self, world, n_formations=1, seed=1, loss=0.005, uwb_profile="flight_20261201",
                 plant="params/plant_20261201.json", cross=True, out_dir=None, start_centers=None, keep_s=None,
                 deadlock=True):
        self.world = world
        self.nf = n_formations
        self.n = PER_FORMATION * n_formations
        self.seed, self.loss, self.cross = seed, loss, cross
        self.deadlock = deadlock   # 시뮬레이션 노트북의 교착 풀기 (실기 노트북엔 없다)
        self.keep_s = keep_s       # None = 모두 보관 (배치). 숫자면 웹이 안 쓰는 옛 기록을 이만큼 (s) 만 남긴다
        self.uwb_profile = uwb_profile
        self.plant_params = load_plant(Path(plant) if Path(plant).is_absolute() else HERE / plant)
        self.start_centers = list(start_centers or default_centers(world, n_formations))
        self.out_dir = Path(out_dir or tempfile.mkdtemp(prefix="sim12_"))
        self.dll = self._build_dll()
        self.k = 0
        self.t = 0.0
        self.sw = None
        self.laptops = []          # 편대마다 FormationLaptop (prepare 에서 만든다)
        self.starts_user = []      # 드론마다 출발 자리 (사용자 좌표)
        self.goals_user = None
        self._wall = collections.deque()   # (wall s, sim s) 최근 1 s 분
        self.ready = False

    def _build_dll(self):
        extra = ["-DTTD_OBS_MAX_CFG=16"]
        if self.nf == 2:
            extra.append("-DUWBF_TAGS=12")
        d = self.out_dir / f"dll_{self.nf}f"
        dll = d / "fcl_ttd.dll"
        if not dll.exists():
            tm.build(d, extra=extra)
        return dll

    def _slots(self, f):
        return SLOTS_A_USER if f == 0 else SLOTS_B_USER

    def _start_positions(self, centers):
        """편대마다 출발 중심 + 슬롯 = 드론 순서의 사용자 좌표."""
        out = []
        for f in range(self.nf):
            cx, cy = centers[f]
            for sx, sy in self._slots(f):
                out.append((cx + sx, cy + sy))
        return out

    def start(self):
        """출발 자리에서 시동한다. 떠 있으면 무시하고, 착륙해 있으면 다시 만든다. 실패하면 이유 문자열."""
        if self.sw is not None and any(d.fc.airborne() for d in self.sw.drones):
            return None
        return None if self.prepare() else "시동 준비가 안 됐습니다"

    def stop(self):
        """모두 그 자리에서 착륙 (op 5, a = 0). 노트북은 더 목표를 보내지 않는다."""
        if self.sw is None:
            return
        for d in self.sw.drones:
            d.tg(5, 0.0)
        for lp in self.laptops:
            lp.goal_user, lp.fixed, lp.path_user = None, None, []
        self._update_goals()

    def set_cross(self, on):
        """편대 사이 전달 켜기/끄기. 편대가 하나면 쓸 수 없고, 떠 있는 동안에도 안 된다. 거부면 이유 문자열."""
        if self.nf == 1:
            return "편대가 하나입니다"
        if self.sw is not None and any(d.fc.airborne() for d in self.sw.drones):
            return "착지한 뒤에 바꿀 수 있습니다"
        self.cross = bool(on)
        return None

    def prepare(self, start_centers_user=None):
        """Swarm 을 만들고 시동 -> 장애물 (op 11) -> 목표 = 지금 자리 (op 13, op 3). 모든 ACK 가 0 이면 True."""
        centers = list(start_centers_user or self.start_centers)
        starts_user = self._start_positions(centers)
        starts = [user_to_map(q) for q in starts_user]
        self.starts_user = starts_user
        run_dir = self.out_dir / f"run{next(_run_ids)}"
        run_dir.mkdir(parents=True, exist_ok=True)
        libs = tm.load(self.dll, self.n, run_dir)
        groups = [list(range(PER_FORMATION * f, PER_FORMATION * (f + 1))) for f in range(self.nf)]
        self.sw = tm.Swarm(starts, libs=libs, seed=self.seed, loss=self.loss, anchors=self.world.anchors_map,
                           fence=self.world.fence_map, groups=groups, cross=self.cross,
                           fc_factory=make_fc_factory(self.plant_params),
                           ranger=make_ranger(UwbModel(self.uwb_profile, random.Random(self.seed + 7))))
        self.laptops = [FormationLaptop(self.sw.drones[PER_FORMATION * f:PER_FORMATION * (f + 1)],
                                        self._slots(f), self.world, random.Random(self.seed + 100 + f),
                                        starts_user=starts_user[PER_FORMATION * f:PER_FORMATION * (f + 1)],
                                        deadlock=self.deadlock)
                        for f in range(self.nf)]
        ok = self.sw.prepare(alt=1.0)
        obs_map = [user_to_map((x, y)) + (r,) for x, y, r in self.world.obstacles]
        for d in self.sw.drones:
            for x, y, r in obs_map:
                ok &= tm.ack_ok(d.tg(11, x, y, r))
        goals = [d.fc.truth_map() for d in self.sw.drones]
        if self.cross:
            need = self.n - 1
            masks = [sum(1 << j for j in range(self.n) if j != k) for k in range(self.n)]
        else:
            need = PER_FORMATION - 1
            masks = [sum(1 << j for j in range(self.n) if j != k and k // PER_FORMATION == j // PER_FORMATION)
                     for k in range(self.n)]
        acks = self.sw.ttd_start(goals, need=need, masks=masks)
        ok &= all(a[2] is not None and a[2][0] == 0 for a in acks)
        self.ready = bool(ok)
        return self.ready

    def step(self):
        if self.sw is None:               # 시동 전: 시간만 간다 (웹 루프가 멈추지 않게)
            self.k += 1
            self.t = self.k * self.dt
            return
        self.sw.run(20)
        self.k += 1
        self.t = self.k * self.dt
        now_ms = self.sw.now
        for lp in self.laptops:
            lp.tick(now_ms)
        if self.keep_s is not None and self.k % 50 == 0:
            self._trim(now_ms - self.keep_s * 1000)
        self._wall.append((time.monotonic(), self.t))

    def _trim(self, cutoff_ms):
        """cutoff 보다 오래된 기록을 버린다 (긴 웹 실행에서 메모리가 커지지 않게). state() 와 노트북이 쓰는 부분은 남긴다."""
        def cut(lst, upto=None):
            k = 0
            while k < len(lst) and lst[k][0] < cutoff_ms and (upto is None or k < upto):
                k += 1
            del lst[:k]
            return k
        cut(self.sw.truth)
        for i, d in enumerate(self.sw.drones):
            for lst in (d.tlines, d.glines, d.jlines):
                cut(lst)
            for lst in d.events.values():
                cut(lst)
            lp = self.laptops[self.formation_of(i)]
            j = i - self.formation_of(i) * PER_FORMATION
            lp._seen[j] -= cut(d.ble, lp._seen[j])             # 노트북이 아직 안 읽은 메시지는 남긴다
        for lp in self.laptops:
            cut(lp.goal_log)
            cut(lp.rejects)

    def _update_goals(self):
        finals = [lp.finals_user for lp in self.laptops]
        self.goals_user = sum(finals, []) if all(f is not None for f in finals) else None

    def goto(self, f, x, y):
        """편대 f 의 중심 목표 (x, y). 거절이면 이유 문자열 (목표와 경로는 그대로)."""
        if self.sw is None:
            return "편대가 시작되지 않았습니다"
        why = self.laptops[f].goto(x, y)
        if why is None:
            self._update_goals()
        return why

    def goto_each(self, f, goals):
        """편대 f 의 드론마다 고정 목표 (사용자 좌표 6개). 거절이면 이유 문자열."""
        if self.sw is None:
            return "편대가 시작되지 않았습니다"
        why = self.laptops[f].goto_each(goals)
        if why is None:
            self._update_goals()
        return why

    def _occupied(self):
        return [(x, y) for x, y, _, _, _ in self.truth_user()] + list(self.starts_user)

    def add_obstacle(self, x, y, r=0.5):
        """장애물을 넣고 모든 기체에 보낸다. 경로가 없어지면 넣지 않고 이유를 돌려준다."""
        if self.sw is None:
            return "편대가 시작되지 않았습니다"
        why = self.world.check_obstacle(x, y, r, occupied=self._occupied())
        if why:
            return why
        for lp in self.laptops:
            if lp.fixed is not None and any(math.hypot(gx - x, gy - y) < r + MARGIN for gx, gy in lp.fixed):
                return "고정 목표가 새 장애물 안입니다"
        self.world.obstacles.append((x, y, r))
        plans = []
        for lp in self.laptops:
            if lp.goal_user is not None:
                why, path = lp.plan(*lp.goal_user)
                if why:
                    self.world.obstacles.pop()
                    return f"장애물 때문에 {why}"
                plans.append((lp, path))
        for d in self.sw.drones:
            if not tm.ack_ok(d.tg(11, *user_to_map((x, y)), r)):
                self.world.obstacles.pop()
                return "태그가 장애물을 거절했습니다"
        for lp, path in plans:
            lp.commit(path, lp.goal_user)
        return None

    def clear_obstacles(self):
        if self.sw is None:
            return "편대가 시작되지 않았습니다"
        self.world.obstacles.clear()
        for d in self.sw.drones:
            d.tg(11, 0.0, 0.0, 0.0)                        # c <= 0 이면 모두 지움
        for lp in self.laptops:
            if lp.goal_user is not None:
                why, path = lp.plan(*lp.goal_user)
                if why is None:
                    lp.commit(path, lp.goal_user)
        return None

    def formation_of(self, i):
        return i // PER_FORMATION

    def truth_user(self):
        out = []
        for d in self.sw.drones:
            x, y = map_to_user(d.fc.truth_map())
            vx, vy = map_to_user(d.fc.truth_map_vel())
            out.append((x, y, d.fc.alt, vx, vy))
        return out

    def _speed_factor(self):
        now = time.monotonic()
        recent = [(w, s) for w, s in self._wall if w >= now - 1.0]
        if len(recent) < 2 or recent[-1][0] - recent[0][0] <= 0:
            return 0.0
        return (recent[-1][1] - recent[0][1]) / (recent[-1][0] - recent[0][0])

    def _binding(self, d):
        if not d.tlines:
            return None
        return tm.BIND_NAMES.get(int(d.tlines[-1][1][12]))

    def _tubes(self):
        f5 = (ctypes.c_float * 5)()
        u32 = ctypes.c_uint32()
        out = []
        for k in range(self.n):
            for r in self.sw.drones:
                if r.tag == k:
                    continue
                if r.lib.fcl_tube_get(k, f5, ctypes.byref(u32)):
                    t = list(f5)
                    out.append({"sender": k, "a": list(map_to_user(t[0:2])), "b": list(map_to_user(t[2:4])),
                                "r": t[4]})
                    break
        return out

    def _ground_state(self):
        """시동 전: 출발 자리에 지상 상태로 놓인 기체 (fc 가 없다)."""
        return [{"id": i + 1, "x": x, "y": y, "z": 0.0, "phase": "ground", "formation_id": self.formation_of(i),
                 "roll": 0.0, "pitch": 0.0, "avoiding": False}
                for i, (x, y) in enumerate(self._start_positions(self.start_centers))]

    def _flight_state(self):
        out = []
        for i, d in enumerate(self.sw.drones):
            x, y = map_to_user(d.fc.truth_map())
            b = self._binding(d)
            tilt = d.fc.tilt() if hasattr(d.fc, "tilt") else (0.0, 0.0)
            out.append({"id": i + 1, "x": x, "y": y, "z": d.fc.alt,
                        "phase": "hover" if d.fc.airborne() else "ground",
                        "formation_id": self.formation_of(i), "roll": tilt[0], "pitch": tilt[1],
                        "avoiding": b in ("tube1", "nbr")})
        return out

    def state(self):
        flying = self.sw is not None
        drones = self._flight_state() if flying else self._ground_state()
        pts = [(d["x"], d["y"]) for d in drones]
        pairs = [(math.dist(pts[i], pts[j]), i, j) for i in range(self.n) for j in range(i + 1, self.n)]
        min_pair = None
        if pairs:
            dd, i, j = min(pairs)
            min_pair = [i + 1, j + 1, dd]
        xmin, xmax, ymin, ymax = self.world.fence_user
        return {"mode": self.mode, "t": round(self.t, 3), "cross": self.cross,
                "speed_factor": self._speed_factor(),
                "drones": drones,
                "anchors": [{"id": k, "x": x, "y": y, "z": z} for k, (x, y, z) in self.world.anchors_user.items()],
                "fence": [xmin, xmax, ymin, ymax],
                "goal_area": [goal_area(self.world, self._slots(f)) for f in range(self.nf)],
                "obstacles": [{"x": x, "y": y, "r": r} for x, y, r in self.world.obstacles],
                "goals": self.goals_user,
                "goal_users": [lp.goal_user for lp in self.laptops],
                "paths": [lp.path_user for lp in self.laptops],
                "c_refs": [lp.c_ref_user for lp in self.laptops],
                "tubes": self._tubes() if flying else [],
                "min_pair": min_pair}
