"""흔들림을 더한 가짜 FC (sim12 Task 3).

AR1(sigma, tau_c, rng): 정상 상태 표준편차 sigma, 자기상관 exp(-lag/tau_c). step(dt) 마다 갱신.
JitterFC(MeasuredFC): 수평·높이 응답은 params 에서 읽는다. MeasuredFC.step/emit 은 가속 2.5 와 ATTITUDE 0 을
    상수로 가지고 있어서 ttd_multisim.py 를 건드리지 않으려고 여기서 다시 쓴다.
    - 위치 흔들림: 적분한 n, e 에 AR1 값의 변화량만 더한다 (흔들림이 쌓이지 않는다). 참 위치와 보고 위치 모두에 들어간다. 공중에서만.
    - 높이 흔들림: 적분한 높이 _z 는 그대로 두고 alt = _z + AR1 로 둔다 (제어기가 흔들림을 쫓지 않도록). 공중에서만.
    - roll, pitch: 수평 가속도로 atan(a/g) (ArduPilot 부호: 앞으로 가속하면 pitch 음수, 오른쪽으로 가속하면 roll 양수)
      + AR1. 각속도는 0.
"""
import json
import math
from collections import deque
from pathlib import Path

from ._tag import tm

G = 9.81


class AR1:
    def __init__(self, sigma, tau_c, rng):
        self.sigma, self.tau_c, self.rng = sigma, tau_c, rng
        self.x = sigma * rng.gauss(0, 1)           # 정상 상태에서 출발

    def step(self, dt):
        phi = math.exp(-dt / self.tau_c)
        self.x = self.x * phi + self.sigma * math.sqrt(1 - phi * phi) * self.rng.gauss(0, 1)
        return self.x


def load_plant(path):
    """{값 이름: 값, ..., "sources": {값 이름: 출처}}"""
    raw = json.loads(Path(path).read_text(encoding="utf-8"))
    out = {k: v["value"] for k, v in raw.items()}
    out["sources"] = {k: v["source"] for k, v in raw.items()}
    return out


class JitterFC(tm.MeasuredFC):
    def __init__(self, map_start, yaw0, rng, params, **kw):
        super().__init__(map_start, yaw0, rng, plant="measured", **kw)
        p = params
        self.dead_ms, self.tau, self.creep, self.accel_max = p["dead_ms"], p["tau"], p["creep"], p["accel_max"]
        self.hist = deque([(0.0, 0.0)] * (self.dead_ms + 1), maxlen=self.dead_ms + 1)
        self._z = 0.0                               # 적분한 높이 (제어기가 보는 값)
        self._pos_ar = [AR1(p["pos_sigma"], p["pos_tau"], rng) for _ in range(2)]
        self._pos_applied = [0.0, 0.0]
        self._alt_ar = AR1(p["alt_sigma"], p["alt_tau"], rng)
        self._tilt_ar = [AR1(p["tilt_sigma_deg"], p["tilt_tau"], rng) for _ in range(2)]
        self._acc = (0.0, 0.0)
        self._roll_deg = self._pitch_deg = 0.0

    def tilt(self):
        return self._roll_deg, self._pitch_deg

    def step(self, dt, now):
        if not self.armed:
            self.vn = self.ve = self.vd = 0.0
            self.hist.append((0.0, 0.0))
            self._acc = (0.0, 0.0)
            return
        z = self._z
        vt_n = vt_e = vt_d = 0.0
        if self.mode == tm.GUIDED:
            if self.climb_to is not None:
                if z < self.climb_to - 0.005:
                    vt_d = -0.5
                else:
                    self.alt_hold, self.climb_to = self.climb_to, None
            else:
                fresh = self.cmd is not None and now - self.cmd[3] <= self.guid_timeout_ms
                if fresh:
                    vt_n, vt_e = self.cmd[0], self.cmd[1]
                if fresh and abs(self.cmd[2]) > 1e-3:
                    vt_d = self.cmd[2]
                    self.alt_hold = z
                elif self.alt_hold is not None:
                    vt_d = max(-0.5, min(0.5, 1.5 * (z - self.alt_hold)))
        elif self.mode == tm.LAND:
            vt_d = 0.5
        if self.airborne():
            vt_n -= self.drift_v[0]
            vt_e -= self.drift_v[1]
            self.drift_off[0] += self.drift_v[0] * dt
            self.drift_off[1] += self.drift_v[1] * dt
        self.hist.append((vt_n, vt_e))
        dn, de = self.hist[0]                       # dead_ms 전의 명령
        a = self.accel_max
        old_vn, old_ve = self.vn, self.ve
        for j, d in enumerate((dn, de)):
            self.lp[j] += (d - self.lp[j]) * dt / 1.5
            target = d + self.creep * (self.lp[j] - d)
            v = self.vn if j == 0 else self.ve
            acc = max(-a, min(a, (target - v) / self.tau))
            if j == 0:
                self.vn += acc * dt
            else:
                self.ve += acc * dt
        self._acc = ((self.vn - old_vn) / dt, (self.ve - old_ve) / dt)
        k, av = min(1.0, dt / 0.25), a * dt
        self.vd += max(-av, min(av, (vt_d - self.vd) * k))
        self.n += self.vn * dt
        self.e += self.ve * dt
        self._z -= self.vd * dt
        if self.yaw_target is not None:
            err = tm.wrap_pi(self.yaw_target - self.yaw)
            lim = math.radians(90.0) * dt
            self.yaw += max(-lim, min(lim, err))
        if self._z <= 0.0:
            self._z = 0.0
            self.vd = min(self.vd, 0.0)
            self.vn = self.ve = 0.0
            if self.mode == tm.LAND:
                if self.ground_ms is None:
                    self.ground_ms = now
                elif now - self.ground_ms >= 1000:
                    self.armed = False
                    self.ground_ms = None
        else:
            self.ground_ms = None

        for j in range(2):                          # 위치 흔들림: 변화량만 더한다. 지상에서는 없다 (붙어 있던 값도 걷어낸다)
            new = self._pos_ar[j].step(dt) if self._z > 0.02 else 0.0
            if j == 0:
                self.n += new - self._pos_applied[0]
            else:
                self.e += new - self._pos_applied[1]
            self._pos_applied[j] = new
        self.alt = self._z + (self._alt_ar.step(dt) if self._z > 0.02 else 0.0)

        yaw = self.yaw
        fwd = self._acc[0] * math.cos(yaw) + self._acc[1] * math.sin(yaw)
        right = -self._acc[0] * math.sin(yaw) + self._acc[1] * math.cos(yaw)
        self._pitch_deg = -math.degrees(math.atan(fwd / G)) + self._tilt_ar[0].step(dt)
        self._roll_deg = math.degrees(math.atan(right / G)) + self._tilt_ar[1].step(dt)

    def emit(self, now):
        mav = tm.mav
        out, self.queue = self.queue, []
        if now % 1000 == 0:
            base = mav.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED | (mav.MAV_MODE_FLAG_SAFETY_ARMED if self.armed else 0)
            out.append(mav.MAVLink_heartbeat_message(mav.MAV_TYPE_QUADROTOR, mav.MAV_AUTOPILOT_ARDUPILOTMEGA, base,
                                                     self.mode, mav.MAV_STATE_ACTIVE, 3).pack(self.mav))
        if (now + self.phase) % 20 == 0 and not self.mute:
            n, e, vn, ve = self.reported()
            out.append(mav.MAVLink_local_position_ned_message(now, n + self.rng.gauss(0, 0.002),
                                                              e + self.rng.gauss(0, 0.002), -self.alt,
                                                              vn, ve, self.vd).pack(self.mav))
        if now % 100 == 5:
            out.append(mav.MAVLink_attitude_message(now, math.radians(self._roll_deg), math.radians(self._pitch_deg),
                                                    tm.wrap_pi(self.yaw), 0.0, 0.0, 0.0).pack(self.mav))
        if now % 200 == 15:
            cm = max(1, int(round(self.alt * 100)))
            out.append(mav.MAVLink_distance_sensor_message(now, 1, 800, cm, 0, 0, 25, 0).pack(self.mav))
        return out


def make_fc_factory(params):
    """Swarm 이 부르는 fc_factory(k, start, yaw, rng, drift, fc_start, phase_ms) -> JitterFC"""
    def factory(k, start, yaw, rng, drift, fc_start, phase_ms):
        return JitterFC(start, yaw, rng, params, drift=drift, fc_start=fc_start, phase_ms=phase_ms)
    return factory
