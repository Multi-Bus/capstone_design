"""앵커 1 의 실험 차례(anchorf_v3/src/program.h)와 태그의 대본 처리(fcl.c)를 함께 PC 에서 시험한다.

    $env:CC = "C:\\n6\\venv\\Scripts\\python.exe -m ziglang cc"; python tag/test_program_fcl.py

확인하는 것
  - 실험 1 (직선 속도 4단계): 단계의 프레임, 시작·끝, 그리고 그 제어를 프레임마다 받은 태그 0 이 0.3 -> 0.5 -> 0.7 -> 1.0 m/s
    대본을 차례로 시작하고 끝내는지 (중간에 그만두거나 빠지지 않는지). 태그 1~5 는 제자리.
  - 실험 2~5 (통신 설정 차례): 단계의 시각과 설정, 단계마다 무선이 12 ms 안에 끝나는지, 대본 없음.
"""
__test__ = False  # 스크립트로 실행한다. pytest 가 test_* 함수를 모으지 않게 한다.

import ctypes
import math
import os
import shlex
import subprocess
import sys
import tempfile
from pathlib import Path

HERE = Path(__file__).resolve().parent
ANCHOR_SRC = HERE.parents[1] / "anchor_dwm3001_frame" / "src"
sys.path.insert(0, str(HERE))
import test_fcl as t  # noqa: E402  (Bench, check, velocities 를 그대로 쓴다)

FLAG_COORD, FLAG_EXCH = 0x02, 0x04
FRAME_US = 20000


def build():
    out = Path(tempfile.mkdtemp(prefix="prog_")) / ("prog.dll" if sys.platform == "win32" else "libprog.so")
    cc = shlex.split(os.environ.get("CC", "gcc"), posix=sys.platform != "win32")
    subprocess.run(cc + ["-O2", "-std=c11", "-Wall", "-Wextra", "-Werror", "-shared", f"-I{HERE}", f"-I{ANCHOR_SRC}",
                         "-o", str(out), str(HERE / "fcl.c"), str(HERE / "upos.c"), str(HERE / "ufuse.c"), str(HERE / "fcl_test_shim.c"),
                         str(HERE / "program_shim.c"), str(HERE / "ttderg.c")],   # v3.7: fcl.c 가 TT-D-ERG 를 부른다
                   check=True)
    lib = ctypes.CDLL(str(out))
    lib.fcl_script_velocity.argtypes = [ctypes.c_uint8, ctypes.c_uint8, ctypes.c_uint32, ctypes.c_uint32,
                                        ctypes.POINTER(ctypes.c_int16), ctypes.POINTER(ctypes.c_int16),
                                        ctypes.POINTER(ctypes.c_uint16)]
    lib.fcl_script_velocity.restype = ctypes.c_bool
    return lib


MOVER = 4    # 실험 1 에서 움직일 태그 = 5번 기체 (기체 k번 = 태그 k-1)


def steps_of(lib, program, mover=MOVER):
    n = lib.shim_prog_build(program, FRAME_US, mover)
    out = []
    for i in range(n):
        a = (ctypes.c_uint * 9)()
        lib.shim_prog_step(i, a)
        out.append(dict(zip(("from", "extra", "flags", "script", "speed", "limit", "mover", "start", "end"), list(a))))
    return out


def fcl_frames(lib, script, speed):
    """fcl.c 에서 그 대본이 끝날 때까지의 프레임 수"""
    a, b, r = ctypes.c_int16(), ctypes.c_int16(), ctypes.c_uint16()
    step = 0
    while lib.fcl_script_velocity(script, speed, FRAME_US, step, ctypes.byref(a), ctypes.byref(b), ctypes.byref(r)):
        step += 1
    return step


def run_program(lib, steps, tag, last_frame):
    """앵커 1 이 프레임마다 그 단계의 제어를 싣는 것처럼 태그 한 대를 돌린다 (FC 는 GUIDED, 시동, 위치 50 Hz)"""
    b = t.Bench(lib, tag=tag)
    b.heartbeat()
    sent = []
    for frame in range(1, last_frame + 1):
        b.now += 20
        if frame % 50 == 0:
            b.heartbeat()
        b.position()
        s = steps[lib.shim_prog_step_at(len(steps), frame)]
        lib.shim_control(frame, s["script"], 1 if s["script"] else 0, s["start"], s["mover"], s["speed"], s["limit"],
                         1, b.now)
        lib.fcl_tick(b.now)
        to_fc, _ = b.take()
        b.drain()
        sent.append((frame, to_fc))
    events = [line.split(",") for line in b.lines() if line.startswith("E,")]
    return t.velocities(sent), events


def test_line(lib):
    print(f"\n--- 실험 1: 직선 3 m, 0.3 -> 0.5 -> 0.7 -> 1.0 m/s (태그 {MOVER} = {MOVER + 1}번 기체만)")
    s = steps_of(lib, 1)
    t.check("단계 수 (속도 4 + 끝)", len(s), 5)
    t.check("첫 대본 시작 = 앵커 1 을 켠 뒤 60 s", s[0]["start"], 3000)
    t.check("속도 차례", [x["speed"] for x in s[:4]], [30, 50, 70, 100])
    t.check(f"모두 대본 3, 태그 {MOVER} 만, 한도 1.0 m/s", {(x["script"], x["mover"], x["limit"]) for x in s[:4]},
            {(3, MOVER, 100)})
    t.check("움직일 태그를 0 으로 빌드하면 0", {x["mover"] for x in steps_of(lib, 1, 0)[:4]}, {0})
    t.check("단계의 끝 = 시작 + fcl.c 의 대본 3 길이",
            [x["end"] - x["start"] for x in s[:4]], [fcl_frames(lib, 3, v) for v in (30, 50, 70, 100)])
    t.check("다음 단계는 앞 대본이 끝나고 2 s 뒤, 그 시작은 다시 8 s 뒤",
            [(s[i]["from"] - s[i - 1]["end"], s[i]["start"] - s[i]["from"]) for i in range(1, 4)], [(100, 400)] * 3)
    t.check("마지막 단계: 대본 없음 (제자리)", (s[4]["script"], lib.shim_prog_command(4)), (0, 0))
    t.check("대본 단계의 명령은 RUN", [lib.shim_prog_command(i) for i in range(4)], [1] * 4)
    print(f"      시각: " + ", ".join(f"{x['speed'] / 100:.1f} m/s {x['start'] / 50:.0f}~{x['end'] / 50:.0f} s" for x in s[:4])
          + f", 끝 {s[4]['from'] / 50:.0f} s")
    last = s[4]["from"] + 500
    v, ev = run_program(lib, s, MOVER, last)
    names = [e[2] for e in ev if e[2] in ("start", "done") or e[2].startswith(("abort", "skip"))]
    t.check(f"태그 {MOVER}: 사건이 start, done 을 네 번 (그만둠·빠짐 없음)", names, ["start", "done"] * 4)
    starts = [(int(e[1]), int(e[4])) for e in ev if e[2] == "start"]
    t.check(f"태그 {MOVER}: 대본마다 시작 프레임과 속도", starts, [(x["start"], x["speed"]) for x in s[:4]])
    first = []
    for x in s[:4]:
        cmd = next((c for c in v if c[0] >= x["start"]), None)
        first.append(cmd)
    t.check(f"태그 {MOVER}: 대본마다 첫 명령 (프레임, 앞 속도)", first, [(x["start"], x["speed"] / 100, 0.0) for x in s[:4]])
    t.check(f"태그 {MOVER}: 대본 사이와 끝난 뒤에는 속도 0 만", {c[1:] for c in v
            if not any(x["start"] <= c[0] < x["end"] for x in s[:4])}, {(0.0, 0.0)})
    for other in (0, 1, 5):
        v1, ev1 = run_program(lib, s, other, last)
        t.check(f"태그 {other}: 속도 0 만 (제자리)", {c[1:] for c in v1}, {(0.0, 0.0)})
        t.check(f"태그 {other}: 그만둠·빠짐 없음", [e[2] for e in ev1 if e[2].startswith(("abort", "skip"))], [])


def test_comm(lib):
    print("\n--- 실험 2~5: 통신 설정 차례 (6대, 들고)")
    s = steps_of(lib, 2)
    t.check("단계 수 (준비 + 5 + 끝)", len(s), 7)
    t.check("단계 시작 프레임 (30 s 준비 뒤 2분씩)", [x["from"] for x in s], [0, 1500, 7500, 13500, 19500, 25500, 31500])
    t.check("추가 슬롯 수", [x["extra"] for x in s], [1, 1, 3, 5, 1, 3, 1])
    t.check("표시 (일정을 드론 0번이 = 02, 교환 = 04)", [x["flags"] for x in s], [0, 0, 0, 0, FLAG_COORD, FLAG_EXCH, 0])
    t.check("대본 없음", {(x["script"], lib.shim_prog_command(i)) for i, x in enumerate(s)}, {(0, 0)})
    ends = [lib.shim_prog_radio_end(i) for i in range(len(s))]
    t.check("단계마다 무선이 12 ms (프레임의 60 %) 안에 끝남", all(e <= 12000 for e in ends), True)
    print("      무선이 끝나는 때 µs: " + ", ".join(str(e) for e in ends))
    t.check("단계 찾기: 경계 바로 앞과 그 프레임",
            [lib.shim_prog_step_at(len(s), f) for f in (0, 1499, 1500, 7499, 7500, 31499, 31500, 10 ** 6)],
            [0, 0, 1, 1, 2, 5, 6, 6])
    v, ev = run_program(lib, s, 0, 2000)
    t.check("태그 0: 속도 명령 없음 (대본 없음)", v, [])


def main():
    lib = build()
    test_line(lib)
    test_comm(lib)
    print(f"\n{'모두 통과' if not t.FAILS else '실패 ' + str(len(t.FAILS)) + '개: ' + ', '.join(t.FAILS)}")
    sys.exit(1 if t.FAILS else 0)


if __name__ == "__main__":
    main()
