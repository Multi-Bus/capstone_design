r"""기체끼리 위치 나누기 (tag/fcl.c 와 fcl.h 의 8, frames.h 의 3판, tagf-v3.6) 를 PC 에서 시험한다.
v3.7 고침도 본다: VALID = 앵커 지도 위의 위치 (UWB 로 잡은 시작 자리 + FC 만 아님), fcl_neighbor_get 은 지도 위의 것만,
NBR 은 태그 모드에서 1 s 마다 지도 위의 것만, 이웃·관 소식 E 줄은 줄 고리에 6칸 넘게 빌 때만 (4b), 나이 + 한 프레임.

    $env:CC = "C:\n6\venv\Scripts\python.exe -m ziglang cc"; C:\n6\venv\Scripts\python.exe -I -X utf8 tag\test_nbr.py [결과 폴더]
    (컴파일러: CC 환경 변수, 없으면 gcc, 그것도 없으면 python -m ziglang cc)

DLL 은 test_fcl.py 와 같은 파일 넷(fcl.c, upos.c, ufuse.c, fcl_test_shim.c)에 frames.h 의 함수를 부르는 작은 C 파일
(이 시험이 결과 폴더에 쓴다)을 더해 만든다. 가짜 FC·노트북·UWB 는 test_tgoto.py 의 것을 그대로 쓴다.
보드(fcl)는 DLL 안에 하나뿐이다 (전역 변수, shim_init 이 모두 지운다). 그래서 둘째 기체는 기록을 직접 만들어 흉내 낸다.

확인할 수 없는 것: tag_f.c 의 무선 구간 (조각에 32바이트 덮어쓰기, 받은 머리에서 옮기기, 제어 계산에서 넘기기)과
실제 BLE 손실. 무선 구간의 바이트 옮기기는 이 시험의 C 파일이 tag_f.c 와 같은 방법으로 흉내 낸다 (h_tx_fragment, h_rx_fragment).
"""
__test__ = False  # 스크립트로 실행한다. pytest 가 test_* 함수를 모으지 않게 한다.

import ctypes
import math
import struct
import subprocess
import sys
import tempfile
from pathlib import Path

from pymavlink.dialects.v20 import ardupilotmega as mav
from pymavlink.generator.mavcrc import x25crc

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import test_tgoto as tt  # noqa: E402  (가짜 FC, Bench, prepare 를 그대로 쓴다)

FRAME_US = 20000
PIPE_MS = FRAME_US // 1000      # v3.7: 받는 쪽이 나이에 더하는 한 프레임 (보낸 쪽이 만든 때 -> 넘겨받은 때)
NBR_EVERY_MS = 1000             # v3.7: 노트북으로 NBR 간격 (태그 모드에서만)
FIELDS = ("flags", "state", "x", "y", "vx", "vy", "tx", "ty", "h", "stamp", "age", "seq")
ST_VALID, ST_FUSED, ST_CONTROL, ST_UWB_BAD, ST_UWB_STALE, ST_LANDING, ST_RAW = 1, 2, 4, 8, 16, 32, 64
BAD_MAGIC, BAD_CRC, BAD_OWN, BAD_ID = 1, 2, 3, 4
PASSES, FAILS = [], []

HELPER = r"""
/* test_nbr.py 가 쓴다: frames.h 의 static inline 함수와 fcl_neighbor_get 을 ctypes 로 부르게 */
#include <string.h>
#include "fcl.h"

/* v = flags, state, x, y, vx, vy, tx, ty, h, stamp, age, seq */
static void to_v(const struct uwbf_state *s, int32_t *v)
{
    v[0] = s->flags; v[1] = s->state; v[2] = s->x; v[3] = s->y; v[4] = s->vx; v[5] = s->vy;
    v[6] = s->tx; v[7] = s->ty; v[8] = s->h; v[9] = s->stamp; v[10] = s->age; v[11] = s->seq;
}

void h_put(const int32_t *v, uint8_t *out)
{
    struct uwbf_state s;
    memset(&s, 0, sizeof(s));          /* v3.7b 2차 검토: ext ([22]) = 0 (v3.7 이전 보드처럼) */
    s.flags = (uint8_t)v[0]; s.state = (uint8_t)v[1]; s.x = (int16_t)v[2]; s.y = (int16_t)v[3];
    s.vx = (int16_t)v[4]; s.vy = (int16_t)v[5]; s.tx = (int16_t)v[6]; s.ty = (int16_t)v[7]; s.h = (int16_t)v[8];
    s.stamp = (uint16_t)v[9]; s.age = (uint8_t)v[10]; s.seq = (uint8_t)v[11];
    uwbf_put_state(out, &s);
}

/* 0 = 받음 (v 를 채움), 아니면 uwbf_state_check 의 값 */
int h_get(const uint8_t *in, int32_t *v)
{
    struct uwbf_state s;
    const int check = uwbf_state_check(in);
    if (!uwbf_get_state(in, &s)) {
        return check == UWBF_STATE_OK ? -1 : check;
    }
    to_v(&s, v);
    return 0;
}

unsigned h_crc(const uint8_t *in, unsigned n) { return uwbf_crc16(in, n); }

/* 2판 방송 조각 (빈 데이터 무늬) */
void h_dummy(unsigned serial, unsigned sender, uint8_t *out)
{
    struct uwbf_packet p = { 1234, (uint16_t)serial, UWBF_DATA, (uint8_t)sender, UWBF_NOBODY, 0, 0, UWBF_DATA_FRAGS };
    uwbf_encode_data(out, &p);
}

/* tag_f.c 의 prepare_next 와 같게: 방송 조각을 만들고 [20..51] 을 기록으로 덮어쓴다 */
void h_tx_fragment(unsigned frame, unsigned serial, unsigned sender, unsigned slot, unsigned part, const uint8_t *rec,
                   uint8_t *out)
{
    struct uwbf_packet p = { frame, (uint16_t)serial, UWBF_DATA, (uint8_t)sender, UWBF_NOBODY, (uint8_t)slot,
                             (uint8_t)part, UWBF_DATA_FRAGS };
    uwbf_encode_data(out, &p);
    memcpy(out + UWBF_STATE_AT, rec, UWBF_STATE_LEN);
}

/* tag_f.c 의 받기와 같게: 머리(have 바이트)를 풀고, 방송 조각이면 [20..51] 을 fcl_neighbor 로. 보낸 번호 (못 풀면 -1) */
int h_rx_fragment(const uint8_t *head, unsigned length, unsigned have, unsigned now)
{
    struct uwbf_packet p;
    if (!uwbf_decode_drone(head, (uint16_t)length, (uint16_t)have, &p, NULL) || p.type != UWBF_DATA) {
        return -1;
    }
    if (have >= UWBF_STATE_AT + UWBF_STATE_LEN) {
        fcl_neighbor(p.sender, head + UWBF_STATE_AT, p.frame, now);
    }
    return p.sender;
}

/* v[0..11] = 기록, v[12] = 받은 ms, v[13] = 받은 프레임, v[14] = 나이 ms. 돌려주는 것 = fcl_neighbor_get */
int h_lookup(unsigned id, unsigned now, int32_t *v)
{
    struct fcl_neighbor n;
    memset(&n, 0, sizeof(n));
    memset(v, 0, 15 * sizeof(int32_t));
    const bool ok = fcl_neighbor_get((uint8_t)id, &n, now);
    to_v(&n.s, v);
    v[12] = (int32_t)n.rx_ms;
    v[13] = (int32_t)n.rx_frame;
    v[14] = (int32_t)n.age_ms;
    return ok;
}

unsigned h_const(unsigned which)
{
    const unsigned c[] = { UWBF_STATE_AT, UWBF_STATE_LEN, UWBF_DATA_LEN, UWBF_STATE_MAGIC, UWBF_STATE_VERSION };
    return which < sizeof(c) / sizeof(c[0]) ? c[which] : 0U;
}
"""


def check(name, ok, detail=""):
    ok = bool(ok)
    print(f"{'PASS' if ok else 'FAIL'}  {name}" + (f": {detail}" if detail != "" else ""))
    (PASSES if ok else FAILS).append(name)


def build(out_dir):
    helper = out_dir / "nbr_helper.c"
    helper.write_text(HELPER, encoding="utf-8")
    out = out_dir / ("fcl_nbr.dll" if sys.platform == "win32" else "libfcl_nbr.so")
    subprocess.run(tt.compiler() + ["-O2", "-std=c11", "-Wall", "-Wextra", "-Werror", "-fPIC", "-shared", f"-I{HERE}",
                                    "-o", str(out), str(HERE / "fcl.c"), str(HERE / "upos.c"), str(HERE / "ufuse.c"),
                                    str(HERE / "fcl_test_shim.c"), str(helper), str(HERE / "ttderg.c")], check=True)   # v3.7
    lib = ctypes.CDLL(str(out))
    u, u32, u8p, i32p = ctypes.c_uint, ctypes.c_uint32, ctypes.POINTER(ctypes.c_uint8), ctypes.POINTER(ctypes.c_int32)
    # test_tgoto.Bench 가 쓰는 것 (test_tgoto.build 와 같게)
    lib.shim_init.argtypes = [u, u]
    for f in (lib.shim_take_fc, lib.shim_take_ble, lib.fcl_take_line):
        f.argtypes = [ctypes.c_void_p, u]
        f.restype = u
    lib.shim_control.argtypes = [u, u, u, u, u, u, u, ctypes.c_int, u]
    lib.fcl_from_fc.argtypes = [ctypes.c_char_p, u, u32]
    lib.fcl_from_ble.argtypes = [ctypes.c_char_p, u, u32]
    lib.fcl_tick.argtypes = [u32]
    lib.fcl_uwb_ranges.argtypes = [u32, i32p, ctypes.c_uint8, u32]
    lib.fcl_uwb_ranges.restype = None
    # 이 시험의 것
    lib.fcl_state_record.argtypes = [u8p, u32]
    lib.fcl_state_record.restype = None
    lib.fcl_neighbor.argtypes = [ctypes.c_uint8, ctypes.c_char_p, u32, u32]
    lib.fcl_neighbor.restype = None
    lib.fcl_neighbor_stats.argtypes = [ctypes.POINTER(ctypes.c_uint32)]
    lib.fcl_neighbor_stats.restype = None
    lib.fcl_bench.argtypes = [ctypes.c_float]
    lib.fcl_bench.restype = None
    lib.h_put.argtypes = [i32p, u8p]
    lib.h_put.restype = None
    lib.h_get.argtypes = [ctypes.c_char_p, i32p]
    lib.h_get.restype = ctypes.c_int
    lib.h_crc.argtypes = [ctypes.c_char_p, u]
    lib.h_crc.restype = u
    lib.h_dummy.argtypes = [u, u, u8p]
    lib.h_dummy.restype = None
    lib.h_tx_fragment.argtypes = [u, u, u, u, u, ctypes.c_char_p, u8p]
    lib.h_tx_fragment.restype = None
    lib.h_rx_fragment.argtypes = [ctypes.c_char_p, u, u, u]
    lib.h_rx_fragment.restype = ctypes.c_int
    lib.h_lookup.argtypes = [u, u, i32p]
    lib.h_lookup.restype = ctypes.c_int
    lib.h_const.argtypes = [u]
    lib.h_const.restype = u
    # v3.7: 관 기록 (줄 고리 아끼기, VALID 와 같은 조건)
    lib.fcl_tube.argtypes = [ctypes.c_uint8, ctypes.c_char_p, u32, u32]
    lib.fcl_tube.restype = None
    lib.fcl_tube_record.argtypes = [u8p, u32]
    lib.fcl_tube_record.restype = ctypes.c_bool
    lib.shim_put_tube.argtypes = [ctypes.POINTER(ctypes.c_float), u, u, u, u8p]
    lib.shim_put_tube.restype = None
    return lib


# ---------------------------------------------------------------------- 기록 다루기
def encode(lib, **kw):
    v = (ctypes.c_int32 * 12)(*[int(kw.get(k, 0)) for k in FIELDS])
    out = (ctypes.c_uint8 * 32)()
    lib.h_put(v, out)
    return bytes(out)


def decode(lib, rec):
    v = (ctypes.c_int32 * 12)()
    code = lib.h_get(bytes(rec), v)
    return code, (dict(zip(FIELDS, list(v))) if code == 0 else None)


def own_record(lib, now):
    out = (ctypes.c_uint8 * 32)()
    lib.fcl_state_record(out, now)
    rec = bytes(out)
    return rec, decode(lib, rec)[1]


def stats(lib):
    a = (ctypes.c_uint32 * 3)()
    lib.fcl_neighbor_stats(a)
    return tuple(a)


def tube_rec(lib, v=(0.5, -0.2, 0.4, -0.1, 0.1), seq=1, flags=0x04):
    """4판 관 기록 32 바이트 (frames.h, fcl_test_shim.c 의 shim_put_tube)"""
    out = (ctypes.c_uint8 * 32)()
    lib.shim_put_tube((ctypes.c_float * 5)(*v), seq, flags, 0, out)
    return bytes(out)


def lookup(lib, nid, now):
    v = (ctypes.c_int32 * 15)()
    ok = lib.h_lookup(nid, now, v)
    d = dict(zip(FIELDS, list(v)[:12]))
    d.update(rx_ms=v[12], rx_frame=v[13], age_ms=v[14])
    return bool(ok), d


def flag_text(f):
    names = ((ST_VALID, "VALID"), (ST_FUSED, "FUSED"), (ST_CONTROL, "CONTROL"), (ST_UWB_BAD, "UWB_BAD"),
             (ST_UWB_STALE, "UWB_STALE"), (ST_LANDING, "LANDING"), (ST_RAW, "RAW_UWB"))
    return "없음" if f is None else f"{f} ({'|'.join(n for b, n in names if f & b) or '-'})"


def ranges_mm(x, y, h):
    return [int(round(1000 * math.dist((x, y, h), tt.ANCHORS[k]))) for k in (1, 2, 3)]


class Board:
    """FC·노트북 없는 보드 하나 (fcl 만). 1 ms 씩 fcl_tick, 노트북으로 간 것과 기록 줄을 모은다"""

    def __init__(self, lib, tag=0, now=1000):
        self.lib = lib
        lib.shim_init(tag, FRAME_US)
        self.now = now
        self.at = mav.MAVLink(None)
        self.at.robust_parsing = True
        self.buf = ctypes.create_string_buffer(65536)
        self.lbuf = ctypes.create_string_buffer(256)
        self.ble = []        # (ms, 메시지)
        self.lines = []      # (ms, 줄)
        self.bad = 0

    def collect(self, drain=True):
        n = self.lib.shim_take_ble(self.buf, len(self.buf))
        if n:
            for m in self.at.parse_buffer(ctypes.string_at(self.buf, n)) or []:
                if m.get_type() == "BAD_DATA":
                    self.bad += 1
                else:
                    self.ble.append((self.now, m))
        while drain:
            n = self.lib.fcl_take_line(self.lbuf, len(self.lbuf))
            if not n:
                break
            self.lines.append((self.now, ctypes.string_at(self.lbuf, n).decode().strip()))

    def tick(self, drain=True):
        self.now += 1
        self.lib.fcl_tick(self.now)
        self.collect(drain)

    def nbr(self, nid, rec, frame=None):
        self.lib.fcl_neighbor(nid, rec, self.now // 20 if frame is None else frame, self.now)

    def tube(self, nid, rec):
        self.lib.fcl_tube(nid, rec, self.now // 20, self.now)

    def cmd(self, op, a=0.0):
        """노트북 명령 31011 (답은 collect 가 모은다)"""
        m = mav.MAVLink_command_long_message(251, 191, 31011, 0, op, a, 0, 0, 0, 0, 0).pack(
            mav.MAVLink(None, srcSystem=250, srcComponent=190))
        self.lib.fcl_from_ble(m, len(m), self.now)

    def hello(self):
        """op 0 (인사): 태그 모드 (v3.7: NBR 은 이때부터)"""
        self.cmd(0)

    def queue_lines(self, n, first=0):
        """E tg_speed 줄 n 개를 줄 고리에 쌓는다 (꺼내지 않음). op 7 = 최고 속도 (0.10 + 0.01 k m/s, 모두 받음)"""
        for k in range(n):
            self.cmd(7, 0.10 + 0.01 * (first + k))

    def names(self):
        return [line.split(",")[2] for _, line in self.lines if line.startswith("E,")]

    def nlines(self, nid=None, since=0):
        out = []
        for ms, line in self.lines:
            p = line.split(",")
            if p[0] == "N" and ms >= since and (nid is None or int(p[3]) == nid):
                out.append((ms, p))
        return out

    def events(self, name, since=0):
        return [(ms, line.split(",")) for ms, line in self.lines
                if line.startswith("E,") and line.split(",")[2] == name and ms >= since]

    def nbr_msgs(self, since=0):
        return [(ms, m) for ms, m in self.ble if ms >= since and m.get_type() == "DEBUG_FLOAT_ARRAY" and
                m.name.rstrip("\x00") == "NBR"]


# ====================================================================== 1) 기록 형식 (frames.h)
def test_format(lib):
    print("\n--- 1) 3판 기록 형식 (frames.h): 자리, 리틀 엔디언, CRC, 거르기")
    consts = [lib.h_const(i) for i in range(5)]
    check("상수: 자리 20, 길이 32, 조각 110, 머리 0xA5, 판 1 (20 + 32 = tag_f.c 가 읽는 머리 52)",
          consts == [20, 32, 110, 0xA5, 1], consts)
    check("CRC-16/MCRF4XX 확인 값 '123456789' -> 0x6F91", lib.h_crc(b"123456789", 9) == 0x6F91,
          hex(lib.h_crc(b"123456789", 9)))
    cases = [dict(flags=0x7F, state=2, x=-1234, y=32767, vx=-32768, vy=5, tx=-5, ty=0, h=1500, stamp=65535, age=255, seq=0),
             dict(flags=0, state=0, x=0, y=-1, vx=1, vy=-32767, tx=32767, ty=-32768, h=-20, stamp=0, age=0, seq=255),
             dict(flags=ST_VALID | ST_FUSED, state=1, x=812, y=-433, vx=-301, vy=250, tx=800, ty=500, h=1003, stamp=4660,
                  age=17, seq=77)]
    ok_all, why = True, []
    for c in cases:
        rec = encode(lib, **c)
        code, got = decode(lib, rec)
        if code != 0 or got != c:
            ok_all = False
            why.append((code, got))
    check("넣고 풀기: 음수, int16 끝값 (-32768, 32767), stamp 65535, 나이 255, 일련번호 0/255 그대로", ok_all, why)
    c = cases[0]
    rec = encode(lib, **c)
    layout = (rec[0] == 0xA5 and rec[1] == 1 and rec[2] == 0x7F and rec[3] == 2 and
              int.from_bytes(rec[4:6], "little", signed=True) == -1234 and
              int.from_bytes(rec[6:8], "little", signed=True) == 32767 and
              int.from_bytes(rec[8:10], "little", signed=True) == -32768 and
              int.from_bytes(rec[16:18], "little", signed=True) == 1500 and
              int.from_bytes(rec[18:20], "little") == 65535 and rec[20] == 255 and rec[21] == 0 and
              rec[22:30] == bytes(8))
    check("바이트 자리: [0] A5 [1] 1 [2] 표시 [3] 상태 [4..17] int16 LE 7개 [18..19] stamp [20] 나이 [21] 일련 [22..29] 0",
          layout, rec.hex())
    crc = x25crc(rec[:30]).crc
    check("[30..31] = pymavlink x25crc(처음 30바이트) (MAVLink 와 같은 CRC, 끝 바이트 없음)",
          int.from_bytes(rec[30:32], "little") == crc, f"{rec[30:32].hex()} / {crc:04x}")
    bad = []
    for i in range(32):
        for bit in (0, 7):
            r = bytearray(rec)
            r[i] ^= 1 << bit
            code, _ = decode(lib, r)
            want = BAD_MAGIC if i < 2 else BAD_CRC
            if code != want:
                bad.append((i, bit, code))
    check("한 비트라도 바뀌면 버림 (0..1 = 머리·판, 2..31 = CRC, 예약 칸 22..29 도 CRC 안)", not bad, bad[:5])
    r = bytearray(rec)
    r[1] = 2
    r[30:32] = x25crc(bytes(r[:30])).crc.to_bytes(2, "little")
    check("판 2 (CRC 는 맞음): 버림 (머리·판)", decode(lib, r)[0] == BAD_MAGIC, decode(lib, r)[0])
    r = bytearray(rec)
    r[0] = 0xA4
    r[30:32] = x25crc(bytes(r[:30])).crc.to_bytes(2, "little")
    check("머리 0xA4 (CRC 는 맞음): 버림", decode(lib, r)[0] == BAD_MAGIC, decode(lib, r)[0])
    accepted = []
    for k in range(256):
        out = (ctypes.c_uint8 * 110)()
        lib.h_dummy(k, k % 6, out)
        if decode(lib, bytes(out)[20:52])[0] == 0:
            accepted.append(k)
    check("2판 빈 데이터 무늬 (일련번호 0..255): 하나도 기록으로 안 풀림", not accepted, accepted[:5])
    # 조각 하나에 실어 머리 52바이트만 읽어도 풀린다 (uwbf_decode_drone 은 [20..] 을 보지 않는다)
    b = Board(lib, tag=0)
    pk = (ctypes.c_uint8 * 110)()
    rec = encode(lib, **cases[2])
    lib.h_tx_fragment(5000, 77, 3, 2, 1, rec, pk)
    pkt = bytes(pk)
    sender = lib.h_rx_fragment(pkt[:52], 112, 52, b.now)
    ok, got = lookup(lib, 3, b.now)
    check("조각(태그 3, 추가 슬롯 2, 둘째 조각)에 실어 머리 52바이트만 넘김: uwbf_decode_drone 통과, 이웃 3 = 실은 기록",
          sender == 3 and ok and all(got[k] == cases[2][k] for k in FIELDS) and got["rx_frame"] == 5000 and
          pkt[20:52] == rec, (sender, ok, got))
    dummy = (ctypes.c_uint8 * 110)()
    lib.h_dummy(77, 3, dummy)
    check("  [52..109] 는 2판의 빈 무늬 그대로", pkt[52:] == bytes(dummy)[52:], "")


# ====================================================================== 2) 내 기록 (fcl_state_record)
def test_record(lib):
    print("\n--- 2) 내 방송 기록 fcl_state_record: 상태마다")
    b = Board(lib, tag=0)
    r1, d1 = own_record(lib, 70000)
    r2, d2 = own_record(lib, 70001)
    check("켠 뒤 아무것도 없음: VALID 없음, 위치·목표 0, 나이 255, 상태 0, stamp = ms 아래 16비트, 일련번호 1씩",
          d1 is not None and d1["flags"] == 0 and d1["x"] == d1["y"] == d1["tx"] == d1["ty"] == 0 and d1["age"] == 255 and
          d1["state"] == 0 and d1["stamp"] == 70000 & 0xFFFF and d2["seq"] == (d1["seq"] + 1) & 0xFF, (d1, d2))
    b.collect()
    check("  fcl_state_record 는 줄도 노트북 메시지도 내지 않는다", not b.lines and not b.ble, (b.lines, b.ble))
    check("  v3.7b 2차 검토: [22] = 1 (UWBF_SX_AIR: 날고 있음은 상태 칸으로 다 알림), [23..29] = 0, CRC 안 (풀기는 그대로)",
          r1[22] == 1 and r1[23:30] == bytes(7) and d1 is not None, r1.hex())

    # FC 있음, 시작 자리 없음 (UWB 는 정상)
    bn = tt.Bench(lib, seed=31)
    bn.run(1500)
    bn.config_uwb()
    bn.run(800)
    _, d = own_record(lib, bn.now)
    check("FC 있음 + UWB 정상, 시작 자리 없음: VALID 없음 (FC 를 본 보드는 UWB 원본을 싣지 않음), 나이 255",
          d["flags"] & (ST_VALID | ST_RAW) == 0 and d["age"] == 255, flag_text(d["flags"]))

    # 바닥, 시작 자리 있음
    t = bn.now
    bn.tg(1)
    bn.run(3000, until=lambda: bn.ev("tg_home_ok", t))
    bn.run(300)
    _, d = own_record(lib, bn.now)
    mx, my = tt.MAP_START
    check("바닥 + 시작 자리 (UWB): VALID|FUSED, 상태 0, CONTROL 없음, 지도 위치 = 놓은 자리 ±5 cm",
          d["flags"] & (ST_VALID | ST_FUSED | ST_CONTROL | ST_RAW) == ST_VALID | ST_FUSED and d["state"] == 0 and
          math.hypot(d["x"] / 1000 - mx, d["y"] / 1000 - my) < 0.05, (flag_text(d["flags"]), d["x"], d["y"]))
    check("  목표 = 지금 자리 (제어 중 아님), 속도 0 근처, 높이 = 거리 센서 1 cm, 나이 < 21 ms (FC 위치 50 Hz)",
          d["tx"] == d["x"] and d["ty"] == d["y"] and abs(d["vx"]) < 30 and abs(d["vy"]) < 30 and d["h"] == 10 and
          d["age"] <= 20, d)
    bn.tg(9, 0.0)
    _, d_off = own_record(lib, bn.now)
    bn.tg(9, 1.0)
    _, d_on = own_record(lib, bn.now)
    check("op 9 UWB 보정 끔 -> UWB_BAD, 다시 켬 -> 지워짐", d_off["flags"] & ST_UWB_BAD and not d_on["flags"] & ST_UWB_BAD,
          (flag_text(d_off["flags"]), flag_text(d_on["flags"])))
    # 넘침: 40 m 떨어진 FC 위치, 100 m/s
    for dn, want_x in ((40.0, 32767), (-40.0, -32768)):
        m = mav.MAVLink_local_position_ned_message(bn.now, tt.FC_START[0] + dn, tt.FC_START[1], 0.0, 100.0, -100.0,
                                                   0.0).pack(bn.fc.mav)
        lib.fcl_from_fc(m, len(m), bn.now)
        _, d = own_record(lib, bn.now)
        check(f"FC 위치 북 {dn:+.0f} m, 속도 (100, -100) m/s: x {want_x} 에서 멈춤, vx 32767, vy -32768, 목표도 끝값",
              d["x"] == want_x and abs(d["y"] - round((-dn * 0.5 + my) * 1000)) < 300 and d["vx"] == 32767 and
              d["vy"] == -32768 and d["tx"] == d["x"], d)
    bn.run(100)

    # v3.7: 시작 자리(op 1)는 있는데 UWB 로 못 잡음 -> VALID 없음 (v3.6 은 FUSED 없는 VALID 로 FC 시작 자리 기준 위치)
    bh = tt.Bench(lib, seed=34)
    bh.run(1500)
    bh.config_uwb()
    bh.run(200)
    bh.uwb_on = False
    t = bh.now
    bh.tg(1)
    bh.run(3500, until=lambda: bh.ev("tg_home_fail", t))
    bh.run(600)
    _, d = own_record(lib, bh.now)
    fl = bh.flags()
    check("v3.7 시작 자리 있음 + UWB 로 못 잡음 (E tg_home_fail, TGOTO 표시 BASE, STARTED 없음, FC 위치는 새것): VALID 없음, "
          "위치·속도·목표 0, 나이 255",
          bh.ev("tg_home_fail", t) and fl is not None and fl & 1 and not fl & 2 and
          not d["flags"] & (ST_VALID | ST_FUSED | ST_RAW) and d["x"] == d["y"] == d["vx"] == d["vy"] == 0 and
          d["tx"] == d["ty"] == 0 and d["age"] == 255, (fl, flag_text(d["flags"]), d))
    lib.fcl_neighbor(2, own_record(lib, bh.now)[0], bh.now // 20, bh.now)
    ok, got = lookup(lib, 2, bh.now)
    check("  그 기록을 이웃으로 받으면: 저장은 하되 fcl_neighbor_get 거짓 (위치로 쓰지 않음)", not ok and got["flags"] == d["flags"],
          (ok, flag_text(got["flags"])))
    tube = (ctypes.c_uint8 * 32)()
    check("  관 기록도 없음 (fcl_tube_record 거짓, 같은 조건)", not lib.fcl_tube_record(tube, bh.now), "")
    bh.uwb_on = True
    t = bh.now
    bh.run(3000, until=lambda: bh.ev("tg_home_late", t))
    bh.run(300)
    _, d = own_record(lib, bh.now)
    check("  UWB 가 와서 바닥에서 늦게 잡음 (E tg_home_late): VALID|FUSED, 위치 = 놓은 자리 ±5 cm",
          bh.ev("tg_home_late", t) and d["flags"] & (ST_VALID | ST_FUSED) == ST_VALID | ST_FUSED and
          math.hypot(d["x"] / 1000 - mx, d["y"] / 1000 - my) < 0.05, (flag_text(d["flags"]), d["x"], d["y"]))
    # FC 만으로 날기 (op 2 a = 1): 시작 자리를 UWB 로 잡았어도 VALID 없음
    bh.fc.armed = True
    bh.run(1100)
    # v3.7b 검토 2: 시동만 걸린 바닥 (높이 1 cm) 은 날고 있음이 아니다: 상태 0, CONTROL·LANDING 없음, 관 AIR 없음 반지름 0
    _, d = own_record(lib, bh.now)
    tb_ = (ctypes.c_uint8 * 32)()
    tok = lib.fcl_tube_record(tb_, bh.now)
    tbb = bytes(tb_)
    check("v3.7b 시동 + 바닥 (이륙 전, 높이 0.2 m 아래): 상태 0, CONTROL·LANDING 없음, 관 있음 + AIR 없음 + 반지름 0 "
          "(이웃의 곧은 이동을 막지 않음)", d["state"] == 0 and not d["flags"] & (ST_CONTROL | ST_LANDING) and tok and
          not tbb[23] & 0x04 and struct.unpack("<f", tbb[18:22])[0] == 0.0,
          (d["state"], flag_text(d["flags"]), tok, tbb[23], struct.unpack("<f", tbb[18:22])[0]))
    bh.fc.takeoff(1.0)
    bh.run(5000, until=lambda: bh.fc.climb_to is None)
    bh.run(1500)
    bh.tg(7, tt.SPEED)
    bh.tg(8, *tt.FENCE, tt.MARGIN)
    started = tt.ack_res(bh.tg(2, 1.0)) == 0
    bh.tg(3, 0.8, 0.5)
    bh.run(800)
    _, d = own_record(lib, bh.now)
    check("v3.7 FC 만으로 날기 (op 2 a = 1, 시작 자리는 UWB 로 잡힘, 목표 (0.8, 0.5) 로 가는 중): VALID 없음, 위치·목표 0, "
          "나이 255, CONTROL, 상태 1, 관 기록 없음",
          started and not d["flags"] & (ST_VALID | ST_FUSED | ST_RAW) and d["flags"] & ST_CONTROL and d["state"] == 1 and
          d["x"] == d["y"] == d["tx"] == d["ty"] == 0 and d["age"] == 255 and not lib.fcl_tube_record(tube, bh.now),
          (started, flag_text(d["flags"]), d))
    bh.tg(6)
    bh.run(500)
    tt.BAD.append(bh.bad)

    # 날기
    bf = tt.Bench(lib, seed=32)
    check("(준비) 시작 자리, 시동, 이륙, op 2", tt.prepare(bf))
    bf.tg(3, 0.8, 0.5)
    bf.run(1200)
    _, d = own_record(lib, bf.now)
    tx_, ty_, alt, tvx, tvy = bf.truth[max(ms for ms in bf.truth if ms <= bf.now)]
    check("날기 (op 3 으로 (0.8, 0.5) 가는 중): VALID|FUSED|CONTROL, 상태 1, 목표 = (800, 500) mm",
          d["flags"] & (ST_VALID | ST_FUSED | ST_CONTROL) == ST_VALID | ST_FUSED | ST_CONTROL and d["state"] == 1 and
          (d["tx"], d["ty"]) == (800, 500), (flag_text(d["flags"]), d["state"], d["tx"], d["ty"]))
    check("  위치 = 실제 ±0.15 m, 속도 = 실제 ±0.1 m/s (밀림 고침 포함), 높이 = 1.0 m ±6 cm, 나이 < 21 ms",
          math.hypot(d["x"] / 1000 - tx_, d["y"] / 1000 - ty_) < 0.15 and
          math.hypot(d["vx"] / 1000 - tvx, d["vy"] / 1000 - tvy) < 0.1 and abs(d["h"] - 1000) < 60 and d["age"] <= 20 and
          math.hypot(tvx, tvy) > 0.2,
          f"추정 ({d['x']}, {d['y']}) 실제 ({tx_ * 1000:.0f}, {ty_ * 1000:.0f}), 속도 ({d['vx']}, {d['vy']}) "
          f"실제 ({tvx * 1000:.0f}, {tvy * 1000:.0f}), 높이 {d['h']}, 나이 {d['age']}")
    bf.run(3000)
    bf.uwb_on = False
    bf.run(3300)
    _, d = own_record(lib, bf.now)
    check("날 때 UWB 3.3 s 없음: UWB_STALE (아직 VALID, CONTROL)",
          d["flags"] & (ST_UWB_STALE | ST_VALID | ST_CONTROL) == ST_UWB_STALE | ST_VALID | ST_CONTROL,
          flag_text(d["flags"]))
    bf.uwb_on = True
    bf.run(1000)
    # FC 위치 늦음
    bf.fc.mute_position = True
    bf.run(350)
    _, d = own_record(lib, bf.now)
    check("FC 위치 350 ms 없음: VALID 없음, 위치 0, 나이 255 (RAW_UWB 도 아님), 제어는 아직 (CONTROL, 상태 1)",
          not d["flags"] & (ST_VALID | ST_RAW) and d["x"] == d["y"] == 0 and d["age"] == 255 and
          d["flags"] & ST_CONTROL and d["state"] == 1, (flag_text(d["flags"]), d))
    check("  v3.7: 제어 중이어도 VALID 가 아니면 목표도 0 (v3.6 은 목표 (800, 500) 를 실었다)", d["tx"] == d["ty"] == 0,
          (d["tx"], d["ty"]))
    t = bf.now
    bf.run(1500, until=lambda: bf.ev("tg_land_pos", t))
    _, d = own_record(lib, bf.now)          # 바로 (FC 의 다음 HEARTBEAT 가 LAND 를 알리면 표시가 지워진다)
    # v3.7b 검토 2: 보드가 제어하지 않아도 시동 + 0.2 m 넘게 떠 있으면 상태 3 (v3.7 은 0)
    check("FC 위치 1 s 없음 -> 보드가 LAND (tg_land_pos): LANDING, CONTROL 없음, 상태 3 (v3.7b: 시동 + 떠 있음, 제어 안 함)",
          bf.ev("tg_land_pos", t) and d["flags"] & ST_LANDING and not d["flags"] & ST_CONTROL and d["state"] == 3,
          (bf.ev("tg_land_pos", t)[:1], flag_text(d["flags"]), d["state"]))
    bf.fc.mute_position = False
    bf.run(3000)
    tt.BAD.extend([bn.bad, bf.bad])

    # 내려오기
    bd = tt.Bench(lib, seed=33)
    tt.prepare(bd)
    bd.run(1000)
    bd.tg(5)
    bd.run(300)
    _, d = own_record(lib, bd.now)
    check("정밀 착륙 중: 상태 2, CONTROL", d["state"] == 2 and d["flags"] & ST_CONTROL,
          (d["state"], flag_text(d["flags"])))
    tt.BAD.append(bd.bad)


# ====================================================================== 3) 보드만 시험 (FC 없음)
def test_bench(lib):
    print("\n--- 3) 보드만 시험 (TAGF_BENCH: fcl_bench, FC·노트북 없음)")
    b = Board(lib, tag=5)
    lib.fcl_uwb_ranges(b.now // 20, (ctypes.c_int32 * 3)(*ranges_mm(1.2, -0.7, 1.0)), 7, b.now)
    b.collect()
    q = [line for _, line in b.lines if line.startswith("Q,")]
    _, d = own_record(lib, b.now)
    check("fcl_bench 전 (앵커 좌표 없음): Q 줄 없음, VALID 없음", not q and not d["flags"] & ST_VALID, (q, d["flags"]))
    lib.fcl_bench(1.0)
    b.collect()
    ev = b.events("bench")
    check("fcl_bench(1.0): E bench (1000 mm, 앵커 비트 7)", ev and ev[0][1][3:5] == ["1000", "7"], ev)
    for _ in range(250):                 # UWBPOS 는 200 ms 에 하나까지 (위의 "없음" 바로 뒤라)
        b.tick()
    px, py = 1.2, -0.7
    lib.fcl_uwb_ranges(b.now // 20, (ctypes.c_int32 * 3)(*ranges_mm(px, py, 1.0)), 7, b.now)
    b.collect()
    q = [line.split(",") for _, line in b.lines if line.startswith("Q,")]
    check("노트북 없이 UWB 위치를 푼다: Q 줄 상태 0, 앵커 7, 높이 1000 mm (FC 가 없을 때의 높이), (1.2, -0.7) ±2 cm",
          q and q[-1][6] == "0" and q[-1][5] == "7" and q[-1][7] == "1000" and
          math.hypot(int(q[-1][2]) / 1000 - px, int(q[-1][3]) / 1000 - py) < 0.02, q[-1:] if q else None)
    up = [m for _, m in b.ble if m.get_type() == "DEBUG_FLOAT_ARRAY" and m.name.rstrip("\x00") == "UWBPOS"]
    check("  UWBPOS: 높이 1.0, 상태 0 + 16 x 7", up and abs(up[-1].data[6] - 1.0) < 1e-6 and up[-1].data[7] == 112,
          list(up[-1].data[:8]) if up else None)
    for _ in range(7):
        b.tick()
    _, d = own_record(lib, b.now)
    check("FC 없는 보드의 기록: VALID|RAW_UWB, 위치 = UWB 풀이, 속도 0, 높이 1000, 목표 = 자리, 나이 7 ms, 상태 0",
          d["flags"] == ST_VALID | ST_RAW and math.hypot(d["x"] / 1000 - px, d["y"] / 1000 - py) < 0.02 and
          d["vx"] == d["vy"] == 0 and d["h"] == 1000 and (d["tx"], d["ty"]) == (d["x"], d["y"]) and d["age"] == 7 and
          d["state"] == 0, (flag_text(d["flags"]), d))
    for _ in range(300):
        b.tick()
    _, d = own_record(lib, b.now)
    check("UWB 풀이가 300 ms 넘게 없음: VALID 없음", not d["flags"] & ST_VALID, flag_text(d["flags"]))
    # FC 를 처음 봄: 그 뒤로는 UWB 원본을 싣지 않는다
    hb = mav.MAVLink_heartbeat_message(mav.MAV_TYPE_QUADROTOR, mav.MAV_AUTOPILOT_ARDUPILOTMEGA, 0, 4,
                                       mav.MAV_STATE_STANDBY, 3).pack(mav.MAVLink(None, srcSystem=1, srcComponent=1))
    lib.fcl_from_fc(hb, len(hb), b.now)
    lib.fcl_uwb_ranges(b.now // 20, (ctypes.c_int32 * 3)(*ranges_mm(px, py, 1.0)), 7, b.now)
    b.collect()
    _, d = own_record(lib, b.now)
    q = [line.split(",") for _, line in b.lines if line.startswith("Q,")]
    check("FC HEARTBEAT 을 본 뒤 (위치는 아직 없음): UWB 가 정상이어도 VALID 없음, 높이는 그대로 1000 (거리 센서·FC 위치 없음)",
          not d["flags"] & ST_VALID and q and q[-1][7] == "1000", (flag_text(d["flags"]), q[-1][7] if q else None))
    # 보드만 시험이 아닌 보드: 높이 0 + 안테나
    b2 = Board(lib, tag=5)
    for i, (x, y, z) in tt.ANCHORS.items():
        m = mav.MAVLink_command_long_message(251, 191, 31010, 0, i, x, y, z, 0, 0, 0).pack(
            mav.MAVLink(None, srcSystem=250, srcComponent=190))
        lib.fcl_from_ble(m, len(m), b2.now)
    m = mav.MAVLink_command_long_message(251, 191, 31010, 0, 0, 0.045, 0, 0, 0, 0, 0).pack(
        mav.MAVLink(None, srcSystem=250, srcComponent=190))
    lib.fcl_from_ble(m, len(m), b2.now)
    lib.fcl_uwb_ranges(b2.now // 20, (ctypes.c_int32 * 3)(*ranges_mm(px, py, 0.045)), 7, b2.now)
    b2.collect()
    q = [line.split(",") for _, line in b2.lines if line.startswith("Q,")]
    check("fcl_bench 없는 보드 (노트북 설정): FC 가 없으면 전처럼 높이 = 안테나 0.045 m (바닥)", q and q[-1][7] == "45",
          q[-1:] if q else None)


# ====================================================================== 4) 받기, 거르기, N 줄
def test_receive(lib):
    print("\n--- 4) 이웃 기록 받기 fcl_neighbor: 거르기, 저장, N 줄 빠르기")
    b = Board(lib, tag=0)
    good = encode(lib, flags=ST_VALID | ST_FUSED, state=1, x=100, y=-200, vx=10, vy=-20, tx=300, ty=-400, h=950,
                  stamp=1, age=12, seq=9)
    b.nbr(0, good)
    b.nbr(6, good)
    bad_crc = bytearray(good)
    bad_crc[10] ^= 0x40
    b.nbr(2, bytes(bad_crc))
    old = (ctypes.c_uint8 * 110)()
    lib.h_dummy(33, 2, old)
    b.nbr(2, bytes(old)[20:52])
    b.collect()
    st = stats(lib)
    ok2, _ = lookup(lib, 2, b.now)
    ok0, _ = lookup(lib, 0, b.now)
    check("내 번호(0), 번호 6, CRC 틀림, 2판 무늬: 모두 버림 (받음 0, 버림 4), 저장 안 됨, N 줄 없음",
          st[:2] == (0, 4) and not ok2 and not ok0 and not b.nlines(), (st, ok2, ok0))
    ev = b.events("nbr_bad")
    check("  E nbr_bad 는 처음 한 번만 (10 s 안): 이유 3 (내 번호), 보낸 번호 0", len(ev) == 1 and ev[0][1][3:5] == ["3", "0"],
          ev)
    for _ in range(10001):
        b.tick()
    b.nbr(6, good)
    b.nbr(0, good)
    b.collect()
    ev = b.events("nbr_bad")
    check("  10 s 뒤 다시 하나: 이유 4 (번호 밖), 보낸 번호 6", len(ev) == 2 and ev[1][1][3:5] == ["4", "6"], ev)
    b.nbr(4, bytes(old)[20:52])
    bad_ver = bytearray(good)
    bad_ver[1] = 2
    b.nbr(4, bytes(bad_ver))
    t = b.now
    b.nbr(2, good)
    b.collect()
    ok, d = lookup(lib, 2, b.now)
    ev = b.events("nbr_new", t)
    check("맞는 기록 (이웃 2): 저장 (받은 ms, 프레임), E nbr_new (2, 표시 3), N 줄 하나",
          ok and all(d[k] == v for k, v in decode(lib, good)[1].items()) and d["rx_ms"] == t and
          d["rx_frame"] == t // 20 and ev and ev[0][1][3:5] == ["2", "3"] and len(b.nlines(2)) == 1, (ok, d, ev))
    n = b.nlines(2)[0][1]
    want = ["N", str(t // 20), str(t), "2", "100", "-200", "10", "-20", "300", "-400", "1", "3", "950", "9", "12"]
    check("N 줄 = N,프레임,ms,번호,x,y,vx,vy,목표 x,목표 y,상태,표시,높이,일련,나이 (15칸)", n == want, n)
    # 받은 때는 거꾸로 셈한 값이라 1 ms 앞으로 갈 수 있다 (flight.c): 새 이웃·N 줄이 다시 나오면 안 된다
    lib.fcl_neighbor(2, good, t // 20, t - 1)
    ok, d = lookup(lib, 2, t + 499)
    b.collect()
    check("  받은 때가 1 ms 뒤로 간 기록: E nbr_new 다시 없음, N 줄 더 없음, fcl_neighbor_get 참 "
          "(나이 500 + 12 + 한 프레임 20, v3.7)",
          len(b.events("nbr_new", t)) == 1 and len(b.nlines(2)) == 1 and ok and d["age_ms"] == 500 + 12 + PIPE_MS,
          (len(b.events("nbr_new", t)), len(b.nlines(2)), ok, d["age_ms"]))
    # v3.7: fcl_neighbor_get 은 앵커 지도 위의 위치 (VALID + FUSED 또는 RAW_UWB) 만 참
    res = {}
    for name, fl in (("표시 0 (VALID 없음)", 0), ("FUSED 만 (VALID 없음)", ST_FUSED | ST_CONTROL),
                     ("VALID 만 (v3.6 의 FC 시작 자리 기준)", ST_VALID | ST_CONTROL), ("VALID|FUSED", ST_VALID | ST_FUSED),
                     ("VALID|RAW_UWB (보드만 시험)", ST_VALID | ST_RAW)):
        b.nbr(3, encode(lib, flags=fl, state=1, x=700, y=-300, tx=900, ty=0, h=1000, age=5, seq=len(res)))
        ok, d = lookup(lib, 3, b.now)
        res[name] = (ok, d["x"], d["flags"])
    check("v3.7 fcl_neighbor_get: VALID 없음 / FUSED 만 / VALID 만 -> 거짓 (값은 채움), VALID|FUSED, VALID|RAW_UWB -> 참",
          [v[0] for v in res.values()] == [False, False, False, True, True] and all(v[1] == 700 for v in res.values()),
          res)

    # 빠르기: 이웃 2 는 30 ms, 이웃 3 은 40 ms 마다, 2 s
    b = Board(lib, tag=0)
    fed = {2: {}, 3: {}}
    t0 = b.now
    for k in range(2000):
        b.tick()
        for nid, every in ((2, 30), (3, 40)):
            if (b.now - t0) % every == 0:
                rec = encode(lib, flags=ST_VALID | ST_FUSED, state=1, x=nid * 1000 + k, y=-k, vx=k % 500, vy=0,
                             tx=0, ty=0, h=1000, stamp=k, age=k % 30, seq=k % 256)
                b.nbr(nid, rec)
                fed[nid][b.now] = decode(lib, rec)[1]
    b.collect()
    for nid in (2, 3):
        nl = b.nlines(nid)
        times = [int(p[2]) for _, p in nl]
        gaps = [q - p for p, q in zip(times, times[1:])]
        match = all(fed[nid].get(int(p[2])) is not None and int(p[4]) == fed[nid][int(p[2])]["x"] and
                    int(p[13]) == fed[nid][int(p[2])]["seq"] for _, p in nl)
        check(f"이웃 {nid} ({30 if nid == 2 else 40} ms 마다 2 s): N 줄 250 ms 에 하나까지 (7~9줄), 간격 >= 250 ms, "
              f"값 = 그때 받은 기록", 7 <= len(nl) <= 9 and min(gaps) >= 250 and match,
              f"{len(nl)}줄, 간격 {gaps}")
    st = stats(lib)
    check("  받은 수 = 넣은 수 (버림 0, 건너뛴 줄 0)", st == (len(fed[2]) + len(fed[3]), 0, 0), st)
    for _ in range(10000):
        b.tick()
    ev = b.events("nbr_stat")
    check("  10 s 마다 E nbr_stat (받음, 버림 누계)", ev and ev[-1][1][3:5] == [str(st[0]), "0"], ev[-1:])

    # 줄 고리 아끼기: 고리에 E 줄 8개가 쌓여 있으면 N 줄은 건너뛰고, E 줄은 끝까지 들어간다
    # (v3.7: nbr_new 는 고리에 6칸 넘게 비었을 때만이라 8개면 아직 들어간다. 더 붐빌 때는 4b) test_ring)
    b = Board(lib, tag=0)
    b.queue_lines(8)
    b.nbr(4, good)                       # nbr_new (E) 는 들어가고, N 줄은 반 이상 찬 고리라 건너뜀
    b.queue_lines(7, first=8)
    st = stats(lib)
    b.collect(drain=True)
    names = b.names()
    check("고리에 줄 8개 (E tg_speed): N 줄 건너뜀 (건너뛴 수 1), E nbr_new 와 뒤의 E tg_speed 7개는 다 들어감 (16줄)",
          st[2] == 1 and not b.nlines() and names.count("tg_speed") == 15 and names.count("nbr_new") == 1 and
          len(b.lines) == 16, (st, len(b.lines), names))
    b.tick()
    b.nbr(4, good)
    b.collect()
    check("  고리가 비면 다음 기록에 바로 N 줄 (건너뛴 것은 250 ms 를 기다리지 않음)", len(b.nlines(4)) == 1, b.nlines(4))
    for _ in range(10000):
        b.tick()
    ev = b.events("nbr_line_skip")
    check("  10 s 뒤 E nbr_line_skip (1)", ev and ev[-1][1][3] == "1", ev)


# ====================================================================== 4b) 줄 고리: 이웃·관 소식 E 줄 (v3.7)
def test_ring(lib):
    print("\n--- 4b) v3.7 줄 고리 아끼기: nbr_new / nbr_bad / ttd_tube_new / ttd_tube_bad / 누계는 6칸 넘게 빌 때만 (못 쓰면 다음에)")
    good = encode(lib, flags=ST_VALID | ST_FUSED, state=1, x=100, y=-200, h=950, age=12, seq=9)
    tb_good = tube_rec(lib)
    tb_bad = bytearray(tb_good)
    tb_bad[5] ^= 0x10                    # CRC 틀림 (이유 2)
    tb_bad = bytes(tb_bad)

    def feed(b):
        b.nbr(4, good)                   # 새 이웃 4: nbr_new + N 줄
        b.nbr(0, good)                   # 내 번호: nbr_bad (이유 3)
        b.tube(2, tb_good)               # 새 관 2: ttd_tube_new
        b.tube(3, tb_bad)                # 깨진 관 3: ttd_tube_bad (이유 2)

    def count(b, name):
        return b.names().count(name)

    b = Board(lib, tag=0)
    b.queue_lines(10)
    feed(b)
    b.queue_lines(6, first=10)           # 안전 E 줄 흉내: 소식 E 줄 뒤에도 6칸이 남아 있어야
    b.collect()
    names = b.names()
    check("고리에 E 줄 10개: nbr_new, nbr_bad, ttd_tube_new, ttd_tube_bad, N 줄 모두 미룸, 그 뒤 E 줄 6개는 다 들어감 (16줄)",
          len(b.lines) == 16 and names.count("tg_speed") == 16 and not b.nlines(), (len(b.lines), names))
    b.tick()
    feed(b)
    b.collect()
    ok = (count(b, "nbr_new") == 1 and count(b, "nbr_bad") == 1 and count(b, "ttd_tube_new") == 1 and
          count(b, "ttd_tube_bad") == 1 and len(b.nlines(4)) == 1 and b.events("nbr_new")[0][1][3:5] == ["4", "3"] and
          b.events("nbr_bad")[0][1][3:5] == ["3", "0"] and b.events("ttd_tube_new")[0][1][3:5] == ["2", "4"] and
          b.events("ttd_tube_bad")[0][1][3:5] == ["2", "3"])
    check("  고리가 비면 다음 기록·관·버림 때 바로 (10 s 를 기다리지 않음): nbr_new (4, 표시 3), nbr_bad (3, 0), "
          "ttd_tube_new (2, 표시 4), ttd_tube_bad (2, 3) 하나씩 + N 줄", ok, b.names())
    for _ in range(300):
        b.tick()
        if b.now % 30 == 0:
            feed(b)
    check("  그 뒤 0.3 s 같은 것이 이어져도 더 안 씀 (새 이웃·새 관은 10 s 못 들었을 때만, 버림은 10 s 마다)",
          [count(b, k) for k in ("nbr_new", "nbr_bad", "ttd_tube_new", "ttd_tube_bad")] == [1, 1, 1, 1],
          [count(b, k) for k in ("nbr_new", "nbr_bad", "ttd_tube_new", "ttd_tube_bad")])

    # 이웃 다섯이 한 프레임에 처음 들림 (상태 5 + 관 5): 소식은 고리 10줄까지만, 안전 E 줄 6칸은 남음
    b = Board(lib, tag=0)
    b.queue_lines(4)
    for nid in range(1, 6):
        b.nbr(nid, good)
    for nid in range(1, 6):
        b.tube(nid, tb_good)
    b.queue_lines(6, first=4)
    b.collect()
    names = b.names()
    check("이웃 다섯이 한 번에 처음 들림 (상태 5 + 관 5) + 고리에 4줄: 소식 E 줄·N 줄은 고리 10줄까지 (nbr_new 4, N 2), "
          "뒤의 E 줄 6개 다 들어감 (16줄)",
          len(b.lines) == 16 and names.count("tg_speed") == 10 and names.count("nbr_new") == 4 and len(b.nlines()) == 2,
          (len(b.lines), names, len(b.nlines())))
    b.tick()
    for nid in range(1, 6):
        b.nbr(nid, good)
    for nid in range(1, 6):
        b.tube(nid, tb_good)
    b.collect()
    new_ids = sorted(int(p[3]) for _, p in b.events("nbr_new"))
    tube_ids = sorted(int(p[3]) for _, p in b.events("ttd_tube_new"))
    check("  다음 프레임에 미룬 것 (nbr_new 1, ttd_tube_new 5): 이웃마다 하나씩, 빠짐 없음",
          new_ids == [1, 2, 3, 4, 5] and tube_ids == [1, 2, 3, 4, 5], (new_ids, tube_ids))

    # 누계 (nbr_stat): 10 s 때 고리가 붐비면 다음 10 s 에
    b = Board(lib, tag=0)
    b.nbr(4, good)
    while b.now < 9999:
        b.tick()
    b.queue_lines(10)
    b.tick(drain=False)                  # 10000 ms: 10 s 누계 차례 (고리 10줄)
    b.collect()
    first = b.events("nbr_stat")
    while b.now < 20000:
        b.tick()
    ev = b.events("nbr_stat")
    check("  누계 E nbr_stat: 10 s 때 고리가 붐비면 쓰지 않고, 다음 10 s 에 그때 누계 (1, 0)",
          not first and len(ev) == 1 and ev[0][0] == 20000 and ev[0][1][3:5] == ["1", "0"], (first, ev))


# ====================================================================== 5) 노트북으로 NBR, 가져오기
def test_status(lib):
    print("\n--- 5) 노트북으로 NBR (v3.7: 태그 모드에서만, 1 s, 돌아가며, 지도 위 위치만), fcl_neighbor_get")
    # v3.7: 태그 모드 (op 0) 전에는 보내지 않는다
    b = Board(lib, tag=0)
    rec = encode(lib, flags=ST_VALID | ST_FUSED, x=1000, y=-100, h=900, age=11, seq=1)
    for k in range(3000):
        b.tick()
        if k % 30 == 0:
            b.nbr(1, rec)
    pre = b.nbr_msgs()
    t = b.now
    b.hello()
    b.tick()
    b.tick()
    post = b.nbr_msgs(t)
    check("v3.7 태그 모드 전 (op 0 없음): 이웃 1 을 3 s 들어도 NBR 없음 -> op 0 을 받은 다음 ms 에 바로 하나",
          not pre and len(post) == 1 and post[0][0] == t + 1 and post[0][1].array_id == 1,
          (len(pre), [(ms - t, m.array_id) for ms, m in post]))

    b = Board(lib, tag=0)
    b.hello()
    fed = {}
    t0 = b.now
    stop3, stop4 = t0 + 5000, t0 + 14000
    for k in range(30000):
        b.tick()
        for nid, every, off in ((1, 30, 0), (2, 30, 3), (3, 40, 7), (4, 30, 15)):
            if nid == 3 and b.now > stop3:
                continue
            if nid == 4 and b.now > stop4:
                continue
            if (b.now - t0 - off) % every == 0:
                if nid == 2:                 # 시작 자리를 UWB 로 못 잡은 기체 (v3.7 기록: VALID 없음, 위치 0, 나이 255)
                    rec = encode(lib, flags=ST_CONTROL, state=1, h=950, stamp=k, age=255, seq=k % 256)
                else:
                    rec = encode(lib, flags=ST_VALID | ST_FUSED | (ST_CONTROL if nid == 4 else 0),
                                 state=1 if nid == 4 else 0, x=nid * 1000 + k % 1000, y=-nid * 100, vx=nid * 10,
                                 vy=-nid * 10, tx=nid * 1000, ty=-500, h=900 + nid, stamp=k, age=10 + nid, seq=k % 256)
                b.nbr(nid, rec, frame=b.now // 20)
                fed.setdefault(nid, []).append((b.now, decode(lib, rec)[1]))
    last_rx = {nid: rows[-1][0] for nid, rows in fed.items()}
    for _ in range(11000):               # 아무것도 안 들음
        b.tick()
    msgs = b.nbr_msgs()
    times = [ms for ms, _ in msgs]
    gaps = [q - p for p, q in zip(times, times[1:])]
    first_rx = min(rows[0][0] for nid, rows in fed.items() if nid != 2)
    check("NBR 는 1 s 에 하나 (간격 모두 >= 1000 ms, 처음 것은 지도 위 위치를 처음 들은 다음 ms 에 바로)",
          msgs and min(gaps) >= NBR_EVERY_MS and times[0] == first_rx + 1,
          f"{len(msgs)}개, 처음 {times[0] - first_rx if times else None} ms 뒤, 간격 {sorted(set(gaps))[:4]}")
    check("  VALID 없는 이웃 2 (기록은 30 s 내내 옴, 위치 0): NBR 에 한 번도 없음 (n6_goto 가 (0, 0) 에 그리지 않게)",
          not [1 for _, m in msgs if m.array_id == 2] and len(fed[2]) > 900, len(fed[2]))
    early = [m.array_id for ms, m in msgs if ms <= stop3]
    nxt = {1: 3, 3: 4, 4: 1}
    check("  5 s 동안: 지도 위 위치를 보낸 이웃 1, 3, 4 를 번호 차례로 돌아가며 (2 는 건너뜀)",
          len(early) >= 5 and all(q == nxt[p] for p, q in zip(early, early[1:])) and set(early[1:]) == {1, 3, 4}, early)
    mid = [m.array_id for ms, m in msgs if last_rx[3] + 10000 <= ms < last_rx[4] + 10000]
    late3 = [m.array_id for ms, m in msgs if ms >= last_rx[3] + 10000 and m.array_id == 3]
    check("  이웃 3 을 10 s 못 들은 뒤: 1, 4 만 번갈아", mid and set(mid) == {1, 4} and not late3 and
          all(p != q for p, q in zip(mid, mid[1:])), (mid[:6], late3[:3]))
    only1 = [m.array_id for ms, m in msgs if last_rx[4] + 10000 <= ms < last_rx[1] + 10000]
    none = [m.array_id for ms, m in msgs if ms >= last_rx[1] + 10000]
    check("  10 s 안에 들은 이웃이 1 하나면 1 만, 아무도 없으면 안 보냄", only1 and set(only1) == {1} and not none,
          (only1[:4], none[:4]))

    def latest(nid, ms):
        rows = [r for r in fed[nid] if r[0] < ms]    # 같은 ms 에는 fcl_tick 이 먼저 (그때 넣은 것은 다음에)
        return rows[-1] if rows else None

    bad = []
    for ms, m in msgs:
        rx, d = latest(m.array_id, ms)
        v = list(m.data[:10])
        want = [d["x"] / 1000, d["y"] / 1000, d["vx"] / 1000, d["vy"] / 1000, d["tx"] / 1000, d["ty"] / 1000,
                d["h"] / 1000, (ms - rx + d["age"] + PIPE_MS) / 1000, d["state"], d["flags"]]
        if (any(abs(a - c) > 1e-4 for a, c in zip(v, want)) or m.time_usec != (rx // 20) * FRAME_US or
                len(m.get_msgbuf()) - 12 > 60 or m.get_srcSystem() != 251):
            bad.append((ms, m.array_id, v, want))
    check("NBR 값 = [x, y, vx, vy, 목표 x, y, 높이 (m), 나이 s (지금 - 받은 때 + 보낸 쪽 나이 + 한 프레임, v3.7), 상태, 표시], "
          "time_usec = 받은 프레임 x 20 ms, 60바이트 이하, 보낸 곳 251", not bad and b.bad == 0, bad[:2])

    # 가져오기
    b = Board(lib, tag=0)
    rec = encode(lib, flags=ST_VALID | ST_FUSED, state=1, x=1, y=2, vx=3, vy=4, tx=5, ty=6, h=7, stamp=8, age=40, seq=9)
    t = b.now
    b.nbr(2, rec)
    ok0, d0 = lookup(lib, 2, t + 500)
    ok1, d1 = lookup(lib, 2, t + 501)
    check("fcl_neighbor_get: 받은 지 500 ms 까지 참, 501 ms 면 거짓 (값은 채움), "
          "나이 = 지난 ms + 보낸 쪽 나이 + 한 프레임 20 ms (v3.7)",
          ok0 and not ok1 and d0["x"] == 1 and d1["x"] == 1 and d0["age_ms"] == 500 + 40 + PIPE_MS and
          d1["age_ms"] == 501 + 40 + PIPE_MS, (ok0, ok1, d0["age_ms"], d1["age_ms"]))
    check("  못 들은 이웃 (5), 내 번호 (0), 번호 밖 (6): 거짓",
          not lookup(lib, 5, t)[0] and not lookup(lib, 0, t)[0] and not lookup(lib, 6, t)[0], "")
    lib.shim_init(0, FRAME_US)
    check("보드는 DLL 에 하나뿐: shim_init(fcl_init) 이 이웃 기록과 셈을 지운다 (둘째 기체는 기록을 직접 만들어 흉내)",
          not lookup(lib, 2, t)[0] and stats(lib) == (0, 0, 0), stats(lib))


# ====================================================================== 6) 끝에서 끝: 내 기록 -> 조각 -> 이웃
def test_loop(lib):
    print("\n--- 6) 날고 있는 기체의 기록을 조각에 실어 다른 번호로 받기 (같은 DLL 하나로)")
    b = tt.Bench(lib, seed=41)
    check("(준비) 시작 자리, 시동, 이륙, op 2", tt.prepare(b))
    check("(준비) op 0 인사 (태그 모드: v3.7 NBR 은 이때부터)", tt.ack_res(b.tg(0)) == 0, "")
    b.tg(3, -0.5, 0.6)
    b.run(1000)
    rec, d = own_record(lib, b.now)
    frags = []
    for part in (0, 1):
        pk = (ctypes.c_uint8 * 110)()
        lib.h_tx_fragment(b.now // 20, 500, 3, 0, part, rec, pk)
        frags.append(bytes(pk))
    senders = [lib.h_rx_fragment(f[:52], 112, 52, b.now) for f in frags]
    b.collect()
    ok, got = lookup(lib, 3, b.now + 10)
    nl = [line.split(",") for _, line in b.lines if line.startswith("N,")]
    check("heartbeat 조각 둘 (같은 기록) -> 이웃 3: 두 번 받음, 값 = 보낸 기록, N 줄 하나 (250 ms 안)",
          senders == [3, 3] and ok and all(got[k] == d[k] for k in FIELDS) and len(nl) == 1 and
          nl[0][4:6] == [str(d["x"]), str(d["y"])], (senders, got, d, nl))
    check("  보낸 기록: VALID|FUSED|CONTROL, 목표 (-500, 600)",
          d["flags"] & (ST_VALID | ST_FUSED | ST_CONTROL) == 7 and (d["tx"], d["ty"]) == (-500, 600), d)
    b.run(600)
    nb_ = [m for _, m in b.ble if m.get_type() == "DEBUG_FLOAT_ARRAY" and m.name.rstrip("\x00") == "NBR"]
    check("  노트북으로 NBR (이웃 3) 이 TGOTO 와 같이 나감", nb_ and nb_[0].array_id == 3 and
          abs(nb_[0].data[4] + 0.5) < 1e-3, [(m.array_id, list(m.data[:6])) for m in nb_[:1]])
    # v3.7 나이: tag_f.c 처럼 프레임 f 의 제어 계산 (+10 ms, FC 위치는 +0 ms 에 옴) 끝에 만든 기록을 f+1 에 보내고,
    # 받은 쪽은 f+1 의 제어 계산 (+10 ms) 에서 넘겨받는다. 그때 그 위치의 실제 나이 = 30 ms
    b.run(20 - b.now % 20 + 10)
    t_make = b.now
    rec, d = own_record(lib, t_make)
    b.run(20)
    pk = (ctypes.c_uint8 * 110)()
    lib.h_tx_fragment((t_make + 10) // 20, 501, 3, 0, 0, rec, pk)
    lib.h_rx_fragment(bytes(pk)[:52], 112, 52, b.now)
    ok, got = lookup(lib, 3, b.now)
    true_age = b.now - (t_make - t_make % 20)      # 가짜 FC 는 20 ms 의 배수 ms 에 위치를 보낸다
    check("  나이 (끝에서 끝): 만든 때 나이 10 ms + 한 프레임 = 넘겨받은 때의 실제 위치 나이 30 ms (v3.6 은 10 ms 로 셌다)",
          t_make % 20 == 10 and d["age"] == 10 and ok and got["age_ms"] == true_age == 30,
          f"만든 때 {t_make % 20} ms, 기록 나이 {d['age']}, fcl_neighbor_get 나이 {got['age_ms']}, 실제 {true_age}")
    tt.BAD.append(b.bad)


def main():
    out = Path(sys.argv[1]) if len(sys.argv) > 1 else Path(tempfile.mkdtemp(prefix="nbr_"))
    out.mkdir(parents=True, exist_ok=True)
    lib = build(out)
    test_format(lib)
    test_record(lib)
    test_bench(lib)
    test_receive(lib)
    test_ring(lib)
    test_status(lib)
    test_loop(lib)
    check("보드가 낸 MAVLink 에 깨진 것 없음 (Bench)", sum(tt.BAD) == 0, f"깨진 것 {sum(tt.BAD)}")
    print(f"\n통과 {len(PASSES)}, 실패 {len(FAILS)}" + (": " + " / ".join(FAILS) if FAILS else " (모두 통과)"))
    print(f"결과 폴더: {out}")
    sys.exit(1 if FAILS else 0)


if __name__ == "__main__":
    main()
