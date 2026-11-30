/* PC 시험용: fcl.c 를 공유 라이브러리로 만들어 tag/test_fcl.py 가 부른다. 보드에는 들어가지 않는다. */
#include <string.h>
#include "fcl.h"

static uint8_t fc_out[65536], ble_out[65536];
static unsigned fc_len, ble_len, room = sizeof(fc_out);

/* v3.7: tag_f.c 흉내 (ttd_multisim.py, test_ttd.py). tag_f.c 의 같은 이름 변수와 같은 일을 한다 */
static struct { uint32_t frame; uint8_t rec[UWBF_STATE_LEN]; bool fresh; } s_nbr[UWBF_TAGS], s_tube[UWBF_TAGS];
static uint8_t s_state[UWBF_STATE_LEN], s_tube_rec[UWBF_TUBE_LEN], s_buffer[UWBF_DATA_LEN];
static uint32_t s_state_frame, s_tube_frame;
static bool s_state_ok, s_tube_ok;
static uint16_t s_serial;
static unsigned s_id, s_frame_ms = 20;
enum { S_STATE_MAX_FRAMES = 3, S_TUBE_GAP_MIN_US = 450, S_HEAD_BYTES = UWBF_POLL_LEN + UWB3_FCS };

static bool put(uint8_t *buffer, unsigned *have, const uint8_t *data, unsigned length)
{
    if (*have + length > room) {
        return false;
    }
    memcpy(buffer + *have, data, length);
    *have += length;
    return true;
}

static bool to_fc(const uint8_t *data, unsigned length) { return put(fc_out, &fc_len, data, length); }
static bool to_ble(const uint8_t *data, unsigned length) { return put(ble_out, &ble_len, data, length); }

void shim_init(unsigned id, unsigned frame_us)
{
    static const struct fcl_io io = { to_fc, to_ble };
    fc_len = ble_len = 0;
    room = sizeof(fc_out);
    memset(s_nbr, 0, sizeof(s_nbr));
    memset(s_tube, 0, sizeof(s_tube));
    s_state_ok = s_tube_ok = false;
    s_serial = 0;
    s_id = id;
    s_frame_ms = frame_us / 1000U;
    fcl_init((uint8_t)id, frame_us, &io);
}

void shim_room(unsigned bytes) { room = bytes; }

static unsigned take(uint8_t *buffer, unsigned *have, uint8_t *out, unsigned max)
{
    const unsigned n = *have < max ? *have : max;
    memcpy(out, buffer, n);
    memmove(buffer, buffer + n, *have - n);
    *have -= n;
    return n;
}

unsigned shim_take_fc(uint8_t *out, unsigned max) { return take(fc_out, &fc_len, out, max); }
unsigned shim_take_ble(uint8_t *out, unsigned max) { return take(ble_out, &ble_len, out, max); }

void shim_control(unsigned frame, unsigned script, unsigned command, unsigned start, unsigned mover, unsigned speed,
                  unsigned limit, int log_ok, unsigned now_ms)
{
    struct uwbf_control c = uwbf_control_default();
    c.script = (uint8_t)script;
    c.command = (uint8_t)command;
    c.start = start;
    c.mover = (uint8_t)mover;
    c.speed = (uint8_t)speed;
    c.limit = (uint8_t)limit;
    fcl_control(frame, &c, log_ok != 0, now_ms);
}

/* ---- v3.7 tag_f.c 흉내 ---- */
/* tag_f.c 의 control_step (비행용) 과 같은 순서: flight_control -> flight_uwb (내 차례 거리가 있을 때) -> flight_neighbors
 * -> flight_tubes -> flight_after_control (fcl_tick) -> flight_state_record -> flight_tube_record.
 * 받은 때는 flight.c 와 같은 셈 (지금 - (지금 프레임 - 받은 프레임) x 프레임 길이) */
void shim_frame(unsigned frame, int have_ranges, const int32_t *mm, unsigned valid, int log_ok, unsigned now_ms)
{
    struct uwbf_control c = uwbf_control_default();
    fcl_control(frame, &c, log_ok != 0, now_ms);
    if (have_ranges) {
        fcl_uwb_ranges(frame, mm, (uint8_t)valid, now_ms);
    }
    for (unsigned id = 0; id < UWBF_TAGS; ++id) {
        if (s_nbr[id].fresh) {
            s_nbr[id].fresh = false;
            const uint32_t late = frame - s_nbr[id].frame;
            fcl_neighbor((uint8_t)id, s_nbr[id].rec, s_nbr[id].frame, late <= 250U ? now_ms - late * s_frame_ms : now_ms);
        }
    }
    for (unsigned id = 0; id < UWBF_TAGS; ++id) {
        if (s_tube[id].fresh) {
            s_tube[id].fresh = false;
            const uint32_t late = frame - s_tube[id].frame;
            fcl_tube((uint8_t)id, s_tube[id].rec, s_tube[id].frame, late <= 250U ? now_ms - late * s_frame_ms : now_ms);
        }
    }
    fcl_tick(now_ms);
    fcl_state_record(s_state, now_ms);
    s_state_ok = true;
    s_state_frame = frame;
    s_tube_ok = fcl_tube_record(s_tube_rec, now_ms);
    s_tube_frame = frame;
}

/* tag_f.c 의 prepare_next + run_broadcast: 방송 하나 (조각 0, 1 의 110 바이트씩, 일련번호 하나).
 * 조각 0 = 빈 무늬 + [20..51] 내 상태, 조각 1 = 칩 버퍼의 [15..51] 을 고쳐 쓴 것 (관이 있으면 관, 없으면 조각 번호만).
 * frag_10us = Poll 의 frag (조각 간격). 돌려주는 것: 둘째 조각에 관을 실었으면 1 */
int shim_tx_broadcast(unsigned frame, unsigned slot, unsigned frag_10us, uint8_t *out0, uint8_t *out1)
{
    const struct uwbf_packet p = { frame, s_serial++, UWBF_DATA, (uint8_t)s_id, UWBF_NOBODY, (uint8_t)slot, 0,
                                   UWBF_DATA_FRAGS };
    uwbf_encode_data(s_buffer, &p);
    if (s_state_ok && frame - s_state_frame <= S_STATE_MAX_FRAMES) {
        memcpy(s_buffer + UWBF_STATE_AT, s_state, UWBF_STATE_LEN);
    }
    memcpy(out0, s_buffer, UWBF_DATA_LEN);
    int tube = 0;
    if (s_tube_ok && frame - s_tube_frame <= S_STATE_MAX_FRAMES && 10U * frag_10us >= S_TUBE_GAP_MIN_US) {
        uint8_t patch[UWBF_PART1_PATCH_LEN];
        uwbf_part1_patch(patch, (uint8_t)s_id, p.serial, s_tube_rec);
        memcpy(s_buffer + UWBF_PART1_PATCH_AT, patch, UWBF_PART1_PATCH_LEN);
        tube = 1;
    } else {
        s_buffer[15] = 1;
    }
    memcpy(out1, s_buffer, UWBF_DATA_LEN);
    return tube;
}

/* tag_f.c 의 받기 (주 반복문의 read_head + uwbf_decode_drone + on_drone_packet): 머리 52 바이트만 본다.
 * length = 받은 PSDU 길이 (FCS 포함, 112). 돌려주는 것: 보낸 번호 x 4 + 옮긴 칸 (0 없음 1 상태 2 관), 못 풀면 -1 */
int shim_rx_fragment(const uint8_t *frame_bytes, unsigned length)
{
    uint8_t head[S_HEAD_BYTES];
    const unsigned have = length < S_HEAD_BYTES ? length : S_HEAD_BYTES;
    memcpy(head, frame_bytes, have);
    struct uwbf_packet p;
    struct uwbf_control sched = uwbf_control_default();
    if (!uwbf_decode_drone(head, (uint16_t)length, (uint16_t)have, &p, &sched) || p.type != UWBF_DATA ||
        p.sender >= UWBF_TAGS) {
        return -1;
    }
    int slot = UWBF_RX_NONE;
    if (have >= UWBF_STATE_AT + UWBF_STATE_LEN) {
        slot = uwbf_rx_slot(p.part, head + UWBF_STATE_AT);
        if (slot != UWBF_RX_NONE) {
            uint32_t *f = slot == UWBF_RX_TUBE ? &s_tube[p.sender].frame : &s_nbr[p.sender].frame;
            uint8_t *rec = slot == UWBF_RX_TUBE ? s_tube[p.sender].rec : s_nbr[p.sender].rec;
            bool *fresh = slot == UWBF_RX_TUBE ? &s_tube[p.sender].fresh : &s_nbr[p.sender].fresh;
            memcpy(rec, head + UWBF_STATE_AT, UWBF_STATE_LEN);
            *f = p.frame;
            *fresh = true;
        }
    }
    return (int)p.sender * 4 + slot;
}

/* frames.h 의 4판 도움 함수 (test_ttd.py 가 부른다). v = p0x p0y p1x p1y r, seq, flags, stamp */
void shim_put_tube(const float *v, unsigned seq, unsigned flags, unsigned stamp, uint8_t *out)
{
    const struct uwbf_tube t = { v[0], v[1], v[2], v[3], v[4], (uint8_t)seq, (uint8_t)flags, (uint16_t)stamp };
    uwbf_put_tube(out, &t);
}

/* 0 = 받음 (v[0..4] 와 meta[0..2] = seq, flags, stamp), 아니면 uwbf_tube_check 의 값 */
int shim_get_tube(const uint8_t *in, float *v, unsigned *meta)
{
    struct uwbf_tube t;
    if (!uwbf_get_tube(in, &t)) {
        return uwbf_tube_check(in);
    }
    v[0] = t.p0x;
    v[1] = t.p0y;
    v[2] = t.p1x;
    v[3] = t.p1y;
    v[4] = t.r;
    meta[0] = t.seq;
    meta[1] = t.flags;
    meta[2] = t.stamp;
    return 0;
}

int shim_rx_slot(unsigned part, const uint8_t *rec) { return uwbf_rx_slot((uint8_t)part, rec); }

void shim_part1_patch(unsigned sender, unsigned serial, const uint8_t *tube, uint8_t *out)
{
    uwbf_part1_patch(out, (uint8_t)sender, (uint16_t)serial, tube);
}
