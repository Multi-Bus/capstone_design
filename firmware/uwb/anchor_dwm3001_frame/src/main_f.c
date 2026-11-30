/*
 * DWM3001CDK 앵커, 프레임 방식 (태그 여러 대가 차례로, 20 ms 프레임). build.py --packets f
 * 9패킷은 main.c, 태그 한 대와 하는 7패킷은 main7.c 에 그대로 있다. 태그 쪽 짝은 tag/tag_f.c.
 *
 * 프레임마다 7패킷 묶음을 태그 한 대와 한다. 패킷 형식은 frames.h 의 "프레임 방식" 부분.
 *
 *   Poll 1, 2, 3 (앵커, 간격 S) -> Response (차례인 태그, 방송) -> Final 1, 2, 3 (앵커, 간격 S)
 *
 * 앵커 1 (프레임의 기준)
 *   - 자기 시계로 ANCHOR_FRAME_US 마다 Poll 을 보낸다. 누구에게도 맞추지 않는다.
 *   - Poll 에 프레임 번호, 이번 차례의 태그 번호(프레임 번호를 태그 수로 나눈 나머지), S, D1, D2 를 싣는다.
 * 앵커 2, 3
 *   - 프레임의 시작 시각을 앵커 1 의 Poll(들리면)이나 태그의 Response(시작 = 받은 시각 - 2S - D1)에서 얻는다.
 *     내 Poll = 그 시작 + 프레임 수 x 프레임 길이 + (k-1)S. 시각은 DW3110 시계로 재고 예약 송신한다.
 *   - 프레임 번호와 S, D1, D2 도 거기서 얻는다.
 *   - HOLD_US 넘게 둘 다 못 들으면 Poll 을 멈추고 듣기만 한다(기준 없이 보내면 다른 구간과 겹칠 수 있다).
 * 공통
 *   - Final 은 Response 에 내 회차가 실려 있을 때만 보낸다: Response 받은 시각 + D2 + (k-1)S
 *
 * 2판 (anchorf-v2): Poll 에 제어를 싣는다 (frames.h 의 "2판" 참조).
 *   - 추가 슬롯 수와 일정, 방송/교환, 일정을 누가 보내는지(앵커 1 / 드론 0번), 구간 시각(post, frag, xchg)
 *   - 대본: 번호, 시작 프레임, 움직일 태그, 속도, 속도 한도
 *   이 값은 모두 앵커 1 을 빌드할 때 정한다(build.py 의 옵션). 돌아가는 중에 바꾸는 길은 없다.
 *   바꾸려면 앵커 1 만 다시 올린다. 무선 시간이 프레임의 60 % 를 넘는 설정은 빌드가 되지 않는다.
 *   - 프레임 번호는 앵커 1 을 켠 때부터 1, 2, 3 ... 으로 센다. 대본은 "시작 프레임"부터 프레임 번호를 따라 진행한다.
 *     그래서 대본을 시작하는 방법은 "앵커 1 의 전원을 넣는 것"이다.
 *   앵커 2, 3 은 앵커 1 의 Poll 에서 들은 제어를 그대로 싣는다(태그는 앵커 1 의 것만 따른다).
 */
#include <stdio.h>
#include <string.h>
#include "nrf.h"
#include "deca_probe_interface.h"
#include "deca_spi.h"
#include "port.h"
#include "radio.h"
#include "radio_config.h"
#include "program.h"
#include "anchor_sched.h"

#ifndef UWB3_ANCHOR_ID
#error Set UWB3_ANCHOR_ID (1, 2 or 3) to the address of this board.
#endif
#if UWB3_ANCHOR_ID < 1 || UWB3_ANCHOR_ID > 3
#error UWB3_ANCHOR_ID must be 1, 2 or 3.
#endif
#ifndef UWB3_ANTENNA_DELAY
#define UWB3_ANTENNA_DELAY 16385U
#endif
#ifndef ANCHOR_FRAME_US
#define ANCHOR_FRAME_US 20000U
#endif
#ifndef ANCHOR_EXTRA
#define ANCHOR_EXTRA 1U          /* 켤 때의 추가 슬롯 수 (설계서 6절: 1 = 30대에 해당) */
#endif
#ifndef ANCHOR_EXCHANGE
#define ANCHOR_EXCHANGE 0        /* 1 이면 추가 슬롯을 교환으로 */
#endif
#ifndef ANCHOR_COORD_DRONE
#define ANCHOR_COORD_DRONE 0     /* 1 이면 일정을 드론 0번이 보낸다 */
#endif
#ifndef ANCHOR_POST_US
#define ANCHOR_POST_US 1000U     /* 위치 측정이 끝난 뒤 heartbeat 까지 */
#endif
#ifndef ANCHOR_FRAG_US
#define ANCHOR_FRAG_US 600U      /* 방송 조각 사이 */
#endif
#ifndef ANCHOR_XCHG_US
#define ANCHOR_XCHG_US 700U      /* 교환 패킷 사이 */
#endif
#ifndef ANCHOR_SCRIPT
#define ANCHOR_SCRIPT 0U         /* 대본 번호. 0 이면 대본 없음(통신만) */
#endif
#ifndef ANCHOR_SCRIPT_START
#define ANCHOR_SCRIPT_START 1500U /* 대본이 시작하는 프레임 번호 (앵커 1 을 켠 뒤 30 s) */
#endif
#ifndef ANCHOR_SCRIPT_SPEED
#define ANCHOR_SCRIPT_SPEED 30U  /* cm/s */
#endif
#ifndef ANCHOR_SCRIPT_LIMIT
#define ANCHOR_SCRIPT_LIMIT 50U  /* cm/s. 태그는 이것과 자기 한도 중 작은 쪽을 쓴다 */
#endif
#ifndef ANCHOR_SCRIPT_MOVER
#define ANCHOR_SCRIPT_MOVER 255U /* 움직일 태그. 255 = 모두 */
#endif
#ifndef ANCHOR_PROGRAM
#define ANCHOR_PROGRAM 0U        /* 실험 차례 (program.h). 0 = 없음 (위의 값을 끝까지 그대로) */
#endif
#ifndef ANCHOR_PROGRAM_MOVER
#define ANCHOR_PROGRAM_MOVER 0U  /* 실험 1 에서 움직일 태그 번호 (기체 k번 = 태그 k-1) */
#endif
_Static_assert(ANCHOR_PROGRAM_MOVER < UWBF_TAGS, "ANCHOR_PROGRAM_MOVER 는 0 ~ 태그 수-1");
/* 2026-11-25 v2d: v2 + 프레임마다 들은 드론 패킷을 A<번호>D 줄로 (+ 11-26 실험 차례)
 * 2026-11-26 v2e: 앵커 2, 3 이 앵커 1 재시작 뒤 번호를 다시 맞춤 (anchor_sched.h). 앵커 1 이 앵커 2, 3 의 Poll 이
 *                 제자리(같은 프레임 번호, 내 Poll 뒤 (k-1)S)에 왔는지 A1D 줄 다섯째 칸에 남김. 실험 차례 3 (위치 오차) */
#define FW_VERSION "anchorf-v2e"
#define IS_MASTER (UWB3_ANCHOR_ID == UWBF_MASTER_ANCHOR)
#define RADIO_LIMIT_US (ANCHOR_FRAME_US * 6U / 10U)
#define CONTROL_FLAGS ((ANCHOR_EXCHANGE ? UWBF_FLAG_EXCHANGE : 0) | (ANCHOR_COORD_DRONE ? UWBF_FLAG_COORD_DRONE : 0))
/* 무선이 끝나는 때 (frames.h 의 uwbf_radio_end_us 와 같은 식. 빌드할 때 60 % 규칙을 확인한다) */
#define RADIO_HB_US (4U * UWB7_SLOT_US + UWB7_RESPONSE_DELAY_US + UWB7_FINAL_DELAY_US + ANCHOR_POST_US + \
                     (ANCHOR_COORD_DRONE ? ANCHOR_FRAG_US : 0U))
#define RADIO_END_US (ANCHOR_EXTRA == 0U ? RADIO_HB_US + ANCHOR_FRAG_US + UWBF_TAIL_US : \
                      ANCHOR_EXCHANGE ? RADIO_HB_US + 2U * ANCHOR_FRAG_US + (3U * ANCHOR_EXTRA - 1U) * ANCHOR_XCHG_US + UWBF_TAIL_US : \
                      RADIO_HB_US + (2U * ANCHOR_EXTRA + 1U) * ANCHOR_FRAG_US + UWBF_TAIL_US)
_Static_assert(ANCHOR_EXTRA <= UWBF_EXTRA_MAX, "ANCHOR_EXTRA 0 ~ 5");
_Static_assert(RADIO_END_US <= RADIO_LIMIT_US, "무선 시간이 프레임의 60 % 를 넘는다: 추가 슬롯 수나 frag, xchg 를 줄일 것");
_Static_assert(ANCHOR_POST_US >= 300U && ANCHOR_POST_US <= 2550U && ANCHOR_FRAG_US >= 300U && ANCHOR_FRAG_US <= 2550U &&
               ANCHOR_XCHG_US >= 300U && ANCHOR_XCHG_US <= 2550U, "post, frag, xchg 는 300 ~ 2550 us");
_Static_assert(ANCHOR_SCRIPT_SPEED <= ANCHOR_SCRIPT_LIMIT && ANCHOR_SCRIPT_LIMIT <= 255U, "대본 속도는 한도 이하");

/* 로그의 <단계> 칸. 1, 2, 4 는 9패킷과 같은 뜻이다. */
enum {
    SENT_POLL = 1, RECEIVED_RESPONSE = 2, SENT_FINAL = 4,
    NOT_IN_RESPONSE = 8, /* Response 는 들었는데 내 회차가 없음 = 태그가 내 Poll 을 못 받음 */
    LATE_FINAL = 16,     /* Final 예약이 늦어 못 보냄 (D2 가 짧음) */
    LATE_POLL = 32,      /* Poll 예약이 늦어 못 보냄 */
};
enum {
    TX_LEAD_US = 400,           /* Poll 송신 시작 이만큼 전에 듣기를 멈추고 예약한다 */
    FINE_US = 3000,             /* 내 차례가 이만큼 남으면 MCU 타이머 대신 DW 시계를 읽어 판단 */
    HOLD_US = 2000000,          /* 앵커 2, 3: 프레임의 기준을 이만큼 못 들으면 Poll 을 멈춘다 */
    TAG_LED_US = 500000,
    REPORT_AFTER_US = 6000,     /* Poll 뒤 이만큼 지나 로그 한 줄 (묶음이 끝난 뒤) */
    STATUS_AFTER_US = 13000,    /* 1초 요약 줄은 로그 한 줄이 다 나간 뒤에 (그 프레임의 로그 한 줄은 건너뜀) */
    STATUS_PERIOD_US = 5000000, /* 요약 줄이 길어서 그 프레임의 로그 한 줄이 빠진다. 그래서 드물게 낸다 */
    TX_GIVEUP_US = 3000,        /* 예약한 송신이 끝났다는 표시가 이만큼 늦으면 포기 */
    NO_LEAD = -1,
    HOLD_FRAMES = HOLD_US / ANCHOR_FRAME_US,  /* 앵커 2, 3 이 기준 없이 혼자 앞서 나갈 수 있는 프레임 수 */
    PLACE_TOL_US = 50,          /* 앵커 1: 앵커 2, 3 의 Poll 이 제자리에서 이만큼 안에 오면 정상 */
};
_Static_assert(ANCHOR_FRAME_US >= 10000U && ANCHOR_FRAME_US <= 1000000U, "ANCHOR_FRAME_US 10 ms ~ 1 s");

enum tx_kind { TX_NONE, TX_POLL, TX_FINAL };

/* 2026-11-25 (anchorf-v2d): 한 프레임에 들은 드론 패킷 (방송 조각, 교환, 일정).
 *   mask    비트 (3 x 슬롯 + 조각/단계): 슬롯 0 = heartbeat, 1~5 = 추가 슬롯. 조각 0, 1 (교환은 단계 0, 1, 2). 비트 18 = 일정 패킷
 *   senders 슬롯마다 4비트: 그 슬롯에서 마지막으로 들은 패킷을 보낸 태그 번호 (15 = 못 들음). 슬롯 0 이 아래 4비트
 *   anchors (v2e, 앵커 1 만) 비트 0/1 = 앵커 2/3 의 Poll 이 제자리에 옴, 비트 2/3 = 앵커 2/3 의 Poll 이 왔는데 제자리가 아님
 *           (다른 프레임 번호이거나 시각이 어긋남. 앵커 1 을 다시 켠 뒤 앵커 2, 3 이 옛 번호를 쓰면 이렇게 된다)
 * 무선 시각은 바꾸지 않는다: 프레임의 로그 한 줄은 Poll 6 ms 뒤(방송이 끝나기 전)에 나가므로, 앞 프레임에서 모은 것을
 * 다음 프레임의 로그 한 줄에 A<번호>D 줄로 붙여 함께 내보낸다. */
enum { HEARD_SCHED_BIT = 18, HEARD_NOBODY = 0xFFFFFFU };
struct drone_heard { uint32_t frame, mask, senders, anchors; };

struct round_state {
    uint32_t round, stages, response_status, poll_tx, report_at_us, status_at_us, frame;
    uint8_t turn;
    int32_t poll_lead_us, final_lead_us;
    int16_t rssi, first_path;
    bool active, awaiting;
    struct drone_heard prev;   /* 앞 프레임에 들은 드론 패킷 */
};

/* 디버거(SWD)로도 읽을 수 있게 전역에 둔다 */
struct anchor_stats {
    uint32_t polls, responses, finals;
    uint32_t heard[4];        /* [j] = 앵커 j 의 Poll 을 들은 횟수 */
    uint32_t dup_id;          /* 내 번호와 같은 번호의 Poll (번호 중복 설정!) */
    uint32_t resp_heard;      /* 들은 Response (내 회차가 없는 것 포함) */
    uint32_t not_in_resp, late_poll, late_final, tx_stuck, rx_err, rx_other;
    uint32_t legacy;          /* 9패킷 방식 패킷 (방식이 섞여 있음) */
    uint32_t syncs;           /* 기준을 잃었다가 다시 잡은 횟수 */
    uint32_t skipped;         /* 늦어서 건너뛴 프레임 */
    uint32_t drone;           /* 드론이 보낸 패킷(방송 조각, 일정, 교환)을 들은 횟수 */
    uint32_t renumber;        /* 앵커 2, 3: 앵커 1 이 다시 켜져 프레임 번호를 다시 맞춘 횟수 (v2e) */
    uint32_t in_place[4];     /* 앵커 1: [k] = 앵커 k 의 Poll 이 제자리에 온 횟수 (v2e) */
    uint32_t out_of_place[4]; /* 앵커 1: [k] = 앵커 k 의 Poll 이 제자리가 아닌 데 온 횟수 (v2e) */
};
volatile struct anchor_stats g_stats;

static struct uwb7_timing timing = { UWB7_SLOT_US, UWB7_RESPONSE_DELAY_US, UWB7_FINAL_DELAY_US };
static struct round_state cur;
static uint32_t session, round_no;
static uint32_t due_hi;       /* 내 다음 Poll 의 예약 시각 (DW 시각 상위 32비트) */
static uint32_t due_us;       /* 같은 때를 MCU 타이머로 어림한 값 */
static uint32_t due_frame;    /* 그 Poll 의 프레임 번호 */
static bool armed;            /* 보낼 Poll 이 예약돼 있음. 앵커 2, 3 은 기준을 잡은 뒤에만 */
static uint32_t ref_hi;       /* 앵커 2, 3: 프레임 ref_frame 의 시작(앵커 1 의 Poll 시각)을 내 DW 시계로 */
static uint32_t ref_frame;
static uint32_t last_sent_frame;
static enum tx_kind tx_pending;
static uint32_t tx_giveup_us;
static uint32_t last_sync_us, last_response_us, last_status_us;
static bool ever_synced;
static struct uwbf_control control;   /* 앵커 1: 지금 싣는 제어. 앵커 2, 3: 앵커 1 에서 들은 것 */
static uint8_t control_flags;         /* UWBF_FLAG_COORD_DRONE, UWBF_FLAG_EXCHANGE */
static struct drone_heard heard_now = { 0, 0, HEARD_NOBODY, 0 };   /* 지금 프레임에 들은 드론 패킷 */
static struct prog_step prog[PROG_STEPS_MAX];   /* 앵커 1 의 실험 차례 (program.h). prog_count 가 0 이면 없음 */
static unsigned prog_count, prog_now = 0xFFFFFFFFU;

/* 앵커 1: 이 프레임의 단계로 제어를 바꾼다. 단계가 바뀔 때만 바꾸고 seq 를 올린다 (태그 SD 에 K 줄) */
static void program_apply(uint32_t frame)
{
    if (prog_count == 0) {
        return;
    }
    const unsigned k = prog_step_at(prog, prog_count, frame);
    if (k == prog_now) {
        return;
    }
    prog_now = k;
    prog_apply(&prog[k], &control, &control_flags);
    ++control.seq;
}

static void note_drone(const struct uwbf_packet *p)
{
    if (p->type == UWBF_SCHED) {
        heard_now.mask |= 1UL << HEARD_SCHED_BIT;
    } else if (p->slot <= UWBF_EXTRA_MAX && p->part < 3U) {
        const unsigned shift = 4U * p->slot;
        heard_now.mask |= 1UL << (3U * p->slot + p->part);
        heard_now.senders = (heard_now.senders & ~(15UL << shift)) | ((uint32_t)(p->sender & 15U) << shift);
    }
}

/* SYS_TIME 을 읽기 전에 SYS_STATE 를 한 번 읽는다. DW3110 이 수신 중일 때 SYS_TIME 만 읽으면 예전 값이 나와서
 * 앵커 1 이 첫 Poll 을 영영 보내지 못했다 (2026-11-25 A1 실기에서 확인. 이 읽기를 넣자 50 Hz 로 정상). */
static uint32_t sys_hi(void)
{
    (void)dwt_read_reg(0xF0030UL); /* SYS_STATE_LO */
    return dwt_readsystimestamphi32();
}

static uint32_t hi_to_us(uint32_t hi)
{
    return (uint32_t)(((uint64_t)hi << 8) / UWB3_DTU_PER_UUS);
}

/* 앵커 1 은 스스로가 기준이라 늘 참이다 */
static bool synced(uint32_t now_us)
{
    return IS_MASTER || (ever_synced && (uint32_t)(now_us - last_sync_us) < HOLD_US);
}

static void set_due(uint32_t hi)
{
    due_hi = hi;
    const int32_t ahead = (int32_t)(hi - sys_hi());
    due_us = cdk_time_us() + (ahead > 0 ? hi_to_us((uint32_t)ahead) : 0U);
}

/* 앵커 2, 3: 기준(ref)에서 내 다음 Poll 을 정한다. 아직 안 보낸 프레임 중 준비할 시간이 남은 가장 이른 것. */
static void schedule_from_ref(void)
{
    const uint32_t frame_hi = uwb7_us_to_hi(ANCHOR_FRAME_US);
    const uint32_t offset_hi = uwb7_us_to_hi((UWB3_ANCHOR_ID - 1U) * timing.slot);
    const uint32_t ready_hi = sys_hi() + uwb7_us_to_hi(UWB7_SHR_US + TX_LEAD_US + 100U);
    bool renumbered;
    uint32_t frame = anchor_next_frame(ref_frame, last_sent_frame, HOLD_FRAMES, &renumbered);
    if (renumbered) {
        ++g_stats.renumber;   /* 앵커 1 이 다시 켜졌다: 옛 번호를 버리고 앵커 1 의 번호를 따른다 */
    }
    uint32_t hi = ref_hi + (frame - ref_frame) * frame_hi + offset_hi;
    while ((int32_t)(hi - ready_hi) < 0) {
        ++frame;
        hi += frame_hi;
    }
    due_frame = frame;
    armed = true;
    set_due(hi);
}

/* 앵커 2, 3: 프레임 frame 의 시작이 내 시계로 start_hi 였다는 것을 들었다 */
static void take_reference(uint32_t start_hi, const struct uwbf_frame *info)
{
    const uint32_t now_us = cdk_time_us();
    if (IS_MASTER) {
        return;
    }
    if (!synced(now_us)) {
        ++g_stats.syncs;
    }
    ever_synced = true;
    last_sync_us = now_us;
    timing = info->timing;
    ref_hi = start_hi;
    ref_frame = info->frame;
    if (tx_pending != TX_POLL) {
        schedule_from_ref();
    }
}

/* 예약 명령을 내린 때부터 송신이 실제로 시작될 때까지 남은 시간. 로그에 남겨 S, D2 를 줄일 여유를 본다. */
static int32_t lead_us(uint32_t tx_hi)
{
    const int32_t left = (int32_t)(tx_hi - uwb7_us_to_hi(UWB7_SHR_US) - sys_hi());
    return left >= 0 ? (int32_t)hi_to_us((uint32_t)left) : -(int32_t)hi_to_us((uint32_t)-left);
}

static void rx_start(void)
{
    dwt_writesysstatuslo(UWB3_ATTEMPT_EVENTS);
    dwt_rxenable(DWT_START_RX_IMMEDIATE);
}

/* ------------------------------------------------------------------ 로그 */
static void emit_report(const struct round_state *r, uint32_t now_us)
{
    char line[160];
    const bool is_synced = synced(now_us);
    if (r->stages & SENT_POLL) {
        port_led_toggle(LED_D10_POLL);
    }
    port_led(LED_D11_TAG, (uint32_t)(now_us - last_response_us) < TAG_LED_US);
    port_led(LED_D12_SYNC, is_synced);
    /* A<번호>,<회차>,<단계>,<Response RSSI>,<첫경로>,<동기 1/0>,<Response 상태>,<Poll 예약 여유 µs>,
     *  <Final 예약 여유 µs>,<프레임 번호>,<차례인 태그> */
    /* 두 번째 줄 A<번호>D,<프레임>,<mask>,<senders>,<anchors>: 그 앞 프레임에 들은 드론 패킷과 앵커 2, 3 의 Poll 이
     * 제자리에 왔는지 (위 struct drone_heard. <anchors> 는 v2e 에서 더한 한 자리 16진수 칸).
     * 한 번의 port_log 로 두 줄을 같이 보낸다 (port_log 는 앞 줄이 다 나가기 전에 부르면 버린다). 팀 분석 도구의
     * A 줄 정규식(칸 11개)은 그대로 맞고, D 줄은 모르는 줄로 지나간다. */
    snprintf(line, sizeof(line), "A%u,%lu,%lu,%d,%d,%u,%08lX,%ld,%ld,%lu,%u\r\nA%uD,%lu,%05lX,%06lX,%lX",
             (unsigned)UWB3_ANCHOR_ID,
             (unsigned long)r->round, (unsigned long)r->stages, r->rssi, r->first_path, (unsigned)is_synced,
             (unsigned long)r->response_status, (long)r->poll_lead_us, (long)r->final_lead_us,
             (unsigned long)r->frame, (unsigned)r->turn, (unsigned)UWB3_ANCHOR_ID, (unsigned long)r->prev.frame,
             (unsigned long)r->prev.mask, (unsigned long)r->prev.senders, (unsigned long)r->prev.anchors);
    port_log(line);
}

static void emit_status(uint32_t now_us)
{
    char line[256];
    /* port_log 는 한 줄 190자까지라 이름을 짧게 쓴다.
     * resp_all 들은 Response 전부, no_me 그중 내 회차가 없던 것, late 늦어서 못 보낸 Poll/Final, sdd 지금 쓰는 S/D1/D2,
     * skip 늦어서 건너뛴 프레임, frame 지금 프레임 번호 */
    snprintf(line, sizeof(line),
             "A%u_STAT,polls=%lu,resp=%lu,finals=%lu,heard1=%lu,heard2=%lu,heard3=%lu,dup_id=%lu,"
             "resp_all=%lu,no_me=%lu,late=%lu/%lu,rx_err=%lu,legacy=%lu,syncs=%lu,synced=%u,sdd=%u/%u/%u,skip=%lu,frame=%lu,"
             "log_drop=%lu,drone=%lu,ctl=%u/%u/%02X/%u",
             (unsigned)UWB3_ANCHOR_ID, (unsigned long)g_stats.polls, (unsigned long)g_stats.responses,
             (unsigned long)g_stats.finals, (unsigned long)g_stats.heard[1], (unsigned long)g_stats.heard[2],
             (unsigned long)g_stats.heard[3], (unsigned long)g_stats.dup_id, (unsigned long)g_stats.resp_heard,
             (unsigned long)g_stats.not_in_resp, (unsigned long)g_stats.late_poll,
             (unsigned long)g_stats.late_final, (unsigned long)g_stats.rx_err, (unsigned long)g_stats.legacy,
             (unsigned long)g_stats.syncs, (unsigned)synced(now_us), (unsigned)timing.slot,
             (unsigned)timing.response_delay, (unsigned)timing.final_delay, (unsigned long)g_stats.skipped,
             (unsigned long)last_sent_frame, (unsigned long)port_log_dropped(), (unsigned long)g_stats.drone,
             (unsigned)control.seq, (unsigned)control.extra, (unsigned)control_flags, (unsigned)control.command);
    port_log(line);
}

/* 무선이 조용할 때만 부른다. 묶음(약 4 ms)이 끝난 뒤에 줄을 내보낸다. */
static void housekeeping(void)
{
    const uint32_t now_us = cdk_time_us();
    if (cur.active && (int32_t)(now_us - cur.report_at_us) >= 0) {
        cur.active = false;
        emit_report(&cur, now_us);
    } else if (!cur.active && (int32_t)(now_us - cur.status_at_us) >= 0 &&
               (uint32_t)(now_us - last_status_us) >= STATUS_PERIOD_US) {
        last_status_us = now_us;
        emit_status(now_us);
    }
}

/* ------------------------------------------------------------------ Response -> Final, 다음 차례 */
static void send_final(uint64_t response_rx, struct uwb7_timing t, uint8_t tag)
{
    uint8_t frame[UWB3_FINAL_LEN];
    const struct uwb3_key key = { UWB3_ANCHOR_ID, session, cur.round };
    const uint32_t wait_us = t.final_delay + (UWB3_ANCHOR_ID - 1U) * t.slot;
    const uint32_t delayed = (uint32_t)((response_rx + (uint64_t)wait_us * UWB3_DTU_PER_UUS) >> 8);
    /* Response 를 받은 때부터 아래 예약 명령까지가 D2 의 하한을 정하므로, 꼭 필요한 일만 먼저 한다 */
    dwt_setdelayedtrxtime(delayed);
    uwbf_encode_final(frame, key, tag);
    uwb3_put32(frame + UWB3_HEADER, cur.poll_tx);
    uwb3_put32(frame + UWB3_HEADER + 4, (uint32_t)response_rx);
    uwb3_put32(frame + UWB3_HEADER + 8, ((delayed & ~1U) << 8) + UWB3_ANTENNA_DELAY);
    const int sent = uwb3_send(frame, UWB3_FINAL_LEN, DWT_START_TX_DELAYED | DWT_RESPONSE_EXPECTED);
    dwt_writesysstatuslo(UWB3_RX_EVENTS); /* Response 의 수신 표시를 지운다. 송신 끝 표시는 건드리지 않는다 */
    if (sent == DWT_SUCCESS) {
        cur.final_lead_us = lead_us(delayed);
        tx_pending = TX_FINAL;
        tx_giveup_us = cdk_time_us() + wait_us + TX_GIVEUP_US;
    } else {
        cur.stages |= LATE_FINAL;
        ++g_stats.late_final;
    }
}

static void on_response(const struct uwbf_response *response, uint32_t status)
{
    const uint64_t response_rx = uwb3_timestamp(false);
    const struct uwb7_timing t = response->info.timing;
    bool mine = false;
    ++g_stats.resp_heard;
    if (cur.awaiting) {
        cur.awaiting = false;
        if (response->info.frame == cur.frame && response->round[UWB3_ANCHOR_ID - 1] == cur.round) {
            mine = true;
            cur.stages |= RECEIVED_RESPONSE;
            cur.response_status = status;
            send_final(response_rx, t, response->tag);
        } else {
            cur.stages |= NOT_IN_RESPONSE;
            ++g_stats.not_in_resp;
        }
    }
    /* 이 프레임의 시작(앵커 1 의 Poll) = Response - (2S + D1) */
    take_reference((uint32_t)(response_rx >> 8) - uwb7_us_to_hi(2U * t.slot + t.response_delay), &response->info);
    if (mine) {
        ++g_stats.responses;
        last_response_us = cdk_time_us();
        const struct uwb3_power power = uwb3_read_power(); /* Final 예약을 걸어 둔 뒤라 시간 여유가 있다 */
        cur.rssi = power.rssi;
        cur.first_path = power.first_path;
    }
}

static void on_frame(uint32_t status)
{
    uint8_t frame[UWBF_POLL_LEN + UWB3_FCS];
    struct uwb3_key key;
    struct uwbf_frame info;
    struct uwbf_response response;
    struct uwbf_packet packet;
    uint8_t tag;
    uint16_t have = 0;
    const uint16_t length = uwbf_read_head(frame, sizeof(frame), &have);
    if (length != 0 && uwbf_decode_drone(frame, length, have, &packet, NULL)) {
        ++g_stats.drone;
        note_drone(&packet);
    } else if (length != 0 && uwbf_decode_response(frame, length, &response)) {
        on_response(&response, status);
    } else if (length != 0 && uwbf_decode_poll(frame, length, &key, &info)) {
        if (key.anchor == UWB3_ANCHOR_ID) {
            ++g_stats.dup_id;
        } else {
            ++g_stats.heard[key.anchor];
            if (IS_MASTER && key.anchor >= 2U && key.anchor <= 3U) {
                /* v2e: 앵커 2, 3 의 Poll 이 제자리(이 프레임, 내 Poll 뒤 (k-1)S)에 왔는가 */
                const uint32_t dt = (uint32_t)uwb3_timestamp(false) - cur.poll_tx;
                if (anchor_poll_in_place(info.frame, cur.frame, dt, key.anchor, timing.slot, PLACE_TOL_US,
                                         UWB3_DTU_PER_UUS)) {
                    ++g_stats.in_place[key.anchor];
                    heard_now.anchors |= 1UL << (key.anchor - 2U);
                } else {
                    ++g_stats.out_of_place[key.anchor];
                    heard_now.anchors |= 1UL << key.anchor;
                }
            }
            if (key.anchor == UWBF_MASTER_ANCHOR && (info.flags & UWBF_FLAG_MASTER)) {
                take_reference((uint32_t)(uwb3_timestamp(false) >> 8), &info);
                control = info.ctl;
                control_flags = info.flags & (UWBF_FLAG_COORD_DRONE | UWBF_FLAG_EXCHANGE);
            }
        }
    } else if (length != 0 && uwbf_decode_final(frame, length, &key, &tag)) {
        /* 다른 앵커의 Final */
    } else if (length != 0 && (frame[9] == UWB3_POLL || frame[9] == UWB3_RESPONSE || frame[9] == UWB3_FINAL ||
                               frame[9] == UWB7_POLL || frame[9] == UWB7_RESPONSE || frame[9] == UWB7_FINAL ||
                               frame[9] == UWBF_POLL_V1)) {
        ++g_stats.legacy; /* 9패킷, 태그 한 대용 7패킷, 프레임 방식 1판 펌웨어가 섞여 있음 */
    } else {
        ++g_stats.rx_other;
    }
}

/* ------------------------------------------------------------------ 듣기, Poll */
static bool time_to_prepare(void)
{
    if (!armed) {
        return false;
    }
    if (!synced(cdk_time_us())) {
        armed = false; /* 앵커 2, 3: 기준을 잃었다. 다시 들을 때까지 Poll 을 멈춘다 */
        return false;
    }
    if ((int32_t)(due_us - cdk_time_us()) > (int32_t)FINE_US) {
        return false;
    }
    const uint32_t prepare_hi = due_hi - uwb7_us_to_hi(UWB7_SHR_US + TX_LEAD_US);
    return (int32_t)(sys_hi() - prepare_hi) >= 0;
}

/* 내 Poll 을 예약할 때가 될 때까지 듣는다. 예약해 둔 송신(Poll, Final)이 끝나면 칩이 스스로 수신을 켠다. */
static void listen(void)
{
    for (;;) {
        port_wdt_feed();
        if (tx_pending == TX_NONE && time_to_prepare()) {
            break;
        }
        const uint32_t status = dwt_readsysstatuslo();
        if (tx_pending != TX_NONE) {
            if (status & DWT_INT_TXFRS_BIT_MASK) {
                if (tx_pending == TX_POLL) {
                    cur.stages |= SENT_POLL;
                    ++g_stats.polls;
                } else {
                    cur.stages |= SENT_FINAL;
                    ++g_stats.finals;
                }
                tx_pending = TX_NONE;
                dwt_writesysstatuslo(DWT_INT_TXFRS_BIT_MASK);
            } else if ((int32_t)(cdk_time_us() - tx_giveup_us) >= 0) {
                ++g_stats.tx_stuck;
                tx_pending = TX_NONE;
                cur.awaiting = false;
                dwt_forcetrxoff();
                rx_start();
                continue;
            } else {
                continue;
            }
        }
        if (status & DWT_INT_RXFCG_BIT_MASK) {
            on_frame(status);
            if (tx_pending == TX_NONE) {
                rx_start();
            }
        } else if (status & (SYS_STATUS_ALL_RX_TO | SYS_STATUS_ALL_RX_ERR)) {
            ++g_stats.rx_err;
            rx_start();
        } else {
            housekeeping();
        }
    }
    dwt_forcetrxoff();
    dwt_writesysstatuslo(UWB3_ATTEMPT_EVENTS);
}

static void send_poll(void)
{
    uint8_t frame[UWBF_POLL_LEN];
    const struct round_state old = cur;
    const uint32_t now_us = cdk_time_us();
    const uint32_t poll_hi = due_hi;
    if (IS_MASTER) {
        program_apply(due_frame);   /* 실험 차례가 있으면 이 프레임의 단계로 (없으면 아무것도 안 함) */
    }
    struct uwbf_frame info = { due_frame, (uint8_t)(due_frame % UWBF_TAGS),
                               (uint8_t)((IS_MASTER ? UWBF_FLAG_MASTER : 0) | control_flags), timing, control };
    if (IS_MASTER) {
        /* 추가 슬롯은 차례대로 돌린다. 일정을 드론 0번이 보내는 설정이면 주인 칸을 비워 둔다 */
        if (control_flags & UWBF_FLAG_COORD_DRONE) {
            memset(info.ctl.owner, UWBF_NOBODY, sizeof(info.ctl.owner));
            memset(info.ctl.partner, UWBF_NOBODY, sizeof(info.ctl.partner));
        } else {
            uwbf_round_robin(due_frame, &info.ctl);
        }
    }
    if (++round_no == 0) {
        round_no = 1;
    }
    /* 끝나 가는 프레임(old.frame)에 들은 드론 패킷을 새 줄에 넘기고 비운다. 방송은 Poll 뒤 12 ms 안에 끝나고
     * 이 함수는 다음 Poll 0.4 ms 전에 불리므로 그 프레임의 것이 다 들어 있다 */
    const struct drone_heard prev = { old.frame, heard_now.mask, heard_now.senders, heard_now.anchors };
    heard_now.mask = 0;
    heard_now.senders = HEARD_NOBODY;
    heard_now.anchors = 0;
    cur = (struct round_state){ .round = round_no, .rssi = UWB3_UNKNOWN_POWER, .first_path = UWB3_UNKNOWN_POWER,
                                .prev = prev,
                                .poll_lead_us = NO_LEAD, .final_lead_us = NO_LEAD, .active = true,
                                .report_at_us = now_us + REPORT_AFTER_US, .status_at_us = now_us + STATUS_AFTER_US,
                                .poll_tx = ((poll_hi & ~1U) << 8) + UWB3_ANTENNA_DELAY,
                                .frame = info.frame, .turn = info.turn };
    const struct uwb3_key key = { UWB3_ANCHOR_ID, session, round_no };
    uwbf_encode_poll(frame, key, &info);
    dwt_setdelayedtrxtime(poll_hi);
    if (uwb3_send(frame, UWBF_POLL_LEN, DWT_START_TX_DELAYED | DWT_RESPONSE_EXPECTED) == DWT_SUCCESS) {
        cur.poll_lead_us = lead_us(poll_hi);
        cur.awaiting = true;
        tx_pending = TX_POLL;
        tx_giveup_us = now_us + TX_LEAD_US + TX_GIVEUP_US;
    } else {
        cur.stages |= LATE_POLL;
        ++g_stats.late_poll;
        rx_start();
    }
    last_sent_frame = info.frame;
    if (IS_MASTER) {
        /* 다음 프레임. 늦어서 준비할 시간이 없으면 그만큼 프레임을 건너뛴다(프레임 번호는 시각과 함께 간다) */
        const uint32_t frame_hi = uwb7_us_to_hi(ANCHOR_FRAME_US);
        const uint32_t ready_hi = sys_hi() + uwb7_us_to_hi(UWB7_SHR_US + TX_LEAD_US + 100U);
        uint32_t next_hi = poll_hi + frame_hi;
        ++due_frame;
        while ((int32_t)(next_hi - ready_hi) < 0) {
            next_hi += frame_hi;
            ++due_frame;
            ++g_stats.skipped;
        }
        set_due(next_hi);
    } else {
        schedule_from_ref();
    }
    if (old.active) {
        emit_report(&old, now_us);
    }
}

/* ------------------------------------------------------------------ 초기화 */
static const char *radio_init(struct radio_power_info *power)
{
    if (dwt_probe((struct dwt_probe_s *)&dw3000_probe_interf) != DWT_SUCCESS) {
        return "probe";
    }
    if (!dwt_checkidlerc()) {
        return "idlerc";
    }
    if (dwt_initialise(DWT_READ_OTP_ALL) != DWT_SUCCESS) {
        return "initialise";
    }
    if (dwt_configure(&config_options) != DWT_SUCCESS) {
        return "configure";
    }
    port_set_dw_ic_spi_fastrate();
    if (radio_apply_tx_power(power) != DWT_SUCCESS) {
        return "tx_power";
    }
    dwt_setlnapamode(DWT_LNA_ENABLE | DWT_PA_ENABLE);
    dwt_settxantennadelay(UWB3_ANTENNA_DELAY);
    dwt_setrxantennadelay(UWB3_ANTENNA_DELAY);
    dwt_configciadiag(DW_CIA_DIAG_LOG_ALL);
    dwt_setrxaftertxdelay(0); /* 송신이 끝나면 바로 수신 */
    dwt_setrxtimeout(0);      /* 수신 시간 제한 없음 */
    dwt_setpreambledetecttimeout(0);
    return NULL;
}

int main(void)
{
    char line[288];
    const uint32_t reset_reason = NRF_POWER->RESETREAS;
    NRF_POWER->RESETREAS = reset_reason;
    port_init();
    control = uwbf_control_default();
    if (IS_MASTER) {
        control.extra = ANCHOR_EXTRA;
        control.post = (uint8_t)(ANCHOR_POST_US / 10U);
        control.frag = (uint8_t)(ANCHOR_FRAG_US / 10U);
        control.xchg = (uint8_t)(ANCHOR_XCHG_US / 10U);
        control.script = ANCHOR_SCRIPT;
        control.command = ANCHOR_SCRIPT != 0U ? UWBF_CMD_RUN : UWBF_CMD_IDLE;
        control.start = ANCHOR_SCRIPT_START;
        control.mover = ANCHOR_SCRIPT_MOVER;
        control.speed = ANCHOR_SCRIPT_SPEED;
        control.limit = ANCHOR_SCRIPT_LIMIT;
        control_flags = (uint8_t)CONTROL_FLAGS;
    }

    while (session == 0) {
        session = port_random32();
    }
    snprintf(line, sizeof(line),
             "A%u_BOOT,fw=" FW_VERSION ",ficr=%08lX%08lX,reset=0x%05lX,dev_id=0x%08lX,session=0x%08lX,"
             "mode=frame,frame_us=%u,tags=%u,s=%u,d1=%u,d2=%u,ant_dly=%u,hfxo=%u,k=%u,flags=%02X,post=%u,frag=%u,"
             "xchg=%u,radio_end=%lu,script=%u,start=%lu,speed=%u,limit=%u,mover=%u",
             (unsigned)UWB3_ANCHOR_ID, (unsigned long)NRF_FICR->DEVICEID[1], (unsigned long)NRF_FICR->DEVICEID[0],
             (unsigned long)reset_reason, (unsigned long)port_dw_device_id(), (unsigned long)session,
             (unsigned)ANCHOR_FRAME_US, (unsigned)UWBF_TAGS, (unsigned)timing.slot,
             (unsigned)timing.response_delay, (unsigned)timing.final_delay, (unsigned)UWB3_ANTENNA_DELAY,
             (unsigned)((NRF_CLOCK->HFCLKSTAT & CLOCK_HFCLKSTAT_SRC_Msk) == CLOCK_HFCLKSTAT_SRC_Xtal),
             (unsigned)control.extra, (unsigned)control_flags, 10U * control.post, 10U * control.frag,
             10U * control.xchg, (unsigned long)uwbf_radio_end_us(timing, &control, control_flags),
             (unsigned)control.script, (unsigned long)control.start, (unsigned)control.speed, (unsigned)control.limit,
             (unsigned)control.mover);
    port_log(line);

    struct radio_power_info power = { 0 };
    const char *failed = radio_init(&power);
    port_log_flush(30000U);
    if (failed != NULL) {
        snprintf(line, sizeof(line), "A%u_INIT_FAILED,step=%s,dev_id=0x%08lX", (unsigned)UWB3_ANCHOR_ID, failed,
                 (unsigned long)port_dw_device_id());
        port_log(line);
        port_led(LED_D9_ERROR, true);
        for (;;) { } /* 감시 타이머가 2 s 뒤 재시작 -> 초기화 다시 시도 */
    }
    snprintf(line, sizeof(line), "A%u_READY,channel=5,tag=256,power_index=%lu,tx_power=0x%08lX,pll_bias=%lu",
             (unsigned)UWB3_ANCHOR_ID, (unsigned long)power.power_index, (unsigned long)power.tx_power,
             (unsigned long)power.pll_bias);
    port_log(line);
    port_log_flush(20000U);

    if (IS_MASTER && ANCHOR_PROGRAM != 0U) {
        /* 실험 차례: 단계마다 무선 시간이 프레임의 60 % 를 넘지 않는지 보고, 넘는 단계가 있으면 차례를 쓰지 않는다 */
        prog_count = prog_build(ANCHOR_PROGRAM, ANCHOR_FRAME_US, (uint8_t)ANCHOR_PROGRAM_MOVER, prog);
        bool ok = prog_count != 0;
        for (unsigned i = 0; i < prog_count; ++i) {
            struct uwbf_control c = control;
            uint8_t f = 0;
            prog_apply(&prog[i], &c, &f);
            const uint32_t end_us = uwbf_radio_end_us(timing, &c, f);
            ok = ok && end_us <= RADIO_LIMIT_US && c.extra <= UWBF_EXTRA_MAX;
            snprintf(line, sizeof(line), "A1_PROG,program=%u,step=%u,name=%s,from=%lu,extra=%u,flags=%02X,script=%u,"
                     "speed=%u,mover=%u,start=%lu,end=%lu,radio_end=%lu",
                     (unsigned)ANCHOR_PROGRAM, i, prog[i].name, (unsigned long)prog[i].from, (unsigned)c.extra,
                     (unsigned)f, (unsigned)c.script, (unsigned)c.speed, (unsigned)c.mover,
                     (unsigned long)prog[i].start, (unsigned long)prog[i].end, (unsigned long)end_us);
            port_log(line);
            port_log_flush(30000U);
        }
        if (!ok) {
            prog_count = 0;
            port_log("A1_PROG_REFUSED,radio_end_over_limit_or_empty");
            port_log_flush(20000U);
        }
    }

    const uint32_t now_us = cdk_time_us();
    last_status_us = now_us;
    last_response_us = now_us - TAG_LED_US;
    cur.status_at_us = now_us;
    if (IS_MASTER) {
        /* 앵커 1: 잠깐 뒤부터 프레임 1 을 시작한다 */
        due_frame = 1;
        armed = true;
        set_due(sys_hi() + uwb7_us_to_hi(5U * ANCHOR_FRAME_US));
    } else {
        /* 앵커 2, 3: 기준(앵커 1 의 Poll 이나 태그의 Response)을 들을 때까지 듣기만 한다 */
        set_due(sys_hi());
    }
    rx_start();
    for (;;) {
        listen();
        send_poll();
    }
}
