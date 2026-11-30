/*
 * DWM3001CDK 앵커, 7패킷(묶음) 방식. 9패킷 방식은 main.c 에 그대로 있다 (build.py --mode 9 / 7).
 *
 * 태그(NUCLEO-N657 + DWM3000EVB)의 tag7.c 와 짝이다. 패킷 형식과 시각표는 frames.h 의 "7패킷" 부분.
 *
 *   Poll 1, 2, 3 (앵커, 간격 S) -> Response (태그, 방송 한 번) -> Final 1, 2, 3 (앵커, 간격 S)
 *
 * 차례 맞추기
 *   - 기준은 태그의 Response 다. 세 앵커가 같이 듣는 패킷은 이것 하나뿐이다.
 *     Response 를 들으면: 다음 묶음의 내 Poll = Response 받은 시각 + 한 바퀴 - (2S + D1) + (k-1)S
 *     묶음 안에서 앞 앵커의 Poll 을 듣고 시각을 정하지는 않는다.
 *   - 시각은 모두 DW3110 의 시계로 재고, Poll 과 Final 은 예약 송신한다(오차는 크리스털 차이 정도, 한 바퀴에 수 µs).
 *   - Response 를 못 들은 바퀴는 지난 Poll + 한 바퀴에 보낸다. HOLD_US 넘게 못 들으면 0 ~ 한 바퀴/8 난수를 더한다
 *     (태그가 안 들리는 앵커끼리 Poll 이 계속 겹치는 것을 막는다).
 *   - 다른 앵커의 Poll 은 횟수만 센다(heard1~3).
 *   - S, D1, D2 는 Response 에 실려 온 값을 따른다. 빌드 값(UWB7_*_US)은 태그를 듣기 전에만 쓴다.
 *   - Final 은 Response 에 내 회차가 실려 있을 때만 보낸다: Response 받은 시각 + D2 + (k-1)S
 */
#include <stdio.h>
#include "nrf.h"
#include "deca_probe_interface.h"
#include "deca_spi.h"
#include "port.h"
#include "radio.h"
#include "radio_config.h"

#ifndef UWB3_ANCHOR_ID
#error Set UWB3_ANCHOR_ID (1, 2 or 3) to the address of this board.
#endif
#if UWB3_ANCHOR_ID < 1 || UWB3_ANCHOR_ID > 3
#error UWB3_ANCHOR_ID must be 1, 2 or 3.
#endif
#ifndef UWB3_ANTENNA_DELAY
#define UWB3_ANTENNA_DELAY 16385U
#endif
#ifndef ANCHOR_CYCLE_US
#define ANCHOR_CYCLE_US 60000U
#endif
#define FW_VERSION "anchor7p-v1"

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
    HOLD_US = 2000000,          /* Response 를 이만큼 못 들으면 혼자 모드 */
    TAG_LED_US = 500000,
    REPORT_AFTER_US = 8000,     /* Poll 뒤 이만큼 지나 로그 한 줄 (묶음이 끝난 뒤) */
    STATUS_AFTER_US = 25000,    /* 1초 요약 줄은 로그 한 줄이 다 나간 뒤에 */
    STATUS_PERIOD_US = 1000000,
    TX_GIVEUP_US = 3000,        /* 예약한 송신이 끝났다는 표시가 이만큼 늦으면 포기 */
    NO_LEAD = -1,
};
_Static_assert(ANCHOR_CYCLE_US >= 10000U && ANCHOR_CYCLE_US <= 1000000U, "ANCHOR_CYCLE_US 10 ms ~ 1 s");

enum tx_kind { TX_NONE, TX_POLL, TX_FINAL };

struct round_state {
    uint32_t round, stages, response_status, poll_tx, report_at_us, status_at_us;
    int32_t poll_lead_us, final_lead_us;
    int16_t rssi, first_path;
    bool active, awaiting;
};

/* 디버거(SWD)로도 읽을 수 있게 전역에 둔다 */
struct anchor_stats {
    uint32_t polls, responses, finals;
    uint32_t heard[4];        /* [j] = 앵커 j 의 Poll 을 들은 횟수 */
    uint32_t dup_id;          /* 내 번호와 같은 번호의 Poll (번호 중복 설정!) */
    uint32_t resp_heard;      /* 들은 Response (내 회차가 없는 것 포함) */
    uint32_t not_in_resp, late_poll, late_final, tx_stuck, rx_err, rx_other;
    uint32_t legacy;          /* 9패킷 방식 패킷 (방식이 섞여 있음) */
    uint32_t syncs;           /* 혼자 모드에서 태그를 다시 잡은 횟수 */
};
volatile struct anchor_stats g_stats;

static struct uwb7_timing timing = { UWB7_SLOT_US, UWB7_RESPONSE_DELAY_US, UWB7_FINAL_DELAY_US };
static struct round_state cur;
static uint32_t session, round_no;
static uint32_t due_hi;       /* 내 다음 Poll 의 예약 시각 (DW 시각 상위 32비트) */
static uint32_t due_us;       /* 같은 때를 MCU 타이머로 어림한 값 */
static enum tx_kind tx_pending;
static uint32_t tx_giveup_us;
static uint32_t last_sync_us, last_response_us, last_status_us;
static bool ever_synced;
static uint32_t rng_state;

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

static uint32_t random_next(void)
{
    rng_state ^= rng_state << 13;
    rng_state ^= rng_state >> 17;
    rng_state ^= rng_state << 5;
    return rng_state;
}

static bool synced(uint32_t now_us)
{
    return ever_synced && (uint32_t)(now_us - last_sync_us) < HOLD_US;
}

static void set_due(uint32_t hi)
{
    due_hi = hi;
    const int32_t ahead = (int32_t)(hi - sys_hi());
    due_us = cdk_time_us() + (ahead > 0 ? hi_to_us((uint32_t)ahead) : 0U);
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
    char line[96];
    const bool is_synced = synced(now_us);
    if (r->stages & SENT_POLL) {
        port_led_toggle(LED_D10_POLL);
    }
    port_led(LED_D11_TAG, (uint32_t)(now_us - last_response_us) < TAG_LED_US);
    port_led(LED_D12_SYNC, is_synced);
    /* A<번호>,<회차>,<단계>,<Response RSSI>,<첫경로>,<동기 1/0>,<Response 상태>,<Poll 예약 여유 µs>,<Final 예약 여유 µs> */
    snprintf(line, sizeof(line), "A%u,%lu,%lu,%d,%d,%u,%08lX,%ld,%ld", (unsigned)UWB3_ANCHOR_ID,
             (unsigned long)r->round, (unsigned long)r->stages, r->rssi, r->first_path, (unsigned)is_synced,
             (unsigned long)r->response_status, (long)r->poll_lead_us, (long)r->final_lead_us);
    port_log(line);
}

static void emit_status(uint32_t now_us)
{
    char line[256];
    /* port_log 는 한 줄 190자까지라 이름을 짧게 쓴다.
     * resp_all 들은 Response 전부, no_me 그중 내 회차가 없던 것, late 늦어서 못 보낸 Poll/Final, sdd 지금 쓰는 S/D1/D2 */
    snprintf(line, sizeof(line),
             "A%u_STAT,polls=%lu,resp=%lu,finals=%lu,heard1=%lu,heard2=%lu,heard3=%lu,dup_id=%lu,"
             "resp_all=%lu,no_me=%lu,late=%lu/%lu,rx_err=%lu,legacy=%lu,syncs=%lu,synced=%u,sdd=%u/%u/%u,log_drop=%lu",
             (unsigned)UWB3_ANCHOR_ID, (unsigned long)g_stats.polls, (unsigned long)g_stats.responses,
             (unsigned long)g_stats.finals, (unsigned long)g_stats.heard[1], (unsigned long)g_stats.heard[2],
             (unsigned long)g_stats.heard[3], (unsigned long)g_stats.dup_id, (unsigned long)g_stats.resp_heard,
             (unsigned long)g_stats.not_in_resp, (unsigned long)g_stats.late_poll,
             (unsigned long)g_stats.late_final, (unsigned long)g_stats.rx_err, (unsigned long)g_stats.legacy,
             (unsigned long)g_stats.syncs, (unsigned)synced(now_us), (unsigned)timing.slot,
             (unsigned)timing.response_delay, (unsigned)timing.final_delay, (unsigned long)port_log_dropped());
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
static void send_final(uint64_t response_rx, struct uwb7_timing t)
{
    uint8_t frame[UWB3_FINAL_LEN];
    const struct uwb3_key key = { UWB3_ANCHOR_ID, session, cur.round };
    const uint32_t wait_us = t.final_delay + (UWB3_ANCHOR_ID - 1U) * t.slot;
    const uint32_t delayed = (uint32_t)((response_rx + (uint64_t)wait_us * UWB3_DTU_PER_UUS) >> 8);
    /* Response 를 받은 때부터 아래 예약 명령까지가 D2 의 하한을 정하므로, 꼭 필요한 일만 먼저 한다 */
    dwt_setdelayedtrxtime(delayed);
    uwb7_encode(frame, UWB7_FINAL, key);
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

static void on_response(const struct uwb7_response *response, uint32_t status)
{
    const uint64_t response_rx = uwb3_timestamp(false);
    const struct uwb7_timing t = response->timing;
    bool mine = false;
    ++g_stats.resp_heard;
    if (cur.awaiting) {
        cur.awaiting = false;
        if (response->round[UWB3_ANCHOR_ID - 1] == cur.round) {
            mine = true;
            cur.stages |= RECEIVED_RESPONSE;
            cur.response_status = status;
            send_final(response_rx, t);
        } else {
            cur.stages |= NOT_IN_RESPONSE;
            ++g_stats.not_in_resp;
        }
    }
    /* 이번 묶음의 원점(앵커 1 의 Poll) = Response - (2S + D1). 다음 묶음에서 내 Poll = 원점 + 한 바퀴 + (k-1)S */
    timing = t;
    set_due((uint32_t)(response_rx >> 8) +
            uwb7_us_to_hi(ANCHOR_CYCLE_US - 2U * t.slot - t.response_delay + (UWB3_ANCHOR_ID - 1U) * t.slot));
    const uint32_t now_us = cdk_time_us();
    if (!synced(now_us)) {
        ++g_stats.syncs;
    }
    ever_synced = true;
    last_sync_us = now_us;
    if (mine) {
        ++g_stats.responses;
        last_response_us = now_us;
        const struct uwb3_power power = uwb3_read_power(); /* Final 예약을 걸어 둔 뒤라 시간 여유가 있다 */
        cur.rssi = power.rssi;
        cur.first_path = power.first_path;
    }
}

static void on_frame(uint32_t status)
{
    uint8_t frame[UWB3_FINAL_LEN + UWB3_FCS];
    struct uwb3_key key;
    struct uwb7_response response;
    const uint16_t length = uwb3_read(frame);
    if (length != 0 && uwb7_decode_response(frame, length, &response)) {
        on_response(&response, status);
    } else if (length != 0 && uwb7_decode(frame, length, UWB7_POLL, &key)) {
        if (key.anchor == UWB3_ANCHOR_ID) {
            ++g_stats.dup_id;
        } else {
            ++g_stats.heard[key.anchor];
        }
    } else if (length != 0 && uwb7_decode(frame, length, UWB7_FINAL, &key)) {
        /* 다른 앵커의 Final */
    } else if (length != 0 && (uwb3_decode(frame, length, UWB3_POLL, &key) ||
                               uwb3_decode(frame, length, UWB3_RESPONSE, &key) ||
                               uwb3_decode(frame, length, UWB3_FINAL, &key))) {
        ++g_stats.legacy;
    } else {
        ++g_stats.rx_other;
    }
}

/* ------------------------------------------------------------------ 듣기, Poll */
static bool time_to_prepare(void)
{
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
    uint8_t frame[UWB3_HEADER];
    const struct round_state old = cur;
    const uint32_t now_us = cdk_time_us();
    const uint32_t poll_hi = due_hi;
    if (++round_no == 0) {
        round_no = 1;
    }
    cur = (struct round_state){ .round = round_no, .rssi = UWB3_UNKNOWN_POWER, .first_path = UWB3_UNKNOWN_POWER,
                                .poll_lead_us = NO_LEAD, .final_lead_us = NO_LEAD, .active = true,
                                .report_at_us = now_us + REPORT_AFTER_US, .status_at_us = now_us + STATUS_AFTER_US,
                                .poll_tx = ((poll_hi & ~1U) << 8) + UWB3_ANTENNA_DELAY };
    const struct uwb3_key key = { UWB3_ANCHOR_ID, session, round_no };
    uwb7_encode(frame, UWB7_POLL, key);
    dwt_setdelayedtrxtime(poll_hi);
    uint32_t next_hi = poll_hi + uwb7_us_to_hi(ANCHOR_CYCLE_US);
    if (uwb3_send(frame, UWB3_HEADER, DWT_START_TX_DELAYED | DWT_RESPONSE_EXPECTED) == DWT_SUCCESS) {
        cur.poll_lead_us = lead_us(poll_hi);
        cur.awaiting = true;
        tx_pending = TX_POLL;
        tx_giveup_us = now_us + TX_LEAD_US + TX_GIVEUP_US;
    } else {
        cur.stages |= LATE_POLL;
        ++g_stats.late_poll;
        next_hi = sys_hi() + uwb7_us_to_hi(ANCHOR_CYCLE_US);
        rx_start();
    }
    /* Response 를 들으면 on_response 가 이 값을 다시 맞춘다 */
    if (!synced(now_us)) {
        next_hi += uwb7_us_to_hi(random_next() % (ANCHOR_CYCLE_US / 8U));
    }
    set_due(next_hi);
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
    char line[224];
    const uint32_t reset_reason = NRF_POWER->RESETREAS;
    NRF_POWER->RESETREAS = reset_reason;
    port_init();

    while (session == 0) {
        session = port_random32();
    }
    do {
        rng_state = port_random32();
    } while (rng_state == 0);
    snprintf(line, sizeof(line),
             "A%u_BOOT,fw=" FW_VERSION ",ficr=%08lX%08lX,reset=0x%05lX,dev_id=0x%08lX,session=0x%08lX,"
             "packets=7,cycle_us=%u,s=%u,d1=%u,d2=%u,ant_dly=%u,hfxo=%u",
             (unsigned)UWB3_ANCHOR_ID, (unsigned long)NRF_FICR->DEVICEID[1], (unsigned long)NRF_FICR->DEVICEID[0],
             (unsigned long)reset_reason, (unsigned long)port_dw_device_id(), (unsigned long)session,
             (unsigned)ANCHOR_CYCLE_US, (unsigned)timing.slot, (unsigned)timing.response_delay,
             (unsigned)timing.final_delay, (unsigned)UWB3_ANTENNA_DELAY,
             (unsigned)((NRF_CLOCK->HFCLKSTAT & CLOCK_HFCLKSTAT_SRC_Msk) == CLOCK_HFCLKSTAT_SRC_Xtal));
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

    /* 처음에는 두 바퀴 동안 듣기만 한다. 그 사이 Response 를 들으면 돌고 있는 묶음에 바로 맞춘다. */
    const uint32_t now_us = cdk_time_us();
    last_status_us = now_us;
    last_response_us = now_us - TAG_LED_US;
    cur.status_at_us = now_us;
    set_due(sys_hi() +
            uwb7_us_to_hi(2U * ANCHOR_CYCLE_US + random_next() % ANCHOR_CYCLE_US));
    rx_start();
    for (;;) {
        listen();
        send_poll();
    }
}
