"""A1 기록(log_anchor / log_for)을 실험 단계별로 정리: 태그별 응답, heartbeat·추가 슬롯 방송 수신, 일정·교환, A2/A3.
python -I a1log_exp_summary.py <A1.log> [빠진 태그 번호 ...]"""
import collections
import sys

path = sys.argv[1]
absent = {int(x) for x in sys.argv[2:]}
TAGS = 6
steps, A, D, ST = [], {}, {}, []
for line in open(path, encoding="ascii", errors="replace"):
    p = line.strip().split(",")
    if p[0] == "A1_PROG":
        kv = dict(x.split("=", 1) for x in p[1:] if "=" in x)
        steps.append((int(kv["from"]), kv["name"], int(kv["extra"]), int(kv["flags"], 16)))
    elif p[0] == "A1" and len(p) == 11:
        try:
            A[int(p[9])] = (int(p[10]), int(p[2]))
        except ValueError:
            pass
    elif p[0] == "A1D" and len(p) >= 4:   # v2e 부터 다섯째 칸(앵커 2, 3 Poll 제자리)이 붙는다
        try:
            D[int(p[1])] = (int(p[2], 16), int(p[3], 16))
        except ValueError:
            pass
    elif p[0] == "A1_STAT":
        kv = dict(x.split("=", 1) for x in p[1:] if "=" in x)
        ST.append(kv)
if not steps:
    sys.exit("A1_PROG 줄이 없음 (실험 차례 판의 기록이 아님)")
steps.sort()
last_frame = max(A) if A else 0
print(f"기록: 프레임 {min(A)}~{last_frame} ({len(A) / 50:.0f} s), A1D {len(D)}줄, 빠진 태그 {sorted(absent) or '없음'}")
for i, (f0, name, extra, flags) in enumerate(steps):
    f1 = steps[i + 1][0] if i + 1 < len(steps) else last_frame + 1
    frames = [f for f in range(f0, f1) if f in A and f in D]
    if not frames:
        continue
    resp, nresp = collections.Counter(), collections.Counter()
    hb, nhb = collections.Counter(), collections.Counter()
    xs, nxs = collections.Counter(), collections.Counter()
    sched = xchg_full = nxchg = 0
    for f in frames:
        turn, stages = A[f]
        mask, snd = D[f]
        if turn not in absent:
            nresp[turn] += 1
            resp[turn] += bool(stages & 2)
            nhb[turn] += 1
            hb[turn] += bool(mask & 3) and (snd & 15) == turn
        if flags & 0x02:
            sched += bool(mask >> 18 & 1)
        for j in range(1, extra + 1):
            owner = (turn + j) % TAGS
            if flags & 0x04:
                partner = (owner + 1 + (f // TAGS) % (TAGS - 1)) % TAGS
                if owner in absent or partner in absent:
                    continue
                nxchg += 1
                xchg_full += (mask >> (3 * j) & 7) == 7
            elif not (flags & 0x02 and False):
                if owner in absent:
                    continue
                nxs[owner] += 1
                xs[owner] += bool(mask >> (3 * j) & 3) and (snd >> (4 * j) & 15) == owner
    t0 = (f0 - steps[0][0]) / 50
    print(f"\n== {name} (A1 을 켠 뒤 {int(t0 // 60)}:{int(t0 % 60):02d}~, 추가 슬롯 {extra}, 표시 {flags:02X}), {len(frames)} 프레임")
    print("   태그(기체)  응답      heartbeat  추가 슬롯 방송")
    for t in range(TAGS):
        if t in absent:
            continue
        r = 100 * resp[t] / max(1, nresp[t])
        h = 100 * hb[t] / max(1, nhb[t])
        x = f"{100 * xs[t] / nxs[t]:5.1f} %" if nxs[t] else "   -  "
        print(f"   {t} ({t + 1}번)    {r:5.1f} %   {h:5.1f} %    {x}")
    if flags & 0x02:
        print(f"   일정 패킷(1번 기체) 들음: {100 * sched / len(frames):.1f} %")
    if flags & 0x04:
        print(f"   교환 세 단계를 다 들음 (상대가 있는 것만): {xchg_full}/{nxchg} ({100 * xchg_full / max(1, nxchg):.1f} %)")
if len(ST) >= 2:
    a, b = ST[0], ST[-1]
    df = int(b["frame"]) - int(a["frame"])
    print(f"\nA2/A3 의 Poll 을 들음 (전체): A2 {100 * (int(b['heard2']) - int(a['heard2'])) / df:.1f} %, "
          f"A3 {100 * (int(b['heard3']) - int(a['heard3'])) / df:.1f} %, 수신 오류 {int(b['rx_err']) - int(a['rx_err'])}")
