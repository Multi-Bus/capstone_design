"""교환 시작이 늦은(ok=0) 경우: 어느 슬롯, 앞 슬롯에서 무엇을 했나, 그때 칩 시각과 예약 시각 차이"""
import collections
import csv
import sys

rows = list(csv.DictReader(open(sys.argv[1], encoding="utf-8-sig")))
by = collections.defaultdict(list)
for r in rows:
    by[(r["tag"], r["frame"])].append(r)
late = [r for r in rows if r["kind"] == "X" and r["direction"] == "T" and r["part"] == "0" and r["ok"] == "0"]
print("late starts:", len(late))
c = collections.Counter()
ex = 0
for r in late:
    tag, fr, slot = r["tag"], r["frame"], int(r["slot"])
    prev = [q for q in by[(tag, fr)] if q["kind"] == "X" and int(q["slot"]) == slot - 1]
    role = "-"
    if prev:
        role = "answered prev" if any(q["direction"] == "T" and q["part"] == "1" for q in prev) else \
            "started prev" if any(q["direction"] == "T" and q["part"] == "0" for q in prev) else "heard prev"
    c[(slot, role, (int(fr) // 6) % 5)] += 1
    if ex < 3:
        ex += 1
        print(f"\n tag {tag} frame {fr} slot {slot}:")
        for q in by[(tag, fr)]:
            if q["kind"] in ("X", "H") and int(q["slot"]) >= slot - 1:
                print("   ", q["kind"], q["direction"], "slot", q["slot"], "part", q["part"], q["from"], "->", q["to"],
                      "ok", q["ok"], "sched", q["scheduled_us"], "err", q["error_ns"], "hi", q["chip_time_hi32"])
print("\n(slot, 앞 슬롯에서, frame/6%5):", sorted(c.items()))
# 교환 시작이 정상인 경우 앞 슬롯에서 답한 적이 있나
ok_after_answer = 0
for r in rows:
    if r["kind"] == "X" and r["direction"] == "T" and r["part"] == "0" and r["ok"] == "1":
        prev = [q for q in by[(r["tag"], r["frame"])] if q["kind"] == "X" and int(q["slot"]) == int(r["slot"]) - 1
                and q["direction"] == "T" and q["part"] == "1"]
        ok_after_answer += bool(prev)
print("앞 슬롯에서 답하고도 제때 시작한 경우:", ok_after_answer)
