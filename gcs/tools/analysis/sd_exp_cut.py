"""태그 SD 기록에서 실험 2~5 구간만 잘라내고(A1 이 마지막으로 처음부터 켜진 뒤 seq 1 -> 7 이 이어진 곳), 간단히 본다.
python -I sd_exp_cut.py <tagN_runM.raw.log> <out.log>
잘라낸 파일: 머리 줄(TF_*) + 그 K 줄부터 기록 끝까지 (그 뒤 A1 이 다시 켜졌으면 거기까지)."""
import collections
import sys

src, out = sys.argv[1], sys.argv[2]
lines = open(src, encoding="ascii", errors="replace").read().splitlines()
head = [l for l in lines[:20] if l.startswith("TF_")]
# 'K,1,1,' 또는 프레임이 작고 seq 1 인 K 줄 가운데, 뒤에 seq 7 (31500) 이 이어지는 마지막 것
ks = [(i, l.split(",")) for i, l in enumerate(lines) if l.startswith("K,")]
start = None
for n, (i, p) in enumerate(ks):
    if p[2] == "1" and int(p[1]) < 1500 and any(q[2] == "7" for _, q in ks[n + 1:n + 8]):
        start = i
if start is None:
    sys.exit("seq 1 -> 7 이 이어진 실험 구간을 못 찾음")
end = len(lines)
for i, p in ks:
    if i > start and int(p[1]) < 1500 and p[2] == "1":
        end = i            # 그 뒤 A1 이 다시 처음부터 켜짐
        break
body = lines[start:end]
open(out, "w", encoding="ascii").write("\n".join(head + body) + "\n")
kinds = collections.Counter(l.split(",", 1)[0] for l in body)
frames = [int(l.split(",")[1]) for l in body if l.startswith("F,")]
R = [l.split(",") for l in body if l.startswith("R,")]
ok = collections.Counter((p[2], p[4]) for p in R)
print(f"{out}: {len(body)}줄, 프레임 {min(frames)}~{max(frames)} ({(max(frames) - min(frames)) / 50:.0f} s), 줄 종류 "
      + ", ".join(f"{k} {v}" for k, v in kinds.most_common(10)))
for a in ("1", "2", "3"):
    n = ok[(a, "1")] + ok[(a, "0")]
    print(f"   앵커 A{a}: 거리 {ok[(a, '1')]}/{n} 유효 ({100 * ok[(a, '1')] / max(1, n):.1f} %)")
S = [l.split(",") for l in body if l.startswith("S,")]
if S:
    print(f"   기록 버림 누계 {S[-1][2]}, 수신 오류 누계 {S[-1][3]}")
D = [l.split(",") for l in body if l.startswith("D,")]
if D:
    print(f"   SD 상태 {D[-1][2]}, 쓰기 오류 {D[-1][6]}, 버린 글자 {D[-1][5]}")
E = [l for l in body if l.startswith("E,")]
print(f"   사건 {len(E)}개: " + ", ".join(sorted({l.split(',')[2] for l in E})))
