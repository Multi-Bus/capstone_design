r"""태그 SD 의 UWBLOG.BIN(글자 줄 + 뒤는 0)을 켤 때(TF_INFO)마다 나눠 본다. 고른 것은 .log 로 쓴다.
python -I sd_sessions.py <UWBLOG.BIN 복사본> [out 폴더] [fw 문자열(기본 tagf-v3.4)]
out 폴더를 주면 그 fw 로 켠 것마다 session_<번호>.log 를 쓴다. 카드는 건드리지 않는다 (복사본을 준다)."""
import collections
import sys
from pathlib import Path

src = Path(sys.argv[1])
out = Path(sys.argv[2]) if len(sys.argv) > 2 else None
want = sys.argv[3] if len(sys.argv) > 3 else "tagf-v3.4"
raw = src.read_bytes()
end = len(raw.rstrip(b"\x00"))
text = raw[:end].decode("ascii", errors="replace")
lines = [ln for ln in text.splitlines() if ln.strip()]
starts = [i for i, ln in enumerate(lines) if ln.startswith("TF_INFO")]
print(f"{src.name}: 쓴 글자 {end} B, 줄 {len(lines)}, 켠 횟수(TF_INFO) {len(starts)}")
bounds = list(zip(starts, starts[1:] + [len(lines)]))
if starts and starts[0] > 0:
    bounds = [(0, starts[0])] + bounds
for n, (a, b) in enumerate(bounds):
    body = lines[a:b]
    info = body[0] if body[0].startswith("TF_INFO") else "(TF_INFO 없음)"
    fw = info.split("fw=")[1].split(",")[0] if "fw=" in info else "?"
    kinds = collections.Counter(ln.split(",", 1)[0] for ln in body)
    frames = []
    for ln in body:
        p = ln.split(",")
        if len(p) > 2 and p[0] in ("C", "G", "Q", "E", "F", "R"):
            try:
                frames.append(int(p[1]))
            except ValueError:
                pass
    span = f"프레임 {min(frames)}~{max(frames)} ({(max(frames) - min(frames)) / 50:.0f} s)" if frames else "프레임 없음"
    ev = sorted({ln.split(",")[2] for ln in body if ln.startswith("E,") and len(ln.split(",")) > 2})
    print(f"[{n}] fw {fw}: 줄 {len(body)}, {span}, 종류 " + ", ".join(f"{k} {v}" for k, v in kinds.most_common(8)))
    if fw == want:
        print("     사건: " + ", ".join(ev))
        if out is not None:
            out.mkdir(parents=True, exist_ok=True)
            (out / f"session_{n}.log").write_text("\n".join(body) + "\n", encoding="ascii", errors="replace")
