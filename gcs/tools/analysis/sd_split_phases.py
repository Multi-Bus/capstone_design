r"""실험 2~5 태그 기록(5대)을 단계별로 나눈다. A2/A3 의 옛 번호로 생긴 유령 프레임(번호 >= 40000)은 뺀다.
python -I sd_split_phases.py <실험\sd 폴더> <out 폴더>
단계 프레임은 A1 차례 2 (program.h): 1500, 7500, 13500, 19500, 25500, 31500."""
import sys
from pathlib import Path

SD, OUT = Path(sys.argv[1]), Path(sys.argv[2])
PHASES = [("exp2_base_k1", 1500, 7500), ("exp3a_k3", 7500, 13500), ("exp3b_k5", 13500, 19500),
          ("exp4_sched_drone0", 19500, 25500), ("exp5_exchange_x3", 25500, 31500)]
GHOST = 40000
files = sorted(SD.glob("*번기체/exp2-5_tag*.log"))
print(f"{len(files)} 태그 기록")
for name, f0, f1 in PHASES:
    d = OUT / name
    d.mkdir(parents=True, exist_ok=True)
    for src in files:
        tag = src.stem.split("_tag")[-1]
        keep, ghost = [], 0
        for line in open(src, encoding="ascii", errors="replace"):
            if line.startswith("TF_"):
                keep.append(line)
                continue
            p = line.split(",", 2)
            try:
                fr = int(p[1])
            except (IndexError, ValueError):
                continue
            if fr >= GHOST:
                ghost += 1
                continue
            if f0 <= fr < f1:
                keep.append(line)
        (d / f"tag{tag}.raw.log").write_text("".join(keep), encoding="ascii")
    print(f"{name}: 프레임 {f0}~{f1 - 1} ({(f1 - f0) / 50:.0f} s), {len(files)}개 파일")
