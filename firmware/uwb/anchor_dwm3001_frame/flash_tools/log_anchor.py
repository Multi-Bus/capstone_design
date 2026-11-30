"""앵커의 J-Link VCOM(115200) 출력을 파일로 남긴다. 비행마다 파일 하나.

    python tools/log_anchor.py --list                                   J-Link VCOM 포트와 앵커 번호 보기
    python tools/log_anchor.py --port COM9 --out logs/step1_run1_A1.log  Ctrl+C 로 끝냄

- 받은 줄을 그대로 쓴다 (팀 tools/frame_measure.py --anchor-logs 가 읽는 형식). A1 은 프레임마다
  A1,... 줄과 A1D,... 줄(앞 프레임에 들은 드론 패킷, README 6장)을 낸다.
- <이름>.pctime.csv 에 1초마다 PC 시각과 그때까지 받은 줄 수를 남긴다 (영상, 노트북 기록과 시각을 맞출 때).
- pyserial 이 필요하다 (C:\\n6\\venv 에는 있음).
"""
import argparse
import sys
import time
from pathlib import Path

NAMES = {"760226397": "A1", "760226502": "A2", "760226407": "A3"}


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("--port", help="COM 포트 (--list 로 확인)")
    p.add_argument("--out", help="남길 파일")
    p.add_argument("--list", action="store_true", help="J-Link VCOM 포트 목록")
    opt = p.parse_args()
    try:
        import serial
        import serial.tools.list_ports
    except ImportError:
        sys.exit("pyserial 이 없습니다: C:\\n6\\venv\\Scripts\\python.exe 로 실행하거나 pip install pyserial")
    if opt.list:
        for port in serial.tools.list_ports.comports():
            sn = (port.serial_number or "").lstrip("0")
            if "jlink" in (port.description or "").lower().replace("-", "") or sn in NAMES:
                print(f"{port.device}  J-Link {sn or '?'}  {NAMES.get(sn, '알 수 없는 보드')}  ({port.description})")
        return
    if not opt.port or not opt.out:
        sys.exit("--port 와 --out 이 필요합니다")
    out = Path(opt.out)
    out.parent.mkdir(parents=True, exist_ok=True)
    if out.exists():
        sys.exit(f"이미 있음: {out} (비행마다 새 이름으로)")
    lines, last_mark = 0, 0.0
    with serial.Serial(opt.port, 115200, timeout=0.2) as s, open(out, "wb") as f, \
            open(out.with_suffix(out.suffix + ".pctime.csv"), "w", encoding="ascii") as t:
        t.write("pc_time_unix,lines_so_far\n")
        print(f"{opt.port} -> {out}  (Ctrl+C 로 끝냄)")
        try:
            while True:
                data = s.readline()
                if data:
                    f.write(data)
                    lines += data.count(b"\n")
                now = time.time()
                if now - last_mark >= 1.0:
                    last_mark = now
                    t.write(f"{now:.3f},{lines}\n")
                    f.flush()
                    t.flush()
                    print(f"\r{lines} 줄", end="", flush=True)
        except KeyboardInterrupt:
            pass
    print(f"\n끝: {lines} 줄 -> {out}")


if __name__ == "__main__":
    main()
