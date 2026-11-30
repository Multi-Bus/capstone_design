"""앵커를 재시작한다 (J-Link: 재시작 후 실행). 플래시는 건드리지 않는다.

    python tools/reset_anchor.py --serial 760226397        앵커 1 재시작 = 대본 시작 (판에 대본이 있으면 30 s 뒤)
    python tools/reset_anchor.py --serial 760226397 --dry-run

앵커 1 을 재시작하면 프레임 번호가 1 부터 다시 세어진다. 대본 판(anchor/A1/script/...)이면 시작 프레임(1500 = 30 s)에
"시동 + GUIDED + 위치 값 + SD 기록 중"인 기체가 함께 대본을 시작한다. 그 밖의 기체는 끼지 않고 제자리에 있는다.
UWB 는 비행 제어에 쓰지 않으므로 재시작하는 동안에도 호버는 그대로다.
"""
import argparse
import glob
import os
import shutil
import subprocess
import sys
import tempfile
from pathlib import Path

NAMES = {"760226397": "A1", "760226502": "A2", "760226407": "A3"}


def find_jlink(given):
    if given:
        return Path(given)
    name = "JLink.exe" if os.name == "nt" else "JLinkExe"
    if shutil.which(name):
        return Path(shutil.which(name))
    for pattern in (r"C:\ST\STM32CubeIDE_*\STM32CubeIDE\plugins\*jlink*\tools\bin\JLink.exe",
                    r"C:\Program Files\SEGGER\JLink*\JLink.exe", r"C:\Program Files (x86)\SEGGER\JLink*\JLink.exe",
                    str(Path.home() / "opt/SEGGER/JLink*/JLinkExe"), "/opt/SEGGER/JLink*/JLinkExe"):
        hits = sorted(glob.glob(pattern))
        if hits:
            return Path(hits[-1])
    sys.exit("J-Link Commander 를 못 찾았습니다. --jlink <JLink.exe 경로> 로 지정하세요.")


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("--serial", required=True, help="J-Link 번호 (A1 760226397)")
    p.add_argument("--jlink", help="JLink.exe 경로")
    p.add_argument("--dry-run", action="store_true")
    opt = p.parse_args()
    serial = opt.serial.lstrip("0")
    jlink = find_jlink(opt.jlink)
    args = [str(jlink), "-NoGui", "1", "-ExitOnError", "1", "-USB", serial, "-device", "NRF52833_XXAA", "-if", "SWD",
            "-speed", "4000", "-autoconnect", "1"]
    print(f"{NAMES.get(serial, '알 수 없는 보드')} (J-Link {serial}) 재시작")
    if opt.dry_run:
        print("(dry-run) " + " ".join(args) + "  명령: r, g, exit")
        return
    with tempfile.NamedTemporaryFile("w", suffix=".jlink", delete=False, encoding="ascii") as f:
        f.write("r\ng\nexit\n")
        path = f.name
    try:
        r = subprocess.run(args + ["-CommandFile", path], capture_output=True, text=True, errors="replace")
    finally:
        os.unlink(path)
    out = r.stdout + r.stderr
    if r.returncode != 0 or "Cannot connect" in out or "ERROR" in out:
        print(out[-1500:])
        sys.exit("재시작 실패")
    print("재시작함. 대본 판이면 30 s 뒤 시작합니다.")


if __name__ == "__main__":
    main()
