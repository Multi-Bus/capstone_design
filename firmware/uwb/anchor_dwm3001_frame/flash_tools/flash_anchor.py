"""앵커(DWM3001CDK)에 이 묶음의 판 하나를 올린다. SEGGER J-Link (보드의 J9 USB).

    python tools/flash_anchor.py --list                                   연결된 J-Link 번호 보기
    python tools/flash_anchor.py anchor/A1/script/s4_hold60s --serial 760226397
    python tools/flash_anchor.py anchor/A2 --serial 760226502
    python tools/flash_anchor.py <판 폴더> --serial <번호> --dry-run      명령만 보여 주고 쓰지 않음

- 판 폴더에는 hex, bin, manifest.json 이 있어야 한다. hex 의 SHA-256 이 manifest 와 다르면 쓰지 않는다.
- 이 앵커들의 J-Link 번호: A1 760226397, A2 760226502, A3 760226407. 판의 앵커 번호와 번호가 맞지 않으면
  멈춘다 (A1 판을 A2 에 쓰는 실수 방지). 다른 보드에 쓸 때만 --force.
- 팀 flash.py 와 같은 순서: 멈춤 → 쓰기(loadfile) → 확인(verifybin) → 재시작. UICR 은 건드리지 않는다.
- J-Link 는 경로에 한글이 있으면 실패하므로, 파일을 영문 임시 폴더에 복사해서 쓴다.
"""
import argparse
import glob
import hashlib
import json
import os
import shutil
import subprocess
import sys
import tempfile
from pathlib import Path

KNOWN_SERIAL = {1: "760226397", 2: "760226502", 3: "760226407"}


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


def jlink_run(jlink, args, script):
    with tempfile.NamedTemporaryFile("w", suffix=".jlink", delete=False, encoding="ascii") as f:
        f.write(script)
        path = f.name
    try:
        r = subprocess.run([str(jlink), "-NoGui", "1", "-ExitOnError", "1"] + args + ["-CommandFile", path],
                           capture_output=True, text=True, errors="replace")
    finally:
        os.unlink(path)
    return r.returncode, r.stdout + r.stderr


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("folder", nargs="?", help="판 폴더 (hex, bin, manifest.json 이 있는 곳)")
    p.add_argument("--serial", help="J-Link 번호 (보드 J9). --list 로 확인")
    p.add_argument("--jlink", help="JLink.exe 경로")
    p.add_argument("--list", action="store_true", help="연결된 J-Link 목록만 보기")
    p.add_argument("--force", action="store_true", help="알려진 번호와 앵커 번호가 달라도 쓴다")
    p.add_argument("--dry-run", action="store_true", help="확인과 명령만 보여 주고 쓰지 않는다")
    opt = p.parse_args()
    jlink = find_jlink(opt.jlink)
    if opt.list:
        _, out = jlink_run(jlink, [], "ShowEmuList\nexit\n")
        print("\n".join(line for line in out.splitlines() if "Serial number" in line or "J-Link[" in line) or out)
        return
    if not opt.folder or not opt.serial:
        sys.exit("판 폴더와 --serial 이 필요합니다 (--list 로 번호 확인)")

    folder = Path(opt.folder).resolve()
    m = json.loads((folder / "manifest.json").read_text(encoding="utf-8"))
    hexfile = folder / m["hex"]
    binfile = hexfile.with_suffix(".bin")
    if hashlib.sha256(hexfile.read_bytes()).hexdigest() != m["hex_sha256"]:
        sys.exit(f"{hexfile.name} 의 SHA-256 이 manifest 와 다릅니다. 파일이 바뀌었거나 손상됐습니다.")
    anchor = int(m["anchor_id"])
    serial = opt.serial.lstrip("0")
    if KNOWN_SERIAL.get(anchor) != serial:
        owner = next((a for a, s in KNOWN_SERIAL.items() if s == serial), None)
        msg = (f"이 판은 앵커 A{anchor} 용인데 J-Link {serial} 은 "
               + (f"A{owner} 입니다." if owner else "알려진 앵커가 아닙니다."))
        if not opt.force:
            sys.exit(msg + " 맞게 꽂았는지 확인하세요. 정말 이 보드에 쓰려면 --force.")
        print("주의: " + msg + " (--force)")
    variant = m.get("variant") or "기본"
    print(f"A{anchor} 판 [{variant}] {hexfile.name} (안테나 지연 {m['antenna_delay_dtu']}, 대본 {m['script']}, "
          f"추가 슬롯 {m['extra_slots']}) -> J-Link {serial}")

    with tempfile.TemporaryDirectory(prefix="anchor_") as tmp:
        hx, bn = Path(tmp) / "image.hex", Path(tmp) / "image.bin"
        shutil.copy2(hexfile, hx)
        shutil.copy2(binfile, bn)
        script = "\n".join(["r", "h", f'loadfile "{hx}"', f'verifybin "{bn}" 0x0', "r", "g", "exit", ""])
        args = ["-USB", serial, "-device", "NRF52833_XXAA", "-if", "SWD", "-speed", "4000", "-autoconnect", "1"]
        if opt.dry_run:
            print("(dry-run) " + " ".join([str(jlink), "-NoGui", "1", "-ExitOnError", "1"] + args))
            print("(dry-run) 명령 파일:\n" + script)
            return
        code, out = jlink_run(jlink, args, script)
    keep = ("Downloading", "O.K.", "Verify", "ERROR", "Error", "failed", "Flash download", "Comparing",
            "Cannot connect", "differs")
    print("\n".join(line for line in out.splitlines() if any(k in line for k in keep)))
    if code != 0 or "ERROR" in out or "differs" in out or "Verify failed" in out or "Cannot connect" in out:
        print(out[-2000:])
        sys.exit("플래시 실패")
    print("완료: 쓰기와 확인 끝, 재시작함")


if __name__ == "__main__":
    main()
