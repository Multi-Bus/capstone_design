"""드론 NUCLEO-N657 의 외부 플래시(0x70000000)에 이 묶음의 판 하나를 올린다. STM32CubeProgrammer CLI.

    python tools/flash_tag.py --list                                       연결된 ST-LINK 번호 보기
    python tools/flash_tag.py tag/ID0 --sn 001900333335511135383531
    python tools/flash_tag.py tag/rollback/bridge_original --sn <번호>    되돌리기
    python tools/flash_tag.py tag/ID1 --sn <번호> --dry-run                 명령만 보여 주고 쓰지 않음

보드 준비 (README_FLIGHT_KO.md 4장): 전원을 끈 상태에서 BOOT1 = 2-3, CN9 = 1-2, PC 를 CN10 에 연결.
끝나면 전원을 끄고 BOOT0 = 1-2, BOOT1 = 1-2, CN9 = 3-4 (비행 모드)로 되돌린다.

하는 일
  1) 판 폴더의 .bin 이 sha256.txt 와 같은지 확인 (다르면 쓰지 않음)
  2) 지금 들어 있는 1 MiB 를 backups/<ST-LINK 번호>_<시각>.bin 으로 읽어 둠 (--no-backup 으로 건너뜀)
  3) 쓰고(-w) 확인(-v)하고 재시작
STM32 CLI 는 경로에 한글이 있으면 실패하므로 파일을 영문 임시 폴더를 거쳐 쓴다.
"""
import argparse
import glob
import hashlib
import shutil
import subprocess
import sys
import tempfile
import time
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
LOADER = "MX25UM51245G_STM32N6570-NUCLEO.stldr"
FLASH_BASE, BACKUP_SIZE = "0x70000000", "0x100000"


def find_cli(given):
    if given:
        return Path(given)
    if shutil.which("STM32_Programmer_CLI"):
        return Path(shutil.which("STM32_Programmer_CLI"))
    for pattern in (r"C:\ST\STM32CubeIDE_*\STM32CubeIDE\plugins\*cubeprogrammer.win32*\tools\bin\STM32_Programmer_CLI.exe",
                    r"C:\Program Files\STMicroelectronics\STM32Cube\STM32CubeProgrammer\bin\STM32_Programmer_CLI.exe",
                    r"C:\ST\**\STM32_Programmer_CLI.exe"):
        hits = sorted(glob.glob(pattern, recursive=True))
        if hits:
            return Path(hits[-1])
    sys.exit("STM32_Programmer_CLI 를 못 찾았습니다. --cli <경로> 로 지정하세요.")


def run(cmd, dry):
    print(("(dry-run) " if dry else "> ") + " ".join(str(c) for c in cmd))
    if dry:
        return 0, ""
    r = subprocess.run([str(c) for c in cmd], capture_output=True, text=True, errors="replace")
    return r.returncode, r.stdout + r.stderr


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("folder", nargs="?", help="판 폴더 (.bin 과 sha256.txt 가 있는 곳)")
    p.add_argument("--sn", help="ST-LINK 번호. --list 로 확인")
    p.add_argument("--cli", help="STM32_Programmer_CLI 경로")
    p.add_argument("--list", action="store_true", help="연결된 ST-LINK 목록만 보기")
    p.add_argument("--no-backup", action="store_true", help="쓰기 전에 지금 것을 읽어 두지 않는다")
    p.add_argument("--dry-run", action="store_true", help="확인과 명령만 보여 주고 쓰지 않는다")
    opt = p.parse_args()
    cli = find_cli(opt.cli)
    if opt.list:
        _, out = run([cli, "-l", "st-link"], False)
        print("\n".join(line for line in out.splitlines() if "ST-LINK SN" in line or "Board" in line or "Voltage" in line)
              or out)
        return
    if not opt.folder or not opt.sn:
        sys.exit("판 폴더와 --sn 이 필요합니다 (--list 로 번호 확인)")
    loader = cli.parent / "ExternalLoader" / LOADER
    if not loader.is_file():
        sys.exit(f"외부 플래시 로더가 없습니다: {loader}")

    folder = Path(opt.folder).resolve()
    want = {}
    for line in (folder / "sha256.txt").read_text(encoding="ascii").splitlines():
        if line.strip():
            h, name = line.split(None, 1)
            want[name.strip()] = h.lower()
    if len(want) != 1:
        sys.exit("sha256.txt 에 파일이 하나만 있어야 합니다")
    name, h = next(iter(want.items()))
    image = folder / name
    if hashlib.sha256(image.read_bytes()).hexdigest() != h:
        sys.exit(f"{name} 의 SHA-256 이 sha256.txt 와 다릅니다. 파일이 바뀌었거나 손상됐습니다.")
    print(f"올릴 판: {folder.relative_to(ROOT) if folder.is_relative_to(ROOT) else folder} / {name} ({h[:8]}) -> ST-LINK {opt.sn}")
    connect = ["-c", "port=SWD", f"sn={opt.sn}", "mode=HOTPLUG", "-el", loader]

    with tempfile.TemporaryDirectory(prefix="tag_") as tmp:
        if not opt.no_backup:
            dump = Path(tmp) / "backup.bin"
            code, out = run([cli] + connect + ["-r", FLASH_BASE, BACKUP_SIZE, dump], opt.dry_run)
            if not opt.dry_run:
                if code != 0 or not dump.is_file() or dump.stat().st_size != int(BACKUP_SIZE, 16):
                    print(out[-1500:])
                    sys.exit("지금 들어 있는 것을 읽지 못했습니다. 연결(CN10, BOOT1 2-3, CN9 1-2)을 확인하세요. 쓰지 않았습니다.")
                bdir = ROOT / "backups"
                bdir.mkdir(exist_ok=True)
                kept = bdir / f"{opt.sn}_{time.strftime('%Y%m%d_%H%M%S')}.bin"
                shutil.copy2(dump, kept)
                print(f"읽어 둠: {kept}  SHA-256 {hashlib.sha256(kept.read_bytes()).hexdigest()[:8]}")
        img = Path(tmp) / "image.bin"
        shutil.copy2(image, img)
        code, out = run([cli] + connect + ["-hardRst", "-w", img, FLASH_BASE, "-v"], opt.dry_run)
    if opt.dry_run:
        return
    print("\n".join(line for line in out.splitlines()
                    if any(k in line for k in ("Download", "verif", "Verif", "Error", "error", "complete"))))
    if code != 0 or "Error" in out or "verified successfully" not in out.replace("Verified", "verified"):
        print(out[-2000:])
        sys.exit("쓰기 또는 확인 실패")
    print("완료: 쓰기와 확인 끝. 전원을 끄고 점퍼를 비행 모드(BOOT0 1-2, BOOT1 1-2, CN9 3-4)로 되돌리세요.")


if __name__ == "__main__":
    main()
