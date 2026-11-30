"""DWM3001CDK 앵커 펌웨어 빌드 (Windows / Linux 공용).

    python build.py --id 2                 # 앵커 2번, 9패킷 -> build/A2/anchor_A2.hex
    python build.py --id 1 --id 2 --id 3   # 세 대 모두
    python build.py --packets 7 --id 1 --id 2 --id 3   # 7패킷 -> build/7p/A1/anchor7_A1.hex ...
    python build.py --packets f --id 1 --id 2 --id 3   # 프레임 방식(태그 여러 대) -> build/f/A1/anchorf_A1.hex ...

컴파일러: --gcc-bin 으로 지정하거나, PATH 의 arm-none-eabi-gcc, 없으면 STM32CubeIDE 안의 GNU Tools 를 찾는다.
9패킷: 세 앵커는 같은 --slot-us 로 빌드해야 한다.
7패킷: 세 앵커는 같은 --cycle-us 로 빌드한다. S, D1, D2 는 태그가 Response 에 실어 보내는 값을 따르므로
       --s-us / --d1-us / --d2-us 는 태그를 듣기 전에만 쓰인다.
프레임: 세 앵커와 태그는 같은 --tags 로 빌드한다. 프레임 길이(--frame-us)와 S, D1, D2 는 앵커 1 의 값이 기준이고
       앵커 2, 3 과 태그는 앵커 1 이 Poll 에 실어 보내는 값을 따른다. 값을 바꾸려면 앵커 1 만 다시 올리면 된다.
"""
import argparse
import glob
import hashlib
import json
import os
import shutil
import subprocess
import sys
import time
from pathlib import Path

ROOT = Path(__file__).resolve().parent
SRC = ROOT / "src"
TP = ROOT / "third_party"
DRV = TP / "qorvo_dwt_uwb_driver"
MDK = TP / "nordic_mdk"
CMSIS = TP / "cmsis"
EXE = ".exe" if os.name == "nt" else ""

COMMON_SOURCES = [SRC / "port.c", SRC / "radio_config.c", SRC / "syscalls.c"]
THIRD_PARTY_SOURCES = [
    DRV / "deca_interface.c", DRV / "deca_compat.c", DRV / "deca_rsl.c",
    DRV / "lib" / "qmath" / "src" / "qmath.c", DRV / "dw3000" / "dw3000_device.c",
    MDK / "system_nrf52833.c", MDK / "gcc_startup_nrf52833.S",
]
INCLUDES = [SRC, DRV, DRV / "lib" / "qmath" / "include", MDK, CMSIS]
CPU = ["-mcpu=cortex-m4", "-mthumb", "-mfloat-abi=soft"]


def find_gcc_bin(given):
    if given:
        return Path(given)
    on_path = shutil.which("arm-none-eabi-gcc")
    if on_path:
        return Path(on_path).parent
    patterns = [
        "/opt/st/stm32cubeide_*/plugins/*gnu-tools-for-stm32*/tools/bin",
        r"C:\ST\STM32CubeIDE_*\STM32CubeIDE\plugins\*gnu-tools-for-stm32*\tools\bin",
        r"C:\Program Files (x86)\Arm GNU Toolchain arm-none-eabi\*\bin",
        r"C:\Program Files\Arm GNU Toolchain arm-none-eabi\*\bin",
    ]
    for pattern in patterns:
        hits = sorted(glob.glob(pattern))
        if hits:
            return Path(hits[-1])
    sys.exit("arm-none-eabi-gcc 를 못 찾았습니다. --gcc-bin <툴체인 bin 폴더> 로 지정하세요.")


def run(cmd):
    result = subprocess.run([str(c) for c in cmd], capture_output=True, text=True)
    if result.stdout:
        print(result.stdout, end="")
    if result.stderr:
        print(result.stderr, end="", file=sys.stderr)
    if result.returncode != 0:
        sys.exit(f"실패: {Path(cmd[0]).name} (종료 코드 {result.returncode})")
    return result


def build(anchor_id, opt, gcc_bin):
    gcc = gcc_bin / f"arm-none-eabi-gcc{EXE}"
    objcopy = gcc_bin / f"arm-none-eabi-objcopy{EXE}"
    size = gcc_bin / f"arm-none-eabi-size{EXE}"
    seven, framed = opt.packets == "7", opt.packets == "f"
    if framed:
        tail = f"_{opt.variant}" if opt.variant else ""
        out, stem, main_source = ROOT / "build" / "f" / f"A{anchor_id}{tail}", f"anchorf_A{anchor_id}{tail}", "main_f.c"
    elif seven:
        out, stem, main_source = ROOT / "build" / "7p" / f"A{anchor_id}", f"anchor7_A{anchor_id}", "main7.c"
    else:
        out, stem, main_source = ROOT / "build" / f"A{anchor_id}", f"anchor_A{anchor_id}", "main.c"
    own_sources = [SRC / main_source] + COMMON_SOURCES
    obj_dir = out / "obj"
    obj_dir.mkdir(parents=True, exist_ok=True)
    defines = [
        "-DNRF52833_XXAA", "-DUSE_DRV_DW3000", "-D__STARTUP_CLEAR_BSS", "-D__START=main",
        f"-DUWB3_ANCHOR_ID={anchor_id}", f"-DUWB3_ANTENNA_DELAY={opt.antenna_delay}U",
        f"-DCDK_POWER_INDEX={opt.power_index}",
    ]
    if framed:
        defines += [f"-DANCHOR_FRAME_US={opt.frame_us}U", f"-DUWBF_TAGS={opt.tags}", f"-DUWB7_SLOT_US={opt.s_us}",
                    f"-DUWB7_RESPONSE_DELAY_US={opt.d1_us}", f"-DUWB7_FINAL_DELAY_US={opt.d2_us}",
                    f"-DANCHOR_EXTRA={opt.extra}U", f"-DANCHOR_EXCHANGE={int(opt.exchange)}",
                    f"-DANCHOR_COORD_DRONE={int(opt.coord_drone)}", f"-DANCHOR_POST_US={opt.post_us}U",
                    f"-DANCHOR_FRAG_US={opt.frag_us}U", f"-DANCHOR_XCHG_US={opt.xchg_us}U",
                    f"-DANCHOR_SCRIPT={opt.script}U", f"-DANCHOR_SCRIPT_START={opt.script_start}U",
                    f"-DANCHOR_SCRIPT_SPEED={opt.script_speed}U", f"-DANCHOR_SCRIPT_LIMIT={opt.script_limit}U",
                    f"-DANCHOR_SCRIPT_MOVER={255 if opt.script_mover < 0 else opt.script_mover}U",
                    f"-DANCHOR_PROGRAM={opt.program}U", f"-DANCHOR_PROGRAM_MOVER={opt.program_mover}U"]
    elif seven:
        defines += [f"-DANCHOR_CYCLE_US={opt.cycle_us}U", f"-DUWB7_SLOT_US={opt.s_us}",
                    f"-DUWB7_RESPONSE_DELAY_US={opt.d1_us}", f"-DUWB7_FINAL_DELAY_US={opt.d2_us}"]
    else:
        defines += [f"-DANCHOR_SLOT_US={opt.slot_us}U"]
    level = opt.opt or ("-O2" if seven or framed else "-Os")
    common = CPU + ["-std=c11", level, "-g", "-ffunction-sections", "-fdata-sections"] + defines + \
        [f"-I{p}" for p in INCLUDES]
    objects = []
    for source in own_sources + THIRD_PARTY_SOURCES:
        obj = obj_dir / (source.stem + ".o")
        warn = ["-Wall", "-Wextra", "-Werror"] if source in own_sources else ["-w"]
        lang = ["-x", "assembler-with-cpp"] if source.suffix == ".S" else []
        run([gcc] + common + warn + lang + ["-c", source, "-o", obj])
        objects.append(obj)
    elf = out / f"{stem}.elf"
    run([gcc] + CPU + objects + [
        "-nostartfiles", "--specs=nano.specs",
        f"-L{MDK}", f"-T{MDK / 'nrf52833_xxaa.ld'}", "-Wl,--gc-sections",
        f"-Wl,-Map={out / f'{stem}.map'}", "-lm", "-o", elf])
    hexfile = elf.with_suffix(".hex")
    run([objcopy, "-O", "ihex", elf, hexfile])
    # 섹션 사이 정렬 빈틈을 지워진 플래시 값(0xFF)으로 채운다. 0x00 이면 flash.py 의 verifybin 이 그 자리에서 실패한다.
    run([objcopy, "-O", "binary", "--gap-fill", "0xFF", elf, elf.with_suffix(".bin")])
    run([size, elf])
    digest = hashlib.sha256(hexfile.read_bytes()).hexdigest()
    manifest = {
        "anchor_id": anchor_id, "packets": opt.packets,
        "firmware": "anchorf-v2e" if framed else "anchor7p-v1" if seven else "anchor3to1-v1",
        "antenna_delay_dtu": opt.antenna_delay, "tx_power_index": opt.power_index, "optimization": level,
        "channel": 5, "hex": hexfile.name, "hex_sha256": digest,
        "built": time.strftime("%Y-%m-%d %H:%M:%S"), "gcc": str(gcc),
    }
    if framed:
        manifest.update(frame_us=opt.frame_us, tags=opt.tags, s_us=opt.s_us, d1_us=opt.d1_us, d2_us=opt.d2_us,
                        extra_slots=opt.extra, exchange=opt.exchange, coord_drone=opt.coord_drone, post_us=opt.post_us,
                        frag_us=opt.frag_us, xchg_us=opt.xchg_us, script=opt.script, script_start=opt.script_start,
                        script_speed_cm_s=opt.script_speed, script_limit_cm_s=opt.script_limit,
                        script_mover=opt.script_mover, variant=opt.variant, program=opt.program,
                        program_mover=opt.program_mover)
    elif seven:
        manifest.update(cycle_us=opt.cycle_us, s_us=opt.s_us, d1_us=opt.d1_us, d2_us=opt.d2_us)
    else:
        manifest.update(slot_us=opt.slot_us)
    (out / "manifest.json").write_text(json.dumps(manifest, indent=2, ensure_ascii=False), encoding="utf-8")
    label = "프레임 방식" if framed else f"{opt.packets}패킷"
    print(f"A{anchor_id} ({label}): {hexfile.relative_to(ROOT)}  sha256 {digest}")


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("--id", type=int, action="append", required=True, choices=[1, 2, 3], help="앵커 번호")
    p.add_argument("--packets", default="9", choices=["9", "7", "f"],
                   help="9 = src/main.c, 7 = src/main7.c, f = src/main_f.c (프레임 방식). 기본 9")
    p.add_argument("--frame-us", type=int, default=20000, help="프레임 방식: 프레임 길이 (us). 기본 20000")
    p.add_argument("--tags", type=int, default=6, help="프레임 방식: 태그 수 (번호 0 ~ tags-1). 기본 6")
    # 아래는 프레임 방식에서 앵커 1 에만 뜻이 있다. 앵커 2, 3 은 앵커 1 에서 들은 값을 따른다
    p.add_argument("--extra", type=int, default=1, choices=range(6),
                   help="프레임 방식(앵커 1): 프레임당 추가 슬롯 수. 0, 1 = 30대에 해당(기본), 3 = 16대에 해당, 5")
    p.add_argument("--exchange", action="store_true", help="프레임 방식(앵커 1): 추가 슬롯을 교환(패킷 3개)으로")
    p.add_argument("--coord-drone", action="store_true", help="프레임 방식(앵커 1): 일정을 드론 0번이 보내게")
    p.add_argument("--post-us", type=int, default=1000, help="프레임 방식(앵커 1): 위치 측정 뒤 heartbeat 까지. 기본 1000")
    p.add_argument("--frag-us", type=int, default=600, help="프레임 방식(앵커 1): 방송 조각 사이. 기본 600")
    p.add_argument("--xchg-us", type=int, default=700, help="프레임 방식(앵커 1): 교환 패킷 사이. 기본 700")
    p.add_argument("--variant", default="", help="프레임 방식: 결과 폴더 이름에 붙일 말 (build/f/A1_<말>/). "
                   "설정이 다른 앵커 1 을 여러 개 만들어 둘 때")
    p.add_argument("--script", type=int, default=0, help="프레임 방식(앵커 1): 대본 번호. 0 = 대본 없음(기본)")
    p.add_argument("--script-start", type=int, default=1500,
                   help="프레임 방식(앵커 1): 대본이 시작하는 프레임 번호. 기본 1500 (앵커 1 을 켠 뒤 30 s)")
    p.add_argument("--script-speed", type=int, default=30, help="프레임 방식(앵커 1): 대본 속도 cm/s. 기본 30")
    p.add_argument("--script-limit", type=int, default=50, help="프레임 방식(앵커 1): 속도 한도 cm/s. 기본 50")
    p.add_argument("--script-mover", type=int, default=-1,
                   help="프레임 방식(앵커 1): 움직일 태그 번호. -1 = 모두(기본)")
    p.add_argument("--program", type=int, default=0, choices=[0, 1, 2, 3],
                   help="프레임 방식(앵커 1): 실험 차례 (src/program.h). 0 = 없음(기본), 1 = 실험 1 직선 속도 4단계, "
                        "2 = 실험 2~5 통신 설정 차례, 3 = 위치 오차 시험 (K3, 정지/이동/다가가기)")
    p.add_argument("--program-mover", type=int, default=0, choices=range(6),
                   help="실험 1 에서 움직일 태그 번호 (기체 k번 = 태그 k-1). 기본 0")
    p.add_argument("--slot-us", type=int, default=20000, help="9패킷: 앵커 한 칸 (us). 세 대 같게. 기본 20000")
    p.add_argument("--cycle-us", type=int, default=60000, help="7패킷: 묶음 한 바퀴 (us). 세 대 같게. 기본 60000")
    p.add_argument("--s-us", type=int, default=600, help="7패킷: 태그를 듣기 전에 쓰는 S. 기본 600")
    p.add_argument("--d1-us", type=int, default=900, help="7패킷: 태그를 듣기 전에 쓰는 D1. 기본 900")
    p.add_argument("--d2-us", type=int, default=700, help="7패킷: 태그를 듣기 전에 쓰는 D2. 기본 700")
    p.add_argument("--opt", default="", help="최적화 옵션. 기본은 9패킷 -Os, 7패킷 -O2")
    p.add_argument("--antenna-delay", type=int, default=16385, help="안테나 지연 (DTU). 기본 16385 (보정 전)")
    p.add_argument("--power-index", type=int, default=27, help="채널 5 송신 전력 인덱스. 기본 27")
    p.add_argument("--gcc-bin", help="arm-none-eabi-gcc 가 있는 bin 폴더")
    opt = p.parse_args()
    if not 5000 <= opt.slot_us <= 1000000:
        sys.exit("--slot-us 는 5000~1000000")
    if not 10000 <= opt.cycle_us <= 1000000 or not 10000 <= opt.frame_us <= 1000000:
        sys.exit("--cycle-us, --frame-us 는 10000~1000000")
    if not 1 <= opt.tags <= 15:
        sys.exit("--tags 는 1~15")
    if not all(300 <= v <= 2550 and v % 10 == 0 for v in (opt.post_us, opt.frag_us, opt.xchg_us)):
        sys.exit("--post-us, --frag-us, --xchg-us 는 300~2550 이고 10 의 배수")
    if opt.variant and (opt.packets != "f" or not opt.variant.replace("_", "").isalnum()):
        sys.exit("--variant 는 프레임 방식에서만, 글자·숫자·밑줄만")
    if not 0 <= opt.script <= 255 or not 0 < opt.script_speed <= opt.script_limit <= 255 or \
            not -1 <= opt.script_mover < opt.tags or not 250 <= opt.script_start <= 1000000:
        sys.exit("--script 0~255, 0 < --script-speed <= --script-limit <= 255, --script-mover -1~tags-1, "
                 "--script-start 250~1000000")
    if min(opt.s_us, opt.d1_us, opt.d2_us) < 200 or 2 * opt.s_us + max(opt.d1_us, opt.d2_us) > 2900:
        sys.exit("--s-us, --d1-us, --d2-us 는 200 이상이고 2S + D1, 2S + D2 가 2900 이하여야 함")
    if opt.opt and opt.opt not in ("-O0", "-O1", "-O2", "-O3", "-Os", "-Og"):
        sys.exit("--opt 는 -O0 -O1 -O2 -O3 -Os -Og 중 하나 (예: --opt=-O2)")
    if not 0 <= opt.antenna_delay <= 65535 or not 0 <= opt.power_index <= 255:
        sys.exit("--antenna-delay 0~65535, --power-index 0~255")
    gcc_bin = find_gcc_bin(opt.gcc_bin)
    print(f"컴파일러: {gcc_bin}")
    for anchor_id in sorted(set(opt.id)):
        build(anchor_id, opt, gcc_bin)


if __name__ == "__main__":
    main()
