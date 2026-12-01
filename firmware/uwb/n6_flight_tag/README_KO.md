# n6_flight_tag: BLE 중계 + UWB 태그 + SD 기록 + 링크 끊김 강제 DISARM

NUCLEO-N657X0-Q(+ DWM3000EVB)에 올리는 비행용 펌웨어다. `n6_bridge`를 대신한다. 한 펌웨어로 `n6_fly.py` 호버(BLE 중계)와 UWB 측정, SD 카드 기록을 같이 한다.

## tagf-v3.7b (2026-11-30 인계본 동기화)

- `tag/`, `FSBL_main_v3.c`, `build/`, `images/`, `tools/flash_tag.py`는 `N6_UWB_handoff_20261130.zip`의 `tagf-v3.7b`다. 바뀐 것은 `docs/handoff_20261130/변경내역.md` 2장.
- 보드 UWB 위치, 점 이동 제어, 기체끼리 위치·관 방송, TT-D-ERG가 들어 있다. 링크 끊김 규칙은 `tag/fcl.c` 안에 있고 LAND 명령을 먼저 보낸다. 그래서 `tag/link_failsafe.h`는 없앴다.
- 빌드는 `build/BUILD_KO.txt`, 올리기는 `python tools/flash_tag.py images/drone<k>_ID<k-1> --sn <번호>` (담당자 승인 뒤).
- `images/`의 `tagf-v3.7b`는 이 저장소에서 보드에 올려 시험하지 않았다(기록을 늘린 판은 아래). 3호기(id2)는 CubeIDE 2.3.0 으로 다시 빌드한 것이 `images/`의 서명 이미지 내용(0x400 부터)과 바이트까지 같았다. 다른 id 는 대 보지 않았다.
- 아래 절들은 이전 판 `tagf-v2-lfs`의 기록이다. `build/n6_flight_tagf_v2lfs_*`도 그 판이다.

## 출처와 바꾼 것

- 바탕: 팀 Dropbox `STM32_DWM3000_태그_펌웨어_실측실험_20261124.zip`의 `tag/`(tagf v2, 비행용). 설명은 `README_FLIGHT_KO.md`, `README_FRAME_KO.md`(원본 그대로).
- 바꾼 것: `n6_bridge`의 링크 끊김 강제 DISARM(`firmware/nucleo/n6_bridge/FSBL/Inc/link_failsafe.h`)을 `tag/fcl.c`에 붙였다. 조건은 브리지와 같다. 노트북 HEARTBEAT(sysid 250)가 5초 넘게 없고 FC가 LAND + 시동 ON을 9초 이어 가면 강제 DISARM(`COMMAND_LONG` 400, param2 21196)을 1초마다 보낸다. 보내면 SD에 `E,<프레임>,linkfs_cut,<횟수>,<모드>` 줄이 남는다. GUIDED 등 다른 모드에서는 아무것도 안 한다.
- 시작 줄의 펌웨어 이름은 `fw=tagf-v2-lfs`다.
- 팀원이 2026-11-26 실측에 쓴 `tagf-v3.1`의 소스는 없어서 v2를 바탕으로 했다. v2와 v3.1의 차이는 모른다.

## 기록 늘림 (`tagf-v3.7b-log`, `feat/sd-loader`)

필터·군집 제어 분석에 쓰려고 SD 기록(`UWBLOG.BIN`)에 줄을 더했다. 노트북으로 가는 BLE 양은 그대로다(보드가 줄여서 넘김).
11-28에 `tagf-v2-lfs` 위에 만든 것(`tagf-v2-log`)을 11-30에 `tagf-v3.7b` 위로 옮겼다. 옮긴 판의 SD 로더용(`--app-link`) 빌드는 `firmware/uwb/n6_sd_loader/build/`에 있고 2026-11-30 6대에 올렸다(`VERSIONS.md`). `images/`의 `tagf-v3.7b`와 `build/`의 `tagf-v2-lfs`에는 이 줄이 없다.

`tagf-v3.7b`에 맞춰 바꾼 것:

- 노트북 목표 줄은 `G`가 아니라 `H`다. `G`는 v3.4부터 보드의 점 이동 제어 줄이다.
- 기록 줄(`A`, `O`, `B`, `H`, `M`)은 줄 고리(16줄)가 절반 넘게 비어 있을 때만 쓴다. 제어 줄이 밀리지 않게 하고, 버린 수는 센다.
- 위치는 v3.7b의 방식(늦게 오면 다시 요청)을 그대로 쓴다. 10초마다 다시 요청하는 것은 자세, 거리 센서, 광류, 배터리다.
- 태그 모드에서는 거리 센서, 광류, 배터리를 노트북에 1 Hz만 넘긴다.

| 줄 | 빈도 | 칸 (프레임 번호 뒤) |
| --- | --- | --- |
| `C` | FC 위치마다 (50 Hz 요청) | 지금 20칸 + 끝에 `위치 FC ms`, `자세 FC ms` (FC의 `time_boot_ms`, DataFlash 로그와 맞출 때) |
| `A` | 20 Hz | 거리센서: `FC ms, 거리 cm, 최소 cm, 최대 cm, 방향(25=아래), 신호 품질` |
| `O` | 20 Hz | 광류: `FC ms, flow_x, flow_y(0.1 px), 보정 속도 x, y(mm/s), 높이 mm, 품질, 각속도 x, y(mrad/s)` |
| `B` | 2 Hz | 배터리: `mV, 전류 cA, 남은 %, 부하(0.1 %), 통신 손실(0.01 %)` |
| `H` | 노트북이 FC에 보낼 때 | 노트북 목표(`SET_POSITION_TARGET_LOCAL_NED`): `보낸 sysid, FC ms, 기준(1 LOCAL_NED, 8 BODY_NED), 무시 표시(16진), x, y, z(mm), vx, vy, vz(mm/s), 요(0.01°), 요 속도(0.01°/s)` |
| `M` | 노트북이 보낼 때 | 노트북 명령(`COMMAND_LONG`): `보낸 sysid, 명령 번호, param1~7 x 1000` (NaN·무한대는 0) |
| `TF_INFO` | 켤 때 | 끝에 `boot=sd/builtin/direct`, `boot_reason=<번호>` (SD 로더 `DESIGN_KO.md` 6장) |

- 보드는 FC에 `DISTANCE_SENSOR` 20 Hz, `OPTICAL_FLOW` 20 Hz, `SYS_STATUS` 2 Hz를 요청한다. 노트북(`n6_fly.py`)이 같은 포트에 다른 간격을 요청하면 덮어써지므로 다시 요청한다.
- 노트북으로 넘기는 양: 거리센서 5 Hz, 광류·배터리 2 Hz까지(위치 5 Hz, 자세 2 Hz는 전과 같음).
- 늘어나는 기록 양: 초당 약 2~3 kB. 256 MiB 파일로 10시간 이상.
- PC 해석: `tools/frame_measure.py`가 위 줄을 `log.extra["A"]` 등으로 읽는다. 22칸 `C` 줄도 읽는다.

## 확인한 것과 안 한 것

- PC: `python tag/test_fcl.py` 전부 통과(원본 시험 + 링크 끊김 시험 6개).
- 빌드: STM32CubeIDE 2.3.0 headless, Debug 구성 `-O2`, 6개 모두 오류 0, 경고 0. 코드 약 111 kB.
- 서명: `STM32_SigningTool_CLI -nk -of 0x80000000 -t fsbl -hv 2.3 -align`. 페이로드가 0x400에 있는 것을 확인했다.
- 보드 (4호기, id3, 2026-11-27): RAM 실행에서 `TF_INFO,fw=tagf-v2-lfs`, 앵커 3대 거리(`R` 줄), SD 카드 응답(`card=1`, 캐리어 전원을 넣어야 함), FC 하트비트를 확인했다. 외부 플래시에 쓴 뒤 비행 부팅, `n6_fly.py --no-arm` 양방향, 1.3 m 호버를 확인했다.
- 아직 확인하지 않은 것: SD 기록 파일(`UWBLOG.BIN`)을 만든 뒤의 비행 기록, 링크 끊김 강제 DISARM의 실제 동작(시동이 필요).
- 이 펌웨어는 LED1을 1초마다 깜빡이지 않는다. 파란 LED는 앵커 1의 프레임을 받을 때만 5초마다 0.1초 켜진다.

## 파일

`build/n6_flight_tagf_v2lfs_id<N>-trusted.bin`(외부 플래시용), `build/n6_flight_tagf_v2lfs_id<N>.elf`(RAM 시험용, 커밋하지 않음). N은 태그 번호 0~5이고 기체마다 달라야 한다. SHA-256은 `build/SHA256.txt`.

## 다시 빌드하기

1. 팀 `n6_drone_handoff_20261120.zip`의 `stm32_projects`를 태그 번호마다 새 폴더에 푼다.
2. ST HAL v1.4.0의 SD 드라이버 8개(`stm32n6xx_hal_sd*.{c,h}`, `stm32n6xx_ll_sdmmc.{c,h}`, `stm32n6xx_ll_dlyb.{c,h}`)를 `<pkg>/Drivers/STM32N6xx_HAL_Driver/{Inc,Src}`에 둔다(GitHub `STMicroelectronics/stm32n6xx-hal-driver` 태그 `v1.4.0`). 핸드오프 프로젝트의 HAL이 1.4.0이다.
3. `python tag/prepare_tag.py --fsbl-copy <폴더>\stm32_projects\FSBL --packets f --opt O2 --tag-id N --sd --flight --st-package <pkg>`
4. `headless-build.bat -data <작업공간> -import <폴더>\stm32_projects\FSBL -build stm32_projects_FSBL/Debug`
5. `arm-none-eabi-objcopy -O binary`, 그다음 위 서명 명령.

## 올리기 전에

- 앵커: 이 태그는 프레임 방식(`--packets f`) 앵커가 있어야 측정한다. Dropbox `DWM3001_앵커_펌웨어_실측실험_20261124.zip`의 `build/f/`(앵커 1은 대본 없는 기본 판). 앵커가 없어도 BLE 중계는 된다.
- SD 카드: FAT32 포맷 뒤 `python tools/sd_prepare.py --drive E:\`. 카드가 없어도 중계는 되지만 기록은 남지 않는다.
- 올리는 순서와 확인할 줄은 `README_FLIGHT_KO.md` 4장, 6장. 먼저 RAM(`python tools/load_tag.py build/..._id<N>.elf`)으로 `TF_INFO,fw=tagf-v2-lfs,...,flight=1`, `TF_SD,ready=1`, `E,0,flight_uart,1`을 보고 외부 플래시에 쓴다. 쓰기 전에 지금 플래시를 백업한다.
- 되돌리기: `firmware/nucleo/release/n6_bridge_FSBL-trusted.bin`을 같은 명령으로 쓴다.
