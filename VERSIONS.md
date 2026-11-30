# 기체별 올라간 버전

기체에 코드를 올리거나 바꾸면 이 문서를 같이 고친다. 해시는 SHA-256이다.
"미확인"은 아직 기체에서 직접 확인하지 않았다는 뜻이다.

## 2026-11-30 SD 로더와 `tagf-v3.7b-log` (6대)

6대의 NUCLEO 외부 플래시 `0x70000000`에 SD 로더(`firmware/uwb/n6_sd_loader/build/`)를 쓰고 다시 읽어 대조했다. SD 카드에는 기체별 `N6APP.BIN`을 넣었다. **NUCLEO 는 이 절이 가장 새 기록이다.** XIAO 와 FC 파라미터는 바꾸지 않았다. 시험 결과는 `firmware/uwb/n6_sd_loader/TASK_실기체적용_KO.md` 10장.

| 기체 | 외부 플래시 (SHA-256) | 보드 ST-LINK SN | SD 카드 | 확인 |
| --- | --- | --- | --- | --- |
| 1호기 | `loader_id0-trusted.bin` `38e7c3086289f2d028bfd5d4bfc075546a0911d68712f4195d2355e9890260ae` | `002300413335511135383531` | `v3.7b-log` id0, CRC `0x979c2652` | SD 부팅, BLE 양방향 통과. 1.3 m 호버(시험자 확인, SD 기록 미확인) (`ms` 936) |
| 2호기 | `loader_id1-trusted.bin` `007204f60dc7a00351f683f9ee8a2e7eefed99d7694f9ae12cc3a0ef0857d28e` | `002A00483335511035383531` | `v3.7b-log` id1, CRC `0x87476e87` | **첫 비행 점퍼 부팅에서 `TF_INIT_FAILED` 1회.** 다음 확인에서 UWB 수신, 반복 확인 안 함. 호버 기록 없음 (`ms` 934) |
| 3호기 | `loader_id2-trusted.bin` `1e961804a5abceb9c3fb2456f2df1a07957e884ebbbe425c501910a130ac01e8` | `002300233335511035383531` | `v3.7b-log` id2, CRC `0x1c1adf99` | TASK 1~8단계. 1.3 m 호버와 SD 기록 확인 (`ms` 898~916) |
| 4호기 | `loader_id3-trusted.bin` `d3e9623fc45739fe16b0f4b37cf2e263812f19a6581f84a2523477ab70cf93e6` | `0036004D3335510735383531` | `v3.7b-log` id3, CRC `0xed4efcfe` | SD 부팅, BLE 양방향 통과(11-29 의 노트북→FC 불통은 재현 안 됨). 호버 기록 없음 (`ms` 922~936) |
| 5호기 | `loader_id4-trusted.bin` `c7893208332f4a9ee46aba6beff9efcc78abcb8a3d2038020af46240f704f66f` | `001900333335511135383531` | `v3.7b-log` id4, CRC `0x30fb0e52` | SD 부팅, BLE 양방향 통과. 호버 기록 없음 (`ms` 913~941) |
| 6호기 | `loader_id5-trusted.bin` `1493ead7d800035bfc883581e242164fba22ea2a4eb50f8c66c8c73dae8f37e1` | `004700233335511035383531` | `v3.7b-log` id5, CRC `0xdc74bb43` | SD 부팅, BLE 양방향 통과. 호버 기록 없음 (`ms` 954) |

- 모든 기체에서 앵커 A2 거리가 들어오지 않았다(3호기의 한 번만 수신). `n6_swarm.py`의 UWB 위치가 나오지 않으므로 편대 비행 전에 고친다.
- 되돌리기: 쓰기 전 플래시 1 MB 를 기체별로 백업했다(`firmware/nucleo/backup_*_20261130.bin`, 커밋하지 않음). 백업 앞부분은 6대 모두 `n6_flight_tag/images/`의 `tagf-v3.7b`와 바이트까지 같았다. SD 카드를 빼면 로더 안의 `tagf-v3.7b-log`로 켜지며 `tagf-v3.7b`로 돌아가지는 않는다.

## 2026-11-29 밤 인계 상태 (인계 기록, 이 저장소에서 기체를 다시 확인하지 않음)

`N6_UWB_handoff_20261130.zip`의 문서 기준이다. 아래 "한눈에 보기"와 부품별 상세는 그 전 기록이라 NUCLEO, 앵커, FC 파라미터는 이 절이 더 새 것이다. 자세한 내용은 `docs/handoff_20261130/README_먼저읽기.md`.

| 기체 | NUCLEO (`tagf-v3.7b`) | 보드 ST-LINK SN | 올린 때 | FC 파라미터 변경 |
| --- | --- | --- | --- | --- |
| 1호기 | id0 `c4c39a74` | `002300413335511135383531` | 11-29 21:25 | `GUID_TIMEOUT 0.5` |
| 2호기 | id1 `bb0bb22f` | `002A00483335511035383531` | 11-29 21:27 | `GUID_TIMEOUT 0.5`, `LOG_BACKEND_TYPE 0`(켜지 말 것), `EK3_SRC1_POSZ 2`, `AHRS_TRIM` 다시 맞춤 |
| 3호기 | id2 `bca18848` | `002300233335511035383531` | 11-29 17:40 | `GUID_TIMEOUT 0.5` |
| 4호기 | id3 `2a1c4357` | `0036004D3335510735383531` | 11-29 21:29 | `GUID_TIMEOUT 0.5`. 노트북에서 FC 방향 불통 (`docs/handoff_20261130/알려진_문제.md` 3) |
| 5호기 | id4 `3cee3c77` | `001900333335511135383531` | 11-29 17:36 | `GUID_TIMEOUT 0.5` |
| 6호기 | id5 `61124c24` | `004700233335511035383531` | 11-29 17:58 | `GUID_TIMEOUT 0.5` |

- 앵커: `anchorf-v2e`. A1 `3de402a7`(K3, 안테나 지연 16371), A2 `c595302b`(16356), A3 `b511e1fb`(16385). hex SHA-256 앞 8자리.
- XIAO: 인계 문서는 v3 사용 여부를 "확인 안 됨"으로 적었다. 아래 XIAO 절은 6대 모두 v3로 기록한다. 기체에서 다시 확인해야 한다.

## 한눈에 보기

| 기체 | NUCLEO 브리지 | FC 펌웨어 / 파라미터 | XIAO BLE 릴레이 |
| --- | --- | --- | --- |
| 1호기 | SD 로더 + `tagf-v3.7b-log` id0 (2026-11-30, 위 절) | 4.7.3, base + `drone1.param` | v3 |
| 2호기 | SD 로더 + `tagf-v3.7b-log` id1 (2026-11-30, 위 절) | 4.7.3, base + `drone2.param` | v3 (2026-11-27 여분 XIAO로 교체) |
| 3호기 | SD 로더 + `tagf-v3.7b-log` id2 (2026-11-30, 위 절) | 미확인 | v3 |
| 4호기 | SD 로더 + `tagf-v3.7b-log` id3 (2026-11-30, 위 절) | 4.7.3, base + `drone4.param` (높이 소스 거리센서) | v3 |
| 5호기 | SD 로더 + `tagf-v3.7b-log` id4 (2026-11-30, 위 절) | 미확인 | v3 |
| 6호기 | SD 로더 + `tagf-v3.7b-log` id5 (2026-11-30, 위 절) | 4.7.3, base + 고도 펜스 (`drone6_asis_20261120.param` 있음) | v3 |

## 부품별 상세

### NUCLEO 브리지 (`firmware/nucleo/`)

| 기체 | 올라간 파일 | 해시 | 확인일 |
| --- | --- | --- | --- |
| 1호기 | `firmware/uwb/n6_flight_tag/build/n6_flight_tagf_v2lfs_id0-trusted.bin` (보드 ST-LINK SN `002300413335511135383531`) | `2f81edc620a6bf087b5230655640a545228d8055179da2265878d7bdd75c1e6f` | 2026-11-27 |
| 2호기 | `firmware/nucleo/release/n6_bridge_linkfs_FSBL-trusted.bin` | `b5674a42126de7cd28d08bcd44a2ce82ad8a7dd8fc0ede882cc02dc43c785654` | 2026-11-27 |
| 4호기 | `firmware/uwb/n6_flight_tag/build/n6_flight_tagf_v2lfs_id3-trusted.bin` (보드 ST-LINK SN `0036004D3335510735383531`) | `7b482faf505432f988d8cb3d4b23b7269b423bb02bed0ae3b7c22eade8d9dadb` | 2026-11-27 |
| 6호기 | `firmware/uwb/n6_flight_tag/build/n6_flight_tagf_v2lfs_id5-trusted.bin` (보드 ST-LINK SN `004700233335511035383531`) | `066127a31de4d6f0d136ca03b9f2f7fddc656e081d85701a133a4d4fade1ae24` | 2026-11-27 |

`n6_bridge_linkfs_FSBL-trusted.bin`은 기존 브리지에 링크 끊김 강제 DISARM(`FSBL/Inc/link_failsafe.h`)을 더한 것이다. 노트북 하트비트가 12초 없고 FC가 LAND + 시동 ON이면 FC에 강제 DISARM을 보낸다. 해시 `b5674a42126de7cd28d08bcd44a2ce82ad8a7dd8fc0ede882cc02dc43c785654`. 노트북 하트비트가 5초 넘게 없고 FC가 LAND + 시동 ON을 9초 이어 가면 강제 DISARM한다. LAND 시간은 FC가 LAND로 바뀐 때부터 센다.

이전 판(`44b2a0c6…`, 링크가 끊긴 때부터 12초)은 6호기에서 부팅과 1.3 m 호버를 확인했다. 시간을 5초로 줄인 시험판으로 0.2 m에서 BLE를 끊었더니, FC가 LAND로 바뀐 지 1.8초 만에(아직 0.23 m 높이) 브리지가 시동을 껐다. LAND 하강이 그 사이 거의 시작되지 않았다. 그래서 LAND 시간을 따로 세도록 바꿨다. 6호기에서 시험한 뒤 다른 기체에 올린다.

2026-11-25 6호기에 처음 올린 판(`943b43dc…`)은 부팅하지 않았다. 서명할 때 `-align`을 빠뜨려 페이로드가 0x400이 아닌 0x240에 들어갔기 때문이다. 기존 브리지로 되돌린 뒤, `-align`을 넣어 다시 서명했다. 같은 명령으로 기존 소스를 서명하면 기존 릴리스 이미지와 헤더·페이로드가 같고, 무작위 패딩(바이트 169~576)만 다르다. 6호기의 이전 플래시(기존 브리지)는 `firmware/nucleo/backup_drone6_20261125.bin`에 백업했다(커밋하지 않음).

2026-11-26 6호기 NUCLEO를 읽어 보니 위 표의 linkfs 브리지가 아니라 UWB 태그 거리 측정 펌웨어(DW3000 드라이버, `T2 LIBDECA DS-TWR role=initiator address=2`, 이미지 65,408바이트, 시작 주소 `0x3418cd65`)가 올라가 있었다. `firmware/nucleo/backup_drone6_20261126.bin`에 백업했고(커밋하지 않음) 브리지는 다시 쓰지 않았다. 같은 날 6호기는 배터리를 연결할 때 연기가 났다. FC는 USB 전원으로 IMU 두 개, 기압계가 정상이었다.

2026-11-26 저녁 6호기 NUCLEO에 위 표의 linkfs 브리지(`b5674a42…`)를 다시 썼다. 다시 쓰기 전에는 NUCLEO LED2가 켜지고 LED1이 꺼져 있었고(전원을 다시 넣어도 같음), BLE로 붙어도 FC→노트북 하트비트 0개, FC `SERIAL4 RX` 0이었다. 쓰기 전 플래시는 개발 PC에 백업했다(커밋하지 않음). 쓰기는 STM32CubeProgrammer 2.24.0, 외부 로더 `MX25UM51245G_STM32N6570-NUCLEO.stldr`, `-hardRst -w … 0x70000000 -v`로 했고 `Download verified successfully`가 나왔다. 비행 구성으로 켜니 LED1이 깜빡이고 LED2는 꺼졌다. `gcs/tools/diag/n6_ro_check.py`로 BLE에 붙어 FC 하트비트 수신과 파라미터 응답(`MAV_GCS_SYSID`, `FS_GCS_ENABLE`, `FS_GCS_TIMEOUT`, `SERIAL4_BAUD`)을 확인했고, 그동안 FC `SERIAL4 RX`가 1,796바이트였다. 2026-11-27에 같은 점검을 다시 해도 양방향이 정상이었다.

2026-11-27 2호기 NUCLEO(ST-LINK `002A0048…`)를 읽어 보니 기존 브리지(`n6_bridge_FSBL-trusted.bin`과 페이로드가 같음)가 올라가 있었다. 시험 PC에 백업하고(`nucleo_backup_drone2_20261127_133811.bin`, 커밋하지 않음) linkfs 브리지를 써서 검증(`-v`)했다. 비행 구성으로 부팅한 뒤 BLE 양방향(파라미터 5개 응답, FC SERIAL4 RX 1,369 B)을 두 번 확인했다.

2026-11-26 4호기 NUCLEO에는 UWB 통신용 펌웨어(112,608바이트, 시작 주소 `0x34182c89`)가 올라가 있었다. 그 플래시를 `firmware/nucleo/backup_drone4_20261126.bin`에 백업하고(커밋하지 않음) 위 브리지를 다시 써서 검증(`-v`)했다.

2026-11-27 4호기 보드(SN `0036004D…`)의 외부 플래시를 읽어 `firmware/nucleo/backup_0036004D_20261127.bin`에 백업했다(커밋하지 않음). 앞부분이 `n6_bridge_linkfs_FSBL-trusted.bin`과 같았다. 11-25 기록에는 이 SN이 2호기 보드로 적혀 있어 보드가 기체 사이에서 바뀐 것으로 보인다. 그 뒤 `n6_flight_tagf_v2lfs_id3-trusted.bin`(`firmware/uwb/n6_flight_tag/`)을 쓰고 다시 읽어 같은 것을 확인했다. 쓰기 전 RAM 실행에서 UWB 거리, SD 카드 응답(`card=1`, 기록 파일은 아직 없음), FC 하트비트 수신을 확인했다. 비행 부팅(BOOT1 1-2, CN9 3-4) 뒤 `n6_fly.py --no-arm`으로 BLE 연결, 노트북→FC(COMMAND_ACK), FC→노트북(HEARTBEAT, 상태줄)을 확인했고, 1.3 m 호버를 했다.

2026-11-27 1호기 보드(SN `00230041…`)의 외부 플래시를 읽어 `firmware/nucleo/backup_00230041_20261127.bin`에 백업했다(커밋하지 않음). 들어 있던 것은 팀원 펌웨어 `tagf-v3.1`이었다(위 표의 `n6_bridge`는 그 전 기록). RAM 실행에서 `TF_READY`, SD(`ready=1`, `file=ok`, 앞 기록 뒤에 이어 씀), FC 하트비트 수신(10초에 24 kB, 오류 0)을 확인했다. 앵커가 꺼져 있어 UWB 거리는 확인하지 못했다. 그 뒤 `n6_flight_tagf_v2lfs_id0-trusted.bin`을 쓰고 다시 읽어 같은 것을 확인했다. 비행 부팅(BOOT1 1-2, CN9 3-4) 뒤 `n6_fly.py --no-arm`으로 BLE 연결과 양방향 통신을 확인했고, 1.3 m 호버를 했다.

2026-11-27 6호기 보드(SN `004700233335511035383531`)의 외부 플래시를 읽어 보니 팀원의 UWB 실측 펌웨어 `tagf-v3.1`(약 113 KB, 시작 주소 `0x34182c89`)이 올라가 있었다. 1 MB를 시험 PC에 백업하고(`nucleo_backup_drone6_20261127_flighttag_pre.bin`, 커밋하지 않음) 덮어써도 된다는 확인을 받은 뒤 `n6_flight_tagf_v2lfs_id5-trusted.bin`(PR #22 `feat/flight-tag`의 `firmware/uwb/n6_flight_tag/`)을 썼다. 쓰기 검증(`-v`)과 다시 읽기(앞 113,280바이트 일치)를 확인했다. RAM 실행은 하지 않았다(ELF가 커밋되지 않음). 비행 부팅(BOOT1 1-2, CN9 3-4) 뒤 FC USB만으로는 NUCLEO·XIAO가 켜지지 않았고(BLE 광고 없음, SERIAL4 RX 0), 배터리(16.7 V)를 연결하자 BLE 연결과 양방향(HEARTBEAT 수신, 파라미터 4개 응답, `LOCAL_POSITION_NED`·`ATTITUDE` 수신)을 두 번 확인했다. 연기는 없었다. SD 기록, UWB 측정, 모터·ESC 점검, 호버는 아직 하지 않았다.

### FC 파라미터 (`fc/`)

| 기체 | 펌웨어 | 기준 파일 | 기체별 변경 | 확인일 |
| --- | --- | --- | --- | --- |
| 1호기 | ArduCopter 4.7.3 | `firmware/fc/base/n6_base.param` | `firmware/fc/drones/drone1.param`, `FLOW_ORIENT_YAW 18000` | 2026-11-21 |
| 2호기 | ArduCopter 4.7.3 | `firmware/fc/base/n6_base.param` | `firmware/fc/drones/drone2.param`: `SERVO_BLH_RVMASK 15`, `FLOW_ORIENT_YAW 18000`. 2026-11-27 base + drone2 54개 중 53개 일치. 다른 1개는 `SERVO_BLH_RVMASK`(FC 15, 파일 0)로, 파일을 FC 값에 맞춤 | 2026-11-27 |
| 3호기 | ArduCopter 4.7.3 | `firmware/fc/base/n6_base.param` | `firmware/fc/drones/drone3.param`: `FLOW_ORIENT_YAW 18000`, `SERVO_BLH_RVMASK 15`. 2026-11-26 `ATC_RAT_YAW_I` 0.018 → 0.03 직접 씀(이륙 때 요가 20~26° 밀려서), 읽어서 확인 | 2026-11-26 |
| 4호기 | ArduCopter 4.7.3 | `firmware/fc/base/n6_base.param` | `firmware/fc/drones/drone4.param`: `FLOW_ORIENT_YAW 18000`, `SERVO_BLH_RVMASK 15` | 2026-11-23 |
| 5호기 | ArduCopter 4.7.3 | `firmware/fc/base/n6_base.param` | `firmware/fc/drones/drone5.param`: `FLOW_ORIENT_YAW 18000`, `SERVO_BLH_RVMASK 15`. 2026-11-25 고도 펜스(`FENCE_*`) 씀, 읽어서 확인 | 2026-11-25 |
| 6호기 | ArduCopter 4.7.3 | `firmware/fc/base/n6_base.param` (2026-11-27 53개 중 52개 일치, 다른 하나는 `MOT_THST_HOVER` 0.48). `MOT_THST_HOVER` 0.404 → 0.455로 직접 씀(2026-11-25 호버 로그 `ThO` 평균, 자동 학습이 안 됐음) | 파일 없음. FC 값 `FLOW_ORIENT_YAW 18000`, `SERVO_BLH_RVMASK 15`는 아직 시험으로 확인하지 않음. 2026-11-27 고도 펜스(`FENCE_*` 5개) 씀, 읽어서 확인(이전 값 `FENCE_ENABLE 0`, `FENCE_TYPE 7`, `FENCE_ALT_MAX 100`, `FENCE_ACTION 1`, `FENCE_MARGIN 2`) | 2026-11-27 |

2026-11-27 2호기 호버 시험(`n6_fly.py --alt 1.0 --hover 10`, 로그 `n6_fly_20261127_160420`): 이륙, 호버, 착륙, 시동 꺼짐까지 자동으로 끝났다. 0.91 m까지 7.3초. 호버 10초 동안 EKF 높이 평균 0.99 m(0.96~1.00), 거리센서 0.93~1.04 m. 롤이 평균 -1.7°(최대 2.6°) 기울어 있었다. 요는 호버 중 14°, 착륙 때 24° 돌아 착지 때 처음보다 34° 돌아가 있었다. 전압 15.7 V → 호버 끝 14.54 V. BLE 링크 지연 0.0~0.1초.

`EK3_SRC1_POSZ 2`(거리센서 높이)는 2026-11-23부터 `n6_base.param` 공통값이다. 4호기 호버 시험에서 확인했다.

`ATC_RAT_YAW_I 0.03`은 2026-11-26부터 `n6_base.param` 공통값이다. 6대 모두 FC USB로 직접 쓰고 읽어서 확인했다: 3호기 2026-11-26, 1·2·4·5·6호기 2026-11-26~27 (`gcs/tools/diag/fc_setparam.py`, 쓰기 전 값은 모두 0.018).

### XIAO BLE 릴레이 (`firmware/xiao/`)

| 기체 | 버전 | 근거 | 확인일 |
| --- | --- | --- | --- |
| 4호기 | v3 (`dfu/n6_ble_relay_v3_id4_dfu.zip`). 이전에는 v1 | 2026-11-25 DFU. USB 시리얼 `stat ... mtu=247`, BLE 연결 확인. 1분 시험(노트북→FC 초당 5개, 자세 10 Hz)에서 FC→노트북 손실 0.40%, 왕복 0.67%. 첫 시험은 노트북→FC가 0%였고, XIAO↔NUCLEO 커넥터를 다시 꽂자 정상 | 2026-11-25 |
| 6호기 | v3 (`firmware/xiao/n6_ble_relay_v3/`, `dfu/n6_ble_relay_v3_id6_dfu.zip`) | BLE 알림 최대 73바이트. 평소 부하(노트북→FC 초당 5개, 자세 10 Hz) 1분 시험에서 FC→노트북 손실 0.81%, v1일 때는 75% | 2026-11-25 |
| 3호기 | v3 (`dfu/n6_ble_relay_v3_id3_dfu.zip`) | 2026-11-25 DFU. USB 시리얼 `stat ... mtu=247`, BLE 연결 확인. 1분 시험(노트북→FC 초당 5개, 자세 10 Hz)에서 FC→노트북 992개 손실 0%, 왕복 300/300 | 2026-11-25 |
| 1호기 | v3 (`dfu/n6_ble_relay_v3_id1_dfu.zip`) | 2026-11-25 DFU. USB 시리얼 `stat ... mtu=247`, BLE 연결 확인. 1분 시험(노트북→FC 초당 5개, 자세 10 Hz)에서 FC→노트북 992개 손실 0%, 왕복 300/300 | 2026-11-25 |
| 5호기 | v3 (`dfu/n6_ble_relay_v3_id5_dfu.zip`) | 2026-11-25 DFU. USB 시리얼 `stat ... mtu=247`, BLE 연결 확인. 1분 시험(노트북→FC 초당 5개, 자세 10 Hz)에서 FC→노트북 992개 손실 0%, 왕복 300/300. 커넥터를 다시 꽂기 전에는 FC→노트북 3.7~4.8%, 왕복 2~19% 손실, 깨진 프레임이 있었고 XIAO `stat`은 `lost=0`이었다 | 2026-11-25 |
| 2호기 | v3 (`dfu/n6_ble_relay_v3_id2_dfu.zip`), 여분 XIAO(BLE `D6:01:DA:1E:1C:48`) | 2026-11-27 교체. 이전 XIAO(BLE `F5:1B:E0:A8:4B:21`)는 노트북→FC가 막혀 FC SERIAL4 RX가 0 B였다. 펌웨어를 다시 올려도 같았고, 1호기 XIAO를 꽂자 정상이어서 이전 XIAO의 D6(TX) 출력 고장으로 판단했다. 교체 후 파라미터 5개 응답, FC SERIAL4 RX 1,390 B, 두 번 확인 | 2026-11-27 |

`firmware/xiao/n6_ble_relay_v2/`는 어느 기체에도 올라가지 않았다. FC에서 오는 데이터가 쪼개져 일부 유실되는 문제를 고친 버전이고, 올리기 전에 따로 시험해야 한다.

## 코드 출처

- `firmware/nucleo/`, `firmware/xiao/n6_ble_relay_v2/`, `firmware/fc/base`, `firmware/fc/drones/drone1.param`, `firmware/fc/setup/`, `gcs/tools/n6_fly.py`, `gcs/tools/dev/`, `docs/archive/핸드오프/`: 팀 Dropbox 핸드오프 `n6_drone_handoff_20261120.zip`에서 가져왔다.
- `firmware/xiao/n6_ble_relay_v1/`, `firmware/fc/drones/drone2.param`, `firmware/fc/drones/drone6_asis_20261120.param`: 이 저장소에 원래 있던 파일이다.
- `firmware/xiao/n6_ble_relay_v3/`: 팀 Dropbox `n6_ble_relay_v3_20261125.zip`에서 가져왔다. DFU zip은 `dfu/SHA256.txt`로 해시를 확인했다.
- v3는 노트북이 초당 50개 이상 쓰면 FC→노트북 방향이 거의 멈춘다 (2026-11-25 시험). `n6_fly`처럼 초당 5개면 문제없다.
- `firmware/uwb/n6_flight_tag/`: 팀 Dropbox `STM32_DWM3000_태그_펌웨어_실측실험_20261124.zip`의 `tag/`, `tools/`, `sdcheck/`(일부), 비행용 설명서를 가져와 `tag/fcl.c`에 `link_failsafe.h`를 붙였다. 빌드 결과물은 서명한 `-trusted.bin`만 넣었다.
- `firmware/uwb/anchor_dwm3001_3to1/`: 팀 Dropbox `3001앵커_펌웨어_3to1_20261123.zip`에서 가져왔다. `backups/`(A1·A2 원래 플래시)와 `.elf`, `.map`은 빼고, 보드에 올린 `.hex`, `.bin`, `manifest.json`은 넣었다. `backups/`는 Dropbox zip에 있다.
- `gcs/tools/diag/`, `gcs/tools/analysis/`: 이번 호버링 시험 중에 작성한 점검·로그 분석 스크립트다(옛 `tools/hover_test/`). Dropbox 자료가 아니다.

- 2026-11-30 `N6_UWB_handoff_20261130.zip`(팀 Dropbox)에서 가져온 것: `firmware/uwb/n6_flight_tag/`(태그 `tagf-v3.7b` 소스, 빌드 스크립트, 서명한 이미지, `flash_tag.py`), `firmware/uwb/anchor_dwm3001_frame/`(앵커 `anchorf-v2e` 소스), `gcs/tools/n6_goto.py`·`n6_swarm.py`와 진단·분석 도구, `docs/handoff_20261130/`, `firmware/uwb/results/2026-11-29_room_anchors/`.
- 가져오며 바꾼 것: 앵커 bin/hex/elf/map과 A1 `info.txt`는 빌드한 PC의 사용자 이름이 들어 있어 넣지 않았다. `n6_goto.py`의 `DEFAULT_ANCHORS`와 시험 2개의 PC 경로를 저장소 경로로 바꿨다. 시험 스크립트에 `__test__ = False`를 넣었다.
- 가져오지 않은 것: 인계본의 `n6_fly.py`(저장소 판이 더 새것), 저장소에 이미 있는 같은 파일.

시험 절차와 결과는 `docs/호버링_시험_절차.md`에 있다.
