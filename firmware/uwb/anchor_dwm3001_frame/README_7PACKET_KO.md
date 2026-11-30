# 7패킷 방식 (앵커 3대 + 태그 1대, 2026-11-24)

묶음 하나(거리 세 개)를 패킷 9개에서 7개로 줄인 펌웨어입니다. **9패킷 판은 그대로 있습니다.** 앵커와 태그에 어느 쪽을 올리느냐로 고릅니다.

**실제 보드에서는 아직 한 번도 돌려 보지 않았습니다.** 빌드와 PC 모의시험까지만 했습니다(6장). 올리기와 측정 순서는 3장, 4장에 있습니다.

## 1. 무엇이 어디에 있나

| | 9패킷 (그대로) | 7패킷 (새로 만듦) |
|---|---|---|
| 앵커 소스 | `src/main.c` | `src/main7.c` |
| 앵커 빌드 | `python build.py --id N` → `build/AN/anchor_AN.hex` | `python build.py --packets 7 --id N` → `build/7p/AN/anchor7_AN.hex` |
| 앵커 올리기 | `python flash.py --id N --serial <J-Link>` | `python flash.py --packets 7 --id N --serial <J-Link>` |
| 태그 소스 | `tag/tag.c` (v2) | `tag/tag7.c` |
| 태그 설치 | `python tag/prepare_tag.py --fsbl-copy ...` | `python tag/prepare_tag.py --fsbl-copy ... --packets 7 --opt O2` |
| 태그 ELF | `tag/build/..._tag3to1_v2.elf` (-O0) | `tag/build/..._tag7p_v1_*_O2.elf` (-O2) |
| 펌웨어 이름 | `anchor3to1-v1`, `tag3to1-v2` | `anchor7p-v1`, `tag7p-v1` |

- 공통: `src/frames.h` = `tag/frames.h`(같은 파일, 7패킷 부분을 뒤에 더함), `src/radio.h` = `tag/radio.h`(안 바꿈), `src/port.c`, `src/radio_config.c`(안 바꿈).
- 무선 설정(채널 5, 프리앰블 128, 6.8 Mb/s, STS 끔)과 안테나 지연(16385)은 그대로입니다.
- 9패킷 앵커 이미지는 다시 빌드해도 11-23 에 올린 것과 SHA-256 이 같습니다. 9패킷 태그도 올라가는 내용이 바이트 단위로 같습니다.
- 측정 도구 `tools/twr3_measure.py` 는 두 방식의 로그를 모두 읽습니다(로그를 보고 알아냅니다).

## 2. 시각표와 규칙

```
Poll 1, Poll 2, Poll 3 (앵커, 간격 S) → Response (태그, 방송 한 번) → Final 1, Final 2, Final 3 (앵커, 간격 S)
```

| 시각 (앵커 1 의 Poll = 0) | 일 | 기준값 600/900/700 µs 일 때 |
|---|---|---|
| (k − 1) × S | 앵커 k 의 Poll | 0, 600, 1200 |
| 2S + D1 | 태그의 Response | 2100 |
| 2S + D1 + D2 + (k − 1) × S | 앵커 k 의 Final | 2800, 3400, 4000 |

- 묶음이 채널을 쓰는 시간 = **4S + D1 + D2 + 199 µs** (199 = 첫 Poll 의 프리앰블 138 + 마지막 Final 의 뒷부분 61, 계산값).
  - 기준값: 4.20 ms. 목표 3 ms 이하는 4S + D1 + D2 ≤ 2800, 시뮬레이터 전제 2.75 ms 는 ≤ 2550 이어야 합니다.
  - 예: S 400, D1 450, D2 450 → 2.70 ms. 이 값이 실제로 되는지는 4장 D 로 잽니다.
- 인계 문서의 규칙 1~7 은 그대로 따랐습니다. 구현하면서 정한 것은 아래와 같습니다.

**구현하면서 정한 것**

1. **차례 맞추기의 기준은 태그의 Response 입니다.**
   - 앵커는 Response 를 들은 시각으로 다음 묶음의 자기 Poll 을 예약합니다: Response 받은 시각 + 한 바퀴 − (2S + D1) + (k − 1) × S. 묶음 안에서 앞 앵커의 Poll 을 듣고 정하지 않습니다.
   - 9패킷처럼 앵커끼리의 Poll 로 맞추지 않은 까닭: 11-23 기록에서 A1→A2 간격만 20,000.2 µs 이고 나머지 둘은 20,135 µs 였습니다. A2 가 A1 의 Poll 이 아니라 A3 의 Poll 로 맞췄다는 뜻이라, A2 가 A1 을 못 듣는 것으로 보입니다. Response 는 거리를 재려면 어차피 세 앵커가 모두 들어야 하는 패킷입니다.
   - 시각은 DW3110 의 시계로 재고 예약 송신하므로, 앵커 사이의 어긋남은 크리스털 차이(한 바퀴에 1 µs 안팎) 정도입니다.
   - Response 를 못 들은 바퀴는 지난 Poll + 한 바퀴에 보냅니다. 2 s 넘게 못 들으면 0 ~ 7.5 ms 난수를 더합니다(태그 없이 앵커끼리 Poll 이 계속 겹치는 것을 막음). 태그가 다시 들리면 한두 바퀴 안에 맞습니다.
2. **S, D1, D2 는 태그가 정해서 Response 에 실어 보내고, 앵커는 그 값을 따릅니다.**
   - 그래서 값을 바꿔 가며 잴 때 **앵커는 한 번만 올리면 되고 태그만 다시 올립니다**(RAM 이라 명령 한 줄).
   - 앵커의 빌드 값(`--s-us` 등)은 태그를 듣기 전에만 쓰입니다. 태그에서는 빌드할 때 정합니다(`prepare_tag.py --slot-us --resp-delay-us --final-delay-us`).
   - 받아들이는 범위: 각 200 µs 이상, 2S + D1 ≤ 2900, 2S + D2 ≤ 2900. 뒤의 두 조건은 `uwb3_distance_mm` 의 3000 µs 한도 때문입니다. 이 범위 안에서만 쓰므로 한도는 바꾸지 않았습니다.
3. **한 바퀴는 60 ms 입니다**(`build.py --cycle-us`, 세 앵커 같게).
   - 태그가 묶음마다 7줄(약 460자)을 115200 bps 로 내보내는 데 약 40 ms 가 걸립니다. 묶음 4 ms 와 합쳐 약 45 ms 라서 60 ms 로 두었습니다. 9패킷과 위치 횟수(초당 16.7회)가 같아 견주기도 쉽습니다.
   - 한 바퀴를 더 줄이려면 출력을 줄이거나 SD 카드로 바꿔야 합니다(이번 범위 밖).
4. **패킷 종류 값을 9패킷과 다르게 했습니다**(Poll 0x31, Response 0x30, Final 0x33). 두 방식이 섞이면 거리가 안 나올 뿐 엉뚱한 값은 안 나옵니다. 태그는 `TWR3_WARN,9packet_polls=..`, 앵커는 `A?_STAT` 의 `legacy=` 로 알려 줍니다.
5. **7패킷 태그는 -O2 빌드가 전제입니다.** -O0 로는 Response 예약이 늦을 수 있습니다. 앵커도 -O2 로 빌드합니다(9패킷 앵커는 예전대로 -Os).
6. **신호 세기(RSSI, 첫 경로)** 는 다음 패킷을 놓치지 않으려고 수신을 다시 켠 뒤에 읽습니다. 다음 패킷까지 220 µs 가 안 남으면 읽지 않고 `32767` 로 둡니다. 이 방식으로 읽은 값이 맞는지는 9패킷 값과 견줘 확인해야 합니다(거리와 성공률에는 영향 없음).
7. Response 를 보내는 때: 앵커 3 의 Poll 을 받으면 바로 예약하고, 못 받으면 예약에 필요한 시간(D1 − 260 µs 를 130~300 으로 자른 값)만 남기고 듣기를 멈춥니다.

## 3. 올릴 파일과 명령

보드에 올리는 일은 직접 하셔야 합니다. Windows 기준이고, 압축을 푼 폴더에서 실행합니다(`py` 대신 `python` 도 됩니다).

### 3-1. 앵커 3대 (J-Link, 플래시에 씀)

```powershell
py flash.py --list                                         # 꽂힌 J-Link 일련번호
py flash.py --packets 7 --id 1 --serial 000760226397       # A1
py flash.py --packets 7 --id 2 --serial 000760226502       # A2
py flash.py --packets 7 --id 3 --serial <A3 의 J-Link 번호>  # A3
```

- 압축에 들어 있는 `build/7p/A?/` 파일을 그대로 올립니다. 다시 빌드할 필요는 없습니다.
- `완료: 쓰기와 확인 끝, 재시작함` 이 나와야 합니다. 한 대씩 꽂아서 하세요.
- 앵커의 J9 USB 를 PC 에 꽂아 두면 J-Link VCOM(115200)에 아래 줄이 나옵니다.
  ```
  A1_BOOT,fw=anchor7p-v1,ficr=...,reset=...,dev_id=0xDECA0302,session=0x...,packets=7,cycle_us=60000,s=600,d1=900,d2=700,ant_dly=16385,hfxo=1
  A1_READY,channel=5,tag=256,power_index=27,tx_power=0x6D6D6D6D,pll_bias=7
  ```
  `hfxo=1` 이 아니면 알려 주세요.
- LED 는 9패킷과 같습니다. D10 Poll 마다 깜빡, D11 태그와 통신 중, **D12 는 태그의 Response 가 들려서 차례가 맞은 상태**(9패킷에서는 다른 앵커의 Poll 이 들림)입니다. 태그가 없으면 D12 는 꺼집니다.

| 앵커 | 파일 | SHA-256 (.hex) |
|---|---|---|
| A1 | `build/7p/A1/anchor7_A1.hex` | `62740141d0f0fbe8fafcca31d3978e5260c5cbdf45ceecef284a352dd2b84ae7` |
| A2 | `build/7p/A2/anchor7_A2.hex` | `a2effec40511e8e72ed66e1caff96108fec9739db6dd083142a41ff2df481a72` |
| A3 | `build/7p/A3/anchor7_A3.hex` | `7f5c8a131897b81eb3a0fff0c6449e6324759fff85535b34a744b35f68bcc4b2` |

**9패킷으로 되돌리기**: `py flash.py --id N --serial <J-Link>` (`build/AN/anchor_AN.hex`, 11-23 에 올린 것과 같은 파일).

### 3-2. 태그 (ST-LINK, RAM 에만 올림)

보드 설정은 전과 같습니다(BOOT1 2–3 개발 모드, EVB J1 1–2, PC 에는 CN10 만).

```powershell
py tools\load_tag.py tag\build\stm32_projects_FSBL_tag7p_v1_S600_D900_D700_O2.elf
```

- `load_tag.py` 는 ELF 에서 시작 주소를 읽어 `STM32_Programmer_CLI` 명령을 만들고 실행합니다. ST-LINK 가 여러 개면 `--sn <번호>` 를 붙입니다. `--dry-run` 을 붙이면 명령만 보여 줍니다.
- 이 스크립트는 Windows 에서 돌려 보지 못했습니다. 안 되면 아래 명령을 직접 쓰세요. **7패킷 ELF 는 PC 가 `0x341816F4` 입니다(9패킷 v2 는 `0x34181B60`). 섞어 쓰면 안 됩니다.**
  ```powershell
  & $cli -c port=SWD "sn=<ST-LINK SN>" mode=HOTPLUG freq=1000 -halt -d $elf -v -halt -coreReg MSP=0x34200000 PC=0x341816F4 XPSR=0x01000000 -run
  ```
- `Download verified successfully` 가 나오고, 기록 창에 아래 줄이 나와야 합니다.
  ```
  TWR3_READY,channel=5,tag=256
  TWR3_INFO,fw=tag7p-v1,packets=7,ant_dly=16385,s=600,d1=900,d2=700,sweep=0,sweep_bundles=300,tx_lead_us=300,opt=O2
  ```

| 태그 ELF | 파일 | PC | SHA-256 |
|---|---|---|---|
| 기준값 S 600, D1 900, D2 700 | `tag/build/stm32_projects_FSBL_tag7p_v1_S600_D900_D700_O2.elf` | `0x341816F4` | `4bf60b1e292fab68504ac805c2350a7685e28a88b7d23ad28f1837ba9acdff10` |
| 훑기(S, D1, D2 를 300묶음마다 바꿈) | `tag/build/stm32_projects_FSBL_tag7p_v1_sweep_O2.elf` | `0x341816F4` | `c5e0aa324bc2f031a44acabad6a303f4f03efc0333d570e4f790bb4515562559` |
| 줄인 값 후보 S 400, D1 450, D2 450 | `tag/build/stm32_projects_FSBL_tag7p_v1_S400_D450_D450_O2.elf` | `0x341816F4` | `cbacb5535aee71e27118009cc13c8f193c388b7e8604f980a05837662be7abf0` |

세 ELF 모두 MSP 는 `0x34200000` 입니다. 디버그 정보는 뺐습니다(올라가는 내용은 빌드한 것과 같음을 확인).

### 3-3. 기록과 분석

```powershell
py tools\twr3_measure.py --tag-port COM5 --seconds 120 --out results\P1_7p --point "P1 7패킷"
```

- 사용법은 9패킷 때와 같습니다. 기록을 먼저 켜고 태그를 올리면 시작 줄까지 남습니다.
- `--anchor-port COMx` 로 앵커 한 대의 로그를 같이 받으면 그 앵커의 Poll / Response / Final 손실을 나눕니다.

## 4. 측정 순서 (끝났다고 볼 조건 2, 3)

앵커를 7패킷으로 바꾸면 9패킷 측정을 하려면 다시 올려야 하므로, 이 순서를 권합니다. 태그와 앵커는 측정하는 동안 움직이지 않습니다.

**A. 9패킷 기준 (앵커를 바꾸기 전)**
- 태그에 `..._tag3to1_v2.elf` 를 올리고 같은 자리에서 2분 잽니다: `--out results\P1_9p`.

**B. 7패킷 기준값 600/900/700**
- 앵커 3대에 7패킷을 올리고(3-1), 태그에 `..._S600_D900_D700_O2.elf` 를 올린 뒤 같은 자리에서 2분 잽니다: `--out results\P1_7p`.
- 견주기: `py tools\twr3_measure.py --compare results\P1_9p results\P1_7p`
  - 앵커별 거리 평균의 차이가 2 cm 안인지, 성공률이 나빠지지 않았는지 한 표로 나옵니다.
- `results\P1_7p\summary.txt` 의 2장에서 볼 것:
  - `무선 점유` 평균이 시각표 4198.9 µs 와 맞는지(차이 몇 µs 안)
  - `Poll 시각` 이 0 / 600 / 1200, `Final 시각` 이 2800 / 3400 / 4000 근처인지
  - `Response 예약 여유` 최소값, `패킷을 받고 다음 수신을 켜기까지` 최대값(줄일 여유를 봄)
  - `늦어서 못 보냄` 이 0 인지

**C. 앵커 한 대 끄기**
- 기록하는 중에 앵커 하나의 전원을 뺍니다(A1 도 한 번 해 보세요. A1 이 없으면 A2 가 기준이 됩니다).
- 화면의 `A? 성공/받은` 숫자가 남은 두 대는 계속 올라가야 합니다. `bundles.csv` 의 `valid` 열이 `011` 처럼 나옵니다.
- 다시 켜면 수백 ms 안에 `111` 로 돌아와야 합니다.

**D. S, D1, D2 줄이기 (훑기)**
- 태그에 `..._sweep_O2.elf` 를 올리고 **16분 이상**(`--seconds 1000`) 기록합니다. 앵커는 그대로 둡니다.
- 표의 26줄을 300묶음(18 s)마다 바꿉니다. 한 바퀴 도는 데 7.8분이고, 두 바퀴 돌면 줄마다 약 580번입니다.
  - D1 만: 700 → 350, D2 만: 600 → 300, S 만: 500 → 300, 그다음 함께 줄인 7줄. 0번과 18번 줄은 기준값입니다. 표는 `tag/tag7.c` 의 `sweep_table` 에 있습니다.
- 결과 2장에 줄마다 위치 성공률, 앵커별 성공률, 무선 점유, 여유가 표로 나오고, 기준보다 1%p 넘게 떨어지지 않은 가장 짧은 조합을 골라 줍니다.
- 안 되는 줄에서는 거리가 안 나오거나 일부만 나옵니다. 다음 줄로 넘어가면 회복합니다(값이 바뀐 뒤 처음 10묶음은 통계에서 뺍니다).

**E. 고른 값으로 길게**
- 훑기에서 S 400, D1 450, D2 450 이 괜찮으면 `..._S400_D450_D450_O2.elf` (2.70 ms)로 5분쯤 재서 확인합니다.
- 다른 조합이 필요하면 알려 주세요. 태그만 다시 빌드하면 됩니다. 직접 빌드하려면 5장을 보세요.

결과 폴더(`tag.raw.log` 포함)를 Dropbox 에 올려 주시면 다시 분석해서 정리하겠습니다.

## 5. 다시 빌드하기

**앵커** (Windows / Linux): `py build.py --packets 7 --id 1 --id 2 --id 3`. 옵션 `--cycle-us`(기본 60000), `--opt`(기본 -O2), `--antenna-delay`, `--power-index`. 자작 소스는 `-Wall -Wextra -Werror` 로 경고 0 입니다.
- 다른 폴더나 다른 PC 에서 다시 빌드하면 SHA-256 이 3-1 의 표와 달라집니다. Qorvo 드라이버에 들어 있는 파일 경로 문자열 때문이고 코드는 같습니다(9패킷과 같은 사정).

**태그**
1. 팀 `n6_drone_handoff_20261120.zip` 을 새 폴더에 풉니다.
2. `py tag\prepare_tag.py --fsbl-copy <푼 폴더>\stm32_projects\FSBL --packets 7 --opt O2` (기준값). 값을 바꾸려면 `--slot-us 400 --resp-delay-us 450 --final-delay-us 450`, 훑기 판은 `--sweep`.
   - `--opt O2` 는 그 프로젝트 사본의 Debug 구성을 -O2 로 바꿉니다(`.cproject`).
3. STM32CubeIDE 에서 `stm32_projects_FSBL` 의 **Debug** 구성을 빌드합니다. 시작 주소는 `py tools\load_tag.py <ELF> --dry-run` 으로 봅니다.

개발 PC(Linux, CubeIDE 2.2.0, GNU Tools 14.3.1) 결과: 태그 세 가지 모두 오류 0, 경고 0, 95개 파일 전부 -O2.

## 6. 로그

**태그** (`TWR3` 줄은 9패킷과 같은 14칸이라 학생 `capture.py` 도 읽습니다)

```
TWR3,<세션>,<회차>,<앵커>,<Response 보냄>,<Final 받음>,<거리 유효>,<mm>,<Poll RSSI>,<Poll 첫경로>,<Final RSSI>,<Final 첫경로>,<Poll 상태>,<Final 상태>
TWR3T,<n>,<앵커>,<회차>,<Poll 시각>,<준비 µs>,<끝 ns>,<끝 종류>,<수신오류 누계>,<기타프레임 누계>,<늦은Poll 누계>,<묶음 번호>
TWR3B,<묶음 번호>,<기준 앵커>,<Response 시각>,<S>,<D1>,<D2>,<받은 Poll>,<Response>,<받은 Final>,<거리 유효>,<Response 여유 µs>,<되돌림 µs>,<끝 ns>,<묶음 안 수신오류>,<표 줄 번호>
```

- 묶음마다 받은 Poll 수만큼 `TWR3` + `TWR3T` 가 나오고, 끝에 `TWR3B` 한 줄이 나옵니다.
- `TWR3T` 는 9패킷 v2 의 11칸 뒤에 **묶음 번호**가 붙었습니다. `끝 종류`: `F` Final 받음, `T` Final 안 옴, `E` Final 자리에서 수신 오류, `L` Response 예약이 늦음, `B` 출력하느라 Poll 을 늦게 알아챔.
- `TWR3B`
  | 칸 | 뜻 |
  |---|---|
  | 기준 앵커 | 이 묶음에서 처음 받은 Poll 의 앵커. Response 시각을 이 Poll 로 정함 |
  | Response 시각 | 예약한 시각의 DW 시각 상위 32비트(hex). `TWR3T` 의 Poll 시각과 같은 시계 |
  | 받은 Poll, 받은 Final, 거리 유효 | 앵커 1, 2, 3 순서로 1 또는 0 (예: `101`) |
  | Response | `R` 보냄, `L` 예약이 늦어 못 보냄, `N` 송신 끝 표시를 못 봄, `B` 출력하느라 늦게 알아채서 못 보냄 |
  | Response 여유 µs | 예약 명령 바로 뒤에 잰, 송신 시작까지 남은 시간. D1 을 줄일 여유 |
  | 되돌림 µs | 패킷을 받고 다음 수신을 켜기까지 중 가장 긴 것. S − 139 보다 작아야 함 |
  | 끝 ns | 기준 Poll 부터 마지막 Final(다 받았을 때) 또는 묶음을 끝낸 때까지 |
- 훑기 판은 시작할 때 `TWR3_ROW,<줄>,<S>,<D1>,<D2>` 로 표를 한 번 보여 줍니다.

**앵커** (J-Link VCOM)

```
A1,<회차>,<단계>,<Response RSSI>,<첫경로>,<동기 1/0>,<Response 상태>,<Poll 예약 여유 µs>,<Final 예약 여유 µs>
A1_STAT,polls=,resp=,finals=,heard1=,heard2=,heard3=,dup_id=,resp_all=,no_me=,late=<Poll>/<Final>,rx_err=,legacy=,syncs=,synced=,sdd=<S>/<D1>/<D2>,log_drop=
```

- 단계: 1 Poll 보냄, 2 내 회차가 실린 Response 받음, 4 Final 보냄(**7 이면 앵커 쪽 성공**), 8 Response 는 들었는데 내 회차가 없음(태그가 내 Poll 을 못 받음), 16 Final 예약이 늦음, 32 Poll 예약이 늦음.
- `Final 예약 여유` 가 0 에 가까우면 D2 를 더 줄일 수 없습니다. `late=` 의 뒤 숫자가 늘면 D2 가 너무 짧은 것입니다.
- `resp_all` 은 들은 Response 전부, `no_me` 는 그중 내 회차가 없던 것, `sdd` 는 지금 따르는 S/D1/D2, `syncs` 는 혼자 돌다가 태그를 다시 잡은 횟수입니다.

## 7. 확인한 것과 안 한 것 (2026-11-24)

**확인한 것**
- 빌드: 7패킷 앵커 3대(-O2, `-Wall -Wextra -Werror`), 7패킷 태그 3가지(CubeIDE Debug 구성을 -O2 로, 오류 0·경고 0).
- 9패킷이 안 바뀜: 앵커 hex 3개의 SHA-256 이 11-23 과 같고, 태그 v2 는 올라가는 내용이 같음.
- 분석 도구 시험 `python tools/test_twr3_measure.py`: **79개 통과**(기존 40 + 7패킷 39).
- PC 모의시험 `python3 sim/run_sim.py`: **141개 통과**. 펌웨어 C 소스(`main7.c` 3대분, `tag7.c`)를 그대로 PC 에서 컴파일하고 DW3000 드라이버만 가짜(`sim/sim.c`)로 바꿔 돌립니다.
  - 기준값 40 s: 묶음마다 패킷 7개가 시각표 자리(오차 1 µs 안)에 나가고 겹치지 않음. 거리 = 넣어 준 참값(±2 mm). 무선 점유 4199.5 µs.
  - 같은 자리에서 9패킷 펌웨어도 돌려 견줌: 거리 평균 차이 0.5 mm 안.
  - 앵커 한 대 끄기(A2, A1 각각): 남은 두 거리가 계속 나옴.
  - 앵커가 늦게 켜짐, 앵커끼리 서로 못 들음, 태그가 늦게 켜짐, 5 s 가려짐: 0.5 s 안에 세 거리가 다시 나옴.
  - 손실 5 %, 시계 오차 ±20 ppm, 타임스탬프 잡음, 느린 SPI(-O0 수준), 시작 조건 30가지.
  - 줄인 값(400/450/450)과 훑기 판: 앵커가 태그의 값을 따라옴. 안 되는 줄 뒤에도 회복함.
  - 방식이 섞였을 때: 거리 줄이 안 나오고 경고가 나옴.
- 모델이 터무니없지는 않은지: 같은 모델에서 9패킷 펌웨어를 돌리면 11-23 실측과 비슷합니다.
  | | 모의 | 실측 |
  |---|---|---|
  | 교환 Poll → Final | 1600.53 µs | 1600.54 µs |
  | 앵커 차례 간격 | 20,132 µs | 20,135.6 µs |
  | 태그(-O0) 준비 시간 | 236 µs | 234 µs |
  SPI 한 번에 드는 시간 같은 모델 값은 이 세 숫자에 맞춰 어림한 것입니다.

**확인하지 못한 것 (보드에서 봐야 함)**
- **실제 보드 동작 전부.** 7패킷 펌웨어는 어느 보드에도 올려 보지 않았습니다.
- 실제 칩이 모델대로 움직이는지. 특히
  - 수신 중에 DW 시스템 시각을 계속 읽는 것(앵커와 태그가 예약할 때를 이걸로 정함)
  - 예약 송신이 늦었을 때 드라이버가 실패를 돌려주는지(9패킷과 같은 방법이지만 간격이 더 빠듯함)
  - 수신을 다시 켠 뒤 읽는 신호 세기 값
- 줄일 수 있는 한계. 모의시험에서는 D1 350 부터 A3 가 빠지고, D2 350 부터 A1 의 Final 이 늦고, S 는 300 까지 됐습니다. **이 숫자는 모델의 SPI 시간에서 나온 것이라 실제와 다를 수 있습니다.** 4장 D 로 재야 합니다.
- `tools/load_tag.py` 와 고친 `twr3_measure.py` 를 Windows 에서 돌려 보지 못했습니다(표준 라이브러리 + pyserial 만 씀).

## 8. 알아 둘 점

- **위치 하나에 받아야 하는 횟수는 7패킷도 9번입니다.** Response 는 하나지만 세 앵커가 따로 받습니다. 링크마다 독립으로 잃으면 위치 성공률은 (1 − q)⁹ 로 9패킷과 같고, 줄어드는 것은 채널을 쓰는 시간입니다. 모의시험에서도 손실 5 % 일 때 위치 성공률이 0.95⁷ = 70 % 가 아니라 0.95⁹ = 63 % 근처로 나왔습니다. 시뮬레이터에서 7패킷의 성공률을 (1 − q)⁷ 로 잡고 있다면 맞춰야 합니다.
- 11-23 A3 기록에서는 Response 손실(1.7 %)이 Final 손실(0.05 %)보다 훨씬 컸습니다. 7패킷은 Response 하나에 세 거리가 걸려 있으므로, 태그 → 앵커 방향이 약하면 그 영향이 그대로 나타납니다.
- 더 줄일 여지(안 해 본 것): Response 와 Final 의 내용 중 미리 쓸 수 있는 것을 수신 중에 써 두기, 신호 세기 읽기를 끄기, 태그 출력 줄이기.
- 태그 6대가 돌아가며 답하게 하기, SD 카드 기록은 이번 범위 밖입니다.

## 9. 파일

| 경로 | 내용 |
|---|---|
| `src/main7.c` | 7패킷 앵커 |
| `tag/tag7.c` | 7패킷 태그 (`sweep_table` 포함) |
| `src/frames.h`, `tag/frames.h` | 패킷 형식. 뒤쪽 "7패킷" 부분이 새로 더한 것 |
| `tag/prepare_tag.py` | 태그 설치. `--packets 7 --opt O2 [--sweep] [--slot-us ...]` |
| `build.py`, `flash.py` | `--packets 7` 추가 |
| `build/7p/A1~A3/` | 7패킷 앵커 이미지 |
| `tag/build/*tag7p_v1*` | 7패킷 태그 ELF 3개 |
| `tools/load_tag.py` | 태그 ELF 를 RAM 에 올리는 도우미 |
| `tools/twr3_measure.py`, `tools/test_twr3_measure.py` | 분석 도구와 시험 (7패킷, `--compare` 추가) |
| `sim/sim.c`, `sim/run_sim.py`, `sim/inc_*` | PC 모의시험 (Linux, gcc) |
