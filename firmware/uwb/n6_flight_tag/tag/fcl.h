/* 비행 제어기 연결 (보드와 상관없는 부분): MAVLink 중계, 대본, 안전.
 *
 *   노트북 --BLE--> XIAO --USART2--> [이 보드] --UART7--> 비행 제어기(ArduCopter, SERIAL4 MAVLink2)
 *
 * 하는 일
 *   1) 중계: 노트북에서 온 MAVLink 메시지는 통째로 비행 제어기에, 비행 제어기에서 온 것은 통째로 노트북에 넘긴다.
 *      (n6_bridge 는 바이트를 그대로 넘겼다. 여기서는 보드가 자기 명령을 끼워 넣어야 해서 메시지 단위로 넘긴다.)
 *      보드가 요청한 빠른 값(위치 50 Hz, 자세 10 Hz)은 BLE 가 따라오지 못하므로 노트북 쪽으로는 5 Hz, 2 Hz 로 줄인다.
 *   2) 읽기: 비행 제어기의 HEARTBEAT(모드, 시동), LOCAL_POSITION_NED(위치, 속도), ATTITUDE(기울기, 기수 방향),
 *      DISTANCE_SENSOR(아래 거리 센서, 5 Hz 요청 = n6_fly 와 같은 값). 노트북의 HEARTBEAT 도 본다(위 5).
 *   3) 대본: 앵커 1 의 Poll 에 실려 온 대본 번호, 시작 프레임, 속도에 따라 프레임 번호로 속도 명령을 정해
 *      SET_POSITION_TARGET_LOCAL_NED(기체 기준 속도, 기수 방향 유지)로 보낸다. 10 Hz, 값이 바뀌면 바로.
 *   4) 안전
 *      - 시작 프레임에 "시동 + GUIDED + 위치 값이 새것 + 기록이 되는 중"이 아니면 그 대본에 끼지 않는다.
 *      - 도는 중에 모드가 GUIDED 가 아니게 되면(조종기 스위치, 노트북의 착륙 명령) 바로 그만둔다. 아무것도 더 보내지 않는다.
 *      - 시작한 자리에서 정해 둔 거리보다 멀어지면 착륙 명령(LAND 모드)을 보낸다.
 *      - 기록이 2초 넘게 안 되면 착륙 명령을 보낸다.
 *      - 앵커 1 의 Poll 이 0.5초 끊기면 속도 0 을 보내고 그만둔다.
 *      - 속도는 Poll 의 한도와 FCL_HARD_LIMIT_CM 가운데 작은 값을 넘지 못한다.
 *      한 번 그만두면 앵커 1 을 다시 켜기(프레임 번호가 처음부터) 전에는 다시 시작하지 않는다.
 *      비행 제어기 쪽: 명령이 끊기면 제자리에 멈추게 GUID_TIMEOUT 을 0.5 로 둔다(파라미터, 사람이 설정).
 *   5) 노트북과의 링크가 끊겼을 때: 먼저 착륙, 그다음 시동 끔 (2026-11-25. 팀 n6_bridge 의 link_failsafe.h 새 판과
 *      같은 규칙에 "먼저 착륙" 하나를 더함)
 *      - 끊김: 노트북(sysid 250)의 HEARTBEAT 가 FCL_GCS_LOST_MS 넘게 안 옴. 켠 뒤 한 번도 못 봤으면 아무것도 안 한다.
 *      - 먼저 착륙 (더한 것 1): 끊긴 채 시동이 켜져 있고 LAND 가 아니면 LAND 모드 명령을 1초마다 보낸다.
 *        FC 는 GCS 페일세이프(FS_GCS_ENABLE 5, 3 s)로 스스로 LAND 로 가므로 보통은 보낼 일이 없다. 그 설정이 빠진 기체 대비.
 *      - 그다음 시동 끔: 끊긴 채 FC 가 LAND + 시동을 FCL_GCS_LAND_MS 이어 가면(FC 가 LAND 로 바뀐 때부터 센다)
 *        강제 DISARM(COMMAND_LONG 400, param2 21196)을 1초마다 보낸다. LAND 의 착지 감지가 안 되는 경우 대비.
 *      - 거리 센서 값과는 상관없이 끈다 (팀 규칙 그대로). tagf-v3 에 있던 "거리 센서가 0.3 m 보다 높으면 기다림"은
 *        tagf-v3.1 에서 뺐다: 11-25 5호기에서 넘어진 기체를 손으로 들자 거리 센서가 높다고 해서 시동 끔이 미뤄졌다.
 *        우리 비행 높이(1.3 m 이하)에서 LAND 는 4 s 안에 끝나므로 9 s 면 땅에 있다.
 *      - 링크가 돌아오면 바로 그만둔다(모드는 FC 가 둔 그대로). LAND 가 아닌 모드에서는 시동을 끄지 않는다.
 *      팀의 시험판은 끊긴 때부터 시간을 세서 LAND 1.8초 만에 0.23 m 에서 시동을 껐다. 그래서 LAND 시간을 따로 센다.
 *      E 줄: gcs_lost(a 끊긴 ms), gcs_land(a 모드), gcs_disarm(a LAND ms, b 거리 mm 또는 -1), gcs_back(a 끊겼던 ms)
 *
 *   6) UWB 위치 (2026-11-28 tagf-v3.3, upos.c)
 *      - 내 차례(6 프레임 = 120 ms 마다)에 앵커 셋의 거리가 나오면 높이를 고정하고 (x, y) 를 푼다.
 *        높이 = 거리 센서 값(없으면 FC 높이, 그것도 없으면 0) + 안테나 높이(노트북이 보냄).
 *      - 앵커 좌표와 보정은 노트북이 COMMAND_LONG(target_system 251, command 31010 = MAV_CMD_USER_1)으로 보낸다.
 *        param1 = 1~3 이면 그 앵커의 x, y, z (param2~4, m). param1 = 0 이면 안테나 높이(param2), 거리 보정(param3, m).
 *        이 명령은 비행 제어기로 넘기지 않고 COMMAND_ACK(result_param2 = param1)로 답한다.
 *      - 노트북으로 DEBUG_FLOAT_ARRAY(name "UWBPOS", array_id = 태그 번호, time_usec = 프레임 x 프레임 길이)를
 *        약 4 Hz 로 보낸다. data = x, y, 잔차, 같은 때의 FC 위치 x(북), y(동), 그 나이(s, 없으면 -1), 높이,
 *        상태(upos.h) + 16 x 쓴 앵커. 앵커 좌표가 없으면 1 s 마다 상태 1 만 보낸다(노트북이 설정을 다시 보내게).
 *        FC 위치를 같이 보내는 이유: 노트북이 UWB 와 FC 위치를 같은 순간끼리 맞춰 FC 의 밀림을 잰다 (BLE 지연과 상관없이).
 *      - 기록 Q 줄 (위치를 풀 때마다): Q,<프레임>,<x mm>,<y mm>,<잔차 mm>,<쓴 앵커>,<상태>,<높이 mm>,<FC x mm>,<FC y mm>,<FC 나이 ms>
 *      - 비행 제어기에는 아무것도 보내지 않는다 (위치 보정은 노트북이 속도 명령으로 한다).
 *      E 줄: uwb_cfg(a 설정 번호, b 받은 앵커 비트 또는 안테나 높이 mm), uwb_cfg_bad
 *   7) 점 이동 제어 (2026-11-28 tagf-v3.4, ufuse.c): n6_goto.py 가 노트북에서 하던 일을 이 보드가 한다
 *      - 위치 합치기: 정상 UWB 위치와 같은 때의 FC 위치로 FC(광류)의 밀림을 고친다 (ufuse.c = n6_goto.py UwbFusion).
 *      - 합치기에는 UWB 를 약 4 Hz 로만 넣는다(200 ms 넘게 띄움): 돌림 이득·버림 판정 개수가 점 하나 기준이라
 *        노트북에서 튜닝·비행한 빠르기와 같게. 시작 자리를 3 s 안에 못 잡으면(tg_home_fail) 바닥(시동 전)에서는
 *        UWB 가 오는 대로 늦게라도 잡는다(tg_home_late). 공중에서는 잡지 않는다 (노트북 판은 공중에서 잡고 목표를
 *        옮겼다): 대신 시작 명령이 거절된다 (아래). op 9 로 끈 UWB 보정은 op 1 뒤에도 꺼진 채로 있다.
 *      - 제어: 새 FC 위치가 올 때마다(약 20 ms) 지도 좌표의 목표로 가는 속도를 정해 SET_POSITION_TARGET_LOCAL_NED
 *        (FC 지역 좌표 속도 + 기수 = 시작 때 방향, 높이 속도 0) 로 보낸다. 목표까지 (거리 - 속도 x 0.1 s) x 1 /s,
 *        최고 속도로 자름, 1 m/s^2 로 천천히 바꿈(실제 걸음 간격으로), FC 의 밀림 빠르기를 미리 뺌.
 *        LAG 는 노트북 0.2 s -> 0.1 s (BLE 늦음이 없어짐. 감쇠 몫도 하므로 0 근처로 줄이지 않았다).
 *      - 노트북 명령: COMMAND_LONG(target_system 251, command 31011 = MAV_CMD_USER_2), param1 = 무엇:
 *        0 인사, 1 시작 자리(바닥, 시동 전: 지금 FC 위치·기수가 원점, 3 s 안에 UWB 3점으로 시작 자리),
 *        2 시작(시동 + GUIDED, 0.3 m 넘게 떠 있을 때 지금 자리를 잡고 제어를 맡음. param2 = 1 이면 UWB 없이 FC 만.
 *          아니면 시작 자리가 잡혀 있고, 합치기가 멈추지 않았고, 2 s 안에 정상 UWB 가 있어야. 구역 여유의 절반 안,
 *          기수가 시작 자리 때와 20도 안. 이미 맡고 있으면 그냥 받음),
 *        3 목표(param2, 3 = x, y m; 날고 있을 때만, 내려오는 중에는 거절),
 *        4 그 자리에 멈춤(내려오는 중에도 받음: 옆으로만 멈춘다),
 *        5 정밀 착륙(0.3 m/s 로 내려와 거리 센서 0.2 m 에서 LAND. param2 = 1 이면 지금 목표로 가면서, 아니면 그 자리에
 *          멈추며. 높이 / 0.3 + 2 s (최대 10 s) 가 지나거나 1 s 뒤 0.5 s 넘게 안 내려오면 LAND),
 *        6 그만(제어를 놓고 3.5 s 동안 속도 0: GUID_TIMEOUT 이 3 s 인 기체도 마지막 속도로 가지 않게),
 *        7 최고 속도(param2 m/s, 0.8 까지. 켤 때 0.3: 노트북이 GUID_TIMEOUT 을 읽고 n6_goto 의 speed_now() 를 보낸다),
 *        8 구역(param2~5 = 앞 최소, 최대, 오른쪽 최소, 최대, param6 = 찍을 수 있는 여유; 시작 전에 꼭),
 *        9 UWB 보정 켬/끔(param2), 10 UWB 다시 맞춤(바닥).
 *        COMMAND_ACK: result 0 받음 / 2 거부, progress = 판 번호(2), result_param2 = param1 | 거절 이유 << 8
 *        (1 상태, 2 FC 값 늦음, 3 시동·모드, 4 시작 자리 없음, 5 UWB, 6 구역, 7 높이, 8 기수, 9 LAND 중, 10 대본,
 *        11 값, 12 모르는 명령, 13 날고 있는 이웃 (v3.7, 9) 의 검토 B: TT-D-ERG 가 아닌 op 3·12; v3.7b: TT-D-ERG 중 관 없이
 *        나는 이웃 때문에 멈춘 동안의 op 3), 14 내 번호를 쓰는 다른 보드 (v3.7b, 9) 의 검토 5: op 1, op 2, op 13 켬)). 답이 없어 다시 보낸
 *        명령(confirmation > 0, 값이 같고 5 s 안)은 다시 하지 않고 처음 답을 보낸다.
 *      - 안전: 시동이 꺼지거나 GUIDED 가 아니게 되면(노트북 킬, FC 페일세이프, 조종기) 바로 그만둔다(아무것도 더 안 보냄).
 *        아래는 tick 마다 본다 (새 FC 위치가 없어도): FC 위치가 0.3 s 늦으면 50 ms 마다 속도 0(높이도 그대로),
 *        1 s 늦으면 LAND. FC HEARTBEAT 가 3 s 없으면 LAND. 지도 구역 밖이면 LAND. UWB 원래 값이 구역 + 0.4 m 밖으로
 *        4번 이어서 나와도 LAND (합치기와 상관없는 두 번째 울타리). 시작 뒤 300 s 면 그 자리에 정밀 착륙.
 *        보드가 낸 LAND 는 FC 가 GUIDED 를 벗어날 때까지 1 s 마다 다시 보낸다.
 *        UWB 와 FC 가 계속 안 맞으면 UWB 보정을 멈추고(ufuse.h) 가던 것을 멈춰 그 자리에 선다 (FC 위치만으로).
 *        정상 UWB 가 3 s 없으면 밀림 앞먹임을 끈다. 숫자가 아닌 FC 값(NaN)은 버리고, 나갈 명령이 숫자가 아니면 LAND.
 *        보드가 제어하는 동안 노트북에서 온 SET_POSITION_TARGET_* / SET_ATTITUDE_TARGET 은 FC 로 넘기지 않는다
 *        (킬·LAND 같은 COMMAND_LONG 은 넘긴다). 시작 자리를 한 번 잡은 뒤로는 앵커 1 대본(fcl 3)을 돌리지 않는다.
 *        보드가 비행 중에 다시 켜져(처음 본 FC 가 시동 + GUIDED) 하던 제어를 모르면 LAND (fcl_set_orphan_land).
 *      - 노트북으로: DEBUG_FLOAT_ARRAY "TGOTO" 약 4 Hz (x, y, vx, vy, 목표 x, y, 높이, 상태, 표시, b, delta, UWB 차이,
 *        최고 속도). 제어 중에는 FC 위치(LOCAL_POSITION_NED)와 UWB 원본(UWBPOS)을 1 Hz 로만 넘긴다 (BLE 여유).
 *        표시 비트: 1 시작 자리 기준, 2 UWB 시작 자리, 4 보정 멈춤, 8 버림 많음, 16 b 빨리 바뀜, 32 도착, 64 FC 위치 늦음,
 *        128 시작 자리 실패, 256 구역, 512 b 모두 0.6 m 넘게, 1024 UWB 3 s 없음, 2048 LAND 보내는 중, 4096 멈춤(op 6) 중,
 *        8192 FC 만, 16384 노트북 속도 명령을 막았음, 32768 높이 값을 못 믿어 높이를 FC 에 돌려줌 (v3.5). 512 는 v3.5 부터 안 씀.
 *      v3.7 / v3.7b 의 표시는 9) 에 (65536 ~ 4194304).
 *      - v3.5 (판 3, 11-29 3호기 비행 분석 뒤):
 *        · 노트북으로 가는 BLE 를 줄인다: op 0(인사)를 받으면 '태그 모드'. 그 뒤로 FC 위치·자세·거리 센서·UWBPOS 는 1 Hz 만,
 *          TGOTO 는 바닥 2 Hz / 제어 중 4 Hz, 시작 자리 전에도 보낸다. (11-29: 답의 46 % 가 노트북에 못 닿았다. 명령은 다 왔다)
 *        · TGOTO 값 16개: 14 = 마지막으로 처리한 명령 echo (op | 이유 << 8 | 받음 0x10000), 15 = 그 명령의 param7 (노트북이
 *          붙인 번호 token, 0~2^24). 답(ACK)이 사라져도 다음 상태로 결과를 안다. 다시 보낸 명령은 param7 도 같아야 같은 것.
 *        · op 2 의 param3(b) = 오를 높이 m (0.3~1.5, 0 = 높이는 FC). 주면 태그가 위아래도 맡는다: 속도 = 1.0 x (높이 오차 -
 *          오르는 속도 x 0.4 s), 오름 0.4 / 내림 0.3 m/s 까지, 3 cm 안은 0. 이륙 중 0.3 m 넘으면 맡을 수 있다 (11-29: 노트북이
 *          0.97 m 를 기다리는 3.5 s 동안 FC 가 모르는 사이 22~35 cm 밀렸다). 날 때 처지는 높이도 고친다 (11-29 0.75 m 까지).
 *          높이 값을 하나만 믿지 않는다 (검토: 거리 센서가 60 cm 로 붙으면 5 m 넘게 올랐다): 거리 센서는 최소~최대 범위 안만,
 *          FC 높이(+시작 때 차이)와 0.3 m 넘게 0.5 s 다르거나(E tg_alt_disagree) 0.2 m/s 넘게 오르라는데 1.5 s 동안 2 cm 도
 *          안 오르면(E tg_alt_stuck) 그 비행 동안 높이를 FC 에 돌려준다 (표시 ALT_BAD 32768). 두 높이 가운데 큰 것이 목표 +
 *          0.3 m 를 넘으면 오르라는 명령을 안 내고, 2.0 m 를 넘으면 그 자리에 정밀 착륙 (E tg_alt_high).
 *          b = 0 인 op 2 는 FC 가 아직 오르는 중(|vz| > 0.2)이면 거절 (이유 7): 속도 명령이 이륙을 끝내 버리므로.
 *          날 때 op 2 를 다시 보내면: FC 만(param2)이 다르면 거절, 높이만 다르면 새 높이 (E tg_alt).
 *          태그가 멈추면 FC 는 GUID_TIMEOUT 동안 마지막 위아래 속도로 간다: GUID_TIMEOUT 이 1 s 넘는 기체에서는 노트북이
 *          높이를 주지 않는다 (b = 0, 예전처럼 이륙이 끝난 뒤 op 2).
 *        · 다시 보낸 명령(confirmation > 0)은 token 으로 최근 8개 안에서 알아보고 처음 답을 보낸다 (그사이 다른 명령이 끼어도).
 *          기억에 없는데 token 이 마지막 것보다 작으면 하지 않고 거절 (E tg_retry_old): 늦은 재전송이 나중 명령(HOLD 등)을
 *          덮지 않게. echo 는 마지막 명령 하나만 싣는다.
 *        · 바닥에서 노트북이 5 s 끊기면(gcs_lost) 태그 모드를 푼다 (E tg_mode_off): 다음에 붙는 프로그램이 태그 모드가 아닐 수 있다.
 *        · LAG 0.1 -> 0.3 s (FC 따라가기 늦음 약 0.6 s, 목표를 3~20 cm 지나쳤다). 가속 한도를 벡터로 (축마다는 1.41 m/s^2).
 *        · 도착 = 8 cm 안 + 0.1 m/s 아래가 0.5 s 이어질 때 (E tg_arrived 의 b = 이어진 ms).
 *        · 정밀 착륙: 0.5 m 아래는 0.15 m/s. 옆 오차 7 cm 넘으면 내려가기를 멈추고(E tg_descend_pause) 4 cm 안이면 다시.
 *          한도 = 내려올 시간 + 4 s (최대 15 s). 멈춤(stall) 검사는 다시 내려가기 시작한 뒤 1 s 부터.
 *        · 날 때(FC 만 아님) 정상 UWB 가 5 s 없으면 그 자리에 정밀 착륙 (E tg_uwb_lost, b = 마지막 앵커 비트).
 *        · 제어 중 노트북의 SET_MESSAGE_INTERVAL(LOCAL_POSITION_NED, ATTITUDE)·REQUEST_DATA_STREAM 은 FC 로 넘기지 않는다
 *          (E tg_block_stream). 다시 연결한 n6_fly 가 위치를 5 Hz 로 바꿔 50 Hz 제어가 멈추지 않게.
 *        · 'b 가 모두 1 m 넘게 옮겨 감' 안전장치(v3.4 검토 뒤)는 뺐다 (ufuse.h). 남은 약점: 천천히 쌓이는 UWB 치우침.
 *        · E 줄 더함: tg_mode, tg_alt(높이 mm, 그때 높이), tg_speed, tg_fence_x/y, tg_home_fail(이번 시도 정상/전체),
 *          tg_home_used(마지막 앵커 비트), tg_descend_pause, tg_uwb_lost, tg_block_stream. 노트북 쪽 MAVLink 번호(seq)는
 *          FC 쪽과 따로 센다 (빠진 수를 셀 수 있게).
 *      - 기록 G 줄 (제어 한 걸음마다): G,<프레임>,<ms>,<x>,<y>,<vx>,<vy>,<목표 x>,<목표 y>,<명령 vx>,<명령 vy>,<상태>,<높이> (mm, mm/s)
 *      E 줄: tg_home, tg_home_ok, tg_home_fail, tg_home_late, tg_start, tg_goto, tg_hold, tg_descend, tg_handoff, tg_handoff_time,
 *            tg_handoff_stall, tg_stop, tg_arrived, tg_pos_stale, tg_land_pos, tg_land_fence, tg_land_uwb_fence,
 *            tg_land_fc, tg_land_nan, tg_land_ok, tg_orphan_land, tg_max_time, tg_trip_hold, tg_off_mode, tg_uwb_use,
 *            tg_realign, tg_deny(op, 이유), tg_retry, tg_block_gcs_sp, fc_ack(명령, 결과)
 *   8) 기체끼리 위치 나누기 (2026-11-29 tagf-v3.6, 로드맵 3단계)
 *      - 보내기: 내 방송 조각(heartbeat 'H' 와 추가 슬롯 'B', 둘 다 조각 2개)의 [20..51] 에 내 상태 32바이트를 싣는다
 *        (형식은 frames.h 의 "3판"). 조각 둘에 같은 것. heartbeat 는 120 ms 마다, 추가 슬롯 K 개면 120 ms 에 1 + K 번.
 *        fcl_state_record 가 만든다. tag_f.c 는 제어 계산(조용한 구간)에서 프레임마다 한 번 만들어 두고, 다음 프레임의
 *        방송 데이터를 칩에 쓸 때 32바이트만 덮어쓴다 (무선 구간에서는 계산하지 않음). 그래서 만든 때부터 보낼 때까지
 *        약 13~19 ms 가 더 걸린다 (나이 칸은 만든 때 기준). 3 프레임 넘게 못 만들었으면 싣지 않는다 (빈 무늬 = 받는 쪽이 버림).
 *      - 무엇을 싣나 (v3.7: VALID = 앵커 지도 위의 위치): 시작 자리를 UWB 로 잡았고 (op 1 + 보정 시작) FC 만으로 날지
 *        않으며 (op 2 의 a = 1 이 아님) FC 위치가 300 ms 안이면 그것을 지도로 돌린 위치·속도 (VALID | FUSED, 관 기록과 같은
 *        조건). 켠 뒤 FC 를 한 번도 못 본 보드(보드만 시험)는 300 ms 안의 정상 UWB 풀이를 그대로 (VALID | RAW_UWB, 속도 0,
 *        높이 = 그 풀이에 쓴 높이). 그 밖에는 (시작 자리를 UWB 로 못 잡음, FC 만, FC 위치 늦음) VALID 없이 x, y, 속도,
 *        목표 0, 나이 255 (제어 중이어도 목표 0). v3.6 은 시작 자리만 있으면 VALID (FUSED 없이) 였다.
 *        목표 = 제어 중이면 가는 곳, 아니면 지금 자리 (VALID 일 때). 높이 = 거리 센서 (없으면 FC 높이).
 *        상태 칸 = 점 이동 제어 상태 (0 꺼짐, 1 날기, 2 내려오기). v3.7b: 제어하지 않는데 시동 + 높이 0.2 m 넘으면 3 (9) 의 v3.7b).
 *        v3.7b 2차 검토: 기록 [22] 에 UWBF_SX_AIR (1) = '날고 있음은 상태 칸으로 다 알림' (frames.h. v3.7 이전 보드는 0).
 *        받는 쪽은 VALID 에 FUSED 또는 RAW_UWB 가 있는 기록만 위치로 쓴다 (3판 v3.6 펌웨어의 FUSED 없는 VALID 는 버림).
 *      - 받기: 방송 조각을 받으면 tag_f.c 가 머리(52바이트, 전부터 읽던 것) 가운데 [20..51] 을 보낸 기체 칸에 옮겨만 두고
 *        (마지막 것이 남음), 제어 계산 때 fcl_neighbor 로 넘긴다. 머리 0xA5, 판 1, CRC, 보낸 번호(내 번호가 아니고 0~5)를
 *        보고 버린다. 받은 때 = 넘긴 때 - (지금 프레임 - 받은 프레임) x 20 ms.
 *      - 나이 (v3.7): 위치 나이 = 지금 - 받은 때 + 보낸 쪽이 적은 나이 + 한 프레임 (20 ms). 보낸 쪽은 프레임 F 의 제어 계산
 *        끝에 만들어 F+1 의 슬롯에 보내고, 받은 쪽은 F+1 의 제어 계산에서 넘겨받으므로 (받은 때) 만든 때 -> 받은 때 가 슬롯과
 *        상관없이 거의 한 프레임이다 (20 ms - 제어 계산 안의 넘겨받기 -> 만들기 간격 0.1~0.7 ms). v3.6 은 이것을 빠뜨려 약 20 ms
 *        적게 셌다. 보낸 쪽이 제어 계산을 거른 프레임이 있으면 (3 프레임까지 같은 기록) 그만큼 더 적게 센다 (받는 쪽은 모름).
 *      - 기록 N 줄 (이웃마다 250 ms 에 한 번까지): N,<프레임>,<ms>,<번호>,<x>,<y>,<vx>,<vy>,<목표 x>,<목표 y>,<상태>,<표시>,
 *        <높이>,<일련번호>,<나이> (mm, mm/s; 프레임 = 받은 프레임, ms = 받은 때, 나이 = 보낸 쪽이 적은 위치 나이 ms, 한 프레임
 *        더하기 전). 줄 고리(16)가 반 이상 차 있으면 N 줄은 건너뛴다 (G, E 줄 자리를 남긴다. 건너뛴 수는 E nbr_line_skip).
 *        이웃·관 소식 E 줄 (nbr_new, nbr_bad, nbr_stat, nbr_line_skip, 9) 의 ttd_tube_new, ttd_tube_bad, ttd_tube_stat,
 *        ttd_line_skip) 은 v3.7 부터 줄 고리에 6칸 넘게 비어 있을 때만 쓴다. 못 쓰면 nbr_new, ttd_tube_new 는 그 기체의 다음
 *        기록 때, nbr_bad, ttd_tube_bad 는 다음 버림 때, 누계는 10 s 뒤에 다시 (이웃 다섯이 한 프레임에 처음 들려도 안전 E 줄과
 *        G 줄 자리가 남는다). 안전 E 줄 (tg_land_*, tg_descend, ttd_off, ttd_fail 등) 은 전처럼 늘 쓴다 (고리가 꽉 찼을 때만 버림).
 *      - 노트북으로: DEBUG_FLOAT_ARRAY name "NBR", array_id = 이웃 번호, time_usec = 받은 프레임 x 프레임 길이,
 *        data = x, y, vx, vy, 목표 x, y, 높이 (m, m/s), 나이 s (위 나이), 상태, 표시. 60바이트.
 *        v3.7: 태그 모드 (op 0 뒤, 7) 에서만, 1 s 마다 하나 (v3.6: 늘, 500 ms. BLE 가 약할 때 144 -> 72 바이트/s),
 *        10 s 안에 들었고 마지막 기록이 지도 위의 위치인 이웃을 돌아가며 (3대면 이웃마다 2 s 에 한 번). VALID 가 아닌 기록은
 *        보내지 않는다 (위치 0: n6_goto 는 표시를 보지 않고 그린다. 노트북에서는 마지막 것이 3 s 뒤 흐려지고 10 s 뒤 지워진다).
 *      - fcl_neighbor_get: 나중 알고리즘(피하기, TT-D-ERG)용. 받은 지 500 ms 넘었거나 (v3.7) 지도 위의 위치가 아니면
 *        (VALID 에 FUSED 또는 RAW_UWB 가 없음) false (out 은 채운다).
 *      - 보드만 시험 (tag_f.c 의 TAGF_BENCH, 기본 끔): FC·노트북 없는 NUCLEO 에서 fcl_bench 가 11-28 앵커 좌표
 *        (실험/8_점이동_1대/앵커좌표_1128.csv)를 넣고, 거리 센서도 FC 위치도 없을 때 쓸 안테나 높이를 정한다 (기본 1.0 m).
 *        노트북 없이 UWB 위치를 풀어 방송하고, 받은 이웃은 N 줄로 UART(카드가 없으면)에 남긴다.
 *      E 줄: nbr_new(번호, 표시: 처음 또는 10 s 만에 들음; 표시는 쓴 때의 기록), nbr_bad(이유 1 머리·판 / 2 CRC / 3 내 번호 /
 *            4 번호 밖, 보낸 번호; 처음과 그 뒤 10 s 마다), nbr_stat(받음, 버림 누계; 10 s 마다 바뀌었으면), nbr_line_skip(건너뛴 N 줄 누계),
 *            bench(높이 mm, 앵커 비트), bench_bad
 *   9) TT-D-ERG 로 피하기 (2026-11-29 tagf-v3.7, 로드맵 4단계. 시뮬레이터 쪽 C 판 v2 = ttderg.c, double 판 ttd_tick_d)
 *      - 방 크기 상수 다섯은 실행 중 값 (ttderg.h 의 ttd_param). 기본 = 시험 방 (2.4 x 3 m) 값: zeta_a 1.0, delta_a 0.1,
 *        s_perp 0.4, s_par 1.0, zeta_w 0.3. 논문 값은 op 14 번호 20. 나머지 상수와 식은 v2 그대로 (검증값 4741개 통과,
 *        step_clamp 0 으로) 이고 한 군데만 고쳤다 (검토 A, ttderg_impl.inc 의 "실물 쪽에서 바꾼 것", 시뮬레이터 쪽에 알릴 것):
 *        dt 0.02 에 delta 약 20 이면 목표 근처의 기준점 걸음 이득 dt delta / ETA 가 약 4 (> 2) 라 p^v 가 걸음마다 p^r 을 약
 *        ±0.15 m 건너 뛰고 도착한 뒤에도 기체가 약 0.1 m 흔들렸다 (논문 값에서도 같음, dt 0.01 이면 2 로 경계).
 *        고침 (step_clamp 2, 기본): 이웃·벽 항 rho_o 로 먼저 한 걸음 간 자리가 |p^v - p^r + dt delta rho_o| <= ETA + dt delta
 *        (dt delta 는 0 ~ 0.4 m: 이웃·장애물이 없으면 약 0.4, 장애물 옆에 서면 약 0.04) 이면 목표 항을 거꾸로 (backward Euler)
 *        푼다 -> 건너 뛰지 않고, 이웃·벽 항이 있을 때 서는 자리도 연속 식과 같다 (|rho_o| <= 1 이면 p^v - p^r = ETA rho_o,
 *        목표가 장애물·이웃의 막는 띠 안이면 틈 delta_a = 0.1 m 에). 그보다 멀면 v2 와 같다. v3.7 은 |p^r - p^v| 만으로 갈라
 *        목표가 막는 띠 안일 때 연속 식에 없는 자리 (장애물 2 cm 안 목표에서 틈 0.082 m, 연속 식 0.100 m) 에 섰다
 *        (v3.7b 검토 9, 검토 쪽 fixA. 시뮬레이터 쪽에 알릴 것). 검토 쪽이 낸 안 B
 *        (나누는 값 max(|er|, ETA, dt delta)) 는 step_clamp 1 로 남겨 두었다: 떨림은 없애지만 이웃·벽 항이 있으면 p^v 가
 *        p^r 에서 dt delta x 그 항 (모의시험에서 0.1 m 까지) 떨어진 곳에 선다. op 14 번호 22 = 0 이면 v2 그대로 (비교 시험용).
 *      - 관 2 나누기: 내 방송의 둘째 조각(조각 1)의 [20..51] 에 관 기록 (frames.h 의 4판, 0xA6). 첫 조각은 8) 의 상태 그대로.
 *        싣는 것: TT-D-ERG 가 돌면 그 관 (ttd_out.own), 아니면 지금 자리에서 가는 곳까지의 선분 (점 이동 목표, 계단 시험 끝,
 *        멈춰 있으면 점), 반지름 0.1 m (날 때; v3.7b 는 아래의 '날고 있음') / 0 (바닥). UWB 로 잡은 지도 (시작 자리 op 1 + 보정 시작) 이고 FC 만으로 날지
 *        않을 때만 싣는다 (아니면 둘째 조각은 예전처럼 상태를 한 번 더). 받은 관은 보낸 기체마다 마지막 것을 나이와 상관없이
 *        쥔다 (시뮬레이터 쪽 규칙). op 13 으로 켤 때만 10 s 넘게 못 들은 기체의 관을 잊는다.
 *      - 노트북 명령 (31011, 7) 에 더함. 거절 이유는 7) 과 같음:
 *        11 가상 장애물 (a = x, b = y, c = R_o m; c <= 0 이면 모두 지움; 8개까지; 바닥·날 때 모두). TT-D-ERG 에는
 *           {c, c, R_o - R_a} 로 넣고 방송하지 않는다 (기체마다 따로 넣어야 한다). op 1 (새 비행) 이 모두 지운다 (검토 C, 아래).
 *        12 계단 응답 시험 (시뮬레이터 쪽 부탁): a = 축 (0 x, 1 y), b = 가속 m/s^2 (|b| 0.05~1.0, 부호 = 방향), c = 시간 s
 *           (0.8 까지, |b| x c 는 최고 속도 이하). 속도 명령을 b 로 c 초 올리고, 같은 경사로 c 초 내려 0, 그 뒤 2 s 동안 0,
 *           그다음 그 자리에 멈춤 (E tg_step_end a = 축 방향으로 간 mm). 날기(FLY) 에서만, TT-D-ERG 중에는 안 됨, 멈춰 있을 때만
 *           (0.15 m/s 아래). 예상 이동 |b| c^2 + 0.15 m 끝이 구역 - 여유 밖이면 거절 (이유 6), 날고 있는 이웃이 있으면 거절
 *           (이유 13, 아래 검토 B). 다른 축은 0, 높이 지키기는 그대로.
 *           걸음마다 J 줄. op 4 로 그만 (그 자리에), FC 위치가 늦으면 그만 (E tg_step_abort).
 *        13 TT-D-ERG 켬 (a = 1) / 끔 (a = 0, 그 자리에 멈춤). b = 관을 받아야 할 이웃 수 (0~5), c = 시작할 앵커 1 프레임 번호
 *           (0 = 조건이 되면 바로, 아니면 지금 + 1 ~ + 1500 프레임). 날기(FLY) + 구역(op 8) + UWB 로 맞춘 지도 (FC 만 아님, 보정
 *           멈추지 않음) + 지금 자리가 구역에서 R_a + 5 cm 안쪽일 때만 (시작 프레임에는 R_a + 2 cm, v3.7b 2차 검토: 기다리는 동안
 *           흔들려 경계에서 떨어지지 않게. 아니면 E ttd_fail 3). 켜면 기다림: 그 자리에 멈춰서 1 s 안에 관을 받은 이웃이
 *           b 대 이상이고 프레임이 c 가 되면 시작 (E ttd_start a = 프레임, b = 관 수; c 를 넘겨 시작하면 E ttd_late).
 *           5 s 안에 b 대가 안 되면 그만 (E ttd_wait_timeout). 시작하면 기준점 p^v = 지금 자리, 요청 목표 p^r = 기다리는 동안
 *           op 3 으로 받은 것 (없으면 지금 자리). 같은 b, c, d 로 다시 보내면 그냥 받음.
 *           d (= COMMAND_LONG param5, 검토 D) = 관을 받아야 할 이웃 번호 비트 (비트 k = 태그 k, 0 ~ 63 의 정수; 0 = 수 b 만 봄,
 *           전과 같음; 내 번호 비트는 뺀다; 0.5, 64, 음수, NaN 은 거절 이유 11). d 가 있으면 그 이웃이 모두 1 s 안에 관을 보냈어야
 *           시작한다 (다른 기체의 관으로 b 를 채우지 않게). 또 d 와 상관없이: 날고 있다고 알린 이웃 (상태 기록이 날고 있음,
 *           아래 v3.7b; 500 ms 안에 받음, VALID 가 없어도) 가운데 1 s 안에 관을 못 받은 것이 있거나, 상태 기록이 없는 옛 이웃
 *           (v3.7b 검토 6) 이 있으면 시작하지 않는다 (피할 수 없는 기체).
 *           막히면 한 번 E ttd_wait_mask(없는 비트, 관 수), ttd_wait_nbr(번호, 표시) 또는 ttd_wait_legacy(번호, 이유 1 머리·판 /
 *           2 CRC), 5 s 뒤 E ttd_wait_timeout 의 b = 2000 + 없는 비트 / 3000 + 번호 / 4000 + 옛 이웃 번호 (수가 모자라면 전처럼 b).
 *           d 가 있으면 켤 때 E ttd_on_mask(d, 0). 내 번호를 쓰는 다른 보드가 들리면 켬 (a = 1) 은 거절 (이유 14, v3.7b 검토 5).
 *           시험 보드 (RAW_UWB) 와 시동 꺼진 v3.7b 보드는 높이와 상관없이 날고 있음이 아니다 (아래 v3.7b 2차 검토).
 *        14 TT-D-ERG 값 (a = 번호, b = 값; TT-D-ERG 가 꺼져 있을 때만, 바닥에서도): 0 R_a (0.1~1.0 m, 0.25), 1 a_max
 *           (0.2~1.5, 1.0), 2 v_max (0.05~0.8, 0.5; op 7 최고 속도와 작은 쪽), 3 lag (0.02~1.0 s, 0.35), 4 zeta_a, 5 delta_a,
 *           6 s_perp, 7 s_par, 8 zeta_w (ttderg.c 의 범위), 9 t_lead (0.1~1.5 s, 0.6), 10 slew (0.2~3.0 m/s^2, 1.0),
 *           20 = 4~8 을 논문 값으로 (step_clamp 는 그대로), 21 = 모두 기본값 (괄호 안 끝 수 = 기본, step_clamp 2),
 *           22 = step_clamp (b = 2 목표 항 거꾸로 풂 (기본) / 1 검토 쪽 안 B / 0 v2 그대로, 검토 A).
 *           검토 C: op 1 (시작 자리 = 새 비행) 을 받으면 가상 장애물을 모두 지우고 op 14 값을 모두 기본으로 (E ttd_reset(지운 장애물
 *           수, 0)). n6_goto 는 op 1 을 받은 뒤 장애물을 다시 보낸다 (op 14 는 보내지 않음). 전에는 착륙하고 다시 날아도 남았다.
 *        TT-D-ERG 중: op 3 = 요청 목표 p^r (구역에서 max(여유, R_a + zeta_w) 안쪽, 시뮬레이터 쪽 1-2; v3.7b: 관 없이 나는 이웃
 *        때문에 p^r 을 멈춘 동안은 거절 13), op 4 = p^r = 지금 자리, op 5 = TT-D-ERG 를 그만두고 그 자리에 멈추며 정밀 착륙,
 *        op 6 = 그만 (전과 같음), op 9 끔 = TT-D-ERG 그만.
 *        검토 B: TT-D-ERG 가 아닌 op 3 (점 이동, 피하지 않고 곧게) 과 op 12 는 날고 있는 이웃이 있으면 거절 (이유 13 TGD_NEIGHBOR,
 *        E tg_goto_nbr(이웃 번호, 그 기록을 받은 지 ms)). TT-D-ERG 가 끝난 뒤 (ttd_no_frame, ttd_fail, 합치기 멈춤, op 9,
 *        op 13 끔) 이웃 옆에서 곧게 가지 않게. op 4·5·6 과 op 13 다시 켜기는 된다. 이웃이 없으면 (1대) 전과 같음.
 *        v3.7 은 2 s 안에 받은 관 AIR / 상태 CONTROL 만 봤다. v3.7b 는 아래 (검토 1, 2).
 *      - v3.7b (2026-11-29, v3.7 검토 뒤. 판 번호 4 그대로):
 *        · 날고 있음 (검토 2): 보내는 쪽은 보드가 제어 중 (날기, 내려오기), 보드가 LAND 를 냄, 또는 시동 + 높이 0.2 m 넘음
 *          (op 6 뒤 GUIDED 로 떠 있음, 조종기 LOITER, FC 의 LAND 로 내려오는 중) 이면 관에 AIR, 반지름 0.1 m. 표시 바이트가 꽉
 *          차서 상태 칸에 3 (제어 안 함 + 시동 + 0.2 m 넘음, frames.h). 받는 쪽은 상태 기록의 CONTROL, LANDING, 상태 3,
 *          높이 > 200 mm (상태 3 을 모르는 v3.7 보드용, 아래 2차 검토) 가운데 하나, 또는 관의 AIR, LANDING 을 날고 있음으로 본다
 *          (검토 B 와 op 13 의 관 없이 나는 이웃).
 *        · 이웃 쥐기 (검토 1): 이웃마다 마지막 기록 (상태와 관 가운데 나중 것, 같은 방송이면 둘 다) 이 10 s (NBR_HEARD_MS) 안이고
 *          날고 있다고 하면 날고 있음 (그 뒤 기록이 없어도: 앵커 1 Poll 이 끊기면 이웃 기록도 안 온다. v3.7 은 2 s 뒤 풀어서
 *          Poll 이 끊긴 동안 곧은 op 3 을 받았다). 날고 있지 않다는 새 기록 (내려앉음) 은 바로 푼다. 또 제어 계산 (앵커 1 Poll)
 *          이 200 ms 넘게 없으면 10 s 안에 한 번이라도 날고 있다고 알린 이웃이 있어도 곧은 op 3·12 거절.
 *        · 곧은 이동 멈춤 (검토 3): 받은 곧은 op 3 으로 가는 중 (도착 전), op 12 시험 중에 날고 있는 이웃이 나타나면 그 자리에
 *          멈춘다 (E tg_goto_nbr_hold(번호, 받은 지 ms) / tg_step_abort(8, 번호)).
 *        · 관 없이 나는 이웃 (검토 4): TT-D-ERG 가 도는 중 ttd_unheld_flyer (날고 있다는 상태는 500 ms 안, 관은 1 s 안에 없음) 가
 *          1 s 넘게 이어지면 p^r = 지금 자리 (op 4 처럼), 한 번 E ttd_unheld(번호, 그 이웃의 표시). 그 이웃이 관을 다시 보내거나
 *          날지 않게 될 때까지 TGOTO 표시 2097152, TTD [13] = 번호, TT-D-ERG op 3 거절 (13). 멈춘 동안은 도착을 세지 않고,
 *          풀리면 멈추기 전 p^r 로 되돌린다 (아래 2차 검토).
 *        · 번호 겹침 (검토 5): 내 번호로 온 상태·관 기록을 10 s 안에 들었으면 TGOTO 표시 524288, op 1 (2차 검토), op 2 (날 때도),
 *          op 13 켬은 거절 (이유 14 TGD_OWN_ID). op 4·5·6, op 13 끔은 늘 받는다. 겹침마다 E nbr_own_id(0 상태 / 1 관, 0) 한 번.
 *        · 옛 이웃 (검토 6): 상태 기록이 없는 방송 (v3.6 전 펌웨어의 빈 무늬, 머리·판 또는 CRC 가 틀림) 이 그 번호 (0~5, 내 번호
 *          아님) 에서 이어서 2번 넘게, 마지막이 2 s 안이면 TGOTO 표시 1048576, op 13 시작을 막는다 (위). op 3 은 막지 않는다
 *          (그런 기체는 위치를 몰라 피할 수 없다: 노트북이 표시를 보고 멈춘다). 맞는 기록이 오면 바로 풀림. 한 번만이면 옛 이웃이
 *          아니다 (v3.7 보드도 Poll 이 4 프레임 넘게 끊긴 뒤 한 번은 빈 무늬를 보낸다).
 *        · op 1 (새 비행) 이 FC 만 (op 2 a = 1) 을 지운다 (검토 7): 전에는 다음 비행까지 남아 바닥의 기체가 상태 VALID·관을 안 보냈다.
 *        · 속도 한도 (검토 8): TT-D-ERG 가 명령을 정하면 min(v_max, op 7 최고 속도) = DSM 에 준 v_max 로 자른다 (전에는 op 7 만).
 *        · 도착 (검토 10): 아래 "도착" 에 (나) 를 더함.
 *      - v3.7b 2차 검토 (같은 날, v3.7b 검토 뒤. 판 번호 4 그대로):
 *        · 높이로 보는 '날고 있음' 을 좁힘: 받는 쪽의 높이 > 200 mm 규칙은 상태 기록 [22] 에 UWBF_SX_AIR 가 없는 기록 (상태 3 을
 *          모르는 v3.7 이전 보드) 이고 RAW_UWB 가 아닐 때만. v3.7b 보드는 늘 [22] = 1 을 싣는다 (시동 + 0.2 m 넘음은 상태 3).
 *          전에는 시험 보드 (TAGF_BENCH: FC 없음, 높이 = 정해 둔 1.0 m) 하나가 켜져 있으면 모든 기체의 op 13 시작이 막히고
 *          (ttd_wait_nbr), 도는 TT-D-ERG 가 그 자리에 멈췄으며 (ttd_unheld), 1대의 곧은 op 3 도 거절 13 이었다. 시동 꺼진 바닥
 *          보드 (op 1 없음, 관 없음) 의 거리 센서·EKF 높이가 0.2 m 를 넘어도 같았다. v3.7 이전 보드가 바닥에서 높이 0.2 m 를
 *          넘게 읽으면 지금도 날고 있음으로 본다 (막는 쪽: 모든 보드를 v3.7b 로).
 *        · 관 없이 나는 이웃 때문에 p^r 을 멈춘 동안 (TGOTO 2097152) 은 도착을 세지 않는다 (전에는 멈춘 자리에서 E ttd_arrived,
 *          TGOTO 도착 32, TTD 상태 3 이 나서 목표 1.2 m 앞이 도착으로 보였다). 막던 이웃이 모두 관을 1 s 안에 보내거나 날지
 *          않는다는 새 기록을 보내면 멈추기 전 p^r (노트북 목표) 로 되돌려 이어 간다 (그사이 op 4 를 받았으면 그 자리 그대로).
 *          막던 이웃이 조용해지면 (상태 기록이 500 ms 넘게 없음, 어디 있는지 모름) 마지막 기록부터 10 s 동안 멈춘 채로 있다가
 *          표시만 푼다 (되돌리지 않음, 노트북의 다음 op 3·4 까지 도착을 세지 않음). E ttd_unheld_end(번호, 1 관 / 2 내려앉음 /
 *          3 10 s 조용, 되돌렸으면 + 10).
 *        · op 1 도 번호 겹침이면 거절 14 (위): 노트북의 차례 (op 1 -> 시동 -> 이륙 -> op 2) 가 바닥에서 멈춘다.
 *        · TT-D-ERG 시작 프레임의 벽 조건 R_a + 2 cm (op 13 은 그대로 R_a + 5 cm, 이력). E ttd_fail 3 의 b = 걸린 축의 값:
 *          x mm (또는 위치가 늦음), y 축이면 100000 + y mm.
 *        · 곧은 op 3 / op 12 를 날고 있는 이웃 때문에 멈추면 (검토 3) TGOTO 표시 4194304 (TGF_NBR_HOLD). 다음에 받은
 *          op 2·3·4·5·6·12·13 켬까지 (바닥에서는 안 보임). 노트북이 받음 (ACK 0) 을 봤어도 목표가 바뀌었음을 알 수 있게.
 *        · 이웃의 상태와 관이 같은 방송인지는 받은 프레임으로 본다 (받은 때 ms 는 보드에서 flight_neighbors / flight_tubes 가
 *          따로 읽어 1 ms 어긋날 수 있다: 그러면 v3.7 보드의 관만 보아 높이 규칙을 놓쳤다).
 *      - 걸음: 앵커 1 의 Poll 마다 한 번. fcl_control 이 맡기고, 제어 계산 끝의 fcl_tick (tag_f.c 가 FC 바이트를 다 읽고 부름)
 *        에서 푼다. 입력: q, v = 지도 위치·속도 (UWB 로 고친 FC 값), a = 지연 상태 (아래), dt = 0.02 (예측·기준점 걸음은 프레임
 *        으로 고정; 지연 상태는 실제 간격 10~60 ms), walls = 구역 (mask 15), held = 이웃 관 + 가상 장애물.
 *        나온 값이 숫자가 아니거나 ttd_tick 이 -1 이면 그만두고 그 자리에 (E ttd_fail a = 1 tick / 2 NaN / 3 시작 자리;
 *        3 의 b = 걸린 축 x mm, y 면 100000 + y mm).
 *        걸음이 100 ms 없으면 (Poll 끊김) 50 ms 마다 속도 0, 1 s 면 그만 (E ttd_no_frame).
 *      - 명령 바꾸기 (닫힌 고리 모의시험으로 고름, test_ttd.py): FC 명령 속도 = FC 가 보는 속도 + t_lead x u
 *        (u = TT-D-ERG 의 가속 명령을 a_max 로 자른 것, t_lead 0.6 s = FC 늦음 0.36 + 0.24). 속도 명령을 가속으로 적분하는 방법은
 *        11-29 의 FC (0.6 s 늦음) 에서 KP 3 / KD 2 가 떨려 도착하지 못했다. 가속 앞먹임(type_mask 에 가속)은 FC 반응을 재지 않아
 *        쓰지 않는다 (op 12 로 잴 수 있다). 그다음 최고 속도로 자르고, 명령 변화를 slew (1 m/s^2 = v3.5 가속 한도) 로 자른다.
 *        지연 상태: a <- e^(-dt/lag) a + (1 - e^(-dt/lag)) u (자른 값). lag 0.35 = 이 바꾸기를 거친 FC 의 가속 늦음 (약 0.3 s)
 *        보다 조금 크게 (예측이 실제보다 더 넘어가게). 기수는 그대로, 높이 지키기 (op 2 의 b) 는 그대로.
 *      - 도착: 0.1 m/s 아래가 0.5 s 이어지고 그동안 (가) 요청 목표 10 cm 안, 또는 (나, v3.7b 검토 10) 기준점 p^v 10 cm 안 +
 *        p^v 가 0.5 s 넘게 섬 (걸음 < 1 mm, delta > 0.5: delta 가 0 근처로 막혀 기는 것은 도착이 아님 - 세 대가 맞물려
 *        막힌 모의시험에서 목표 1.7 m 앞을 도착이라 했다). 장애물·이웃·벽 옆 목표에서는 p^v 가 p^r 에서 약 0.1 m 떨어져 서서
 *        (가) 로는 도착하지 못했다 (S1 의 (0.3, ±0.6), 막는 띠 끝 (0.85, 0)). E ttd_arrived(|q - p^r| mm, |p^v - p^r| mm)
 *        (v3.7 의 b 는 이어진 ms). 도착 뒤에도 TT-D-ERG 는 돈다 (이웃을 피함).
 *        delta <= 0 이 3 s 이어지면 E ttd_frozen (기록만: 노트북이 목표를 바꾸거나 op 4).
 *      - 7) 의 안전은 모두 그대로 (FC 위치 늦음·LAND, HEARTBEAT, 구역 LAND, UWB 원본 울타리, UWB 끊김 착륙, 높이, 300 s,
 *        다시 보낸 명령). 그 가운데 날기를 바꾸는 것은 TT-D-ERG 를 먼저 끈다 (E ttd_off a = 1 LAND, 2 그만, 3 정밀 착륙,
 *        4 모드·시동, 5 op 9, 6 합치기 멈춤).
 *      - 기록 T 줄 (걸음마다, 줄 고리에 4칸 넘게 비었을 때만; 건너뛴 수는 E ttd_line_skip):
 *        T,<프레임>,<ms>,<기준점 x>,<y>,<요청 목표 x>,<y>,<u x>,<u y>,<명령 vx>,<명령 vy>,<delta x 1000>,<binding>,<n_held>,
 *          <가장 작은 틈>,<saturated>   (mm, mm/s^2, mm/s; binding 0 포화, 1 관 1, 2 이웃, 3 벽, 4 속도; 틈 = 이웃 중심 거리
 *          - 2 R_a 또는 장애물 거리 - R_o - R_a, 없으면 32000)
 *        J 줄 (op 12, 걸음마다): J,<프레임>,<ms>,<축>,<명령 속도>,<x>,<y>,<vx>,<vy>,<FC vn>,<FC ve>,<FC 위치 나이 ms>,<높이>
 *        G 줄은 전과 같음 (목표 = p^r, 명령 = FC 로 간 속도를 지도로).
 *      - 노트북으로 DEBUG_FLOAT_ARRAY "TTD" 1 Hz (켜져 있는 동안; 검토 E: 2 Hz -> 1 Hz, BLE 를 아낀다. 끈 뒤 한 번은 바로):
 *        기준점 x, y, 요청 목표 x, y, delta, binding,
 *        n_held, 가장 작은 틈 m, 상태 (0 꺼짐, 1 기다림, 2 돎, 3 도착), 1 s 안에 받은 관 수, 실패 수, 장애물 수,
 *        v3.7b: [12] |p^v - p^r| m (돌 때만, 아니면 -1), [13] p^r 을 멈추게 한 관 없이 나는 이웃 번호 (없으면 -1). 값 14개.
 *        TGOTO 표시에 65536 TT-D-ERG 돎, 131072 기다림, 262144 계단 시험, v3.7b: 524288 번호 겹침, 1048576 옛 이웃,
 *        2097152 관 없이 나는 이웃 때문에 p^r 멈춤, 4194304 곧은 이동을 날고 있는 이웃 때문에 멈춤 (2차 검토).
 *        3판 상태의 표시에 0x80 (TT-D-ERG 돎), 상태 칸 3 (v3.7b, 위), [22] = 1 (2차 검토).
 *      E 줄: ttd_on(b, c), ttd_start, ttd_late, ttd_goto, ttd_hold, ttd_arrived(|q - p^r| mm, |p^v - p^r| mm),
 *            ttd_frozen(binding, n_held), ttd_off(이유, 이전 상태), ttd_fail, ttd_no_frame,
 *            ttd_wait_timeout(관 수, b / 2000 + 없는 비트 / 3000 + 번호 / 4000 + 옛 이웃 번호),
 *            ttd_on_mask(d, 0), ttd_wait_mask(없는 비트, 관 수), ttd_wait_nbr(번호, 표시), ttd_wait_legacy(번호, 이유),
 *            ttd_unheld(번호, 표시), ttd_unheld_end(번호, 1 관 / 2 내려앉음 / 3 10 s 조용 (+ 10 되돌림)),
 *            ttd_reset(지운 장애물 수, 0), tg_goto_nbr(이웃 번호, 받은 지 ms),
 *            tg_goto_nbr_hold(이웃 번호, 받은 지 ms), nbr_own_id(0 상태 / 1 관, 0), ttd_obs(x, y), ttd_obs_r(개수, R_o),
 *            ttd_obs_clear, ttd_param(번호, 값 x 1000), ttd_tube_new(번호, 표시), ttd_tube_bad(이유 1 머리 2 CRC 3 값 4 내 번호
 *            5 번호 밖, 번호), ttd_tube_stat(받음, 버림), ttd_line_skip, tg_step(축, 가속 mm/s^2), tg_step_dur(시간 ms, 예상 이동 mm),
 *            tg_step_end(간 mm, ms), tg_step_abort(이유 0 op 4 / 1~6 위와 같음 / 7 FC 위치 늦음 / 8 날고 있는 이웃 (v3.7b), 값)
 *      - 보드 시간 (어림, 2026-11-29 test_ttd.py): PC 에서 20 ms 판 한 걸음 3 us (이웃 0~5 + 장애물 8), 포화 다시 계산이면 7 us.
 *        시뮬레이터 쪽 1.1 ms (10 ms 판 프레임당) 와 같은 비율 (x85) 이나 PC x 30~80 (Cortex-M55 600 MHz, double FPU) 로 늘리면
 *        가장 무거운 걸음이 약 0.6 ms. 걸음은 조용한 구간 맨 앞 (K3 기본 시각이면 무선 끝 약 9.4 ms, 다음 프레임까지 약 9 ms)
 *        이라 프레임마다 돌린다 (한 프레임 걸러 돌릴 까닭 없음). F 줄의 제어 계산 끝 µs 로 실기에서 확인한다.
 *        메모리: double 판 예측 버퍼·모델 표 약 31 KB (전역, float 판은 링커가 뺀다), ttd_in 2.7 KB (전역).
 *
 * 이 파일은 보드 없이 PC 에서도 컴파일된다(tag/test_fcl.py 가 그렇게 시험한다).
 */
#ifndef UWB_FCL_H
#define UWB_FCL_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include "frames.h"

enum {
    FCL_SYSID = 251, FCL_COMPID = 191, /* 보드가 보내는 MAVLink 의 번호 (노트북은 250) */
    FCL_MODE_GUIDED = 4, FCL_MODE_LAND = 9,
    FCL_HARD_LIMIT_CM = 100,           /* 대본 속도의 절대 한도 cm/s */
    FCL_ZONE_MARGIN_CM = 150,          /* 대본이 가는 거리에 이만큼 더한 것이 구역 */
    FCL_START_WINDOW_FRAMES = 25,      /* 시작 프레임 뒤 이 안에 첫 계산이 와야 시작한다 */
    FCL_LINK_TIMEOUT_MS = 500, FCL_LOG_TIMEOUT_MS = 2000,
    FCL_HEARTBEAT_FRESH_MS = 1500, FCL_POSITION_FRESH_MS = 500,
    FCL_COMMAND_EVERY_FRAMES = 5,      /* 값이 같아도 이만큼마다 다시 보낸다 (20 ms 프레임이면 10 Hz) */
    FCL_SCRIPTS = 6,
    /* 대본 6 = 네모 (fcl.c). 모든 기체가 같은 네모를 돌되 출발 모서리가 다르다.
     *   앵커 1 의 '움직일 태그' 칸을 이 대본에서만 "모서리 간격"으로 쓴다: 255 또는 0 은 1.
     *   출발 모서리 = 태그 번호 x 간격 (0 = 처음 자리, 그다음부터 시계 방향으로 1, 2, 3).
     *   간격 2 = 2대(ID 0, 1)가 맞은편 모서리에서, 간격 1 = 4대(ID 0~3)가 네 모서리에서.
     *   태그 번호 x 간격이 4 이상인 기체는 끼지 않고 제자리(속도 0)에 있는다 (같은 모서리에 두 대가 서지 않게). */
    FCL_SCRIPT_SQUARE = 6, FCL_SQUARE_CORNERS = 4,
    /* 노트북 링크 끊김 (위 5) */
    FCL_GCS_SYSID = 250,               /* 노트북 = FC 의 MAV_GCS_SYSID */
    FCL_GCS_LOST_MS = 5000,            /* 팀 LINKFS_TIMEOUT_MS 와 같음. FC 의 GCS 페일세이프는 3 s */
    FCL_GCS_LAND_MS = 9000,            /* 팀 LINKFS_LAND_MS 와 같음. 1.3 m 에서 LAND 는 약 4 s (6호기) */
    FCL_GCS_RESEND_MS = 1000,
    FCL_GCS_FC_FRESH_MS = 3000,        /* FC HEARTBEAT 가 이보다 오래되면 FC 상태를 모르니 아무것도 안 한다 (팀과 같음) */
    FCL_RANGE_FRESH_MS = 1000,         /* 거리 센서 값이 이보다 오래되면 없는 것으로 본다 (gcs_disarm 줄의 b 칸) */
};

/* 대본 상태 (C 줄에 나온다) */
enum fcl_state { FCL_IDLE = 0, FCL_READY = 1, FCL_RUN = 2, FCL_DONE = 3, FCL_STOPPED = 4, FCL_SKIPPED = 5 };

struct fcl_io {
    /* 메시지 하나를 통째로 넘긴다. 자리가 없어 못 넣으면 false (그 메시지는 버려진다) */
    bool (*to_fc)(const uint8_t *data, unsigned length);
    bool (*to_ble)(const uint8_t *data, unsigned length);
};

void fcl_init(uint8_t tag_id, uint32_t frame_us, const struct fcl_io *io);
void fcl_from_fc(const uint8_t *data, unsigned length, uint32_t now_ms);
void fcl_from_ble(const uint8_t *data, unsigned length, uint32_t now_ms);

/* 프레임마다 한 번: 앵커 1 의 Poll 을 받은 프레임의 조용한 구간에서 부른다 (제어 계산) */
void fcl_control(uint32_t frame, const struct uwbf_control *ctl, bool log_ok, uint32_t now_ms);

/* 자주 부른다(프레임이 없어도): 시간 제한, 값 요청, 되풀이 보내기 */
void fcl_tick(uint32_t now_ms);

/* 켠 뒤 처음 본 FC 가 시동 + GUIDED 면 LAND (위 7). fcl_init 뒤 실제 보드에서만 켠다 (PC 시험은 끈 채 시작) */
void fcl_set_orphan_land(bool on);

/* 내 차례의 거리 (위 6). mm[i] = 앵커 i+1, valid 비트 i. 조용한 구간에서 부른다 */
void fcl_uwb_ranges(uint32_t frame, const int32_t mm[3], uint8_t valid, uint32_t now_ms);

/* 기록할 줄(C, E)을 하나 꺼낸다. 없으면 0 */
unsigned fcl_take_line(char *out, unsigned size);

/* ---- 기체끼리 위치 나누기 (위 8) ---- */
struct fcl_neighbor {
    struct uwbf_state s;           /* 받은 것 그대로 (frames.h, mm, mm/s) */
    uint32_t rx_ms, rx_frame;      /* 받은 때 (이 보드의 ms), 받은 프레임 */
    uint32_t age_ms;               /* fcl_neighbor_get 이 채운다: 지금 - 받은 때 + 보낸 쪽의 위치 나이 + 한 프레임 (위 8) */
};

/* 내 방송에 실을 상태 (UWBF_STATE_LEN 바이트). 부를 때마다 일련번호가 1 늘어난다. 조용한 구간에서 부른다 */
void fcl_state_record(uint8_t out[UWBF_STATE_LEN], uint32_t now_ms);
/* 이웃 id 의 방송 조각에서 옮겨 둔 [20..51]. frame = 받은 프레임, now_ms = 받은 때. 조용한 구간에서 부른다 */
void fcl_neighbor(uint8_t id, const uint8_t rec[UWBF_STATE_LEN], uint32_t frame, uint32_t now_ms);
/* 이웃 id 의 마지막 상태. 못 들었거나, 받은 지 500 ms 넘었거나, 앵커 지도 위의 위치가 아니면 (VALID 에 FUSED 또는
 * RAW_UWB 가 없음, v3.7) false (들은 적이 있으면 out 은 채운다) */
bool fcl_neighbor_get(uint8_t id, struct fcl_neighbor *out, uint32_t now_ms);
/* 받은 기록 수, 버린 기록 수, 건너뛴 N 줄 수 */
void fcl_neighbor_stats(uint32_t out[3]);
/* 보드만 시험 (TAGF_BENCH): 11-28 앵커 좌표를 넣고, FC 가 없을 때 쓸 안테나 높이 (m). fcl_init 뒤에 부른다 */
void fcl_bench(float height_m);

/* ---- TT-D-ERG (위 9, tagf-v3.7) ---- */
/* 내 방송 둘째 조각에 실을 관 2 (UWBF_TUBE_LEN 바이트). 실을 것이 없으면 false (둘째 조각은 예전처럼 상태). 조용한 구간에서 */
bool fcl_tube_record(uint8_t out[UWBF_TUBE_LEN], uint32_t now_ms);
/* 이웃 id 의 방송 둘째 조각에서 옮겨 둔 관 기록. frame = 받은 프레임, now_ms = 받은 때 */
void fcl_tube(uint8_t id, const uint8_t rec[UWBF_TUBE_LEN], uint32_t frame, uint32_t now_ms);
/* 이웃 id 의 마지막 관 (p0x p0y p1x p1y r, m) 과 받은 때. 못 받았으면 (또는 잊었으면) false */
bool fcl_tube_get(uint8_t id, float out[5], uint32_t *rx_ms);
/* 시험용: 상태, 기준점 x y, 요청 목표 x y, u x y, delta, binding, n_held, 가장 작은 틈, 걸음 수, 실패 수, 도착, 장애물 수,
 * 건너뛴 T 줄 */
void fcl_ttd_info(float out[16]);

enum fcl_state fcl_state_now(void);

/* 대본: 시작한 뒤 step 번째 프레임의 속도(cm/s, 앞 +x, 오른쪽 +y)와 줄 번호. 대본이 끝났으면 false */
bool fcl_script_velocity(uint8_t script, uint8_t speed_cm, uint32_t frame_us, uint32_t step, int16_t *vx_cm,
                         int16_t *vy_cm, uint16_t *row);
uint32_t fcl_script_extent_cm(uint8_t script);   /* 시작한 자리에서 가장 멀리 가는 거리 */

#endif
