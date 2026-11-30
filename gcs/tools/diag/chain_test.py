"""Split-test the laptop <-> BLE <-> XIAO <-> NUCLEO <-> FC chain using the FC's USB port as a probe.
- Connects to the XIAO over BLE (Nordic UART) and sends a GCS HEARTBEAT (sysid 250) twice a second.
- Listens on BLE for anything the FC sends back (FC -> NUCLEO -> XIAO -> laptop).
- Listens on the FC's USB port for the forwarded laptop heartbeat (laptop -> XIAO -> NUCLEO -> FC).
Sends no commands, only HEARTBEAT (same as n6_fly). Do not run while n6_fly is connected.

python -I chain_test.py <BLE name> <FC COMx> [seconds]"""
import asyncio
import sys
import threading
import time
from collections import Counter

from bleak import BleakClient, BleakScanner
from pymavlink import mavutil
from pymavlink.dialects.v20 import ardupilotmega as mav2

NUS_RX = "6e400002-b5a3-f393-e0a9-e50e24dcca9e"  # write: laptop -> XIAO
NUS_TX = "6e400003-b5a3-f393-e0a9-e50e24dcca9e"  # notify: XIAO -> laptop
name, port = sys.argv[1], sys.argv[2]
dur = float(sys.argv[3]) if len(sys.argv) > 3 else 20

usb_seen = Counter()
stop = threading.Event()


def usb_listener():
    m = mavutil.mavlink_connection(port, baud=115200, source_system=254)
    while not stop.is_set():
        r = m.recv_match(blocking=True, timeout=0.3)
        if r is not None and r.get_type() != "BAD_DATA":
            usb_seen[(r.get_srcSystem(), r.get_type())] += 1
    m.close()


async def main():
    th = threading.Thread(target=usb_listener, daemon=True)
    th.start()
    dev = await BleakScanner.find_device_by_name(name, timeout=10.0)
    if dev is None:
        stop.set()
        print(f"BLE '{name}' 광고 없음 (XIAO 꺼짐 또는 다른 프로그램이 연결 중)")
        return
    ble_bytes = 0
    parser = mav2.MAVLink(None)
    parser.robust_parsing = True
    ble_msgs = Counter()

    def on_notify(_h, data):
        nonlocal ble_bytes
        ble_bytes += len(data)
        try:
            for msg in parser.parse_buffer(bytes(data)) or []:
                ble_msgs[(msg.get_srcSystem(), msg.get_type())] += 1
        except Exception:
            pass

    enc = mav2.MAVLink(None, srcSystem=250, srcComponent=190)
    async with BleakClient(dev) as c:
        print(f"BLE 연결: {dev.address}")
        await c.start_notify(NUS_TX, on_notify)
        sent = 0
        t_end = time.time() + dur
        while time.time() < t_end:
            hb = enc.heartbeat_encode(mav2.MAV_TYPE_GCS, mav2.MAV_AUTOPILOT_INVALID, 0, 0, mav2.MAV_STATE_ACTIVE)
            await c.write_gatt_char(NUS_RX, hb.pack(enc), response=False)
            sent += 1
            await asyncio.sleep(0.5)
        await c.stop_notify(NUS_TX)
    stop.set()
    th.join(timeout=2)
    print(f"보낸 하트비트 {sent}개 ({dur:.0f} s)")
    print(f"\n[노트북 -> FC] FC USB 에서 본 sysid 250 메시지: {sum(n for (s, t), n in usb_seen.items() if s == 250)}개")
    print(f"   (FC 자기 HEARTBEAT {usb_seen[(1, 'HEARTBEAT')]}개 — USB 연결 자체 확인용)")
    print(f"[FC -> 노트북] BLE 로 받은 바이트 {ble_bytes}, FC(sysid 1) 메시지 {sum(n for (s, t), n in ble_msgs.items() if s == 1)}개")
    for (s, t), n in sorted(ble_msgs.items()):
        print(f"     sys {s} {t} x{n}")
    up = sum(n for (s, t), n in usb_seen.items() if s == 250) > 0
    down = sum(n for (s, t), n in ble_msgs.items() if s == 1) > 0
    print("\n=> " + {(True, True): "양쪽 정상",
                     (True, False): "노트북→FC 는 됨, FC→노트북 이 끊김 (FC TX4 → NUCLEO RX 또는 NUCLEO → XIAO 쪽)",
                     (False, True): "FC→노트북 은 됨, 노트북→FC 가 끊김 (XIAO → NUCLEO RX 또는 NUCLEO → FC RX4 쪽)",
                     (False, False): "양쪽 다 끊김 (NUCLEO 가 안 돌거나 전원 없음, 또는 XIAO-캐리어/캐리어-FC 배선)"}[(up, down)])


asyncio.run(main())
