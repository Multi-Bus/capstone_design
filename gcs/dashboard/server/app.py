"""FastAPI 서버: 가상 시뮬을 실시간으로 돌리고 WebSocket(/ws)으로 상태를 보내고 명령을 받는다."""
import asyncio
import contextlib
import json
from pathlib import Path

from fastapi import FastAPI, WebSocket, WebSocketDisconnect
from fastapi.staticfiles import StaticFiles

from .sim import SimSwarm

WEB = Path(__file__).resolve().parents[1] / "web"
KEEP_S = 300  # ttd 웹 실행에서 옛 기록을 남기는 시간 (s)
SCENARIO = Path(__file__).resolve().parents[2] / "sim12" / "scenarios" / "single_obstacles.json"


def _is_num(v):
    return isinstance(v, (int, float)) and not isinstance(v, bool)


def _ttd_command(sim, m):
    """TT-D 엔진(Sim12) 명령. 편대 형태와 복귀는 가상 모드 전용이라 모르는 명령으로 답한다."""
    cmd = m.get("cmd")
    if cmd == "start":
        return sim.start()
    if cmd == "stop":
        sim.stop()
    elif cmd in ("goal", "obstacle"):
        x, y = m.get("x"), m.get("y")
        if not (_is_num(x) and _is_num(y)):
            return "x, y는 숫자여야 한다"
        try:
            if cmd == "obstacle":
                r = m.get("r", 0.4)
                if not _is_num(r):
                    return "r은 숫자여야 한다"
                return sim.add_obstacle(x, y, r)
            f = m.get("formation", 0)
            if not (isinstance(f, int) and not isinstance(f, bool) and 0 <= f < sim.nf):
                return "모르는 편대"
            return sim.goto(f, x, y)
        except ValueError as e:
            return str(e)
    elif cmd == "clear_obstacles":
        return sim.clear_obstacles()
    elif cmd == "cross":
        if not isinstance(m.get("on"), bool):
            return "on은 true 또는 false여야 한다"
        return sim.set_cross(m["on"])
    else:
        return f"모르는 명령: {cmd}"
    return None


def handle_command(sim, msg):
    """명령 하나를 적용한다. 문제가 있으면 오류 문자열, 없으면 None. 예외를 던지지 않는다."""
    try:
        m = json.loads(msg)
    except ValueError:
        return "JSON이 아닌 메시지"
    if not isinstance(m, dict):
        return "명령은 JSON 객체여야 한다"
    if getattr(sim, "mode", "virtual") == "ttd":
        return _ttd_command(sim, m)
    cmd = m.get("cmd")
    if cmd == "start":
        sim.start()
    elif cmd == "stop":
        sim.stop()
    elif cmd == "home":
        sim.home()
    elif cmd == "formation":
        try:
            sim.set_formation(m.get("name"))
        except ValueError as e:
            return str(e)
    elif cmd in ("goal", "obstacle"):
        x, y = m.get("x"), m.get("y")
        if not all(isinstance(v, (int, float)) and not isinstance(v, bool) for v in (x, y)):
            return "x, y는 숫자여야 한다"
        try:
            return sim.goto(x, y) if cmd == "goal" else sim.add_obstacle(x, y)
        except ValueError as e:
            return str(e)
    elif cmd == "clear_obstacles":
        sim.clear_obstacles()
    else:
        return f"모르는 명령: {cmd}"
    return None


def create_app(sim=None, sim_hz=50, send_hz=20):
    sim = sim or SimSwarm()
    clients = set()

    async def broadcast(state):
        for ws in list(clients):
            try:
                await ws.send_json(state)
            except Exception:  # 끊긴 소켓은 빼고 계속 돈다
                clients.discard(ws)

    async def loop():
        clock = asyncio.get_running_loop().time
        t0, last_send = clock(), 0.0
        while True:
            await asyncio.sleep(1 / sim_hz)
            now = clock() - t0
            due = int(now / sim.dt)
            for _ in range(min(due - sim.k, 50)):  # 실시간 따라잡기, 한 번에 최대 1초
                sim.step()
            if now - last_send >= 1 / send_hz:
                last_send = now
                await broadcast(sim.state())

    @contextlib.asynccontextmanager
    async def lifespan(_app):
        task = asyncio.create_task(loop())
        yield
        task.cancel()
        with contextlib.suppress(asyncio.CancelledError):
            await task

    app = FastAPI(lifespan=lifespan)

    @app.websocket("/ws")
    async def ws_endpoint(ws: WebSocket):
        await ws.accept()
        clients.add(ws)
        try:
            await ws.send_json(sim.state())
            while True:
                err = handle_command(sim, await ws.receive_text())
                if err:
                    await ws.send_json({"error": err})
        except WebSocketDisconnect:
            pass
        finally:
            clients.discard(ws)

    app.mount("/", StaticFiles(directory=WEB, html=True), name="web")
    return app


def build_ttd_sim(scenario):
    """ttd 장면 JSON 으로 Sim12 를 만든다. 편대 수는 장면의 formations 개수 (1 또는 2)."""
    from gcs.sim12.engine import Sim12
    from gcs.sim12.world import World, load_scenario

    sc = load_scenario(scenario)
    world = World(s=sc["s"], inset=sc["inset"], obstacles=sc["obstacles"])
    return Sim12(world, n_formations=len(sc["formations"]), loss=sc["loss"], uwb_profile=sc["uwb_profile"],
                 cross=sc["cross"], start_centers=[f["start_center"] for f in sc["formations"]], keep_s=KEEP_S)


def main(argv=None):
    import argparse
    import uvicorn

    p = argparse.ArgumentParser(description="편대 제어 대시보드 서버")
    p.add_argument("--engine", choices=["virtual", "ttd"], default="virtual",
                   help="virtual: 가상 6대 (기본), ttd: 태그 C 코드 시뮬레이터 (gcs/sim12)")
    p.add_argument("--scenario", type=Path, default=SCENARIO, help="ttd 장면 JSON")
    p.add_argument("--port", type=int, default=8000)
    args = p.parse_args(argv)
    if args.engine == "ttd":
        uvicorn.run(create_app(build_ttd_sim(args.scenario)), host="127.0.0.1", port=args.port)
    else:
        uvicorn.run(create_app(), host="127.0.0.1", port=args.port)


if __name__ == "__main__":
    main()
