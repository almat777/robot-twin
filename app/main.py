"""Robot twin backend: reads J1..J6 from the PLC (read-only) and serves the web page."""
import asyncio
import logging
import os
import time
from contextlib import asynccontextmanager
from pathlib import Path

from fastapi import FastAPI, WebSocket, WebSocketDisconnect
from fastapi.staticfiles import StaticFiles

from .plc import OpcUaReader, S7Reader

logging.basicConfig(level=logging.INFO, format="%(asctime)s %(levelname)s %(name)s: %(message)s")
logging.getLogger("asyncua").setLevel(logging.ERROR)
logging.getLogger("snap7").setLevel(logging.CRITICAL)
log = logging.getLogger("robot_twin")


def _int_env(name: str, default: int) -> int:
    try:
        return int(os.getenv(name, str(default)))
    except ValueError:
        log.warning("%s is not a number, using %s", name, default)
        return default


PLC_SOURCE = os.getenv("PLC_SOURCE", "s7").strip().lower()
POLL_MS = max(_int_env("POLL_MS", 200), 20)
J23_COUPLING = _int_env("J23_COUPLING", 1)
if J23_COUPLING not in (-1, 0, 1):
    log.warning("J23_COUPLING must be -1, 0 or 1; using 1")
    J23_COUPLING = 1

if PLC_SOURCE == "opcua":
    reader = OpcUaReader(
        os.getenv("OPCUA_URL", "opc.tcp://192.168.0.1:4840"),
        os.getenv("DB_NAME", "DB_RobotPos"),
        POLL_MS,
    )
else:
    if PLC_SOURCE != "s7":
        log.warning("PLC_SOURCE must be s7 or opcua; using s7")
        PLC_SOURCE = "s7"
    reader = S7Reader(
        os.getenv("PLC_IP", "192.168.0.1"),
        _int_env("PLC_RACK", 0),
        _int_env("PLC_SLOT", 1),
        _int_env("DB_NUMBER", 1),
        _int_env("DB_OFFSET", 0),
        POLL_MS,
    )

FRONTEND_DIR = Path(__file__).resolve().parent.parent / "frontend"


@asynccontextmanager
async def lifespan(_app: FastAPI):
    log.info("Source %s, poll %s ms, J23 coupling %s (read-only)", PLC_SOURCE, POLL_MS, J23_COUPLING)
    task = asyncio.create_task(reader.run())
    yield
    task.cancel()
    try:
        await task
    except asyncio.CancelledError:
        pass


app = FastAPI(title="robot-twin", lifespan=lifespan)


@app.get("/api/health")
async def health() -> dict:
    snap = reader.snapshot()
    return {
        "status": "ok",
        "online": snap["online"],
        "last_update": snap["t"],
        "age_s": round(time.time() - snap["t"], 3) if snap["t"] else None,
        "error": reader.error,
        "plc_source": PLC_SOURCE,
        "poll_ms": POLL_MS,
        "source": reader.source_path,
        "node_ids": reader.node_ids,
    }


@app.get("/api/joints")
async def joints() -> dict:
    return reader.snapshot()


@app.get("/api/config")
async def config() -> dict:
    return {"j23_coupling": J23_COUPLING, "poll_ms": POLL_MS}


@app.websocket("/ws")
async def ws(websocket: WebSocket) -> None:
    await websocket.accept()
    try:
        while True:
            await websocket.send_json(reader.snapshot())
            await asyncio.sleep(POLL_MS / 1000)
    except (WebSocketDisconnect, RuntimeError):
        pass  # the browser tab was closed


# The page itself; must be mounted last so /api and /ws keep priority.
app.mount("/", StaticFiles(directory=FRONTEND_DIR, html=True), name="frontend")
