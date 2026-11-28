"""Robot twin backend: reads J1..J6 from the PLC (read-only) and serves the web page."""
import asyncio
import logging
import os
import time
from contextlib import asynccontextmanager
from pathlib import Path

from fastapi import FastAPI, WebSocket, WebSocketDisconnect
from fastapi.staticfiles import StaticFiles

from .plc import PlcReader

logging.basicConfig(level=logging.INFO, format="%(asctime)s %(levelname)s %(name)s: %(message)s")
logging.getLogger("asyncua").setLevel(logging.ERROR)
log = logging.getLogger("robot_twin")

OPCUA_URL = os.getenv("OPCUA_URL", "opc.tcp://192.168.0.1:4840")
DB_NAME = os.getenv("DB_NAME", "DB_RobotPos")


def _int_env(name: str, default: int) -> int:
    try:
        return int(os.getenv(name, str(default)))
    except ValueError:
        log.warning("%s is not a number, using %s", name, default)
        return default


POLL_MS = max(_int_env("POLL_MS", 200), 20)
J23_COUPLING = _int_env("J23_COUPLING", 1)
if J23_COUPLING not in (-1, 0, 1):
    log.warning("J23_COUPLING must be -1, 0 or 1; using 1")
    J23_COUPLING = 1

FRONTEND_DIR = Path(__file__).resolve().parent.parent / "frontend"
reader = PlcReader(OPCUA_URL, DB_NAME, POLL_MS)


@asynccontextmanager
async def lifespan(_app: FastAPI):
    log.info("OPC UA %s, DB %s, poll %s ms, J23 coupling %s (read-only)",
             OPCUA_URL, DB_NAME, POLL_MS, J23_COUPLING)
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
        "opcua_url": OPCUA_URL,
        "db_name": DB_NAME,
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
