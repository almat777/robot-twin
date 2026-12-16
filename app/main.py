"""Robot twin backend: reads J1..J6 from the PLC (or straight from the robot) and serves the web page.

Read-only by default. With ALLOW_WRITE=1 (S7 mode only) the page may send one target pose
to the command DB; see S7Reader.send_target in plc.py, the single write point.
"""
import asyncio
import logging
import math
import os
import time
import xml.etree.ElementTree as ET
from contextlib import asynccontextmanager
from pathlib import Path

from fastapi import FastAPI, HTTPException, WebSocket, WebSocketDisconnect
from fastapi.staticfiles import StaticFiles
from pydantic import BaseModel

from .alarms import AlarmReader
from .alarms_plc import PlcAlarmReader
from .plc import CommandRefused, OpcUaReader, S7Reader, SnpxReader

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

ALLOW_WRITE = os.getenv("ALLOW_WRITE", "0").strip() == "1"
CMD_DB_NUMBER = _int_env("CMD_DB_NUMBER", 3)

FRONTEND_DIR = Path(__file__).resolve().parent.parent / "frontend"


def _joint_limits_deg() -> list:
    """Limits of joint_1..joint_6 from the robot URDF, degrees: [[lower, upper], ...]."""
    root = ET.parse(FRONTEND_DIR / "robot" / "r2000ic210f.urdf").getroot()
    limits = {}
    for joint in root.iter("joint"):
        limit = joint.find("limit")
        if limit is not None:
            limits[joint.get("name")] = [
                round(math.degrees(float(limit.get("lower"))), 3),
                round(math.degrees(float(limit.get("upper"))), 3),
            ]
    return [limits[f"joint_{i}"] for i in range(1, 7)]


LIMITS_DEG = _joint_limits_deg()


def _torque_axes() -> tuple:
    """SNPX_TRQ_AXES: axis number of each torque slot from SNPX_TRQ_ADDR on, e.g. "2,1,3"."""
    text = os.getenv("SNPX_TRQ_AXES", "").strip()
    try:
        axes = tuple(int(a) for a in text.replace(" ", "").split(",") if a)
    except ValueError:
        axes = ()
    if not all(1 <= a <= 6 for a in axes) or len(set(axes)) != len(axes):
        log.warning("SNPX_TRQ_AXES must list distinct axes 1..6, like 2,1,3; torque is off")
        axes = ()
    return axes

# Robot alarms, read-only, from one of two places (ALARM_SOURCE):
#   robot  the robot's web server over HTTP (needs ROBOT_IP), full text, severity and history
#   plc    DB_RobotAlarm in the PLC over S7 (PLC_IP), for a line where the PC cannot reach the robot
ALARM_SOURCE = os.getenv("ALARM_SOURCE", "robot").strip().lower()
if ALARM_SOURCE == "plc":
    alarm_reader = PlcAlarmReader(
        os.getenv("PLC_IP", "192.168.0.1"),
        _int_env("PLC_RACK", 0),
        _int_env("PLC_SLOT", 1),
        _int_env("ALARM_DB_NUMBER", 4),
        period_s=max(_int_env("ALARM_POLL_S", 2), 1),
        texts_path=os.getenv("ALARM_TEXTS", "").strip() or str(Path(__file__).resolve().parent / "alarm_texts.json"),
    )
else:
    if ALARM_SOURCE != "robot":
        log.warning("ALARM_SOURCE must be robot or plc; using robot")
        ALARM_SOURCE = "robot"
    alarm_reader = AlarmReader(os.getenv("ROBOT_IP", "").strip(),
                               period_s=max(_int_env("ALARM_POLL_S", 5), 2))

if PLC_SOURCE == "opcua":
    if ALLOW_WRITE:
        log.warning("ALLOW_WRITE works only with PLC_SOURCE=s7; sending a target stays off")
        ALLOW_WRITE = False
    reader = OpcUaReader(
        os.getenv("OPCUA_URL", "opc.tcp://192.168.0.1:4840"),
        os.getenv("DB_NAME", "DB_RobotPos"),
        POLL_MS,
    )
elif PLC_SOURCE == "snpx":
    if ALLOW_WRITE:
        log.warning("ALLOW_WRITE works only with PLC_SOURCE=s7; sending a target stays off")
        ALLOW_WRITE = False
    reader = SnpxReader(
        os.getenv("ROBOT_IP", "").strip(),
        _int_env("SNPX_PORT", 18245),
        _int_env("SNPX_POS_ADDR", 10001),
        POLL_MS,
        trq_address=_int_env("SNPX_TRQ_ADDR", 0) if os.getenv("SNPX_TRQ_ADDR", "").strip() else 0,
        trq_axes=_torque_axes(),
    )
else:
    if PLC_SOURCE != "s7":
        log.warning("PLC_SOURCE must be s7, snpx or opcua; using s7")
        PLC_SOURCE = "s7"
    reader = S7Reader(
        os.getenv("PLC_IP", "192.168.0.1"),
        _int_env("PLC_RACK", 0),
        _int_env("PLC_SLOT", 1),
        _int_env("DB_NUMBER", 1),
        _int_env("DB_OFFSET", 0),
        POLL_MS,
        allow_write=ALLOW_WRITE,
        cmd_db_number=CMD_DB_NUMBER,
    )


@asynccontextmanager
async def lifespan(_app: FastAPI):
    mode = f"WRITE ENABLED: target goes to DB{CMD_DB_NUMBER}" if ALLOW_WRITE else "read-only"
    log.info("Source %s, poll %s ms, J23 coupling %s (%s)", PLC_SOURCE, POLL_MS, J23_COUPLING, mode)
    tasks = [asyncio.create_task(reader.run()), asyncio.create_task(alarm_reader.run())]
    yield
    for task in tasks:
        task.cancel()
    for task in tasks:
        try:
            await task
        except asyncio.CancelledError:
            pass


app = FastAPI(title="robot-twin", lifespan=lifespan)


@app.middleware("http")
async def revalidate_page_files(request, call_next):
    """Make the browser ask before reusing a page file, so an updated page shows at once."""
    response = await call_next(request)
    response.headers.setdefault("Cache-Control", "no-cache")
    return response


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
        "command": reader.command_state(),
    }


@app.get("/api/joints")
async def joints() -> dict:
    return reader.snapshot()


@app.get("/api/torque")
async def torque() -> dict:
    """Torque command per axis from the robot (SNPX only), None where an axis is not mapped.

    Source $SV_INFO[1].$TORQUE_CMD; it tracks the motor current ($Q_CURRENT) and is 0 while the
    robot stands with the brakes on. Units are not confirmed (probably amps).
    """
    snap = reader.snapshot()
    axes = list(getattr(reader, "trq_axes", ()))
    return {"t": snap["t"], "online": snap["online"], "axes": axes,
            "torque": snap.get("torque"), "units": "unconfirmed"}


@app.get("/api/config")
async def config() -> dict:
    return {
        "j23_coupling": J23_COUPLING,
        "poll_ms": POLL_MS,
        "plc_source": PLC_SOURCE,
        "write_enabled": ALLOW_WRITE,
        "cmd_db": CMD_DB_NUMBER,
        "limits_deg": LIMITS_DEG,
        "torque_axes": list(getattr(reader, "trq_axes", ())),
    }


@app.get("/api/alarms")
async def alarms() -> dict:
    """Active alarms and the last 100 alarm history entries from the robot controller."""
    return alarm_reader.state


class TargetRequest(BaseModel):
    joints_deg: list[float]


@app.post("/api/target")
async def target(req: TargetRequest) -> dict:
    """Send one target pose (pendant J1..J6, degrees) to the command DB of the PLC."""
    if not ALLOW_WRITE:
        raise HTTPException(403, "Запись в ПЛК выключена (ALLOW_WRITE=0)")
    values = req.joints_deg
    if len(values) != 6 or not all(math.isfinite(v) for v in values):
        raise HTTPException(422, "Нужно ровно шесть чисел: J1..J6 в градусах")
    values = [round(v, 4) for v in values]
    for i, (v, (lower, upper)) in enumerate(zip(values, LIMITS_DEG), start=1):
        if not lower <= v <= upper:
            raise HTTPException(422, f"J{i} = {v}° вне пределов оси {lower}…{upper}°")
    try:
        cmd_id = await reader.send_target(values)
    except CommandRefused as exc:
        raise HTTPException(exc.http_status, str(exc))
    return {"cmd_id": cmd_id, "joints_deg": values}


@app.websocket("/ws")
async def ws(websocket: WebSocket) -> None:
    await websocket.accept()
    try:
        while True:
            await websocket.send_json({**reader.snapshot(), "cmd": reader.command_state()})
            await asyncio.sleep(POLL_MS / 1000)
    except (WebSocketDisconnect, RuntimeError):
        pass  # the browser tab was closed


# The page itself; must be mounted last so /api and /ws keep priority.
app.mount("/", StaticFiles(directory=FRONTEND_DIR, html=True), name="frontend")
