"""Background readers of the robot joint angles from the PLC, and one guarded write point.

READ-ONLY BY DEFAULT: the readers only connect and read (OPC UA browse/read, S7 db_read).

The single place that writes to the PLC is S7Reader.send_target(). It works only when
ALLOW_WRITE=1 and writes exactly 28 bytes of the command DB (DB_RobotCmd):
  bytes 0..23   Target : Array[1..6] of Real   target joint angles, degrees (pendant J1..J6)
  bytes 24..27  CmdId  : DInt                  incremented on every send, the PLC reacts to a change
Nothing else is ever written. The PLC logic decides whether the robot may move.
The status byte 28 is written by the PLC logic and only read here:
  28.0 Ready, 28.1 Busy, 28.2 Done, 28.3 Fault

Three sources, chosen by PLC_SOURCE:
  s7     - S7 protocol (port 102), reads 6 x Real from a non-optimized DB by number and offset.
           Needs "Permit access with PUT/GET" in the CPU. This is the way for the S7-1200 stand.
  snpx   - straight from the FANUC controller (option HMI Device (SNPX), TCP 18245), no PLC.
           Read-only: sending a target is not available in this mode.
  opcua  - OPC UA, finds J1..J6 by browsing (S7-1500 DataBlocksGlobal or an S7-1200 Server interface).
           Read-only: sending a target is not available in this mode.
"""
import asyncio
import logging
import math
import struct
import time

log = logging.getLogger("robot_twin.plc")

RECONNECT_S = 2.0      # pause before the next connection attempt
NODES_RETRY_S = 10.0   # pause when the PLC answers but the data is not published
CONNECT_TIMEOUT_S = 5  # OPC UA request timeout
READ_TIMEOUT_S = 2.0   # one poll must answer within this time

CMD_WRITE_LEN = 28     # Target (6 x Real) + CmdId (DInt): the only bytes this program writes
CMD_READ_LEN = 30      # the same plus the status byte and one pad byte
ST_READY, ST_BUSY, ST_DONE, ST_FAULT = 0x01, 0x02, 0x04, 0x08


class CommandRefused(Exception):
    """The target was not sent. http_status tells the API which answer to give."""

    def __init__(self, http_status: int, message: str):
        super().__init__(message)
        self.http_status = http_status


class BaseReader:
    kind = ""

    def __init__(self, poll_ms: int):
        self.poll_s = max(poll_ms, 20) / 1000
        # A value is "fresh" while it is younger than this; older means offline.
        self.stale_s = max(1.0, 5 * self.poll_s)
        self.joints_deg = None   # last good reading, list of 6 floats
        self.last_t = None       # time.time() of the last good reading
        self.connected = False
        self.error = None
        self.source_path = None  # where the values come from, for /api/health and the log
        self.node_ids = []
        self.torque = None       # SNPX only: [6 x float or None], None = axis not mapped
        self._last_logged_error = None

    @property
    def online(self) -> bool:
        return bool(self.connected and self.last_t and time.time() - self.last_t < self.stale_s)

    def snapshot(self) -> dict:
        return {"t": self.last_t, "joints_deg": self.joints_deg, "online": self.online}

    def command_state(self) -> dict:
        """State of the command channel for the page. Readers without it report it as off."""
        return {"enabled": False, "ok": False, "error": None}

    async def send_target(self, target: list) -> int:
        raise CommandRefused(403, "Отправка цели работает только в режиме PLC_SOURCE=s7")

    def _store(self, values) -> None:
        joints = [round(float(v), 4) for v in values]
        if len(joints) != 6 or not all(math.isfinite(v) for v in joints):
            raise ValueError(f"bad joint values from the PLC: {joints}")
        self.joints_deg = joints
        self.last_t = time.time()
        if not self.connected:
            log.info("Source online (%s)", self.source_path)
        self.connected = True
        self.error = None
        self._last_logged_error = None

    def _retry_delay(self, exc: Exception) -> float:
        return RECONNECT_S

    async def _session(self) -> None:
        raise NotImplementedError

    async def run(self) -> None:
        """Connect, poll, and reconnect forever. Cancel the task to stop."""
        while True:
            delay = RECONNECT_S
            try:
                await self._session()
            except asyncio.CancelledError:
                raise
            except Exception as exc:  # connection refused, timeout, data not found ...
                delay = self._retry_delay(exc)
                self.error = f"{type(exc).__name__}: {exc}"
                if self.error != self._last_logged_error:
                    log.warning("Source offline: %s (retry every %.0f s)", self.error, delay)
                    self._last_logged_error = self.error
            self.connected = False
            await asyncio.sleep(delay)


class S7Reader(BaseReader):
    """Reads J1..J6 (6 x Real, big-endian, degrees) from DB<number> at a byte offset."""
    kind = "s7"

    def __init__(self, ip: str, rack: int, slot: int, db_number: int, db_offset: int, poll_ms: int,
                 allow_write: bool = False, cmd_db_number: int = 3):
        super().__init__(poll_ms)
        self.ip, self.rack, self.slot = ip, rack, slot
        self.db_number, self.db_offset = db_number, db_offset
        self.source_path = f"s7://{ip} rack {rack} slot {slot}, DB{db_number} from byte {db_offset}, 6 x Real"
        self.node_ids = [f"DB{db_number}.DBD{db_offset + 4 * i}" for i in range(6)]
        self.allow_write = bool(allow_write)
        self.cmd_db = cmd_db_number
        self.cmd = None          # last reading of the command DB, see _parse_cmd
        self.cmd_error = None    # why the command DB cannot be read
        self._client = None      # the connected client of the current session
        self._lock = asyncio.Lock()  # one request to the PLC at a time: the client is not thread-safe
        self._broken = False     # a request timed out, the session must be reopened

    def command_state(self) -> dict:
        state = {"enabled": self.allow_write, "db": self.cmd_db,
                 "ok": self.cmd is not None, "error": self.cmd_error}
        if self.cmd:
            state.update(self.cmd)
        return state

    @staticmethod
    def _parse_cmd(data: bytes) -> dict:
        target = struct.unpack(">6f", data[:24])
        cmd_id, status = struct.unpack(">iB", data[24:29])
        return {
            "target_deg": [round(v, 4) if math.isfinite(v) else None for v in target],
            "cmd_id": cmd_id,
            "ready": bool(status & ST_READY),
            "busy": bool(status & ST_BUSY),
            "done": bool(status & ST_DONE),
            "fault": bool(status & ST_FAULT),
        }

    async def _request(self, func, *args):
        """One blocking snap7 call in a thread. A timeout leaves the client unusable."""
        try:
            return await asyncio.wait_for(asyncio.to_thread(func, *args), READ_TIMEOUT_S)
        except TimeoutError:
            self._broken = True
            raise

    async def _read_cmd(self, client) -> None:
        try:
            data = bytes(await self._request(client.db_read, self.cmd_db, 0, CMD_READ_LEN))
            self.cmd, self.cmd_error = self._parse_cmd(data), None
        except TimeoutError:
            raise
        except Exception as exc:  # the DB does not exist, is too short or is optimized
            error = f"DB{self.cmd_db} cannot be read: {type(exc).__name__}: {exc}"
            if error != self.cmd_error:
                log.warning("Command DB: %s", error)
            self.cmd, self.cmd_error = None, error

    async def send_target(self, target: list) -> int:
        """Write Target and CmdId to the command DB. Returns the new CmdId.

        This is the only code path that writes to the PLC. The caller has already checked
        that the six values are finite numbers inside the joint limits.
        """
        if not self.allow_write:
            raise CommandRefused(403, "Запись в ПЛК выключена (ALLOW_WRITE=0)")
        client = self._client
        if client is None or not self.online:
            raise CommandRefused(409, "ПЛК не на связи")
        async with self._lock:
            if self._client is not client or self._broken:
                raise CommandRefused(409, "ПЛК не на связи")
            try:
                head = bytes(await self._request(client.db_read, self.cmd_db, 0, CMD_READ_LEN))
                now = self._parse_cmd(head)
                if now["busy"]:
                    raise CommandRefused(409, "Робот едет (Busy): дождитесь остановки")
                if now["fault"]:
                    raise CommandRefused(409, "Робот в аварии (Fault): сначала сбросьте её")
                cmd_id = now["cmd_id"] + 1 if 0 <= now["cmd_id"] < 2**31 - 1 else 1
                payload = struct.pack(">6fi", *target, cmd_id)
                assert len(payload) == CMD_WRITE_LEN
                # THE ONLY WRITE TO THE PLC IN THIS PROGRAM: 28 bytes of the command DB.
                await self._request(client.db_write, self.cmd_db, 0, bytearray(payload))
                back = bytes(await self._request(client.db_read, self.cmd_db, 0, CMD_WRITE_LEN))
            except CommandRefused:
                raise
            except TimeoutError:
                raise CommandRefused(504, "ПЛК не ответил вовремя; перед повтором проверьте блок команды в TIA")
            except Exception as exc:  # the DB does not exist, PUT/GET is off ...
                raise CommandRefused(502, f"ПЛК отклонил запрос к DB{self.cmd_db}: {type(exc).__name__}: {exc}")
            if back != payload:
                raise CommandRefused(502, f"В DB{self.cmd_db} после записи лежит не то, что отправлено")
            self.cmd = {**now, "target_deg": [round(v, 4) for v in struct.unpack(">6f", payload[:24])],
                        "cmd_id": cmd_id}
            log.info("Target sent to DB%s: CmdId %s, J1..J6 = %s", self.cmd_db, cmd_id, self.cmd["target_deg"])
            return cmd_id

    async def _session(self) -> None:
        from snap7.client import Client  # imported here so the OPC UA mode does not need it

        client = Client()
        await asyncio.to_thread(client.connect, self.ip, self.rack, self.slot)
        self._broken = False
        self._client = client
        try:
            if not self._last_logged_error:
                log.info("S7 connected, reading %s", ", ".join(self.node_ids))
            while True:
                started = time.monotonic()
                async with self._lock:
                    if self._broken:
                        raise ConnectionError("an S7 request timed out, reconnecting")
                    # Pure reads: 24 bytes of the joints and, when sending is enabled, the command DB.
                    data = await self._request(client.db_read, self.db_number, self.db_offset, 24)
                    self._store(struct.unpack(">6f", bytes(data)))
                    if self.allow_write:
                        await self._read_cmd(client)
                await asyncio.sleep(max(0.0, self.poll_s - (time.monotonic() - started)))
        finally:
            self._client = None
            self.connected = False
            self.cmd = None
            try:
                await asyncio.wait_for(asyncio.to_thread(client.disconnect), 3)
            except Exception:  # the link is already gone
                pass


class SnpxReader(BaseReader):
    """Reads J1..J6 straight from the FANUC controller over SNPX (option R553), no PLC involved.

    Read-only: the client in snpx.py has no write function. The robot must have one $SNPX_ASG
    slot with $VAR_NAME POS[G1:0], $SIZE 50, $MULTIPLY 0 at $ADDRESS = pos_address.

    Optional torque: one $SNPX_ASG slot per axis, $VAR_NAME $SV_INFO[1].$TORQUE_CMD[n], $SIZE 2,
    $MULTIPLY 0, packed one after another from trq_address. trq_axes lists the axis number of
    each slot in that order (bench robot: 2, 1, 3 at %R10201, %R10203, %R10205). The whole array
    in one slot reads as zeros on this controller, so it has to be one slot per axis.
    """
    kind = "snpx"

    def __init__(self, ip: str, port: int, pos_address: int, poll_ms: int,
                 trq_address: int = 0, trq_axes: tuple = ()):
        super().__init__(poll_ms)
        self.ip, self.port, self.pos_address = ip, port, pos_address
        self.trq_address, self.trq_axes = trq_address, tuple(trq_axes) if trq_address else ()
        first = pos_address + 26  # word 27 of the position block is J1
        self.source_path = (f"snpx://{ip}:{port}, POS[G1:0] at %R{pos_address}, "
                            f"J1..J6 = %R{first}..%R{first + 11} (6 x float32)")
        if self.trq_axes:
            self.source_path += (f"; torque J{',J'.join(map(str, self.trq_axes))} = "
                                 f"%R{trq_address}..%R{trq_address + 2 * len(self.trq_axes) - 1}")
        self.node_ids = [f"%R{first + 2 * i}" for i in range(6)]

    def snapshot(self) -> dict:
        snap = super().snapshot()
        snap["torque"] = self.torque if self.online else None
        return snap

    def _read_all(self, client) -> tuple:
        from .snpx import read_joints_deg

        joints = read_joints_deg(client, self.pos_address)
        if not self.trq_axes:
            return joints, None
        data = client.read_words(self.trq_address, 2 * len(self.trq_axes))
        torque = [None] * 6
        for axis, value in zip(self.trq_axes, struct.unpack(f"<{len(self.trq_axes)}f", data)):
            torque[axis - 1] = round(value, 3) if math.isfinite(value) else None
        return joints, torque

    async def _session(self) -> None:
        from .snpx import SnpxClient

        if not self.ip:
            raise ValueError("ROBOT_IP is not set")
        client = SnpxClient(self.ip, self.port, timeout=READ_TIMEOUT_S)
        await asyncio.wait_for(asyncio.to_thread(client.connect), CONNECT_TIMEOUT_S)
        try:
            if not self._last_logged_error:
                log.info("SNPX connected, reading %s", ", ".join(self.node_ids))
            while True:
                started = time.monotonic()
                # The socket has its own timeout, so the thread always returns.
                values, torque = await asyncio.to_thread(self._read_all, client)
                self._store(values)
                self.torque = torque
                await asyncio.sleep(max(0.0, self.poll_s - (time.monotonic() - started)))
        finally:
            self.connected = False
            client.close()


class OpcUaReader(BaseReader):
    """Finds J1..J6 by browsing the OPC UA server and polls them."""
    kind = "opcua"

    def __init__(self, url: str, db_name: str, poll_ms: int):
        super().__init__(poll_ms)
        self.url, self.db_name = url, db_name

    def _retry_delay(self, exc: Exception) -> float:
        from .opcua_browse import JointNodesNotFound

        # The PLC answers but has no J1..J6 nodes: nothing changes quickly, ask less often.
        return NODES_RETRY_S if isinstance(exc, JointNodesNotFound) else RECONNECT_S

    async def _session(self) -> None:
        from asyncua import Client

        from .opcua_browse import find_joint_nodes

        client = Client(self.url, timeout=CONNECT_TIMEOUT_S)
        await client.connect()
        try:
            # Browse details go to the log once, not on every retry of the same failure.
            browse_log = log.debug if self._last_logged_error else log.info
            source = await find_joint_nodes(client, self.db_name, log=browse_log)
            self.source_path, self.node_ids = f"{self.url}: {source.path}", source.node_ids
            log.info("Joint nodes found at: %s", source.path)
            for i, node_id in enumerate(source.node_ids, start=1):
                log.info("  J%d: %s", i, node_id)
            while True:
                started = time.monotonic()
                values = await asyncio.wait_for(client.read_values(source.nodes), READ_TIMEOUT_S)
                self._store(values)
                await asyncio.sleep(max(0.0, self.poll_s - (time.monotonic() - started)))
        finally:
            self.connected = False
            try:
                await asyncio.wait_for(client.disconnect(), 3)
            except Exception:  # the link is already gone
                pass
