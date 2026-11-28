"""Background readers of the robot joint angles from the PLC.

STRICTLY READ-ONLY: the readers only connect and read (OPC UA browse/read, S7 db_read).
There is no code path here that writes anything to the PLC.

Two sources, chosen by PLC_SOURCE:
  s7     - S7 protocol (port 102), reads 6 x Real from a non-optimized DB by number and offset.
           Needs "Permit access with PUT/GET" in the CPU. This is the way for the S7-1200 stand.
  opcua  - OPC UA, finds J1..J6 by browsing (S7-1500 DataBlocksGlobal or an S7-1200 Server interface).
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
        self._last_logged_error = None

    @property
    def online(self) -> bool:
        return bool(self.connected and self.last_t and time.time() - self.last_t < self.stale_s)

    def snapshot(self) -> dict:
        return {"t": self.last_t, "joints_deg": self.joints_deg, "online": self.online}

    def _store(self, values) -> None:
        joints = [round(float(v), 4) for v in values]
        if len(joints) != 6 or not all(math.isfinite(v) for v in joints):
            raise ValueError(f"bad joint values from the PLC: {joints}")
        self.joints_deg = joints
        self.last_t = time.time()
        if not self.connected:
            log.info("PLC online (%s)", self.source_path)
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
                    log.warning("PLC offline: %s (retry every %.0f s)", self.error, delay)
                    self._last_logged_error = self.error
            self.connected = False
            await asyncio.sleep(delay)


class S7Reader(BaseReader):
    """Reads J1..J6 (6 x Real, big-endian, degrees) from DB<number> at a byte offset."""
    kind = "s7"

    def __init__(self, ip: str, rack: int, slot: int, db_number: int, db_offset: int, poll_ms: int):
        super().__init__(poll_ms)
        self.ip, self.rack, self.slot = ip, rack, slot
        self.db_number, self.db_offset = db_number, db_offset
        self.source_path = f"s7://{ip} rack {rack} slot {slot}, DB{db_number} from byte {db_offset}, 6 x Real"
        self.node_ids = [f"DB{db_number}.DBD{db_offset + 4 * i}" for i in range(6)]

    async def _session(self) -> None:
        from snap7.client import Client  # imported here so the OPC UA mode does not need it

        client = Client()
        await asyncio.to_thread(client.connect, self.ip, self.rack, self.slot)
        try:
            if not self._last_logged_error:
                log.info("S7 connected, reading %s", ", ".join(self.node_ids))
            while True:
                started = time.monotonic()
                # db_read is the only PLC call in this loop: a pure read of 24 bytes.
                data = await asyncio.wait_for(
                    asyncio.to_thread(client.db_read, self.db_number, self.db_offset, 24), READ_TIMEOUT_S)
                self._store(struct.unpack(">6f", bytes(data)))
                await asyncio.sleep(max(0.0, self.poll_s - (time.monotonic() - started)))
        finally:
            self.connected = False
            try:
                await asyncio.wait_for(asyncio.to_thread(client.disconnect), 3)
            except Exception:  # the link is already gone
                pass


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
