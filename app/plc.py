"""Background reader of the robot joint angles from the PLC over OPC UA.

STRICTLY READ-ONLY: this module only connects, browses and reads values.
There is no code path here that writes anything to the PLC.
"""
import asyncio
import logging
import time

from asyncua import Client

from .opcua_browse import JointNodesNotFound, find_joint_nodes

log = logging.getLogger("robot_twin.plc")

RECONNECT_S = 2.0      # pause before the next connection attempt
NODES_RETRY_S = 10.0   # pause when the PLC answers but J1..J6 are not published
CONNECT_TIMEOUT_S = 5  # OPC UA request timeout
READ_TIMEOUT_S = 2.0   # one poll must answer within this time


class PlcReader:
    def __init__(self, url: str, db_name: str, poll_ms: int):
        self.url = url
        self.db_name = db_name
        self.poll_s = max(poll_ms, 20) / 1000
        # A value is "fresh" while it is younger than this; older means offline.
        self.stale_s = max(1.0, 5 * self.poll_s)
        self.joints_deg = None   # last good reading, list of 6 floats
        self.last_t = None       # time.time() of the last good reading
        self.connected = False
        self.error = None
        self.source_path = None
        self.node_ids = []
        self._last_logged_error = None

    @property
    def online(self) -> bool:
        return bool(self.connected and self.last_t and time.time() - self.last_t < self.stale_s)

    def snapshot(self) -> dict:
        return {"t": self.last_t, "joints_deg": self.joints_deg, "online": self.online}

    async def run(self) -> None:
        """Connect, poll, and reconnect forever. Cancel the task to stop."""
        while True:
            try:
                await self._session()
            except asyncio.CancelledError:
                raise
            except Exception as exc:  # connection refused, timeout, nodes not found ...
                # The PLC answers but has no J1..J6 nodes: nothing changes quickly, ask less often.
                delay = NODES_RETRY_S if isinstance(exc, JointNodesNotFound) else RECONNECT_S
                self.error = f"{type(exc).__name__}: {exc}"
                if self.error != self._last_logged_error:
                    log.warning("PLC offline: %s (retry every %.0f s)", self.error, delay)
                    self._last_logged_error = self.error
            else:
                delay = RECONNECT_S
            self.connected = False
            await asyncio.sleep(delay)

    async def _session(self) -> None:
        client = Client(self.url, timeout=CONNECT_TIMEOUT_S)
        await client.connect()
        try:
            # Browse details go to the log once, not on every retry of the same failure.
            browse_log = log.debug if self._last_logged_error else log.info
            source = await find_joint_nodes(client, self.db_name, log=browse_log)
            self.source_path, self.node_ids = source.path, source.node_ids
            log.info("Joint nodes found at: %s", source.path)
            for i, node_id in enumerate(source.node_ids, start=1):
                log.info("  J%d: %s", i, node_id)
            while True:
                started = time.monotonic()
                values = await asyncio.wait_for(client.read_values(source.nodes), READ_TIMEOUT_S)
                self.joints_deg = [round(float(v), 4) for v in values]
                self.last_t = time.time()
                if not self.connected:
                    log.info("PLC online: %s", self.url)
                self.connected = True
                self.error = None
                self._last_logged_error = None
                await asyncio.sleep(max(0.0, self.poll_s - (time.monotonic() - started)))
        finally:
            self.connected = False
            try:
                await asyncio.wait_for(client.disconnect(), 3)
            except Exception:  # the link is already gone
                pass
