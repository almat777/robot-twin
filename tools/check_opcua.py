"""Read-only OPC UA check for the robot twin.

Connects to the PLC, shows what the server exposes, finds J1..J6 by browsing
(no hardcoded NodeIds) and reads them 10 times.

STRICTLY READ-ONLY: this script only browses and reads. It never writes to the PLC.

Run locally:        python tools/check_opcua.py
Run in container:   docker compose exec robot-twin python tools/check_opcua.py

Settings (environment variables):
  OPCUA_URL  default opc.tcp://192.168.0.1:4840
  DB_NAME    default DB_RobotPos
  POLL_MS    default 200
"""
import asyncio
import os
import sys
import time
from pathlib import Path

import asyncua
from asyncua import Client

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))
from app.opcua_browse import JOINT_NAMES, JointNodesNotFound, find_joint_nodes  # noqa: E402

URL = os.getenv("OPCUA_URL", "opc.tcp://192.168.0.1:4840")
DB_NAME = os.getenv("DB_NAME", "DB_RobotPos")
POLL_MS = int(os.getenv("POLL_MS", "200"))
READS = 10


async def main() -> int:
    print(f"asyncua {asyncua.__version__}, python {sys.version.split()[0]}")
    print(f"Connecting to {URL} (no security, read-only) ...")
    client = Client(URL, timeout=10)
    t0 = time.perf_counter()
    await client.connect()
    try:
        print(f"Connected in {(time.perf_counter() - t0) * 1000:.0f} ms")
        try:
            source = await find_joint_nodes(client, DB_NAME, log=print)
        except JointNodesNotFound as exc:
            print(f"ERROR: {exc}")
            return 2

        print(f"J1..J6 found at: {source.path}")
        for name, node in zip(JOINT_NAMES, source.nodes):
            vtype = (await node.read_data_type_as_variant_type()).name
            print(f"  {name}: {node.nodeid.to_string()}  ({vtype})")

        print(f"Reading J1..J6 {READS} times every {POLL_MS} ms (degrees):")
        print("   #  time          " + "".join(f"{n:>11}" for n in JOINT_NAMES) + "   read ms")
        for i in range(1, READS + 1):
            t1 = time.perf_counter()
            values = await client.read_values(source.nodes)
            dt = (time.perf_counter() - t1) * 1000
            now = time.time()
            stamp = time.strftime("%H:%M:%S", time.localtime(now)) + f".{int(now * 1000) % 1000:03d}"
            row = "".join(f"{float(v):11.4f}" for v in values)
            print(f"  {i:2d}  {stamp}  {row}   {dt:7.1f}")
            await asyncio.sleep(POLL_MS / 1000)
        print("OK: read-only check finished.")
        return 0
    finally:
        await client.disconnect()


if __name__ == "__main__":
    try:
        sys.exit(asyncio.run(main()))
    except Exception as exc:  # connection refused, timeout, bad status ...
        print(f"FAILED: {type(exc).__name__}: {exc}")
        sys.exit(1)
