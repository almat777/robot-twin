"""Read-only S7 check for the robot twin.

Connects to the PLC over S7 (port 102) and reads DB_RobotPos 10 times:
J.J1..J6 (6 x Real, degrees) and Raw[1..6] (6 x DInt, 0.0001 degree) for comparison.

STRICTLY READ-ONLY: only db_read is called. It never writes to the PLC.

Run in container:   docker compose exec robot-twin python tools/check_s7.py
Run locally:        python tools/check_s7.py        (needs: pip install python-snap7)

The PLC must allow it: CPU properties -> Protection & Security -> Connection mechanisms ->
"Permit access with PUT/GET", and the DB must have "Optimized block access" switched off.

Settings (environment variables): PLC_IP, PLC_RACK, PLC_SLOT, DB_NUMBER, DB_OFFSET, POLL_MS.
"""
import logging
import os
import struct
import sys
import time

from snap7.client import Client

logging.getLogger("snap7").setLevel(logging.CRITICAL)

IP = os.getenv("PLC_IP", "192.168.0.1")
RACK = int(os.getenv("PLC_RACK", "0"))
SLOT = int(os.getenv("PLC_SLOT", "1"))
DB = int(os.getenv("DB_NUMBER", "1"))
OFFSET = int(os.getenv("DB_OFFSET", "0"))
POLL_MS = int(os.getenv("POLL_MS", "200"))
READS = 10


def main() -> int:
    print(f"Connecting to {IP} rack {RACK} slot {SLOT} over S7 (read-only) ...")
    client = Client()
    t0 = time.perf_counter()
    client.connect(IP, RACK, SLOT)
    try:
        print(f"Connected in {(time.perf_counter() - t0) * 1000:.0f} ms, CPU state: {client.get_cpu_state()}")
        print(f"Reading DB{DB}: J1..J6 = 6 x Real from byte {OFFSET}, Raw[1..6] = 6 x DInt from byte {OFFSET + 24}")
        print("   #  time          " + "".join(f"{'J' + str(i):>11}" for i in range(1, 7)) + "   read ms  Raw/10000 = J")
        for i in range(1, READS + 1):
            t1 = time.perf_counter()
            data = bytes(client.db_read(DB, OFFSET, 48))
            dt = (time.perf_counter() - t1) * 1000
            joints = struct.unpack(">6f", data[:24])
            raw = struct.unpack(">6i", data[24:48])
            same = all(abs(r / 10000 - j) < 0.0002 for r, j in zip(raw, joints))
            now = time.time()
            stamp = time.strftime("%H:%M:%S", time.localtime(now)) + f".{int(now * 1000) % 1000:03d}"
            print(f"  {i:2d}  {stamp}  " + "".join(f"{v:11.4f}" for v in joints) + f"   {dt:7.1f}  {'yes' if same else 'NO'}")
            time.sleep(POLL_MS / 1000)
        print("OK: read-only check finished.")
        return 0
    finally:
        client.disconnect()


if __name__ == "__main__":
    try:
        sys.exit(main())
    except Exception as exc:  # connection refused, PUT/GET not permitted, DB optimized ...
        print(f"FAILED: {type(exc).__name__}: {exc}")
        print("Check in TIA: PUT/GET is permitted in the CPU and the DB is not optimized.")
        sys.exit(1)
