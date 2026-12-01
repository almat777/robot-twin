"""Check reading of the joint angles straight from the FANUC controller over SNPX. READ ONLY.

Run inside the container:
    docker compose exec robot-twin python tools/check_snpx.py
or with another address:
    docker compose exec robot-twin python tools/check_snpx.py 192.168.0.10 10001

Reads the 50-word block POS[G1:0] ten times and prints J1..J6. Compare with the pendant:
POSITION -> JOINT. Nothing is written to the robot.
"""
import os
import struct
import sys
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))

from app.snpx import POS_BLOCK_WORDS, SnpxClient, read_joints_deg  # noqa: E402


def main() -> int:
    ip = sys.argv[1] if len(sys.argv) > 1 else os.getenv("ROBOT_IP", "").strip()
    addr = int(sys.argv[2]) if len(sys.argv) > 2 else int(os.getenv("SNPX_POS_ADDR", "10001"))
    port = int(os.getenv("SNPX_PORT", "18245"))
    if not ip:
        print("ROBOT_IP is not set: put it into .env or pass it as the first argument")
        return 2
    print(f"Robot {ip}:{port}, POS[G1:0] expected at %R{addr} (50 words)")
    client = SnpxClient(ip, port, timeout=3.0)
    try:
        client.connect()
    except Exception as exc:
        print(f"NO CONNECTION: {type(exc).__name__}: {exc}")
        print("Check: ping, the Ethernet port of the robot, option HMI Device (SNPX) R553.")
        return 1
    try:
        block = client.read_words(addr, POS_BLOCK_WORDS)
        xyzwpr = struct.unpack_from("<6f", block, 0)
        print("Raw block:", block.hex())
        print("X Y Z W P R :", "  ".join(f"{v:10.3f}" for v in xyzwpr))
        print("VALIDC, VALIDJ, UF, UT:", struct.unpack_from("<h", block, 50)[0],
              struct.unpack_from("<h", block, 88)[0], struct.unpack_from("<h", block, 90)[0],
              struct.unpack_from("<h", block, 92)[0])
        for n in range(1, 11):
            joints = read_joints_deg(client, addr)
            print(f"{n:2d}  " + "  ".join(f"J{i}={v:9.4f}" for i, v in enumerate(joints, start=1)))
            time.sleep(0.2)
    except Exception as exc:
        print(f"READ FAILED: {type(exc).__name__}: {exc}")
        return 1
    finally:
        client.close()
    print("OK: compare J1..J6 with the pendant (POSITION -> JOINT).")
    return 0


if __name__ == "__main__":
    sys.exit(main())
