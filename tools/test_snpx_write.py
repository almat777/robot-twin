"""One-off TEST WRITE of a position register over SNPX. Nothing moves.

Purpose: find out whether this controller accepts SNPX writes to a PR assigned in $SNPX_ASG,
before any motion feature is built on top of it. The server itself stays read-only: the write
function lives only in this file, app/snpx.py still has none.

What it writes: J1..J6 (words 27..38, six float32) of the 50-word block at %R<pr_address>.
Nothing else: not XYZWPR, not VALIDJ, never UF/UT. Then it reads the block back and compares.

Robot side, before the first run:
  1. $SNPX_ASG, a free element: $ADDRESS = 10101, $SIZE = 50, $VAR_NAME = PR[10] (no spaces),
     $MULTIPLY = 0. PR[10] must not be used by any program.
  2. On the pendant: DATA -> Position Reg -> PR[10] -> RECORD (SHIFT+F5), then REPRE -> Joint.
     So PR[10] already holds a joint position and the tool only changes the six angles.
  3. No program running that uses PR[10]. Writing a PR does not move the robot by itself.

Run inside the container (-it for the confirmation prompt):
    docker compose exec -it robot-twin python tools/test_snpx_write.py
    docker compose exec -it robot-twin python tools/test_snpx_write.py --pr-addr 10101 --joints -83 9 1 2 -83 -32

Default target: the robot's current joint angles with J1 + 1.0 deg, so even a program that
later moved to PR[10] by mistake would go one degree. The write is refused outside the joint
limits from the robot model.
"""
import argparse
import math
import os
import struct
import sys
import xml.etree.ElementTree as ET
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT))

from app.snpx import (  # noqa: E402
    HEADER_LEN, POS_BLOCK_WORDS, POS_JOINT_FIRST_WORD, POS_VALIDJ_WORD,
    SnpxClient, SnpxError, read_joints_deg,
)

_SERVICE_WRITE_SYSTEM_MEMORY = 0x07
_SEGMENT_R_WORDS = 0x08
_MSG_EXTENDED_REQUEST = 0x80
_MSG_SHORT_REPLY = 0xD4
_MSG_EXTENDED_REPLY = 0x94
_MSG_ERROR_REPLY = 0xD1


def write_words(client: SnpxClient, address: int, data: bytes) -> None:
    """Write len(data)//2 words to %R<address> (1-based) in one request.

    Frame per github.com/eponce00/fanuc-snpx docs/PROTOCOL.md (extended request, data after the
    56-byte header). Not an official FANUC specification; this tool exists to test it.
    """
    if client._sock is None:
        raise SnpxError("not connected")
    if not data or len(data) % 2 or len(data) > 1024:
        raise ValueError(f"bad write length {len(data)} bytes")
    count = len(data) // 2
    client._seq = client._seq % 255 + 1
    head = bytearray(HEADER_LEN)
    head[0] = 0x02
    head[2] = client._seq
    struct.pack_into("<H", head, 4, len(data))       # text length
    head[9] = head[17] = 0x02
    head[30] = 0x09
    head[31] = _MSG_EXTENDED_REQUEST
    head[36:40] = b"\x10\x0e\x00\x00"
    head[40] = head[41] = 0x01
    struct.pack_into("<H", head, 42, len(data))
    head[48] = head[49] = 0x01
    head[50] = _SERVICE_WRITE_SYSTEM_MEMORY
    head[51] = _SEGMENT_R_WORDS
    struct.pack_into("<HH", head, 52, address - 1, count)
    client._sock.sendall(bytes(head) + data)

    reply = client._recv_exact(client._sock, HEADER_LEN)
    if reply[0] != 0x03 or reply[2] != client._seq:
        raise SnpxError(f"unexpected reply header: {reply.hex()}")
    text_len = struct.unpack_from("<H", reply, 4)[0]
    if text_len > 2048:
        raise SnpxError(f"unexpected reply header: {reply.hex()}")
    if text_len:
        client._recv_exact(client._sock, text_len)
    # Success is a D4 (or, per the same notes, a 94) ack with status bytes 42-43 = 00 00.
    # D1 marks a refusal even when its status bytes are 00 00.
    if reply[31] == _MSG_ERROR_REPLY:
        raise SnpxError(f"the robot REFUSED the write of %R{address} x {count} words "
                        f"(status {reply[42]:02X} {reply[43]:02X})")
    if reply[31] not in (_MSG_SHORT_REPLY, _MSG_EXTENDED_REPLY):
        raise SnpxError(f"unexpected reply type {reply[31]:02X}: {reply.hex()}")
    if reply[42] or reply[43]:
        raise SnpxError(f"the robot answered the write with status {reply[42]:02X} {reply[43]:02X}: "
                        f"{reply.hex()}")


def joint_limits_deg() -> list:
    root = ET.parse(ROOT / "frontend" / "robot" / "r2000ic210f.urdf").getroot()
    limits = {}
    for joint in root.iter("joint"):
        lim = joint.find("limit")
        if lim is not None:
            limits[joint.get("name")] = (math.degrees(float(lim.get("lower"))),
                                         math.degrees(float(lim.get("upper"))))
    return [limits[f"joint_{i}"] for i in range(1, 7)]


def show_block(title: str, block: bytes) -> list:
    joints = list(struct.unpack_from("<6f", block, 2 * (POS_JOINT_FIRST_WORD - 1)))
    validj = struct.unpack_from("<h", block, 2 * (POS_VALIDJ_WORD - 1))[0]
    uf, ut = struct.unpack_from("<hh", block, 2 * POS_VALIDJ_WORD)
    print(f"{title}: " + "  ".join(f"J{i}={v:9.4f}" for i, v in enumerate(joints, 1))
          + f"   VALIDJ={validj} UF={uf} UT={ut}")
    return joints


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--ip", default=os.getenv("ROBOT_IP", "").strip())
    ap.add_argument("--port", type=int, default=int(os.getenv("SNPX_PORT", "18245")))
    ap.add_argument("--pos-addr", type=int, default=int(os.getenv("SNPX_POS_ADDR", "10001")),
                    help="%%R address of POS[G1:0] (read only, for the default target)")
    ap.add_argument("--pr-addr", type=int, default=10101,
                    help="%%R address of the $SNPX_ASG slot holding the test PR (default 10101)")
    ap.add_argument("--joints", type=float, nargs=6, metavar="DEG",
                    help="target J1..J6 in degrees (default: current position, J1 + 1.0)")
    ap.add_argument("--yes", action="store_true", help="do not ask for confirmation")
    args = ap.parse_args()

    if not args.ip:
        print("ROBOT_IP is not set: put it into .env or pass --ip")
        return 2
    pos_lo, pos_hi = args.pos_addr, args.pos_addr + POS_BLOCK_WORDS - 1
    pr_lo, pr_hi = args.pr_addr, args.pr_addr + POS_BLOCK_WORDS - 1
    if pr_lo <= pos_hi and pos_lo <= pr_hi:
        print(f"REFUSED: %R{pr_lo}..{pr_hi} overlaps the current-position block %R{pos_lo}..{pos_hi}")
        return 2

    client = SnpxClient(args.ip, args.port, timeout=3.0)
    try:
        client.connect()
    except Exception as exc:
        print(f"NO CONNECTION: {type(exc).__name__}: {exc}")
        return 1
    try:
        before = client.read_words(args.pr_addr, POS_BLOCK_WORDS)
        if not any(before):
            print(f"REFUSED: %R{pr_lo}..{pr_hi} reads as zeros: no $SNPX_ASG slot with a PR at "
                  f"%R{args.pr_addr}, or the PR was never recorded. See the steps at the top of this file.")
            return 2
        show_block(f"PR at %R{args.pr_addr} before", before)
        if struct.unpack_from("<h", before, 2 * (POS_VALIDJ_WORD - 1))[0] == 0:
            print("WARNING: VALIDJ = 0, the PR is not in joint representation. Writing joints "
                  "should switch it, but the pendant step REPRE -> Joint is the safer start.")

        if args.joints:
            target = list(args.joints)
        else:
            target = read_joints_deg(client, args.pos_addr)
            target[0] += 1.0
        for i, (v, (lo, hi)) in enumerate(zip(target, joint_limits_deg()), 1):
            if not math.isfinite(v) or not lo <= v <= hi:
                print(f"REFUSED: J{i} = {v} is outside the limits {lo:.1f}..{hi:.1f}")
                return 2
        print("Target          : " + "  ".join(f"J{i}={v:9.4f}" for i, v in enumerate(target, 1)))
        first = args.pr_addr + POS_JOINT_FIRST_WORD - 1
        print(f"Will write %R{first}..%R{first + 11} (J1..J6, 12 words). The robot does not move.")
        if not args.yes and input("Type WRITE to continue: ").strip() != "WRITE":
            print("Cancelled, nothing written.")
            return 0

        try:
            write_words(client, first, struct.pack("<6f", *target))
            print("Write accepted by the controller.")
        except Exception as exc:
            # The request went out, so find out whether it landed anyway: read back on a new session
            # (after a bad reply the old one is not trusted).
            print(f"WRITE NOT CONFIRMED: {type(exc).__name__}: {exc}")
            client.close()
            client = SnpxClient(args.ip, args.port, timeout=3.0)
            client.connect()
            got = show_block(f"PR at %R{args.pr_addr} now   ", client.read_words(args.pr_addr, POS_BLOCK_WORDS))
            landed = all(abs(w - g) <= 0.001 for w, g in zip(target, got))
            print("The new angles ARE in the PR despite the reply." if landed
                  else "The PR is unchanged: the write did not land.")
            return 1

        after = client.read_words(args.pr_addr, POS_BLOCK_WORDS)
        got = show_block(f"PR at %R{args.pr_addr} after ", after)
        bad = [i for i, (w, g) in enumerate(zip(target, got), 1) if abs(w - g) > 0.001]
        if bad:
            print(f"MISMATCH on J{bad}: the write was accepted but did not land as expected.")
            return 1
        print("OK: read back matches. Now check on the pendant: DATA -> Position Reg -> PR[...] "
              "(REPRE -> Joint) shows the same six angles.")
        return 0
    except Exception as exc:
        print(f"FAILED: {type(exc).__name__}: {exc}")
        return 1
    finally:
        client.close()


if __name__ == "__main__":
    sys.exit(main())
