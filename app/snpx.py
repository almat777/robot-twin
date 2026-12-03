"""Minimal READ-ONLY client for the FANUC "HMI Device (SNPX)" option (R553).

The robot controller answers GE SRTP frames on TCP port 18245. This module can only do two
things: open a session and read words of the %R area. There is no write function here.

What %R holds is decided on the robot by the system variable $SNPX_ASG (80 slots: $ADDRESS,
$SIZE, $VAR_NAME, $MULTIPLY). With $VAR_NAME = POS[G1:0] and $MULTIPLY = 0 a slot of 50 words
is the current position, words 27..38 are J1..J6 as six float32 (low word first).

The frame layout follows public descriptions of the protocol (wire captures of a commercial
GE Ethernet driver talking to a FANUC controller, collected in github.com/eponce00/fanuc-snpx,
docs/PROTOCOL.md). It is not an official FANUC specification.
"""
import socket
import struct

SNPX_PORT = 18245
HEADER_LEN = 56

_SERVICE_READ_SYSTEM_MEMORY = 0x04
_SEGMENT_R_WORDS = 0x08          # %R, addressed in 16-bit words
_MSG_SHORT_REQUEST = 0xC0
_MSG_SHORT_REPLY = 0xD4          # up to 6 data bytes inside the header, bytes 44..49
_MSG_EXTENDED_REPLY = 0x94       # data follows the header
_MSG_ERROR_REPLY = 0xD1
MAX_READ_WORDS = 512             # one request; this program reads far less


class SnpxError(Exception):
    """The robot answered something this client does not accept, or refused the request."""


class SnpxClient:
    """One TCP connection = one session. Not thread-safe: one request at a time."""

    def __init__(self, host: str, port: int = SNPX_PORT, timeout: float = 2.0):
        self.host, self.port, self.timeout = host, port, timeout
        self._sock = None
        self._seq = 0

    def connect(self) -> None:
        sock = socket.create_connection((self.host, self.port), timeout=self.timeout)
        try:
            sock.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
            sock.sendall(bytes(HEADER_LEN))  # session start: 56 zero bytes
            reply = self._recv_exact(sock, HEADER_LEN)
            if reply[0] != 0x01:
                raise SnpxError(f"unexpected answer to the session start: {reply[:16].hex()}")
        except Exception:
            sock.close()
            raise
        self._sock, self._seq = sock, 0
        try:
            # The first request of a session is only acknowledged: the controller answers it with
            # a short reply that carries no data (seen on an R-30iB Plus, V9.40, 03.12.2026).
            # Spend one read of %R1 on it, so every later read returns data.
            self._exchange(1, 1)
        except Exception:
            self.close()
            raise

    def close(self) -> None:
        sock, self._sock = self._sock, None
        if sock is not None:
            try:
                sock.close()
            except OSError:
                pass

    def read_words(self, address: int, count: int) -> bytes:
        """Read `count` words starting at %R<address> (1-based). Returns 2 * count bytes."""
        if self._sock is None:
            raise SnpxError("not connected")
        if not 1 <= count <= MAX_READ_WORDS or not 1 <= address <= 65535 - count:
            raise ValueError(f"bad %R range: address {address}, count {count}")
        reply, body = self._exchange(address, count)
        kind, want = reply[31], 2 * count
        if kind == _MSG_EXTENDED_REPLY:
            if len(body) != want:
                raise SnpxError(f"asked for {want} bytes, the robot sent {len(body)}")
            return body
        if kind == _MSG_SHORT_REPLY and not body and want <= 6:
            return bytes(reply[44:44 + want])
        raise SnpxError(f"unexpected reply type {kind:02X}, text length {len(body)}")

    def _exchange(self, address: int, count: int):
        """Send one read request (service 0x04, %R words) and return (reply header, data after it)."""
        self._seq = self._seq % 255 + 1
        head = bytearray(HEADER_LEN)
        head[0] = 0x02                    # request
        head[2] = self._seq               # echoed by the robot
        head[9] = head[17] = 0x01
        head[30] = 0x06
        head[31] = _MSG_SHORT_REQUEST
        head[36:40] = b"\x10\x0e\x00\x00"  # mailbox destination
        head[40] = head[41] = 0x01        # packet 1 of 1
        head[42] = _SERVICE_READ_SYSTEM_MEMORY
        head[43] = _SEGMENT_R_WORDS
        struct.pack_into("<HH", head, 44, address - 1, count)
        self._sock.sendall(head)

        reply = self._recv_exact(self._sock, HEADER_LEN)
        if reply[0] != 0x03 or reply[2] != self._seq:
            raise SnpxError(f"unexpected reply header: {reply.hex()}")
        text_len = struct.unpack_from("<H", reply, 4)[0]
        if text_len > 2 * MAX_READ_WORDS:
            raise SnpxError(f"unexpected reply header: {reply.hex()}")
        body = self._recv_exact(self._sock, text_len) if text_len else b""
        if reply[31] == _MSG_ERROR_REPLY:
            raise SnpxError(f"the robot refused the read of %R{address} x {count} words "
                            f"(status {reply[42]:02X} {reply[43]:02X})")
        return reply, body

    @staticmethod
    def _recv_exact(sock: socket.socket, n: int) -> bytes:
        chunks, left = [], n
        while left:
            chunk = sock.recv(left)
            if not chunk:
                raise ConnectionError("the robot closed the SNPX connection")
            chunks.append(chunk)
            left -= len(chunk)
        return b"".join(chunks)


# Layout of a 50-word position block ($VAR_NAME POS[...] or PR[...]), 1-based word numbers.
POS_BLOCK_WORDS = 50
POS_JOINT_FIRST_WORD = 27   # J1; J1..J9 take words 27..44, two words each
POS_VALIDJ_WORD = 45        # not zero when the joint values are valid


def read_joints_deg(client: SnpxClient, pos_address: int) -> list:
    """J1..J6 in degrees from a POS[G1:0] block that starts at %R<pos_address>.

    Raises SnpxError when the whole joint part reads as zeros with VALIDJ = 0: that is what an
    address without a $SNPX_ASG entry looks like, not a robot standing at zero.
    """
    first = pos_address + POS_JOINT_FIRST_WORD - 1
    data = client.read_words(first, POS_VALIDJ_WORD - POS_JOINT_FIRST_WORD + 1)
    if not any(data):
        raise SnpxError(f"%R{first}..%R{pos_address + POS_VALIDJ_WORD - 1} read as zeros: "
                        f"no $SNPX_ASG slot with POS[G1:0] at %R{pos_address}?")
    return list(struct.unpack_from("<6f", data, 0))
