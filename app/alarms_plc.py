"""Robot alarms from the PLC (S7, port 102). READ ONLY (db_read).

For a line where the PC cannot reach the robot network: the robot publishes the pendant alarm
code on PROFINET, FB_RobotAlarm in the PLC decodes it and copies the result into DB_RobotAlarm
(standard access). See From_Zero_1200/alarm/README_alarm.md and RobotAlarm.scl, UDT "Alarm_Out".

DB_RobotAlarm layout (418 bytes, big-endian):
    0.0 CommOk  0.1 Active  0.2 CodeMissing
    2  AlarmId DInt   6  LastId DInt   10 Seq UDInt   14 Count Int   16 WrIdx Int
    18 Hist[0..19], 20 bytes each: Seq UDInt, Id DInt, DTL (Year UInt, Month, Day, Weekday,
       Hour, Minute, Second USInt, Nanosecond UDInt)
Id = facility * 1000 + number (11003 = SRVO-003); Id 0 = FAULT was set but no code arrived.
The PLC only knows the code: the message text comes from ALARM_TEXTS (JSON, code -> text) if set.
Severity is not transmitted; every entry is shown as FAULT (UOP FAULT was set). Times are the PLC's local clock.

The state has the same shape as AlarmReader (alarms.py), so /api/alarms and the page do not change.
"""
import asyncio
import json
import logging
import struct
import time
from pathlib import Path

log = logging.getLogger("robot_twin.alarms_plc")

DB_LEN = 418
HEAD = struct.Struct(">BxiiIhh")        # flags, AlarmId, LastId, Seq, Count, WrIdx = 18 bytes
ENTRY = struct.Struct(">IiHBBBBBBI")    # Seq, Id, DTL = 20 bytes
HIST_START, HIST_LEN = 18, 20
READ_TIMEOUT_S = 3.0
_MONTHS = "JAN FEB MAR APR MAY JUN JUL AUG SEP OCT NOV DEC".split()

# FANUC facility ids (R-30iB Plus error code manual, table 1-8), as in README_alarm.md
FACILITIES = {
    0: "OS", 1: "SRIO", 2: "FILE", 3: "PROG", 4: "COND", 7: "MEMO", 9: "TPIF", 11: "SRVO",
    12: "INTP", 13: "PRIO", 15: "MOTN", 16: "VARS", 19: "JOG", 23: "SPOT", 24: "SYST",
    26: "PALT", 33: "DICT", 53: "ARC", 57: "MACR", 67: "HOST", 76: "DNET", 117: "CVIS",
}
NO_CODE_TEXT = "FAULT без кода: робот не передал номер аварии"


def code_of(alarm_id: int) -> str:
    """11003 -> 'SRVO-003'. Unknown facility -> 'F<id>-<num>'."""
    fac, num = divmod(alarm_id, 1000)
    return f"{FACILITIES.get(fac, f'F{fac}')}-{num:03d}"


def _fmt_time(year, month, day, hour, minute, second) -> str:
    """Same look as the robot's own list: 08-DEC-26 19:43:50."""
    if not 1 <= month <= 12:
        return ""
    return f"{day:02d}-{_MONTHS[month - 1]}-{year % 100:02d} {hour:02d}:{minute:02d}:{second:02d}"


def load_texts(path: str) -> dict:
    """Optional JSON {"SRVO-003": "Deadman switch released", ...}. Missing or bad file -> {}."""
    if not path:
        return {}
    try:
        data = json.loads(Path(path).read_text(encoding="utf-8"))
        return {str(k).strip().upper(): str(v) for k, v in data.items()}
    except Exception as exc:
        log.warning("ALARM_TEXTS %s not used: %s: %s", path, type(exc).__name__, exc)
        return {}


def _item(alarm_id: int, seq: int, when: str, active: bool, texts: dict) -> dict:
    code = code_of(alarm_id) if alarm_id else ""
    return {"seq": seq, "time": when, "code": code,
            "message": texts.get(code, "") if alarm_id else NO_CODE_TEXT,
            "cause": "", "severity": "FAULT", "active": active, "reset": False}


def parse_db(data: bytes, texts: dict | None = None) -> dict:
    """Decode DB_RobotAlarm. Returns the fields of AlarmReader.state plus 'comm_ok'."""
    texts = texts or {}
    if len(data) < DB_LEN:
        raise ValueError(f"DB_RobotAlarm too short: {len(data)} of {DB_LEN} bytes")
    flags, alarm_id, _last_id, _seq, count, _wr = HEAD.unpack_from(data, 0)
    comm_ok, active, missing = bool(flags & 1), bool(flags & 2), bool(flags & 4)

    history = []
    for i in range(20):
        seq, hid, year, month, day, _wd, hour, minute, second, _ns = \
            ENTRY.unpack_from(data, HIST_START + HIST_LEN * i)
        if seq == 0:
            continue  # empty slot
        history.append(_item(hid, seq, _fmt_time(year, month, day, hour, minute, second), False, texts))
    history.sort(key=lambda a: a["seq"], reverse=True)  # newest first, like ERRALL.LS

    current = []
    if comm_ok and active:
        if alarm_id:
            item = _item(alarm_id, 0, "", True, texts)
        elif missing:
            item = _item(0, 0, "", True, texts)
        else:
            item = None  # FAULT just came on, the code is still settling
        if item:
            # time and seq of the newest matching history entry, if there is one
            match = next((h for h in history if h["code"] == item["code"]), None)
            if match:
                item.update(seq=match["seq"], time=match["time"])
                match["active"] = True
            current.append(item)
    return {"active": current, "history": history, "robot_time": None, "comm_ok": comm_ok,
            "count": count}


class PlcAlarmReader:
    """Polls DB_RobotAlarm every `period_s` seconds over its own S7 connection; keeps the last good result."""

    def __init__(self, ip: str, rack: int, slot: int, db_number: int, period_s: float = 2.0,
                 texts_path: str = ""):
        self.ip, self.rack, self.slot, self.db = ip, rack, slot, db_number
        self.period_s = period_s
        self.texts = load_texts(texts_path)
        self.state = {"enabled": bool(ip), "source": f"plc DB{db_number}", "online": False, "t": None,
                      "robot_time": None, "active": [], "history": [],
                      "error": None if ip else "PLC_IP is not set"}

    async def _read(self, client) -> bytes:
        return bytes(await asyncio.wait_for(asyncio.to_thread(client.db_read, self.db, 0, DB_LEN),
                                            READ_TIMEOUT_S))

    async def run(self) -> None:
        if not self.ip:
            return
        from snap7.client import Client

        was_online = None
        while True:
            client = Client()
            try:
                await asyncio.wait_for(asyncio.to_thread(client.connect, self.ip, self.rack, self.slot),
                                       READ_TIMEOUT_S * 2)
                while True:
                    result = parse_db(await self._read(client), self.texts)
                    comm_ok = result.pop("comm_ok")
                    result.pop("count")
                    error = None if comm_ok else "Нет связи ПЛК с роботом (BitLife не меняется)"
                    self.state.update(result, online=True, t=time.time(), error=error)
                    if was_online is not True:
                        log.info("Alarms online from PLC %s DB%s", self.ip, self.db)
                    was_online = True
                    await asyncio.sleep(self.period_s)
            except asyncio.CancelledError:
                raise
            except Exception as exc:  # PLC unreachable, PUT/GET off, DB missing/optimized/too short
                self.state.update(online=False, error=f"DB{self.db}: {type(exc).__name__}: {exc}")
                if was_online is not False:
                    log.warning("Alarms from PLC offline: %s (retry every %.0f s)",
                                self.state["error"], self.period_s)
                was_online = False
            finally:
                try:
                    client.disconnect()
                except Exception:
                    pass
            await asyncio.sleep(self.period_s)
