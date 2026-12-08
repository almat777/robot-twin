"""Robot alarms from the FANUC controller's own web server. READ ONLY (HTTP GET).

The controller serves its alarm lists as text files wrapped in an HTML page:
    http://<robot>/MD/ERRACT.LS   active alarms
    http://<robot>/MD/ERRALL.LS   alarm history, last 100 entries, newest first
The text sits between <XMP> and </XMP>. One alarm per line, fields separated by '"':
    22997" 08-DEC-26 19:43:50 " SRVO-003 Deadman switch released   " <cause> " SERVO   00110110" act"
    seq      date and time        code and message                    cause     severity, bits   active
Format seen on an R-30iB Plus, V9.40P, 08.12.2026. Times are the controller's clock, as on the pendant.
"""
import asyncio
import logging
import re
import time
import urllib.request

log = logging.getLogger("robot_twin.alarms")

_XMP = re.compile(r"<XMP>(.*?)</XMP>", re.S | re.I)
_HEAD = re.compile(r"\s(\d{2}-[A-Z]{3}-\d{2} \d{2}:\d{2}:\d{2})\s*$")
_CODE = re.compile(r"^([A-Z0-9]{2,5}-\d{3})\s+(.*)$")
# The proxy settings of the host are never used: the robot is on the local cell network.
_OPENER = urllib.request.build_opener(urllib.request.ProxyHandler({}))


def parse_alarm_list(page: str) -> dict:
    """Parse ERRACT.LS / ERRALL.LS. Returns {"robot_time": str | None, "alarms": [...]}."""
    m = _XMP.search(page)
    if not m:
        raise ValueError("no <XMP> block in the alarm page")
    lines = m.group(1).splitlines()
    robot_time, alarms = None, []
    for line in lines:
        if robot_time is None and ".LS" in line:
            h = _HEAD.search(line)
            robot_time = h.group(1) if h else None
            continue
        parts = line.split('"')
        if len(parts) < 5 or not parts[0].strip().isdigit():
            continue
        text = parts[2].strip()
        cm = _CODE.match(text)
        sev_bits = parts[4].split()
        severity = sev_bits[0] if len(sev_bits) == 2 else ""
        alarms.append({
            "seq": int(parts[0].strip()),
            "time": parts[1].strip(),
            "code": cm.group(1) if cm else "",
            "message": cm.group(2).strip() if cm else text,
            "cause": parts[3].strip(),
            "severity": severity,
            "active": len(parts) > 5 and parts[5].strip() == "act",
            "reset": text.replace(" ", "") == "RESET",
        })
    return {"robot_time": robot_time, "alarms": alarms}


class AlarmReader:
    """Polls the two alarm lists every `period_s` seconds; keeps the last good result."""

    def __init__(self, ip: str, period_s: float = 5.0, timeout_s: float = 10.0):
        self.ip, self.period_s, self.timeout_s = ip, period_s, timeout_s
        self.state = {"enabled": bool(ip), "online": False, "t": None, "robot_time": None,
                      "active": [], "history": [], "error": None if ip else "ROBOT_IP is not set"}

    def _get(self, name: str) -> str:
        url = f"http://{self.ip}/MD/{name}"
        with _OPENER.open(url, timeout=self.timeout_s) as resp:
            return resp.read().decode("latin-1")

    def _fetch(self) -> dict:
        active = parse_alarm_list(self._get("ERRACT.LS"))
        for alarm in active["alarms"]:
            alarm["active"] = True  # every line of ERRACT.LS is active; it has no "act" mark
        history = parse_alarm_list(self._get("ERRALL.LS"))
        return {"active": active["alarms"], "history": history["alarms"],
                "robot_time": active["robot_time"] or history["robot_time"]}

    async def run(self) -> None:
        if not self.ip:
            return
        was_online = None
        while True:
            try:
                result = await asyncio.to_thread(self._fetch)
                self.state.update(result, online=True, t=time.time(), error=None)
                if was_online is not True:
                    log.info("Alarm lists online (http://%s/MD/ERRALL.LS)", self.ip)
                was_online = True
            except Exception as exc:
                self.state.update(online=False, error=f"{type(exc).__name__}: {exc}")
                if was_online is not False:
                    log.warning("Alarm lists offline: %s (retry every %.0f s)",
                                self.state["error"], self.period_s)
                was_online = False
            await asyncio.sleep(self.period_s)
