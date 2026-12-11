"""
Turn /diagnostics into the list of CIRCE error codes that are active right now.

circe_diagnostics' health monitor puts an "Error code" value on every status it
publishes (health_monitor.py `_report`). This keeps the latest status per check and
lists the ones that are at WARN or above. Statuses without a code (third-party nodes)
are skipped here; they still count toward the aggregator's overall level.
"""

import re
import time
from typing import NamedTuple

OK, WARN, ERROR, STALE = 0, 1, 2, 3      # diagnostic_msgs/DiagnosticStatus levels
_RANK = {ERROR: 3, STALE: 2, WARN: 1}   # worst first

GPS_SUBSYSTEM = 0xB

_CODE_PREFIX = re.compile(r'^\[0x[0-9A-Fa-f]+\]\s*')
_SOURCE_PREFIX = 'circe_health_monitor: '


class ActiveError(NamedTuple):
    code: int
    name: str
    severity: int       # WARN | ERROR | STALE
    source: str
    message: str
    since: float        # when this check started reporting this code


def code_name(code):
    """Registry name for a code, or 'UNKNOWN_0xNN' if circe_error_codes does not list it."""
    try:
        from circe_error_codes import info
        return info(code).name
    except Exception:                                   # noqa: BLE001
        return f'UNKNOWN_0x{int(code):02X}'


def level_int(level):
    """Return a DiagnosticStatus.level as an int (rclpy hands it over as a byte)."""
    if isinstance(level, (bytes, bytearray)):
        return level[0] if level else OK
    return int(level)


class ErrorTracker:

    def __init__(self, timeout_s=5.0, clock=time.monotonic):
        self._timeout = timeout_s
        self._clock = clock
        self._by_source = {}        # status name -> (ActiveError or None, last update)

    def update(self, name, level, message, values):
        """Record one DiagnosticStatus. `values` is its key/value list as a dict."""
        text = values.get('Error code')
        if text is None:
            return
        try:
            code = int(str(text), 16)
        except ValueError:
            return
        now = self._clock()
        level = level_int(level)
        if code == 0 or level not in _RANK:
            self._by_source[name] = (None, now)
            return
        previous = self._by_source.get(name, (None, 0.0))[0]
        since = previous.since if previous is not None and previous.code == code else now
        source = name[len(_SOURCE_PREFIX):] if name.startswith(_SOURCE_PREFIX) else name
        self._by_source[name] = (ActiveError(
            code=code,
            name=values.get('Error name') or code_name(code),
            severity=level,
            source=source,
            message=_CODE_PREFIX.sub('', message or ''),
            since=since), now)

    def active(self, gps_enabled=True):
        """
        Return the active errors, worst first, then newest first.

        A check that stopped reporting is dropped after the timeout. GPS codes are left
        out when the GPS switch is off for this run.
        """
        now = self._clock()
        for name in [n for n, (_, t) in self._by_source.items() if now - t > self._timeout]:
            del self._by_source[name]
        errors = [e for e, _ in self._by_source.values()
                  if e is not None and (gps_enabled or e.code >> 4 != GPS_SUBSYSTEM)]
        errors.sort(key=lambda e: (-_RANK[e.severity], -e.since, e.code))
        return tuple(errors)
