"""One readable log file per run of the error codes that were reported."""

from datetime import datetime
from pathlib import Path
import sys

from .codes import Code, INFO


def _now():
    return f'{datetime.now():%Y-%m-%d %H:%M:%S}'


class RunLog:
    """Double-spaced log named for the run's start time, e.g. 2026-11-08_18-20-05.log.

    Writes only when a source's code changes, so a status repeated every second is one
    entry. Does nothing until start() is called.
    """

    def __init__(self):
        self.path = None
        self._file = None
        self._codes = {}    # source -> its last code

    def start(self, directory):
        """Start this run's file in directory. OSError if it cannot be created."""
        directory = Path(directory).expanduser()
        directory.mkdir(parents=True, exist_ok=True)
        self.path = directory / f'{datetime.now():%Y-%m-%d_%H-%M-%S}.log'
        self._file = self.path.open('a')
        self._write(['CIRCE error code log', f'Run started: {_now()}'])

    def record(self, source, code, message):
        """Note the code a source (e.g. 'Lidar raw scan') is reporting now."""
        code = Code(code)
        last = self._codes.get(source, Code.NONE)
        if self._file is None or code == last:
            return
        self._codes[source] = code

        info = INFO[code]
        if info.severity == 'OK':
            # Stable and connected are not errors: only the end of a fault is logged.
            if INFO[last].severity != 'OK':
                self._write([f'{_now()}  CLEARED  0x{last:02X} {last.name}  ({source})',
                             f'Now: {message}'])
            return
        self._write([f'{_now()}  {info.severity}  0x{code:02X} {info.name}  ({source})',
                     f'Status: {message}',
                     f'Meaning: {info.summary}',
                     f'Likely cause: {info.cause}',
                     f'What to check: {info.check}'])

    def close(self):
        """End the run's file."""
        if self._file is not None:
            self._write([f'Run ended: {_now()}'])
        if self._file is not None:
            self._file.close()
            self._file = None

    def _write(self, lines):
        """Write one entry, flushed so it survives a crash or power loss."""
        try:
            self._file.write('\n\n'.join(lines) + '\n\n\n')
            self._file.flush()
        except OSError as exc:
            # A full disk must not take the health monitor down with it.
            print(f'circe_error_codes: stopped writing {self.path}: {exc}', file=sys.stderr)
            self._file = None
