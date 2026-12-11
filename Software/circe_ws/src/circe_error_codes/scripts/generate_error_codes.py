#!/usr/bin/env python3
"""Generate the CIRCE error-code files from config/error_codes.yaml.

    python3 scripts/generate_error_codes.py          # rewrite the generated files
    python3 scripts/generate_error_codes.py --check  # exit 1 if any is out of date

Writes (all committed to git, so the Teensy build needs no ROS and no Python):
    circe_error_codes/codes.py               Python: health_monitor.py, teensy_bridge.py
    include/circe_error_codes/error_codes.h  C++: Teensy firmware
    README.md                                package readme + code reference table

Run from anywhere; paths are relative to this package. Needs PyYAML.
"""

import argparse
import re
import sys
from pathlib import Path

import yaml

PKG = Path(__file__).resolve().parent.parent
SOURCE = PKG / 'config' / 'error_codes.yaml'
PY_OUT = PKG / 'circe_error_codes' / 'codes.py'
H_OUT = PKG / 'include' / 'circe_error_codes' / 'error_codes.h'
MD_OUT = PKG / 'README.md'

SEVERITIES = ('OK', 'WARN', 'ERROR')
STATUSES = ('active', 'planned')
FIELDS = ('code', 'name', 'severity', 'status', 'summary', 'cause', 'check')
TEXT_FIELDS = ('summary', 'cause', 'check')
NAME_RE = re.compile(r'^[A-Z][A-Z0-9_]*$')

BANNER = ('GENERATED from config/error_codes.yaml by scripts/generate_error_codes.py. '
          'Do not edit; edit the YAML and regenerate.')


def hex_code(code):
    return f'0x{code:02X}'


def load(path=SOURCE):
    """Read and validate the table. Returns (subsystems, codes), codes sorted by number.
    Raises ValueError listing every problem found."""
    data = yaml.safe_load(Path(path).read_text())
    problems = []

    if not isinstance(data, dict):
        raise ValueError(f'{path}: expected "subsystems" and "codes" at the top level')

    subsystems = data.get('subsystems') or {}
    for key, label in subsystems.items():
        if not isinstance(key, int) or not 0 <= key <= 0xF:
            problems.append(f'subsystem key {key!r} must be one hex digit, 0x0-0xF')
        if not isinstance(label, str) or not label:
            problems.append(f'subsystem {key!r} needs a name')

    codes = data.get('codes') or []
    seen_codes, seen_names = {}, {}
    for i, entry in enumerate(codes):
        where = f'codes[{i}]'
        if not isinstance(entry, dict):
            problems.append(f'{where}: expected a mapping')
            continue
        where = f'codes[{i}] ({entry.get("name", "?")})'

        missing = [f for f in FIELDS if f not in entry]
        extra = [f for f in entry if f not in FIELDS]
        if missing:
            problems.append(f'{where}: missing {", ".join(missing)}')
        if extra:
            problems.append(f'{where}: unknown field(s) {", ".join(extra)}')
        if missing:
            continue

        code, name = entry['code'], entry['name']
        if not isinstance(code, int) or isinstance(code, bool) or not 0 <= code <= 0xFF:
            problems.append(f'{where}: code {code!r} must be a number 0x00-0xFF')
            continue
        if code >> 4 not in subsystems:
            problems.append(f'{where}: {hex_code(code)} is in subsystem 0x{code >> 4:X}, '
                            'which is not listed under subsystems')
        if code in seen_codes:
            problems.append(f'{where}: {hex_code(code)} already used by '
                            f'{seen_codes[code]}')
        seen_codes[code] = name

        if not isinstance(name, str) or not NAME_RE.match(name):
            problems.append(f'{where}: name must be UPPER_SNAKE_CASE')
        elif name in seen_names:
            problems.append(f'{where}: name already used by {hex_code(seen_names[name])}')
        seen_names[name] = code

        if entry['severity'] not in SEVERITIES:
            problems.append(f'{where}: severity must be one of {", ".join(SEVERITIES)}')
        if entry['status'] not in STATUSES:
            problems.append(f'{where}: status must be one of {", ".join(STATUSES)}')
        for field in TEXT_FIELDS:
            if not isinstance(entry[field], str):
                problems.append(f'{where}: {field} must be text (quote it)')

    if 0x00 not in seen_codes or seen_codes[0x00] != 'NONE':
        problems.append('code 0x00 must exist and be named NONE')
    elif next(e for e in codes if e.get('code') == 0x00)['severity'] != 'OK':
        problems.append('code 0x00 (NONE) must have severity OK')

    if problems:
        raise ValueError(f'{path}:\n  ' + '\n  '.join(problems))
    return subsystems, sorted(codes, key=lambda e: e['code'])


def render_python(subsystems, codes):
    lines = [
        f'# {BANNER}',
        '"""CIRCE error codes. Import from the package: from circe_error_codes import Code."""',
        '',
        'from enum import IntEnum',
        'from typing import NamedTuple',
        '',
        '',
        'class Code(IntEnum):',
        '    """One-byte error codes. The upper hex digit is the subsystem."""',
    ]
    lines += [f'    {e["name"]} = {hex_code(e["code"])}' for e in codes]
    lines += [
        '',
        '',
        'class Info(NamedTuple):',
        '    code: Code',
        '    name: str',
        '    subsystem: str',
        '    severity: str   # OK | WARN | ERROR',
        '    status: str     # active | planned',
        '    summary: str',
        '    cause: str',
        '    check: str',
        '',
        '',
        '# Upper hex digit -> subsystem name.',
        'SUBSYSTEMS = {',
    ]
    lines += [f'    0x{k:X}: {v!r},' for k, v in sorted(subsystems.items())]
    lines += ['}', '', 'INFO = {']
    for e in codes:
        lines.append(f'    Code.{e["name"]}: Info(')
        lines.append(f'        Code.{e["name"]}, {e["name"]!r}, '
                     f'{subsystems[e["code"] >> 4]!r}, {e["severity"]!r}, {e["status"]!r},')
        lines += [f'        {e[f]!r},' for f in TEXT_FIELDS]
        lines.append('    ),')
    lines += ['}', '']
    return '\n'.join(lines)


def render_header(subsystems, codes):
    width = max(len(e['name']) for e in codes) + len('CIRCE_ERR_')
    lines = [
        f'// {BANNER}',
        '//',
        '// CIRCE error codes for the Teensy firmware. Same numbers as the Pi side',
        '// (circe_error_codes Python module). Send the code as one byte.',
        '#pragma once',
        '',
        '#include <stdint.h>',
        '',
        '// Same values as diagnostic_msgs/DiagnosticStatus levels.',
        'enum CirceSeverity : uint8_t {',
        '  CIRCE_SEV_OK = 0,',
        '  CIRCE_SEV_WARN = 1,',
        '  CIRCE_SEV_ERROR = 2,',
        '};',
        '',
        '// Upper hex digit = subsystem:',
    ]
    lines += [f'//   0x{k:X}_  {v}' for k, v in sorted(subsystems.items())]
    lines += ['enum CirceErrorCode : uint8_t {']
    lines += [f'  {("CIRCE_ERR_" + e["name"]).ljust(width)} = {hex_code(e["code"])},'
              for e in codes]
    lines += [
        '};',
        '',
        '// Name for serial debug prints; "UNDEFINED" for a number not in the table.',
        'inline const char *circe_error_name(uint8_t code) {',
        '  switch (code) {',
    ]
    lines += [f'    case {hex_code(e["code"])}: return "{e["name"]}";' for e in codes]
    lines += [
        '    default: return "UNDEFINED";',
        '  }',
        '}',
        '',
        '// Severity the Pi reports this code at; ERROR for a number not in the table.',
        'inline CirceSeverity circe_error_severity(uint8_t code) {',
        '  switch (code) {',
    ]
    for severity in SEVERITIES[:-1]:
        lines += [f'    case {hex_code(e["code"])}:'
                  for e in codes if e['severity'] == severity]
        lines.append(f'      return CIRCE_SEV_{severity};')
    lines += [
        '    default: return CIRCE_SEV_ERROR;',
        '  }',
        '}',
        '',
    ]
    return '\n'.join(lines)


def _cell(text):
    return text.replace('|', '\\|').replace('\n', ' ') or '-'


README_INTRO = '''\
## 1. What the software does

Defines CIRCE's error codes: one-byte hex numbers (`0x00`-`0xFF`) that name every fault
the rover can report. The upper hex digit is the subsystem, so `0x1_` is always the
lidar and `0x8_` is always safety.

`config/error_codes.yaml` is the only place codes are defined. A generator turns it into:

| File | Used by |
|---|---|
| `circe_error_codes/codes.py` | Python nodes (`circe_diagnostics/health_monitor.py`) |
| `include/circe_error_codes/error_codes.h` | Teensy firmware and any C++ code |
| `README.md` (this file) | people: the code reference below |

`circe_health_monitor` (in `circe_diagnostics`) puts a code on every status it publishes.
In `rqt_robot_monitor` a fault reads `[0x14] no messages on /scan_raw`, and each status
has `Error code` and `Error name` fields. The code's severity in the YAML sets the
status level (OK / WARN / ERROR).

## 2. Dependencies

- ROS 2 Jazzy with `ament_cmake` and `ament_cmake_python` (to build and install).
- Python 3 standard library only, for the installed `circe_error_codes` module.
- PyYAML (`python3-yaml`), only to run the generator.

The C++ header needs only `<stdint.h>`, so the Teensy build (PlatformIO) needs no ROS.

## 3. How to install

From the workspace root (`~/circe_ws`):

```bash
rosdep install --from-paths src/circe_error_codes --ignore-src -y
colcon build --packages-select circe_error_codes circe_diagnostics
source install/setup.bash
```

Build `circe_error_codes` before `circe_diagnostics`, which imports it. colcon does this
automatically because `circe_diagnostics` lists it as a dependency.

## 4. How to run / use

**Read a code.** Find it in the tables below, or from a terminal:

```bash
python3 -c "from circe_error_codes import info; print(info(0x14))"
```

**See codes live.** Start the rover bringup (diagnostics start with it), then:

```bash
ros2 run rqt_robot_monitor rqt_robot_monitor   # tree view
ros2 topic echo /diagnostics_agg               # text, works over SSH
```

**Read a run's log.** Each run of `circe_health_monitor` writes one double-spaced file to
`error_code_logs/`, named for its start time (`2026-11-08_18-20-05.log`). Each entry has
the time, code, what it means, its likely cause and what to check. A code is written when
it appears and marked `CLEARED` when it goes away; stable and connected codes are not
logged. The folder is set by `error_log_dir`
in `circe_diagnostics/config/health_monitor.yaml` (empty turns the log off). Old logs are
not deleted automatically.

**Add or change a code.**

1. Edit `config/error_codes.yaml`. Never reuse a number for a different meaning.
2. Regenerate: `python3 scripts/generate_error_codes.py` (it stops and lists the
   problems if the table has a duplicate or a bad entry).
3. Rebuild, and commit the YAML together with the three generated files.

**Use a code in Python:**

```python
from circe_error_codes import Code, INFO, hex_str
code = Code.LIDAR_RAW_NO_DATA     # 0x14
hex_str(code), INFO[code].severity  # ('0x14', 'ERROR')
```

**Use a code on the Teensy.** Add `-I ../circe_error_codes/include` to `build_flags` in
`circe_teensy/platformio.ini`, then:

```cpp
#include "circe_error_codes/error_codes.h"
uint8_t code = CIRCE_ERR_ESTOP_PRESSED;            // 0x80, send as one byte
Serial.println(circe_error_name(code));            // "ESTOP_PRESSED"
```

**Health-check codes.** Each rate check in `circe_diagnostics/config/health_monitor.yaml`
has a `code_prefix`; `PREFIX_RATE_LOW` or `PREFIX_NO_DATA` must exist here, and
`PREFIX_STABLE` is optional. A missing prefix shows up as `[0x01] misconfigured`.

**Teensy codes.** Start `teensy_bridge.py`, then add `use_teensy:=true` to the bringup.
'''


def render_markdown(subsystems, codes):
    active = sum(e['status'] == 'active' for e in codes)
    lines = [
        '# circe_error_codes',
        '',
        f'<!-- {BANNER} -->',
        '',
        README_INTRO,
        '## Code reference',
        '',
        f'{len(codes)} codes: {active} **active** (reported today), '
        f'{len(codes) - active} **planned** (defined, waiting on hardware or new checks).',
        '',
        '| Range | Subsystem |',
        '|---|---|',
    ]
    lines += [f'| `0x{k:X}_` | {v} |' for k, v in sorted(subsystems.items())]
    for key, label in sorted(subsystems.items()):
        group = [e for e in codes if e['code'] >> 4 == key]
        if not group:
            continue
        lines += [
            '',
            f'### `0x{key:X}_` {label}',
            '',
            '| Code | Name | Severity | Status | Meaning | Likely cause | What to check |',
            '|---|---|---|---|---|---|---|',
        ]
        lines += [
            f'| `{hex_code(e["code"])}` | `{e["name"]}` | {e["severity"]} | {e["status"]} '
            f'| {_cell(e["summary"])} | {_cell(e["cause"])} | {_cell(e["check"])} |'
            for e in group
        ]
    lines.append('')
    return '\n'.join(lines)


def outputs(path=SOURCE):
    subsystems, codes = load(path)
    return {
        PY_OUT: render_python(subsystems, codes),
        H_OUT: render_header(subsystems, codes),
        MD_OUT: render_markdown(subsystems, codes),
    }


def stale(path=SOURCE):
    """Generated files that don't match the YAML."""
    return [out for out, text in outputs(path).items()
            if not out.exists() or out.read_text() != text]


def main():
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument('--check', action='store_true',
                        help='only check the generated files are up to date')
    args = parser.parse_args()

    try:
        files = outputs()
    except ValueError as exc:
        print(f'error: {exc}', file=sys.stderr)
        return 2

    if args.check:
        bad = stale()
        for out in bad:
            print(f'out of date: {out.relative_to(PKG)}', file=sys.stderr)
        if bad:
            print('run: python3 scripts/generate_error_codes.py', file=sys.stderr)
        return 1 if bad else 0

    for out, text in files.items():
        out.parent.mkdir(parents=True, exist_ok=True)
        out.write_text(text)
        print(f'wrote {out.relative_to(PKG)}')
    return 0


if __name__ == '__main__':
    sys.exit(main())
