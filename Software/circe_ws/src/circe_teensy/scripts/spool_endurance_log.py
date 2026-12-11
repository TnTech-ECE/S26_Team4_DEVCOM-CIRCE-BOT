#!/usr/bin/env python3
"""Log a spool endurance run from the spool_diag firmware (ENDURANCE mode) to a CSV.

    pio run -e spool_diag -t upload                 # flash the diagnostic first
    python3 scripts/spool_endurance_log.py           # then type commands + Enter:

      e          run at 163 motor rpm (0.76 m/s on the full 178 mm spool, 2:1 gear)
      e<rpm>     run at / change to that motor rpm, e.g. e251
      k          switch the step tick 50 kHz <-> 100 kHz
      d          reverse (ramp to 0, flip, ramp up)
      s          ramp down and release the motor
      # text     a note in the CSV (not sent), e.g. "# motor 55 C by IR" or "# buzzing"
      Ctrl-C     sends s, then quits

The CSV (default ~/circe_logs/spool_endurance_<time>.csv) has the Pi's clock time plus each
1 s "END," line: target/commanded/encoder rpm, encoder/commanded ratio, missed steps since
the run started (or since the last reverse), Teensy CPU temperature, state.
Afterwards restore the rover firmware:  pio run -t upload
"""

import argparse
import csv
import datetime
import os
import sys
import threading
import time

import serial

FIELDS = ['pi_time', 't_s', 'tick_hz', 'dir', 'target_rpm', 'cmd_rpm', 'enc_rpm', 'ratio',
          'pulses', 'enc_counts', 'missed_steps', 'cpu_c', 'state', 'note']


def main():
    ap = argparse.ArgumentParser(description=__doc__.split('\n\n')[0])
    ap.add_argument('--port', default='/dev/teensy')
    stamp = datetime.datetime.now().strftime('%Y%m%d_%H%M%S')
    ap.add_argument('--out', default=f'~/circe_logs/spool_endurance_{stamp}.csv')
    args = ap.parse_args()

    out = os.path.expanduser(args.out)
    os.makedirs(os.path.dirname(out), exist_ok=True)
    ser = serial.Serial(args.port, 115200, timeout=0.5)
    f = open(out, 'w', newline='')
    w = csv.writer(f)
    w.writerow(FIELDS)
    lock = threading.Lock()
    stop = threading.Event()

    def row(values, note=''):
        with lock:
            w.writerow([datetime.datetime.now().isoformat(timespec='milliseconds'), *values, note])
            f.flush()

    def reader():
        buf = b''
        while not stop.is_set():
            try:
                buf += ser.read(512)
            except serial.SerialException as exc:
                print(f'serial error: {exc}')
                stop.set()
                return
            while b'\n' in buf:
                line, buf = buf.split(b'\n', 1)
                text = line.decode('utf-8', 'replace').strip()
                if text.startswith('END,t_s'):
                    continue
                if text.startswith('END,'):
                    v = text.split(',')[1:]
                    if len(v) == len(FIELDS) - 2:
                        row(v)
                        t, tick, d, tgt, cmd, enc, ratio, _, _, missed, cpu, state = v
                        print(f'{float(t):7.0f} s  {state:8s} tick {int(tick) // 1000:3d}k  DIR {d:4s}'
                              f'  rpm cmd {cmd:>6s} enc {enc:>6s} ({float(ratio) * 100:5.1f}%)'
                              f'  missed {missed:>7s} steps  cpu {cpu} C')
                        continue
                if text.startswith('#') or 'ENDURANCE' in text:
                    row([''] * (len(FIELDS) - 2), text)
                if text.startswith('t=') or text.startswith('SLOW'):
                    continue  # the diagnostic's other modes; not logged
                print(text)

    th = threading.Thread(target=reader, daemon=True)
    th.start()
    print(f'logging to {out}. Type e + Enter to start (163 rpm), s to stop, # for a note.')
    try:
        for line in sys.stdin:
            line = line.strip()
            if not line:
                continue
            if line.startswith('#'):
                row([''] * (len(FIELDS) - 2), 'NOTE ' + line[1:].strip())
                print('  noted')
                continue
            ser.write((line + '\n').encode())
    except KeyboardInterrupt:
        pass
    finally:
        try:
            ser.write(b's\n')  # ramp down and release
            time.sleep(1.5)
        except serial.SerialException:
            pass
        stop.set()
        th.join(timeout=2)
        ser.close()
        f.close()
        print(f'\nsaved {out}')


if __name__ == '__main__':
    sys.exit(main())
