#!/usr/bin/env python3
"""
ping_logger.py - logs latency and packet loss of the hardwired communication to a CSV after a certain time period.

Independent of CirceSoft/CirceBot (uses the operating system's ping), so it measures the cable itself and
keeps logging while the app is down.  The app's own numbers (RTT through the WebSocket, sequence-number
loss) are in link_stats.csv, written by circesoft_comm.py.

    python ping_logger.py 192.168.1.20                      # Pi's address, one row per minute
    python ping_logger.py 192.168.1.20 --interval 10 --count 20 --out ping_log.csv

Each row: a burst of --count pings (one per second by default) -> min/avg/max RTT and % lost.
A burst that gets no replies is logged as 100 % loss with empty RTT cells.  Ctrl-C to stop.
Note: Windows ping reports whole milliseconds only (replies under 1 ms count as 0).
"""
import argparse
import csv
import os
import platform
import re
import subprocess
import time

WIN = platform.system() == "Windows"


def run_ping(host, count, timeout_s):
    if WIN:
        cmd = ["ping", "-n", str(count), "-w", str(int(timeout_s * 1000)), host]
    else:
        cmd = ["ping", "-c", str(count), "-W", str(max(1, int(timeout_s))), "-i", "1", host]
    try:
        out = subprocess.run(cmd, capture_output=True, text=True, timeout=count * (timeout_s + 1) + 10).stdout
    except subprocess.TimeoutExpired:
        out = ""
    return parse(out, count)


def parse(out, count):
    """-> (sent, received, loss_pct, min_ms, avg_ms, max_ms); RTTs are None when nothing came back."""
    # RTT of each reply: "time=0.41 ms" (Linux/macOS), "time=1ms" / "time<1ms" (Windows, any language's wording)
    times = [float(t) for t in re.findall(r"time[=<]\s*([\d.]+)\s*ms", out, re.I)]
    received = len(times)
    # Windows also prints "Destination host unreachable" as a reply line; those have no time=, so they count as lost.
    sent = count
    loss = 100.0 * (sent - received) / sent if sent else 100.0
    if not times:
        return sent, 0, 100.0, None, None, None
    return sent, received, loss, min(times), sum(times) / len(times), max(times)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("host", help="address to ping, e.g. the Raspberry Pi's Ethernet IP")
    ap.add_argument("--interval", type=float, default=60.0, help="seconds between rows (default 60)")
    ap.add_argument("--count", type=int, default=10, help="pings per row (default 10; must fit in --interval)")
    ap.add_argument("--timeout", type=float, default=1.0, help="seconds to wait for each reply")
    ap.add_argument("--out", default="ping_log.csv")
    a = ap.parse_args()
    if a.count + 1 > a.interval:
        ap.error("--count pings take about --count seconds; use a larger --interval or a smaller --count")

    new = not os.path.exists(a.out) or os.path.getsize(a.out) == 0
    with open(a.out, "a", newline="", encoding="utf-8") as fh:
        w = csv.writer(fh)
        if new:
            w.writerow(["time_iso", "unix_s", "host", "sent", "received", "loss_pct", "rtt_min_ms", "rtt_avg_ms", "rtt_max_ms"])
        nxt = time.monotonic()
        print("Pinging %s: %d pings every %g s -> %s  (Ctrl-C to stop)" % (a.host, a.count, a.interval, a.out))
        try:
            while True:
                now = time.time()
                sent, rec, loss, mn, av, mx = run_ping(a.host, a.count, a.timeout)
                f = lambda v: "%.3f" % v if v is not None else ""
                w.writerow([time.strftime("%Y-%m-%d %H:%M:%S", time.localtime(now)), "%.0f" % now, a.host,
                            sent, rec, "%.2f" % loss, f(mn), f(av), f(mx)])
                fh.flush()
                print("%s  loss %5.1f%%  rtt min/avg/max %s/%s/%s ms" % (
                    time.strftime("%H:%M:%S"), loss, f(mn) or "--", f(av) or "--", f(mx) or "--"))
                nxt += a.interval
                time.sleep(max(0.0, nxt - time.monotonic()))
        except KeyboardInterrupt:
            print("stopped")


if __name__ == "__main__":
    main()
