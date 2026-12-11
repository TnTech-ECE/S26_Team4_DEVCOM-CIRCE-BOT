#!/usr/bin/env python3
"""
plot_link_stats.py - graph link_stats.csv (from circesoft_comm.py) or ping_log.csv (from ping_logger.py).

    pip install matplotlib pandas
    python plot_link_stats.py link_stats.csv
    python plot_link_stats.py ping_log.csv --save plot.png

Draws RTT and packet loss against time, with the spec limits (20 ms, 1 %) as dashed lines, and prints a summary.
"""
import argparse

import matplotlib.pyplot as plt
import pandas as pd

ap = argparse.ArgumentParser()
ap.add_argument("csv")
ap.add_argument("--save", default="", help="write a PNG instead of opening a window")
a = ap.parse_args()

df = pd.read_csv(a.csv, parse_dates=["time_iso"])
if "uplink_loss_pct" in df:   # circesoft_comm.py file
    avg, mx, loss = df["rtt_avg_ms"], df["rtt_p99_ms"], df["uplink_loss_pct"]
    mx_label = "RTT p99"
else:                          # ping_logger.py file
    avg, mx, loss = df["rtt_avg_ms"], df["rtt_max_ms"], df["loss_pct"]
    mx_label = "RTT max"

fig, (ax1, ax2) = plt.subplots(2, 1, sharex=True, figsize=(10, 6))
ax1.plot(df["time_iso"], avg, label="RTT avg")
ax1.plot(df["time_iso"], mx, label=mx_label, alpha=0.7)
ax1.axhline(20, ls="--", c="r", lw=1, label="20 ms limit")
ax1.set_ylabel("ms")
ax1.legend()
ax2.plot(df["time_iso"], loss, c="tab:orange")
ax2.axhline(1, ls="--", c="r", lw=1)
ax2.set_ylabel("packet loss %")
ax2.set_xlabel("time")
fig.tight_layout()
print(df[[c for c in ("rtt_avg_ms", mx.name, loss.name) if c in df]].describe().round(3))
if a.save:
    fig.savefig(a.save, dpi=120)
else:
    plt.show()
