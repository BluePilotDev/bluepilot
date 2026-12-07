#!/usr/bin/env python3
"""The UI's frame rate and CPU time per frame, from the uiDebug messages it publishes every frame it draws.

usage: ui_stats.py [seconds]   (default 60)
"""
import sys
import time

import numpy as np
from openpilot.cereal import messaging


def summary(cpu_ms, frame_ms, secs: float) -> str:
  cpu, frame = np.asarray(cpu_ms, dtype=float), np.asarray(frame_ms, dtype=float)
  if cpu.size == 0:
    return f'no uiDebug in {secs:.0f} s: is the UI running?'
  cpu_part = f'cpu ms/frame median {np.median(cpu):.1f} p90 {np.percentile(cpu, 90):.1f} max {cpu.max():.1f}'
  frame_part = f'frame ms median {np.median(frame):.1f} p90 {np.percentile(frame, 90):.1f} max {frame.max():.1f}'
  return f'{cpu.size / secs:.1f} fps ({cpu.size} frames in {secs:.0f} s) | {cpu_part} | {frame_part}'


def main():
  secs = float(sys.argv[1]) if len(sys.argv) > 1 else 60.0
  sock = messaging.sub_sock('uiDebug', conflate=False, timeout=1000)
  cpu, frame = [], []
  end = time.monotonic() + secs
  while time.monotonic() < end:
    for m in messaging.drain_sock(sock, wait_for_one=True):
      cpu.append(m.uiDebug.cpuTimeMillis)
      frame.append(m.uiDebug.frameTimeMillis)
  print(summary(cpu, frame, secs))


if __name__ == '__main__':
  main()
