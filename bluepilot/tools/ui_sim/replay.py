#!/usr/bin/env python3
"""Feed a logged drive to the UI in real time, to look at and time the onroad UI on a parked device.

Runs on the device, with openpilot stopped (nothing else may publish these services) and the UI started alone:
sim.sh does both. Camera frames are not sent, so the camera view stays empty; the rendered view
(BPHideCameraView) draws only from messages, so it plays in full.

usage: replay.py <route> <first seg> <last seg> [--lc-period S] [--loop]
  route: a folder name in /data/media/0/realdata without its --<segment> suffix
  --lc-period S: fake a lane change every S s (left, then right, ...) by editing modelV2.meta; 0 = off. The
                 logged path does not move into the new lane, so the animation shows but the car does not move over.
"""
import argparse
import glob
import time

from openpilot.cereal import log, messaging
from openpilot.cereal.services import SERVICE_LIST
from openpilot.tools.lib.logreader import LogReader

ROUTES = '/data/media/0/realdata'
# not sent: heavy and unused by the UI, or published by the UI itself (a second publisher crashes it)
SKIP = {'can', 'sendcan', 'logMessage', 'errorLogMessage', 'androidLog', 'qcomGnss', 'initData', 'sentinel', 'procLog',
        'uploaderState', 'thumbnail', 'audioFeedback', 'rawAudioData', 'soundPressure', 'microphone',
        'uiDebug', 'userBookmark', 'bookmarkButton'}
LCS, LCD = log.LaneChangeState, log.LaneChangeDirection
LC_WAIT, LC_MOVE, LC_FINISH = 2.0, 3.0, 1.0  # s in each fake lane change phase


def wanted(name: str) -> bool:
  """Whether the replay sends this service."""
  return name in SERVICE_LIST and name not in SKIP and not name.endswith(('EncodeIdx', 'EncodeData')) \
    and not name.startswith('livestream')


def fake_lane_change(t: float, period: float):
  """(state, direction) of the fake lane change t s into the replay: each period ends with one, waiting, moving
  over, then finishing; the direction alternates, left first."""
  k, p = int(t // period), t % period
  direction = LCD.left if k % 2 == 0 else LCD.right
  start = period - (LC_WAIT + LC_MOVE + LC_FINISH)
  if p < start:
    return LCS.off, LCD.none
  if p < start + LC_WAIT:
    return LCS.preLaneChange, direction
  if p < start + LC_WAIT + LC_MOVE:
    return LCS.laneChangeStarting, direction
  return LCS.laneChangeFinishing, direction


def main():
  ap = argparse.ArgumentParser()
  ap.add_argument('route')
  ap.add_argument('first', type=int)
  ap.add_argument('last', type=int)
  ap.add_argument('--lc-period', type=float, default=15.0)
  ap.add_argument('--loop', action='store_true')
  a = ap.parse_args()
  if 0 < a.lc_period < LC_WAIT + LC_MOVE + LC_FINISH:
    ap.error(f'--lc-period must be 0 or at least {LC_WAIT + LC_MOVE + LC_FINISH:.0f} s')

  socks: dict[str, messaging.PubSocket] = {}
  t_start = time.monotonic()
  while True:
    for seg in range(a.first, a.last + 1):
      files = glob.glob(f'{ROUTES}/{a.route}--{seg}/rlog*')
      if not files:
        print('no rlog for segment', seg, flush=True)
        continue
      print('segment', seg, flush=True)
      log_t0 = wall_t0 = None
      for ev in LogReader(files[0]):
        name = ev.which()
        if not wanted(name):
          continue
        if log_t0 is None:
          log_t0, wall_t0 = ev.logMonoTime, time.monotonic()
        ahead = (ev.logMonoTime - log_t0) / 1e9 - (time.monotonic() - wall_t0)
        if ahead > 0.002:
          time.sleep(ahead)
        b = ev.as_builder()
        if name == 'modelV2' and a.lc_period > 0:
          state, direction = fake_lane_change(time.monotonic() - t_start, a.lc_period)
          b.modelV2.meta.laneChangeState = state
          b.modelV2.meta.laneChangeDirection = direction
        sock = socks.get(name)
        if sock is None:
          sock = socks[name] = messaging.pub_sock(name)
        sock.send(b.to_bytes())
    if not a.loop:
      break


if __name__ == '__main__':
  main()
