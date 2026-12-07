#!/usr/bin/env python3
"""Feed a logged drive to the UI in real time, to look at and time the onroad UI on a parked device.

Runs on the device, with openpilot stopped (nothing else may publish these services) and the UI started alone:
sim.sh does both. Camera frames are not sent, so the camera view stays empty; the rendered view
(BPHideCameraView) draws only from messages, so it plays in full.

Driving scenarios (scenarios.py) are staged over the drive by editing its messages: lane changes, leads braking and
cutting in, stop and go, blind spots, overrides, disengagement, alerts and more, one after another.

usage: replay.py <route> <first seg> <last seg> [--scenarios all|none|name,name] [--as-logged] [--no-label] [--loop]
  route: a folder name in /data/media/0/realdata without its --<segment> suffix
  --scenarios: which to stage, in turn (default all); --list names them
  --as-logged: show engagement as the drive logged it, instead of engaged throughout
  --no-label: don't name the running scenario in a small alert
"""
import argparse
import glob
import sys
import time

from openpilot.cereal import messaging
from openpilot.cereal.services import SERVICE_LIST
from openpilot.tools.lib.logreader import LogReader

try:
  from openpilot.bluepilot.tools.ui_sim.scenarios import SCENARIOS, Player, pick
except ImportError:  # copied to a device whose build lacks this folder: scenarios.py is beside this file
  from scenarios import SCENARIOS, Player, pick  # ty: ignore[import-not-found]

ROUTES = '/data/media/0/realdata'
# not sent: heavy and unused by the UI, or published by the UI itself (a second publisher crashes it)
SKIP = {'can', 'sendcan', 'logMessage', 'errorLogMessage', 'androidLog', 'qcomGnss', 'initData', 'sentinel', 'procLog',
        'uploaderState', 'thumbnail', 'audioFeedback', 'rawAudioData', 'soundPressure', 'microphone',
        'uiDebug', 'userBookmark', 'bookmarkButton'}


def wanted(name: str) -> bool:
  """Whether the replay sends this service."""
  return name in SERVICE_LIST and name not in SKIP and not name.endswith(('EncodeIdx', 'EncodeData')) \
    and not name.startswith('livestream')


def main():
  ap = argparse.ArgumentParser()
  ap.add_argument('route', nargs='?')
  ap.add_argument('first', type=int, nargs='?')
  ap.add_argument('last', type=int, nargs='?')
  ap.add_argument('--scenarios', default='all')
  ap.add_argument('--as-logged', action='store_true')
  ap.add_argument('--no-label', action='store_true')
  ap.add_argument('--list', action='store_true', help='list the scenarios and exit')
  ap.add_argument('--loop', action='store_true')
  a = ap.parse_args()
  if a.list:
    for s in SCENARIOS:
      print(f'{s.name:20} {s.duration:4.0f} s  {s.title}')
    return
  if a.route is None or a.first is None or a.last is None:
    ap.error('route, first and last segment are needed')
  try:
    player = Player(pick(a.scenarios), engaged=not a.as_logged, label=not a.no_label)
  except ValueError as err:
    ap.error(str(err))

  socks: dict[str, messaging.PubSocket] = {}

  def send(name: str, data: bytes) -> None:
    sock = socks.get(name)
    if sock is None:
      sock = socks[name] = messaging.pub_sock(name)
    sock.send(data)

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
        for extra_name, extra in player.edit(name, b, time.monotonic() - t_start):
          send(extra_name, extra.to_bytes())
        send(name, b.to_bytes())
    if not a.loop:
      break


if __name__ == '__main__':
  sys.exit(main())
