#!/usr/bin/env python3
"""Feed a logged drive to the UI in real time, to look at and time the onroad UI on a parked device.

Runs on the device, with openpilot stopped (nothing else may publish these services) and the UI started alone:
sim.sh does both. Camera frames are not sent, so the camera view stays empty; the rendered view
(BPHideCameraView) draws only from messages, so it plays in full.

Driving scenarios (scenarios.py) are staged over the drive by editing its messages: lane changes, leads braking and
cutting in, stop and go, blind spots, overrides, disengagement, alerts and more, one after another.

With --bpview the replay also drives BP view on the Companion phone: it sends the drive's qcamera.ts as the road-camera
encode (road_video.py), moves modelV2's frame timestamps onto this boot's clock with it, and marks the comma onroad
(IsOffroad off) so the Companion offers the phone its driving link. IsOffroad is put back when the replay ends;
sim.sh stop puts it back too.

usage: replay.py <route> <first seg> <last seg> [--scenarios all|none|name,name] [--as-logged] [--no-label] [--loop]
                 [--bpview]
  route: a folder name in /data/media/0/realdata without its --<segment> suffix
  --scenarios: which to stage, in turn (default all); --list names them
  --as-logged: show engagement as the drive logged it, instead of engaged throughout
  --no-label: don't name the running scenario in a small alert
  --bpview: send the road video and mark the comma onroad, for BP view on the Companion phone
"""
import argparse
from contextlib import contextmanager
import glob
import signal
import sys
from threading import Event, Thread
import time

from openpilot.cereal import messaging
from openpilot.cereal.services import SERVICE_LIST
from openpilot.common.hardware import COMMA_HARDWARE
from openpilot.tools.lib.logreader import LogReader

try:
  from openpilot.bluepilot.tools.ui_sim.road_video import INDEX, RoadVideo
  from openpilot.bluepilot.tools.ui_sim.scenarios import SCENARIOS, Player, pick
except ImportError:  # copied to a device whose build lacks this folder: the modules are beside this file
  from road_video import INDEX, RoadVideo  # ty: ignore[import-not-found]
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


@contextmanager
def replay_wifi():
  """Stand in for hardwared while sim.sh has openpilot stopped, including drives without a phone."""
  if not COMMA_HARDWARE:
    yield
    return
  try:
    from bluepilot.system.bluetooth.wifi_awake import WifiPower
  except ImportError:  # ui_sim copied onto a build predating the onroad Wi-Fi policy
    print('Wi-Fi power management unavailable on this build', flush=True)
    yield
    return

  power = WifiPower(note=lambda message: print(message, flush=True))
  stopped = Event()

  def maintain():
    # NetworkManager can reset power save on a hotspot join. Keep socket waits off the frame clock.
    while not stopped.wait(.5):
      power.update(onroad=True, camera=False)

  worker = Thread(target=maintain, name='replay-wifi', daemon=True)
  try:
    power.update(onroad=True, camera=False)
    worker.start()
    yield
  finally:
    stopped.set()
    if worker.is_alive():
      worker.join()
    # WifiPower only restores a setting it changed. Retry once if the first command timed out.
    for _ in range(2):
      power.update(onroad=False, camera=False)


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
  ap.add_argument('--bpview', action='store_true', help='send the road video and mark the comma onroad for BP view')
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

  video = RoadVideo(send) if a.bpview else None
  # sim.sh uses SIGHUP for stop and SIGTERM for restart-replay. Both must unwind the replay's holds.
  for sig in (signal.SIGHUP, signal.SIGTERM):
    signal.signal(sig, lambda *_: sys.exit(0))
  with replay_wifi():
    params = None
    try:
      if video is not None:
        from openpilot.common.params import Params
        params = Params()
        params.put_bool('IsOffroad', False)
      play(a, player, send, video)
    finally:
      if params is not None:
        params.put_bool('IsOffroad', True)


def play(a, player, send, video) -> None:
  t_start = time.monotonic()
  while True:
    for seg in range(a.first, a.last + 1):
      folder = f'{ROUTES}/{a.route}--{seg}'
      files = glob.glob(f'{folder}/rlog*')
      if not files:
        print('no rlog for segment', seg, flush=True)
        continue
      frames = video.load(folder) if video is not None else 0
      print('segment', seg, f'({frames} video frames)' if video is not None else '', flush=True)
      log_t0 = wall_t0 = None
      shift = 0  # log clock to this boot's monotonic clock, in ns
      for ev in LogReader(files[0]):
        name = ev.which()
        if not wanted(name) and not (video is not None and name == INDEX):
          continue
        if log_t0 is None or wall_t0 is None:
          log_t0, wall_t0 = ev.logMonoTime, time.monotonic()
          shift = time.monotonic_ns() - log_t0
        ahead = (ev.logMonoTime - log_t0) / 1e9 - (time.monotonic() - wall_t0)
        if ahead > 0.002:
          time.sleep(ahead)
        if name == INDEX:
          video.send(ev.qNarrowRoadEncodeIdx, shift)
          continue
        b = ev.as_builder()
        if video is not None and name == 'modelV2':
          b.modelV2.timestampEof = b.modelV2.timestampEof + shift  # the frame's time, as its video frame has it
        for extra_name, extra in player.edit(name, b, time.monotonic() - t_start):
          send(extra_name, extra.to_bytes())
        send(name, b.to_bytes())
    if not a.loop:
      break


if __name__ == '__main__':
  sys.exit(main())
