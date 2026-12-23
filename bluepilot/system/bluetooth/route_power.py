"""Recent authenticated recording work on a parked comma.

The Bluetooth service, media requests and export worker share a monotonic timestamp in RAM. Only
hardwared changes power policy. A brief gap between chunks or clips keeps the cores up, but a
stalled phone, cancelled operation or dead worker needs no explicit release. A session ping,
export queue poll or open media listener is not route activity.
"""
from threading import Lock

from bluepilot.system.bluetooth.bpview_streaming import StreamingBeat, bp_view_streaming

# Cover the media socket's eight-second write timeout and the one-second heartbeat throttle.
IDLE_SECONDS = 12.
_beat = StreamingBeat("/dev/shm/bp_companion_routes")
_lock = Lock()


def note() -> None:
  # Requests can run concurrently. StreamingBeat uses a single temporary file per process.
  with _lock:
    _beat.beat()


def active(*, root_uid=0) -> bool:
  # /dev/shm is shared. Only the root Companion service may ask for full power.
  return bp_view_streaming(_beat.path, fresh_seconds=IDLE_SECONDS, owner=root_uid)
