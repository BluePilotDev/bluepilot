"""
Copyright (c) 2026-, Zeph Leggett.

This file is part of jetlink and is licensed under the MIT License.
See the LICENSE file in the root directory for more details.

The next camera frame, before camerad publishes it.

A comma's ISP writes a frame into its VisionIPC buffer row by row while the
sensor reads out: on a comma four, row r of 760 is in memory 1.0 ms + 42.3 us
x r after the start of frame, and camerad publishes the buffer ~2.5 ms after
the last. Which buffer comes next is known (camerad cycles them in order) and
so is when its readout starts (the sensor free-runs), so whatever a frame's
work reads can be read as soon as its rows are in, not when the frame is
published.

For the driving warp that is most of ten milliseconds: its crop ends two
thirds of the way down both cameras. AheadWarp warps the next frame from the
buffer it will arrive in and sends the result ahead (FRAME_PART), so when
modeld brings the frame the request is twelve floats (INFER_REQ with
FRAME_PRELOADED). The image the host runs is the one modeld's own warp would
have made, from the same rows under the same transforms, and its inputs are
the ones modeld computed for the published frame.

Nothing is assumed that is not checked. A frame's early work is used only if
camerad published exactly the buffers and frame ids it was made from, under
the transforms modeld passes now, and was read no earlier than those rows
landed by the published frame's own start-of-frame stamp. The row timing is
measured at start (Calibration) on whatever sensor this is, and every frame's
rows are read again after the publish and compared with what was read early.
Anything else is the old path for that frame: the warp from modeld's buffers,
the whole frame in the request.

The stamp is not always the start of the frame: a comma four's came 2 to 5 ms
late on one frame in twenty of a night drive, with the frame itself on time
and the next stamp back on the beat. So the next frame is planned on the beat
of the last few stamps, not on the last one (Stream.next_sof), and a frame its
own stamp calls early is warped again from the published buffers, where the
warp is a table: used if that is byte for byte the image the host has, the
old path if not (AheadWarp._same_image).

Camera memory is cached ION memory the ISP writes behind the CPU's cache, so
every read here invalidates its range first (Ion).

The cameras come from the fork's adapter (Openpilot.camera_clients), as
VisionIPC clients of this module's own: jetlink imports nothing of openpilot's.
"""
from __future__ import annotations

import ctypes
import os
import threading
import time
from dataclasses import dataclass, field

import numpy as np

# the clock camerad stamps frames in (nanos_since_boot)
BOOT = getattr(time, 'CLOCK_BOOTTIME', time.CLOCK_MONOTONIC)
# How long after a row is due before it is read. Rows were never seen later
# than 0.2 ms past the line (and a frame read early fails its check and goes
# the old way); every ms here is a ms the host starts later
WARP_MARGIN_NS = 500_000
# and how long after its rows were due, by the published frame's own stamp, a
# frame must have been read to be used: past the 0.2 ms a row was ever seen
# late. The margin above covers it with room unless the start of frame came
# later than predicted, and then the frame goes the old way
LANDED_GUARD_NS = 250_000
# how long before a deadline the thread stops sleeping and stays awake: an
# idle big core takes up to 1.1 ms to come back (cpuidle C2)
SPIN_NS = 1_300_000
# rows past the crop's last that the warp may sample (bilinear, and a UV row
# covers two)
GUARD_ROWS = 4
# every Nth row is sampled, SAMPLE bytes at each of COLUMNS places across it
SAMPLE_EVERY = 8
SAMPLE = 16
COLUMNS = (0.25, 0.5, 0.75)
# frames the timing is measured over, and what a measurement must be to be used
CALIBRATION_FRAMES = 48
CALIBRATION_MIN_POINTS = 24
CALIBRATION_MAX_RESIDUAL_NS = 600_000
# measured: (width, height) -> (ns to row 0, ns a row). A calibration that
# disagrees with a sensor known here by more than TABLE_TOLERANCE is refused
ROW_TIMING = {(1344, 760): (1_010_000, 42_295)}
TABLE_TOLERANCE = 0.03
PERIOD_NS = 50_000_000
# frames between log lines on how many went ahead: a minute at 20 Hz
REPORT_EVERY = 1200
# The stamps the next frame's start is predicted from: the median of where
# each says it falls. A camera's start-of-frame stamp was seen 2 to 5 ms late
# on a frame that came on time (one in twenty at night on a comma four, the
# next stamp back on the beat), and a prediction made from that stamp alone
# waits that long for rows already in memory
PHASE_STAMPS = 9
PHASE_MIN_STAMPS = 5
# A frame whose own stamp says it was read early is warped again from what
# camerad published, where the warp is a table, and used if that is the image
# the host has. After this many that were not, with none that was, no more are
# tried: a sensor that does start late pays the table's 1 ms a frame for nothing
REREAD_GIVE_UP = 8
# Learning a table is a few passes of the warp on the GPU. The thread makes
# as many as fit while the frame loop waits for its reply, up to this many a
# frame, and starts none that would not be done this long before the next
# frame's rows are due: it must be awake for them on time. A pass a frame left
# four frames after every change of calibration on the GPU, each some 5 ms
# later with the host than a frame made by lookup
LEARN_PASSES = 5
LEARN_CLEAR_NS = 3_000_000


def _mid(times, per: float = 1e6, places: int = 2) -> float:
  """The median of `times`, in ms: they are ns unless `per` says otherwise."""
  return round(sorted(times)[len(times) // 2] / per, places)


# what this process has measured, by (width, height): a model that rejoins the
# link mid-drive does not measure the same sensor again
_measured: dict[tuple[int, int], RowTiming] = {}


def now() -> int:
  return time.clock_gettime_ns(BOOT)


def sleep_until(t: int, spin: int = 0) -> None:
  """Sleep to `t`, the last `spin` ns of it awake: an idle big core takes 0.6
  to 1.1 ms to come back from its deeper idle states, so a sleep that must
  end on time ends early and stays up. Awake is a sleep of nothing in a
  loop, which lets go of the interpreter each time round: the frame loop,
  should it wake, is not kept waiting for it."""
  left = t - spin - now()
  if left > 0:
    time.sleep(left / 1e9)
  while now() < t:
    time.sleep(0)


# --- camera memory -----------------------------------------------------------

def _iowr(magic: str, nr: int, size: int) -> int:
  return (3 << 30) | (size << 16) | (ord(magic) << 8) | nr


class _FlushData(ctypes.Structure):
  _fields_ = [('handle', ctypes.c_int), ('fd', ctypes.c_int), ('vaddr', ctypes.c_void_p),
              ('offset', ctypes.c_uint), ('length', ctypes.c_uint)]


class _CustomData(ctypes.Structure):
  _fields_ = [('cmd', ctypes.c_uint), ('arg', ctypes.c_ulong)]


ION_IOC_CUSTOM = _iowr('I', 6, ctypes.sizeof(_CustomData))
ION_IOC_INV_CACHES = _iowr('M', 1, ctypes.sizeof(_FlushData))


class Ion:
  """msm ion's cache invalidate for a range of a buffer, by its fd and where
  this process mapped it. Raises OSError where there is no /dev/ion: a device
  whose camera memory this module does not know how to read fresh."""

  def __init__(self):
    import fcntl
    self._ioctl = fcntl.ioctl
    self.fd = os.open('/dev/ion', os.O_RDWR | os.O_CLOEXEC)

  def invalidate(self, buf_fd: int, vaddr: int, offset: int, length: int) -> None:
    # the call's own argument: the frame loop and the early thread may both be here
    flush = _FlushData(0, buf_fd, vaddr, offset, length)
    self._ioctl(self.fd, ION_IOC_CUSTOM, _CustomData(ION_IOC_INV_CACHES, ctypes.addressof(flush)))

@dataclass
class Published:
  """A frame as camerad published it."""
  idx: int
  fid: int
  sof: int


class Stream:
  """One camera's VisionIPC stream as this module reads it: its buffers by
  index, the frames published, and fresh reads of rows. One thread calls
  poll(); another may read rows of a buffer once it is known."""

  def __init__(self, client, ion):
    self.client = client
    self.ion = ion
    self.width, self.height, self.stride = client.width, client.height, client.stride
    self.uv_offset, self.buffers = client.uv_offset, client.num_buffers
    self.views: dict[int, np.ndarray] = {}
    self.fds: dict[int, int] = {}
    self.addr: dict[int, int] = {}
    self.last: Published | None = None
    self._sofs: list[int] = []
    rows = np.arange(0, self.height, SAMPLE_EVERY)
    cols = [min(int(self.width * c) & ~15, self.width - SAMPLE) for c in COLUMNS]
    # the sampled bytes' offsets in a buffer, a row of them per sampled row
    self.sample_rows = rows
    self._sample_at = (rows[:, None, None] * self.stride + np.array(cols)[None, :, None]
                       + np.arange(SAMPLE)[None, None, :]).reshape(len(rows), -1)

  def poll(self) -> bool:
    """Take what camerad has published since the last call; True when there
    was something. Never waits."""
    got = False
    while True:
      buf = self.client.recv(0)
      if buf is None:
        return got
      got = True
      i = buf.idx
      if i not in self.views:
        self.views[i] = np.frombuffer(buf.data, np.uint8)
        self.fds[i] = buf.fd
        self.addr[i] = self.views[i].ctypes.data
      self.last = Published(i, self.client.frame_id, self.client.timestamp_sof)
      if self._sofs and self.last.sof - self._sofs[-1] > PERIOD_NS * 3 // 2:
        # frames went by unseen (nobody polled, or camerad dropped one): the
        # steps across the gap say nothing of the sensor's period
        del self._sofs[:]
      self._sofs.append(self.last.sof)
      del self._sofs[:-40]

  @property
  def learned(self) -> bool:
    return len(self.views) == self.buffers

  @property
  def period(self) -> int:
    if len(self._sofs) < 8:
      return PERIOD_NS
    steps = np.diff(self._sofs)
    # a dropped frame doubles a step; the sensor's own period is the median
    return int(np.median(steps))

  def next_sof(self) -> int:
    """When the frame after the last published one starts: a period past the
    last stamp, as the last few stamps agree it. Each stamp says where the
    next frame falls (its own time and the periods since), and the median of
    those is the sensor's beat, whatever one stamp says: _sofs holds only
    frames that followed one another."""
    period = self.period
    sofs = self._sofs[-PHASE_STAMPS:]
    if len(sofs) < PHASE_MIN_STAMPS:
      return self.last.sof + period
    count = len(sofs)
    falls = sorted(sof + (count - i) * period for i, sof in enumerate(sofs))
    return (falls[(count - 1) // 2] + falls[count // 2]) // 2

  def next(self) -> Published | None:
    """The frame the sensor reads out after the last published one."""
    if self.last is None or not self.learned:
      return None
    return Published((self.last.idx + 1) % self.buffers, self.last.fid + 1, self.next_sof())

  def rows_range(self, top: int, bottom: int) -> list[tuple[int, int]]:
    """(offset, length) in a buffer of Y rows [top, bottom) and the UV rows
    under them."""
    top, bottom = max(0, top & ~1), min(self.height, (bottom + 1) & ~1)
    return [(top * self.stride, (bottom - top) * self.stride),
            (self.uv_offset + (top // 2) * self.stride, (bottom // 2 - top // 2) * self.stride)]

  def freshen(self, idx: int, top: int, bottom: int) -> None:
    """Drop the CPU's cached copy of rows [top, bottom) of buffer `idx`."""
    for offset, length in self.rows_range(top, bottom):
      if length:
        self.ion.invalidate(self.fds[idx], self.addr[idx], offset, length)

  def sample(self, idx: int, top: int = 0, bottom: int | None = None) -> np.ndarray:
    """The sampled bytes of rows [top, bottom), read fresh: a row of them per
    sampled row."""
    bottom = self.height if bottom is None else bottom
    self.freshen(idx, top, bottom)
    # the sampled rows from `top` up to `bottom`: every SAMPLE_EVERYth, so a slice of them
    return self.views[idx][self._sample_at[-(-top // SAMPLE_EVERY):-(-bottom // SAMPLE_EVERY)]]

  def check(self, idx: int, top: int, bottom: int) -> np.ndarray:
    """What is kept of rows [top, bottom) to tell whether they changed after
    they were read, read fresh: the sampled bytes, and whole the last Y row
    and the UV row under it. Those two are the last of the rows to be
    written, so a read that came too early shows there first, and the
    sampled rows alone stop up to seven short of them and never look at UV."""
    sampled = self.sample(idx, top, bottom)
    last = max(0, min(self.height, (bottom + 1) & ~1) - 1)
    view, y, uv = self.views[idx], last * self.stride, self.uv_offset + (last // 2) * self.stride
    return np.concatenate((sampled.reshape(-1), view[y:y + self.width], view[uv:uv + self.width]))


class Cameras:
  """The two streams the model reads, main and extra as modeld pairs them,
  polled together. On a device with no narrow camera both are the wide one."""

  def __init__(self, main: Stream, extra: Stream):
    self.main, self.extra = main, extra
    self.streams = (main,) if extra is main else (main, extra)

  @classmethod
  def over(cls, main, extra) -> Cameras:
    """Over the adapter's VisionIPC clients (Openpilot.camera_clients):
    connected, conflating, and this module's alone. `extra` is `main` on a
    device with one road camera."""
    ion = Ion()
    main_stream = Stream(main, ion)
    return cls(main_stream, main_stream if extra is main else Stream(extra, ion))

  def poll(self) -> bool:
    polled = [s.poll() for s in self.streams]   # every stream, not up to the first with something
    return any(polled)

  @property
  def in_step(self) -> bool:
    """Have both streams published the same frame?"""
    return all(s.last is not None for s in self.streams) and self.main.last.fid == self.extra.last.fid


# --- when a row is in memory -------------------------------------------------

@dataclass(frozen=True)
class RowTiming:
  """Row r is written `row0` + `line` x r ns after the start of frame."""
  row0: int
  line: int

  def landed(self, sof: int, row: int) -> int:
    return sof + self.row0 + self.line * row


@dataclass
class Calibration:
  """Measures a sensor's row timing, a point a frame: before a frame's
  readout the sampled rows of its buffer are read, at some time into the
  readout they are read again, and the lowest row that changed is where the
  ISP had got to. Two short reads a frame, so it can run beside a driving
  frame loop. The fit is refused unless it is a line through enough points:
  a stream whose rows do not arrive in order (one a later stage rewrites)
  never calibrates, and then nothing here is used."""
  height: int
  points: list[tuple[int, int]] = field(default_factory=list)   # (ns after sof, frontier row)
  frames: int = 0

  def offset(self) -> int:
    """How far into this frame's readout to look: spread over what a sensor
    may take, 3 to 36 ms."""
    return 3_000_000 + (self.frames * 7 % 34) * 1_000_000

  def add(self, after_sof: int, before: np.ndarray, at: np.ndarray, sample_rows: np.ndarray) -> None:
    self.frames += 1
    changed = (before != at).any(axis=1)
    if not changed.any() or changed.all():
      return   # before the first row or after the last: no edge in this one
    frontier = int(sample_rows[np.flatnonzero(changed)[-1]])
    self.points.append((after_sof, frontier))

  @property
  def done(self) -> bool:
    return self.frames >= CALIBRATION_FRAMES

  def fit(self) -> RowTiming:
    """The timing, or ValueError saying why this is not one."""
    if len(self.points) < CALIBRATION_MIN_POINTS:
      raise ValueError(f'only {len(self.points)} of {self.frames} frames showed the readout at a row')
    t, rows = (np.array(x, dtype=np.float64) for x in zip(*self.points, strict=True))
    # a row that happened not to change reads as a frontier too low, never too
    # high: fit, drop what sits well under the line, fit again
    keep = np.ones(len(t), bool)
    for _ in range(3):
      # least squares by hand: polyfit's first call imports for milliseconds,
      # and this runs on a thread of the frame loop's process
      x, y = rows[keep], t[keep]
      spread = ((x - x.mean()) ** 2).sum()
      if spread == 0:
        raise ValueError('every frame showed the same row')
      line = ((x - x.mean()) * (y - y.mean())).sum() / spread
      row0 = y.mean() - line * x.mean()
      late = t - (row0 + line * rows)
      keep = late < 2.5 * SAMPLE_EVERY * line
      if keep.sum() < CALIBRATION_MIN_POINTS:
        raise ValueError('too few frames agree on a line')
    residual = np.abs(late[keep])
    # the frontier is the last sampled row that changed, up to SAMPLE_EVERY
    # rows behind the ISP: that much of the residual is the sampling's
    if np.percentile(residual, 90) > CALIBRATION_MAX_RESIDUAL_NS + SAMPLE_EVERY * line:
      raise ValueError(f'rows do not land on a line: p90 residual {np.percentile(residual, 90) / 1e6:.2f} ms')
    if not (1_000_000 * 4 <= line * self.height <= 46_000_000) or not (0 <= row0 <= 6_000_000):
      raise ValueError(f'not a readout: {line * self.height / 1e6:.1f} ms for the frame, {row0 / 1e6:.2f} ms to its first row')
    # the frontier lags the ISP by up to SAMPLE_EVERY rows, so this line is
    # late by half of that on average: a margin, kept
    return RowTiming(int(row0), int(line))


def checked_against_table(timing: RowTiming, width: int, height: int) -> RowTiming:
  """The measured timing, or the table's where the sensor is known and the
  measurement agrees with it; ValueError where it is known and they differ."""
  known = ROW_TIMING.get((width, height))
  if known is None:
    return timing
  row0, line = known
  end, measured_end = row0 + line * height, timing.row0 + timing.line * height
  if abs(measured_end - end) > TABLE_TOLERANCE * end + SAMPLE_EVERY * line:
    raise ValueError(f'measured {measured_end / 1e6:.2f} ms to the last row, this sensor takes {end / 1e6:.2f}')
  return RowTiming(row0, line)


def crop_rows(transform, model_w: int, model_h: int, height: int) -> tuple[int, int]:
  """The camera rows (top, bottom) a warp under `transform` (model pixels to
  camera pixels, 3x3) reads, with the guard rows either side; the whole frame
  when the crop leaves it at the bottom or the transform is degenerate."""
  corners = np.array([[0, 0, 1], [model_w, 0, 1], [0, model_h, 1], [model_w, model_h, 1]], dtype=np.float64).T
  p = np.asarray(transform, dtype=np.float64) @ corners
  if not np.isfinite(p).all() or (np.abs(p[2]) < 1e-9).any():
    return 0, height
  rows = p[1] / p[2]
  return int(max(0, np.floor(rows.min()) - GUARD_ROWS)), int(min(height, max(0, np.ceil(rows.max())) + GUARD_ROWS))


# --- the warp, ahead ---------------------------------------------------------

@dataclass
class Early:
  """A frame's early work: what it was made from and when, and whether the
  host has it."""
  frame_id: int                      # the link's frame id it was sent under
  main: Published
  extra: Published
  transforms: tuple[np.ndarray, np.ndarray]
  rows: tuple[tuple[int, int], tuple[int, int]]   # (top, bottom) read of each camera
  read_at: int = 0
  sent: bool = False
  samples: tuple[np.ndarray, np.ndarray] | None = None
  done_at: int = 0
  # the warp's output as sent, kept only for a run that checks it (verifying())
  output: bytes | None = None
  # the warp under these transforms as a table (warp.GatherMap), where it can be one
  table: object | None = None
  # the image as the table made it, the bytes the host has: AheadWarp's own
  # buffer, good until the thread's next frame
  image: np.ndarray | None = None


class RowsChanged(RuntimeError):
  """Rows read early are not what camerad published: this sensor's timing is
  not what was measured, and nothing of it goes ahead again."""


# sensors (width, height) whose rows changed after they were read, and what
# was seen: for the rest of this modeld, whatever joins come after
_distrusted: dict[tuple[int, int], str] = {}


class _Ahead:
  """A frame's work done ahead of its publish, whichever work it is
  (AheadWarp, AheadFrame): the frame loop's side, the thread that does the
  work, and the camera's row timing, measured first where it is not known.

  The frame loop calls take() when modeld brings a frame, which gives that
  frame's early work if it is exactly that frame's, and plan() once the frame
  is on its way, which sets up the next. Both wait for the thread if it is
  mid-frame, so what the thread works with (the warp, the link's send side)
  is never used by two threads at once. off() is why it stopped, when it has.
  """
  _thread_name = 'jetlink-ahead'
  # for the log: "frames <went> ahead of the publish", "<runs> ahead of the publish", and the thread's end
  _went = 'warped'
  _runs = 'the warp runs'
  _stopped = 'the early warp stopped; frames warp when camerad publishes them'

  def __init__(self, cameras: Cameras, client, log, margin_ns: int, timing: RowTiming | None):
    self.cameras = cameras
    self.client = client
    self._log = log
    self.margin = margin_ns
    self._sensor = (cameras.main.width, cameras.main.height)
    self.timing = timing or _measured.get(self._sensor)
    self._calibration = None if self.timing is not None else Calibration(cameras.main.height)
    self._lock = threading.Lock()          # held by whoever uses what the thread works with
    self._wake = threading.Condition()
    self._planned = None
    self._early = None
    self._check = None                     # the last frame used early, for the thread to read again
    self._stop = False
    self._off: str | None = _distrusted.get(self._sensor)
    # the newest frame id the frame loop has taken up: nothing early is made
    # for it or any before it, so the loop has the warp to itself until plan()
    self._passed = 0
    # the frame loop's scheduling, for the thread to sit just under (plan())
    self._loop_sched: tuple | None = None
    self._sched_applied = False
    self.used = self.missed = 0
    self.reasons: dict[str, int] = {}
    # what became of the frame take() was last asked for: 'ahead' (used),
    # 'replaced' (the host has an image of it that is not used, and gets the
    # frame whole on top of it) or 'whole' (nothing of it went ahead)
    self.outcome = 'whole'
    # (the host's us for a frame, the frame loop's ns), by what became of it (timed())
    # (every key from the start: the thread reads these as the frame loop appends)
    self._frames: dict[str, list[tuple[int, int]]] = {'ahead': [], 'replaced': [], 'whole': []}
    self._report_every = REPORT_EVERY
    self._next_report = self._report_every
    # how long before the frame loop came for a frame it was done; this and
    # whatever else a subclass times start over at each report
    self._lead: list[int] = []
    self._since_report: list[list] = [self._lead, *self._frames.values()]
    self._thread = threading.Thread(target=self._run, name=self._thread_name, daemon=True)

  def _start(self) -> None:
    """The thread, once the subclass has what it works with. None for a
    sensor that is not trusted: off() says why from the first frame."""
    if self._off is None:
      self._thread.start()

  # -- the frame loop's side ------------------------------------------------

  def off(self) -> str | None:
    return self._off

  def take(self, bufs: dict, transforms, frame_id: int):
    """This frame's early work, if it is this frame's: made from the buffers
    camerad published, the ones modeld holds, read after its rows landed, and
    with the host. None is the old path."""
    with self._lock:
      early, self._early = self._early, None
      self._passed = frame_id
      self.outcome = 'whole'
      self.cameras.poll()
      if self._off is not None:
        return None
      why = self._mismatch(early, bufs, frame_id) or self._stale(early, transforms)
      if why is not None:
        self.missed += 1
        self.reasons[why] = self.reasons.get(why, 0) + 1
        if early is not None and early.sent:
          self.outcome = 'replaced'
        return None
      self.used += 1
      self.outcome = 'ahead'
      self._lead.append(now() - early.done_at)
      self._check = early
      return early

  def timed(self, host_us: int, loop_ns: int) -> None:
    """The frame take() was last asked for is answered: the host's time for
    it and the frame loop's, kept by what became of it. A frame that replaces
    an image sent ahead costs the host whatever it had started on that image,
    and the report says how much."""
    self._frames[self.outcome].append((host_us, loop_ns))

  def _mismatch(self, early, bufs: dict, frame_id: int) -> str | None:
    """Why `early` is not the frame modeld brought, by what it was read from."""
    cams = self.cameras
    if early is None:
      return 'nothing early'
    if not early.sent:
      return 'not sent'
    if early.frame_id != frame_id:
      return 'frame id'
    if not cams.in_step:
      return 'cameras out of step'
    for stream, made, name in ((cams.main, early.main, 'img'), (cams.extra, early.extra, 'big_img')):
      got, buf = stream.last, bufs[name]
      if (got.idx, got.fid) != (made.idx, made.fid):
        return 'another buffer'
      if (buf.idx, buf.frame_id) != (made.idx, made.fid):
        return "not modeld's frame"
    return None

  def plan(self, transforms, frame_id: int) -> None:
    """Set up the frame after the one just sent: `frame_id` is the link's id
    for it. Nothing happens until the cameras' buffers are all known and the
    timing is measured."""
    if self._off is not None:
      return
    if self._loop_sched is None:
      self._loop_sched = _scheduling()
    cams = self.cameras
    main, extra = cams.main.next(), cams.extra.next()
    planned = None if main is None or extra is None or not cams.in_step else self._make(frame_id, main, extra, transforms)
    with self._wake:
      self._planned = planned
      self._wake.notify()

  def stop(self) -> None:
    """Nothing more goes ahead, and nothing here waits: for the frame loop,
    as it hands the model back. close() then waits the thread out."""
    with self._wake:
      self._stop = True
      self._wake.notify()

  def close(self) -> None:
    self.stop()
    if self._thread.is_alive():
      self._thread.join(timeout=1.0)

  def summary(self) -> dict:
    out = {'used': self.used, 'missed': self.missed, 'reasons': dict(self.reasons), 'off': self._off,
           'timing': None if self.timing is None else (self.timing.row0, self.timing.line)}
    if self._lead:
      out['done_before_publish_ms'] = _mid(self._lead)
    frames = {}
    for outcome, pairs in self._frames.items():
      pairs = list(pairs)   # a copy: the frame loop appends as this thread reads
      if pairs:
        # how many since the last report, the host's ms for one and the frame loop's: medians
        host, loop = zip(*pairs, strict=True)
        frames[outcome] = (len(pairs), _mid(host, 1e3, 1), _mid(loop, 1e6, 1))
    if frames:
      out['frame_ms'] = frames
    return out

  # -- what each kind of early work says ------------------------------------

  def _make(self, frame_id: int, main: Published, extra: Published, transforms):
    """The record of the frame to work on next. On the frame loop."""
    raise NotImplementedError

  def _stale(self, early, transforms) -> str | None:
    """Why `early`, made from the right buffers, is still not this frame's."""
    raise NotImplementedError

  def _recheck_rows(self, early) -> None:
    """Read again what `early` was made from; RowsChanged if it changed."""
    raise NotImplementedError

  def _idle(self, planned) -> None:
    """What need not be on time, as the frame loop waits for a reply."""

  def _work(self, planned) -> None:
    """The frame's early work, at the time its rows land."""
    raise NotImplementedError

  # -- the thread -----------------------------------------------------------

  def _run(self) -> None:
    try:
      while True:
        with self._wake:
          while self._planned is None and not self._stop:
            self._wake.wait()
          if self._stop:
            return
          planned, self._planned = self._planned, None
        if not self._sched_applied:
          self._sched_applied = True
          _below(self._loop_sched)
        # a plan comes as the frame loop puts a frame on the link and waits
        # for its reply: what need not be on time is done here, now
        self._recheck()
        self._report()
        self._idle(planned)
        if self.timing is not None:
          self._work(planned)
        elif self._calibration.done:
          self._fit()
        else:
          self._calibrate(planned)
    except Exception as error:
      self._off = f'{type(error).__name__}: {error}'
      if isinstance(error, RowsChanged):
        _distrusted[self._sensor] = self._off
      self._log.exception("jetlink: %s", self._stopped)

  def _recheck(self) -> None:
    """The last frame used early, now published: its rows again, against
    what was read. A difference means rows were read before they were
    written, whatever the timing said, and nothing early is trusted again."""
    with self._lock:
      early, self._check = self._check, None
    if early is not None:
      self._recheck_rows(early)

  def _report(self) -> None:
    """How many frames went ahead, to the log every minute of them."""
    if self.used + self.missed >= self._next_report:
      self._next_report += self._report_every
      self._log.warning("jetlink: frames %s ahead of the publish: %s", self._went, self.summary())
      for times in self._since_report:
        times.clear()

  def _calibrate(self, planned) -> None:
    cal, stream, frame = self._calibration, self.cameras.main, planned.main
    before = stream.sample(frame.idx)
    sleep_until(frame.sof + cal.offset())
    at = now()
    cal.add(at - frame.sof, before, stream.sample(frame.idx), stream.sample_rows)

  def _fit(self) -> None:
    cal, stream = self._calibration, self.cameras.main
    timing = checked_against_table(cal.fit(), stream.width, stream.height)   # ValueError turns it off
    self._calibration = None
    self.timing = _measured[self._sensor] = timing
    self._log.warning("jetlink: camera rows land %.2f ms + %.1f us a row after the start of frame (%d of %d frames); "
                      "%s ahead of the publish", timing.row0 / 1e6, timing.line / 1e3, len(cal.points), cal.frames, self._runs)


class AheadWarp(_Ahead):
  """Warps the next frame as soon as the rows its crop reads are in, on a
  thread of modeld's, and sends the result ahead. A frame is used only if its
  transforms are the ones it was warped under and it was read after its rows
  landed, by the published frame's own stamp; its rows are read again after
  the publish, and a difference turns it off."""

  def __init__(self, cameras: Cameras, warp, client, model_size: tuple[int, int], log,
               margin_ns: int = WARP_MARGIN_NS, timing: RowTiming | None = None):
    super().__init__(cameras, client, log, margin_ns, timing)
    self.warp = warp
    self.model_w, self.model_h = model_size
    # The transforms last planned under, as copies of modeld's, and the rows
    # a crop under them reads: they change only when calibration moves.
    self._tfm: tuple[np.ndarray, np.ndarray] | None = None
    self._rows: tuple[tuple[int, int], tuple[int, int]] | None = None
    # JETLINK_AHEAD_VERIFY=1: every frame sent ahead is warped again when
    # modeld brings it, the way it always was, and the two compared. A bench's
    # check that the early warp is the frame's own; it costs the warp it saves
    self.verify = verifying()
    self.verified = self.differed = 0
    if self.verify:
      # a verifying run says how it is going every ten seconds
      self._report_every = self._next_report = 200
    # how long each early step took
    self._took: list[int] = []
    self._since_report.append(self._took)
    # the buffer the warp is made into when it runs as a table on the CPU (warp.GatherMap)
    self._gathered: np.ndarray | None = None
    self._again: np.ndarray | None = None
    self.by_lookup = 0
    if getattr(warp, 'gather_map', None) is not None:
      self._gathered = np.empty((2, len(memoryview(warp.output).cast('B')) // 2), np.uint8)
      # the same warp once more, from the published frame (_same_image)
      self._again = np.empty_like(self._gathered)
    # frames whose stamp said they were read early, warped again from what was
    # published: how many were the image the host had, and how many were not
    self.reread_same = self.reread_differed = 0
    self._reread: list[int] = []
    self._since_report.append(self._reread)
    self._start()

  def _make(self, frame_id: int, main: Published, extra: Published, transforms) -> Early:
    tfm = self._tfm
    if tfm is None or not (np.array_equal(transforms['img'], tfm[0]) and np.array_equal(transforms['big_img'], tfm[1])):
      tfm = self._tfm = (np.array(transforms['img'], dtype=np.float32), np.array(transforms['big_img'], dtype=np.float32))
      self._rows = tuple(crop_rows(t, self.model_w, self.model_h, s.height)
                         for t, s in zip(tfm, (self.cameras.main, self.cameras.extra), strict=True))
    return Early(frame_id, main, extra, tfm, self._rows)

  def _stale(self, early: Early, transforms) -> str | None:
    if not (np.array_equal(transforms['img'], early.transforms[0]) and np.array_equal(transforms['big_img'], early.transforms[1])):
      return 'transform changed'
    for stream, (_, bottom) in zip((self.cameras.main, self.cameras.extra), early.rows, strict=True):
      # by the published frame's own stamp, not the predicted one
      if early.read_at < self.timing.landed(stream.last.sof, bottom) + LANDED_GUARD_NS:
        # The stamp is not always the frame's start (PHASE_STAMPS). What was
        # read is: the frame is published now, so the same warp of it is
        # either the image the host has or it is not
        return None if self._same_image(early) else 'read before its rows landed'
    return None

  def _same_image(self, early: Early) -> bool:
    """Is the image sent ahead the warp of the frame camerad published, byte
    for byte? Only where the warp is a table: the table again, on the CPU,
    from the published buffers' rows read fresh, about a millisecond of the
    frame loop's for a frame that would otherwise cost it ten. On the frame
    loop, under the lock, with the thread between frames."""
    if early.image is None or self._again is None:
      return False
    started = now()
    cams = self.cameras
    try:
      for stream, made, (top, bottom) in zip((cams.main, cams.extra), (early.main, early.extra), early.rows, strict=True):
        stream.freshen(made.idx, top, bottom)
      early.table.take(cams.main.views[early.main.idx], cams.extra.views[early.extra.idx], self._again)
      same = np.array_equal(self._again, early.image)
    except Exception:
      # this is the frame loop: the frame goes whole, as it would have, and no other is tried
      self._log.exception("jetlink: a frame could not be warped again from what was published; none will be")
      self._again = None
      return False
    self._reread.append(now() - started)
    if same:
      self.reread_same += 1
    else:
      self.reread_differed += 1
      if self.reread_same == 0 and self.reread_differed == REREAD_GIVE_UP:
        self._log.warning("jetlink: %d frames read before their rows landed, by their own stamps, were not the frames camerad published: "
                          "no more are warped again to see", REREAD_GIVE_UP)
        self._again = None
    return same

  def summary(self) -> dict:
    out = super().summary()
    out['by_lookup'] = self.by_lookup
    if self.reread_same or self.reread_differed:
      # frames their own stamp called early, warped again from the published frame: how many were
      # the image sent (and used), how many were not (and went whole), and the frame loop's ms for one
      out['stamp_late'] = {'same': self.reread_same, 'differed': self.reread_differed}
      if self._reread:
        out['stamp_late']['ms'] = _mid(self._reread)
    if self._took:
      # the early step, rows read to frame sent, over the frames since the last report: a GPU or a
      # link busy with something else shows here
      took = sorted(self._took)
      out['early_ms'] = {'p50': round(took[len(took) // 2] / 1e6, 2), 'p90': round(took[int(len(took) * 0.9)] / 1e6, 2),
                         'max': round(took[-1] / 1e6, 2)}
    if self.verify:
      out.update(verified=self.verified, differed=self.differed)
    return out

  def compare(self, early: Early, bufs_warped) -> None:
    """A verifying run's check: `bufs_warped` is the warp of the published
    frame, made the old way just now."""
    self.verified += 1
    if bytes(bufs_warped) != early.output:
      self.differed += 1
      if self.differed <= 3:
        a = np.frombuffer(early.output, np.uint8)
        b = np.frombuffer(bytes(bufs_warped), np.uint8)
        where = np.flatnonzero(a != b)
        self._log.warning("jetlink: frame %d warped early differs from its warp at the publish in %d of %d bytes, first at %d",
                          early.frame_id, len(where), len(a), int(where[0]))

  # -- the thread -----------------------------------------------------------

  def _recheck_rows(self, early: Early) -> None:
    if early.samples is None:
      return
    cams = self.cameras
    for stream, made, (top, bottom), was in zip((cams.main, cams.extra), (early.main, early.extra), early.rows, early.samples, strict=True):
      if not np.array_equal(stream.check(made.idx, top, bottom), was):
        raise RowsChanged(f'frame {early.frame_id}: rows {top}-{bottom} changed after they were read')

  def _idle(self, planned: Early) -> None:
    """Passes of learning the warp as a table for the planned transforms,
    where the warp can be one (warp.GatherMap, which the warp keeps by its
    transforms). Now, as the frame loop waits for a reply and has no use for
    the warp or the GPU."""
    make = getattr(self.warp, 'gather_map', None)
    if make is None:
      return
    table = planned.table = make(*planned.transforms)
    if table.ready or table.refused is not None:
      return
    if not self._learn(planned, table):
      return   # the next plan goes on
    table.finish()
    if table.ready:
      # the table must read nothing outside the rows this frame waits for and freshens
      for (top, bottom), (first, last) in zip(planned.rows, table.rows(self.cameras.main.stride, self.cameras.main.height), strict=True):
        if first < top or last > bottom:
          table.ready, table.refused = False, f'it reads rows {first}-{last}, outside the {top}-{bottom} its transform spans'
    if table.refused is not None:
      self._log.warning("jetlink: the early warp stays on the GPU: %s", table.refused)

  def _rows_due(self, planned: Early) -> int:
    """When the last of the rows the planned frame's crop reads has landed."""
    return max(self.timing.landed(frame.sof, bottom)
               for frame, (_, bottom) in zip((planned.main, planned.extra), planned.rows, strict=True))

  def _learn(self, planned: Early, table) -> bool:
    """Passes of the table's learning until it is done: as many as fit before
    this frame's rows are due, up to LEARN_PASSES, and one where that is not
    known. False is not done yet."""
    due = 0 if self.timing is None else self._rows_due(planned) - SPIN_NS - LEARN_CLEAR_NS
    longest = 0
    for _ in range(LEARN_PASSES):
      # the lock only for the pass itself, a warp's worth of GPU: the frame
      # loop waits on it when modeld brings a frame
      with self._lock:
        if self._stop or planned.frame_id <= self._passed:
          # The frame loop took this frame up before this thread got to run
          # (take() sets _passed under this lock) and may be warping it right
          # now, outside the lock: a pass writes the warp's inputs and its
          # output, so it waits for the next plan.
          return False
        started = now()
        done = table.step()
        longest = max(longest, now() - started)
      if done:
        return True
      if now() + 2 * longest > due:
        break
    return False

  def _work(self, planned: Early) -> None:
    cams = self.cameras
    ready = self._rows_due(planned)
    sleep_until(ready + self.margin, SPIN_NS)
    with self._lock:
      if self._stop or self._off is not None or planned.frame_id <= self._passed:
        return   # the frame loop already has this frame: it warps it itself
      planned.read_at = now()
      samples = []
      for stream, frame, (top, bottom) in zip((cams.main, cams.extra), (planned.main, planned.extra), planned.rows, strict=True):
        samples.append(stream.check(frame.idx, top, bottom))   # freshens the rows the warp reads, too
      planned.samples = tuple(samples)
      if planned.table is not None and planned.table.ready:
        # by lookup on the CPU: the GPU may be busy with something else
        planned.table.take(cams.main.views[planned.main.idx], cams.extra.views[planned.extra.idx], self._gathered)
        warped = planned.image = self._gathered
        self.by_lookup += 1
      else:
        frames = (cams.main.addr[planned.main.idx], cams.extra.addr[planned.extra.idx])
        rows_only = getattr(self.warp, 'start_rows', None)
        if rows_only is not None:
          # only the rows the crop reads: the rest of the buffer is the last frame's
          rows_only(*frames, *planned.transforms,
                    [stream.rows_range(top, bottom) for stream, (top, bottom) in zip((cams.main, cams.extra), planned.rows, strict=True)])
        else:
          self.warp.start(*frames, *planned.transforms)
        self.warp.wait()
        warped = self.warp.output
      # no waiting for a host that is behind: the frame then goes whole
      planned.sent = self.client.send_frame_part(planned.frame_id, len(memoryview(warped).cast('B')), [(0, warped)], wait=False)
      if self.verify:
        planned.output = bytes(warped)
      planned.done_at = now()
      self._took.append(planned.done_at - planned.read_at)
      self._early = planned


# --- the whole frame, as it is read out --------------------------------------

# a full frame's last rows are its latency: the measured edge (rows were clean
# at 0.0 ms and wrong at -0.2) plus a third of a millisecond
FRAME_MARGIN_NS = 300_000
# bands a frame goes in, and the rows left for the last: what is still to send
# when the readout ends. A band must be off the wire before the next is due
FRAME_BANDS = 16
FRAME_LAST_ROWS = 24


def bands_for(height: int, count: int = FRAME_BANDS, last_rows: int = FRAME_LAST_ROWS) -> list[tuple[int, int]]:
  """Row ranges, top to bottom: `count` - 1 near-equal bands, then the last
  `last_rows` rows alone. Even boundaries: a UV row covers two Y rows."""
  body = height - last_rows
  edges = [int(round(body * i / (count - 1) / 2)) * 2 for i in range(count)] if count > 1 else [0]
  edges = sorted(set(edges)) + [height]
  return [(a, b) for a, b in zip(edges[:-1], edges[1:], strict=True) if b > a]


def camera_frame_bytes(stream: Stream) -> int:
  """One camera's share of a frame tensor that is its buffer as it is: Y
  rows, the padding to the UV plane, the UV rows."""
  return stream.uv_offset + (stream.height // 2) * stream.stride


@dataclass
class EarlyFrame:
  """A frame streamed ahead: what it was read from, when each band was read,
  and whether every band is with the host."""
  frame_id: int
  main: Published
  extra: Published
  bands: list[tuple[int, int]] = field(default_factory=list)   # (last row of the band, when it was read)
  sent: bool = False
  samples: list = field(default_factory=list)                   # per band, per camera
  done_at: int = 0


class AheadFrame(_Ahead):
  """Sends the next frame to the host band by band as the ISP writes it, for
  a model whose frame input is the two camera buffers as they are (the frame
  tensor is each camera's buffer up to the end of its UV plane, one after the
  other). The last rows leave ~0.7 ms after they land, so the host has the
  whole 3.2 MB frame before camerad has published it, and what is left for
  the request is its floats (INFER_REQ with FRAME_PRELOADED).

  The frame loop's side is _Ahead's, with whole() for a frame that goes the
  old way. A frame is used only if every band was read after its rows landed
  by the published frame's own start-of-frame stamp. Every band's rows are
  read again after the publish and compared; a difference turns it off. The
  bands go straight from camera memory to the kernel.
  """
  _thread_name = 'jetlink-ahead-frame'
  _went = 'streamed'
  _runs = 'frames stream'
  _stopped = 'streaming frames ahead stopped; frames go whole when camerad publishes them'

  def __init__(self, cameras: Cameras, client, log, timing: RowTiming | None = None, bands: list[tuple[int, int]] | None = None,
               margin_ns: int = FRAME_MARGIN_NS):
    super().__init__(cameras, client, log, margin_ns, timing)
    main = cameras.main
    self.bands = bands or bands_for(main.height)
    self.camera_bytes = camera_frame_bytes(main)
    self.total = sum(length for stream in (cameras.main, cameras.extra) for _, length in stream.rows_range(0, stream.height))
    # how late each frame's last band started
    self._late: list[int] = []
    self._since_report.append(self._late)
    self._start()

  # -- the frame loop's side ------------------------------------------------

  def pieces(self, idx: tuple[int, int], top: int, bottom: int, fresh: bool = True) -> list[tuple[int, np.ndarray]]:
    """Rows [top, bottom) of both cameras' buffers `idx`, read fresh: (where
    in the frame tensor, the bytes, as they lie in camera memory). Without
    `fresh` the caller has just freshened those rows itself."""
    out = []
    for cam, stream in enumerate((self.cameras.main, self.cameras.extra)):
      if fresh:
        stream.freshen(idx[cam], top, bottom)
      view = stream.views[idx[cam]]
      for offset, length in stream.rows_range(top, bottom):
        if length:
          out.append((cam * self.camera_bytes + offset, view[offset:offset + length]))
    return out

  def whole(self) -> list[tuple[int, np.ndarray]]:
    """The published frame, all of it, for a frame that goes the old way:
    the frame loop sends these with its request."""
    cams = self.cameras
    return self.pieces((cams.main.last.idx, cams.extra.last.idx), 0, cams.main.height)

  def _make(self, frame_id: int, main: Published, extra: Published, transforms) -> EarlyFrame:
    # no transforms here: the host gets the frame as the camera made it
    return EarlyFrame(frame_id, main, extra)

  def _stale(self, early: EarlyFrame, transforms) -> str | None:
    sof = max(self.cameras.main.last.sof, self.cameras.extra.last.sof)
    for bottom, read_at in early.bands:
      if read_at < self.timing.landed(sof, bottom):
        return 'read before its rows landed'
    return None

  def summary(self) -> dict:
    out = super().summary()
    out['bands'] = len(self.bands)
    if self._late:
      late = sorted(self._late)
      out['last_band_late_ms'] = {'p50': round(late[len(late) // 2] / 1e6, 2), 'max': round(late[-1] / 1e6, 2)}
    return out

  # -- the thread -----------------------------------------------------------

  def _recheck_rows(self, early: EarlyFrame) -> None:
    cams = self.cameras
    for (top, bottom), was in zip(self.bands, early.samples, strict=True):
      for stream, made, sampled in zip((cams.main, cams.extra), (early.main, early.extra), was, strict=True):
        if not np.array_equal(stream.sample(made.idx, top, bottom), sampled):
          raise RowsChanged(f'frame {early.frame_id}: rows {top}-{bottom} changed after they were read')

  def _work(self, planned: EarlyFrame) -> None:
    cams, timing = self.cameras, self.timing
    sof = max(planned.main.sof, planned.extra.sof)
    idx = (planned.main.idx, planned.extra.idx)
    last = len(self.bands) - 1
    for b, (top, bottom) in enumerate(self.bands):
      ready = timing.landed(sof, bottom) + self.margin
      # awake through the last two: the one before the last must not start late
      sleep_until(ready, SPIN_NS if b >= last - 1 else 0)
      with self._lock:
        if self._stop or self._off is not None or planned.frame_id <= self._passed:
          return   # the frame loop has this frame: it goes whole
        read_at = now()
        if b == last:
          self._late.append(read_at - ready)
        planned.samples.append(tuple(stream.sample(i, top, bottom) for stream, i in zip((cams.main, cams.extra), idx, strict=True)))
        planned.bands.append((bottom, read_at))
        # no waiting for a host that is behind: the frame then goes whole
        if not self.client.send_frame_part(planned.frame_id, self.total, self.pieces(idx, top, bottom, fresh=False), wait=False):
          return
    with self._lock:
      planned.sent = True
      planned.done_at = now()
      self._early = planned


def _scheduling() -> tuple | None:
  """The calling thread's scheduling policy, priority and CPUs, where the
  platform has them."""
  try:
    return os.sched_getscheduler(0), os.sched_getparam(0).sched_priority, os.sched_getaffinity(0)
  except (OSError, AttributeError):
    return None


def _below(loop: tuple | None) -> None:
  """Put the calling thread one real-time priority under the frame loop's,
  on its CPUs: it works while the loop waits for a frame, and the loop
  preempts it the moment modeld has one. A thread left at normal priority
  could be descheduled holding the warp, with the frame loop waiting behind
  it. Best effort."""
  if loop is None:
    return
  policy, priority, cpus = loop
  try:
    os.sched_setaffinity(0, cpus)
    if policy in (os.SCHED_FIFO, os.SCHED_RR) and priority > 1:
      os.sched_setscheduler(0, policy, os.sched_param(priority - 1))
  except (OSError, AttributeError, ValueError):
    pass


def prepare(op, warp, log) -> Cameras | None:
  """The cameras for the early warp, and the warp's learning frames, made
  before the frame loop exists: connecting two streams and filling 16 MB of
  arrays is tens of ms, and the model state is built on a driving frame.
  None where there is no early warp to be had: the adapter hands over no
  cameras, or this device's camera memory is not one this module reads."""
  if not enabled():
    return None
  try:
    clients = getattr(op, 'camera_clients', lambda: None)()
    if clients is None:
      return None
    cameras = Cameras.over(*clients)
    if getattr(warp, 'gather_map', None) is not None:
      from jetlink.openpilot.warp import GatherMap
      GatherMap.prepare(warp)
    return cameras
  except Exception as error:
    log.warning("jetlink: no early warp here (%s: %s); frames warp when camerad publishes them", type(error).__name__, error)
    return None


def verifying() -> bool:
  return os.environ.get('JETLINK_AHEAD_VERIFY') == '1'


def enabled() -> bool:
  return os.environ.get('JETLINK_AHEAD', '1') != '0'
