"""Parked camera preview preparation and bounded delivery."""
from collections.abc import Callable
from contextlib import suppress
from mmap import mmap
import secrets
import subprocess
from threading import Event, Lock, Thread

from cryptography.hazmat.primitives.ciphers import Cipher, algorithms, modes


class VideoStream:
  """Keep the established nonce, ciphertext and tag format without buffering the entire sealed movie."""
  BLOCK = 128 * 1024

  def __init__(self, data: bytes | mmap, key: bytes, aad: bytes):
    self.data = data
    self.nonce = secrets.token_bytes(12)
    self.writer = Cipher(algorithms.AES(key), modes.GCM(self.nonce)).encryptor()
    self.writer.authenticate_additional_data(aad)

  def __len__(self):
    return len(self.data) + 12 + 16

  def send(self, output, parked: Callable[[], bool]):
    output.write(self.nonce)
    for pos in range(0, len(self.data), self.BLOCK):
      if not parked():
        return  # No tag. The phone discards the incomplete transfer.
      output.write(self.writer.update(self.data[pos:pos + self.BLOCK]))
    output.write(self.writer.finalize() + self.writer.tag)


class RoadPreparation:
  """One optional encode for the current low-bandwidth minute. No queue of speculative work."""

  def __init__(self):
    self.lock = Lock()
    self.thread: Thread | None = None
    self.clip: str | None = None
    self.cancel = Event()
    self.pending: Callable[[Event], None] | None = None

  def start(self, clip: str, prepare: Callable[[Event], None]):
    with self.lock:
      if self.thread and self.thread.is_alive():
        if self.clip != clip:
          self.cancel.set()
          self.clip = clip
          self.pending = prepare
        return
      self.clip = clip
      self.pending = prepare
      self.thread = Thread(target=self._run, name="companion-road", daemon=True)
      self.thread.start()

  def _run(self):
    while True:
      with self.lock:
        # A seek can replace the target while the previous encoder is stopping.
        # Keep just the latest request and never run two encoders at once.
        prepare, self.pending = self.pending, None
        if prepare is None:
          self.thread = None
          return
        cancelled = self.cancel = Event()
      with suppress(OSError, ValueError, RuntimeError, subprocess.SubprocessError):
        prepare(cancelled)

  def finish(self, clip: str | None = None):
    """Share the running Road encode, or stop it before another camera needs the encoder."""
    with self.lock:
      thread = self.thread
      if thread is None or not thread.is_alive():
        return
      if clip is None or self.clip != clip:
        self.pending = None
        self.cancel.set()
    thread.join()


ROAD = RoadPreparation()
