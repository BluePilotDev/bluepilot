"""Params for the Companion Bluetooth service.

The service runs as root (BlueZ and the radio need it), while every openpilot process runs as the user that owns the
params folder. Params writes each value through a 0600 temp file, so a value root writes is readable by root alone:
the manager then fails to copy the params into the boot log and stops at boot, and every reader sees the setting as
unset. Each write here hands the file back to the folder's owner, which leaves it exactly as an openpilot process
would have written it.
"""
import os
import threading


class ServiceParams:
  """Wraps Params; writes leave the value owned by the params folder's owner."""

  def __init__(self, params=None):
    if params is None:
      from openpilot.common.params import Params
      params = Params()
    self._params = params

  def __getattr__(self, name):
    return getattr(self._params, name)

  def _own(self, key):
    if os.geteuid() != 0:
      return
    path = self._params.get_param_path(key)
    folder = os.stat(os.path.dirname(path))
    try:
      os.chown(path, folder.st_uid, folder.st_gid)
    except FileNotFoundError:
      pass  # removed again before we got to it

  # Python Params queues a write on a background thread unless block=True, so each write here blocks: the file
  # must exist before it can be handed over.
  def put(self, key, value, block=True):
    result = self._params.put(key, value, block=True)
    self._own(key)
    return result

  def put_bool(self, key, value, block=True):
    result = self._params.put_bool(key, value, block=True)
    self._own(key)
    return result

  def put_nonblocking(self, key, value):
    threading.Thread(target=self.put, args=(key, value)).start()

  def put_bool_nonblocking(self, key, value):
    threading.Thread(target=self.put_bool, args=(key, value)).start()
