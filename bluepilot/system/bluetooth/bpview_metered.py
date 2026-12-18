"""BP view's metered Wi-Fi (BPViewMeteredWifi): while a drive has BP view streaming to the paired phone, the comma marks the
Wi-Fi it is on metered, and when the drive ends it puts each connection it changed back as it was.

On a metered network openpilot's uploader holds back video nobody asked for (qlogs still upload) and the updater waits, so
a phone hotspot's cellular data goes to BP view. A drive keeps the mark until it ends, though BP view reconnects many times
in one. A Wi-Fi already metered is left alone: the phone hotspot the app saves is metered for good (phone_hotspot.py), as it
is always cellular. So is the comma's own hotspot.

NetworkManager keeps the change in memory only (Update2 IN_MEMORY): the profile on disk is not touched, a reboot drops the
change, and the saved password stays (an update without secrets keeps them). openpilot reads the in-memory profile first
(/run/NetworkManager/system-connections, HARDWARE.get_network_metered). The connections changed and their values before
are kept in STATE_FILE, so a restarted service still puts them back.
"""
from collections.abc import Callable
from contextlib import suppress
import json
import os
from pathlib import Path

from bluepilot.system.bluetooth import link_log, setup
from bluepilot.system.bluetooth.phone_hotspot import CONNECTION, SETTINGS, SETTINGS_PATH, NetworkManager

PARAM = "BPViewMeteredWifi"
STATE_FILE = setup.STATE / "bpview-metered"
IN_MEMORY = 0x2  # NM_SETTINGS_UPDATE2_FLAG_IN_MEMORY: the profile on disk stays as it was, shadowed until a reboot
METERED_YES = 1  # NM_METERED_YES; 0 is unknown and 2 no


def _metered(settings) -> int:
  return int(dict(settings.get("connection", {})).get("metered", ("i", 0))[1])


def _with_metered(settings, value: int):
  connection = dict(settings["connection"])
  connection["metered"] = ("i", value)
  return {**settings, "connection": connection}


class Metering:
  """Marks the comma's Wi-Fi metered for a drive with BP view, and puts it back after. update() runs every few seconds."""

  def __init__(self, manager_factory: Callable[[], NetworkManager] = NetworkManager, state_file: Path = STATE_FILE):
    self._factory = manager_factory
    self._state_file = state_file
    self._changed = self._load()  # uuid -> its metered value before

  def _load(self) -> dict[str, int]:
    with suppress(OSError, ValueError):
      value = json.loads(self._state_file.read_text())
      if isinstance(value, dict):
        return {uuid: before for uuid, before in value.items() if isinstance(uuid, str) and isinstance(before, int)}
    return {}

  def _save(self) -> None:
    if not self._changed:
      with suppress(FileNotFoundError):
        self._state_file.unlink()
      return
    temporary = self._state_file.with_name(self._state_file.name + ".tmp")
    self._state_file.parent.mkdir(parents=True, exist_ok=True)
    temporary.write_text(json.dumps(self._changed))
    os.replace(temporary, self._state_file)

  @property
  def changed(self) -> dict[str, int]:
    return dict(self._changed)

  def update(self, onroad: bool | None, streaming: bool, enabled: bool) -> None:
    """onroad None (the phase unknown for a moment) changes nothing."""
    if onroad is None:
      return
    if not (onroad and enabled):
      if self._changed:
        self._restore()
      return
    if streaming:
      self._mark()

  def _mark(self) -> None:
    with self._factory() as manager:
      path = manager.active_connection(manager.device())
      if path is None:
        return
      settings = dict(manager.call(path, CONNECTION, "GetSettings")[0])
      wireless = dict(settings.get("802-11-wireless", {}))
      uuid = dict(settings.get("connection", {})).get("uuid", ("s", ""))[1]
      if not uuid or uuid in self._changed or wireless.get("mode", ("s", ""))[1] == "ap":
        return
      before = _metered(settings)
      if before == METERED_YES:
        return
      # Saved first: a crash between the two leaves a note to put back a value that was never changed, which is harmless
      self._changed[uuid] = before
      self._save()
      manager.call(path, CONNECTION, "Update2", "a{sa{sv}}ua{sv}", (_with_metered(settings, METERED_YES), IN_MEMORY, {}))
    link_log.note("BP view: marked the comma's Wi-Fi metered for this drive")

  def _restore(self) -> None:
    restored = 0
    with self._factory() as manager:
      for uuid, before in list(self._changed.items()):
        try:
          path = manager.call(SETTINGS_PATH, SETTINGS, "GetConnectionByUuid", "s", (uuid,))[0]
        except OSError:
          del self._changed[uuid]  # the connection is gone: nothing to put back
          continue
        settings = dict(manager.call(path, CONNECTION, "GetSettings")[0])
        if _metered(settings) == METERED_YES:
          manager.call(path, CONNECTION, "Update2", "a{sa{sv}}ua{sv}", (_with_metered(settings, before), IN_MEMORY, {}))
        del self._changed[uuid]
        restored += 1
    self._save()
    if restored:
      link_log.note(f"BP view: put back the metered setting of {restored} Wi-Fi network(s) after the drive")
