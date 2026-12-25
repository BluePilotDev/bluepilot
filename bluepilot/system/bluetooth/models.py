"""The comma's Models catalog and parked requests, shared with Companion."""
import time

from openpilot.bluepilot import jetlink_adapter
from openpilot.cereal import messaging
from openpilot.selfdrive.ui.bp.lib.jetlink_status import picker_default_big_model
from openpilot.sunnypilot.models.fetcher import ModelFetcher, get_cached_bundles
from openpilot.sunnypilot.models.helpers import ACTIVE_BUNDLE_KEYS, get_selected_bundle, resolve_bundle_by_ref
from openpilot.sunnypilot.models.model_name import DEFAULT_BIG_MODEL, DEFAULT_MODEL

from bluepilot.jetlink_adapter.catalog import is_jetlinks, lists_jetlink
from bluepilot.system.bluetooth import model_details

SOURCES = ("qcom", "chestnut")
SLOTS = {"qcom": "small", "chestnut": "big"}
DOWNLOAD_REF = "ModelManager_DownloadRef"
PAGE_SIZE = 20
MAX_HANDLE = (1 << 24) - 1


def _text(value, default=""):
  if not isinstance(value, str):
    return default
  return "".join(char if char.isprintable() else " " for char in value)[:120].strip() or default


class ModelCatalog:
  def __init__(self, params):
    self._params = params
    # Handles stay bound to a source, origin, and ref for the lifetime of this session.
    self._handles: dict[tuple[str, str, str], int] = {}
    self._choices: dict[int, tuple[str, str, str]] = {}
    self._pages: dict[str, list[dict]] = {}
    self._messages = None
    self._request = None

  def _cache(self, source):
    return self._params.get(f"ModelManager_ModelsCache{ModelFetcher.MODEL_SOURCES[source][1]}")

  def _origin(self, source):
    if source == "qcom":
      return "comma"
    return "JetLink" if is_jetlinks(self._cache(source)) else "Chestnut"

  def _default_name(self, source):
    if source == "qcom":
      return DEFAULT_MODEL
    return picker_default_big_model(self._params) or DEFAULT_BIG_MODEL

  def _handle(self, source, origin, ref):
    choice = (source, origin, ref)
    if (handle := self._handles.get(choice)) is None:
      handle = len(self._choices) + 1
      if handle > MAX_HANDLE:
        raise ValueError("Reconnect to load the model catalog")
      self._handles[choice] = handle
      self._choices[handle] = choice
    return handle

  def _read_rows(self, source):
    origin = self._origin(source)
    favorites = set((self._params.get("ModelManager_Favs") or "").split(";"))
    bundles = get_cached_bundles(self._params, source)
    cache = self._cache(source)
    dates = {row.get("ref"): _text(row.get("build_time"))[:32] for row in cache.get("bundles", []) if isinstance(row, dict)
             and isinstance(row.get("ref"), str)} if isinstance(cache, dict) else {}
    rows = []
    if bundles:
      rows.append({"handle": self._handle(source, origin, ""), "name": _text(self._default_name(source), "Default model"),
                   "group": "", "builtIn": True, "favorite": False})
    seen = set()
    for bundle in sorted(bundles, key=lambda item: item.index, reverse=True):
      if not bundle.ref or bundle.ref in seen:
        continue
      seen.add(bundle.ref)
      group = next((override.value for override in bundle.overrides if override.key == "folder"), "")
      rows.append({"handle": self._handle(source, origin, bundle.ref), "name": _text(bundle.displayName, _text(bundle.internalName, "Model")),
                   "group": _text(group), "builtIn": False, "favorite": bundle.ref in favorites,
                   "details": {"generation": bundle.generation, "runner": str(bundle.runner), "is20hz": bundle.is20hz,
                               "files": len(model_details.artifacts(bundle)), "builtAt": dates.get(bundle.ref, "")}})
    return rows

  def page(self, source, offset):
    if offset == 0 or source not in self._pages:
      self._pages[source] = self._read_rows(source)
    rows = self._pages[source]
    end = min(offset + PAGE_SIZE, len(rows))
    return {"revision": 1, "slot": SLOTS[source], "total": len(rows), "items": rows[offset:end],
            "nextOffset": end if end < len(rows) else None}

  def sizes(self, source):
    origin = self._origin(source)
    handles = {ref: handle for (key, host, ref), handle in self._handles.items() if key == source and host == origin and ref}
    return {"slot": SLOTS[source], **model_details.model_sizes(get_cached_bundles(self._params, source), handles, origin == "JetLink")}

  def _transfer(self, ref, slots):
    if ref or self._request:
      if self._messages is None:
        self._messages = messaging.SubMaster(["modelManagerSP"])
      sm = self._messages
      sm.update(0)
      stamp = sm.logMonoTime["modelManagerSP"]
      if sm.seen["modelManagerSP"] and sm.valid["modelManagerSP"] and 0 <= time.monotonic_ns() - stamp <= 3_000_000_000:
        bundle = sm["modelManagerSP"].selectedBundle
        request = self._request
        handle = request[2] if request and request[0] == bundle.ref and stamp >= request[1] else None
        # A failed bundle stays on the bus until the next selection. Don't attach it to a retry or a new session.
        failed = str(bundle.status) == "failed"
        if bundle.ref and ((bundle.ref == ref and not failed) or (handle and not ref and failed)):
          report = model_details.manager_transfer(bundle, _text(bundle.displayName, "Model"))
          if report:
            return {**report, "handle": handle}
    if not ref:
      self._request = None
      if slots["big"]["origin"] == "JetLink":
        report = model_details.jetlink_transfer(jetlink_adapter.status(), slots["big"]["selectedName"])
        if report:
          return {**report, "handle": slots["big"]["selectedHandle"]}
    return None

  def status(self):
    slots = {}
    for source in SOURCES:
      selected = get_selected_bundle(self._params, source)
      ref = selected.ref if selected is not None else ""
      origin = self._origin(source)
      sync = self._params.get(f"ModelManager_LastSyncTime{ModelFetcher.MODEL_SOURCES[source][1]}") or 0
      # Model manager stores monotonic nanoseconds. Keep comparisons exact on the phone.
      slots[SLOTS[source]] = {"selectedName": _text(selected.displayName if selected is not None else self._default_name(source), "Model"),
                             "selectedHandle": self._handles.get((source, origin, ref)), "origin": origin, "sync": str(sync)}
    ref = self._params.get(DOWNLOAD_REF)
    return {"revision": 1, "slots": slots, "busy": ref is not None or self._params.get_bool("ModelManager_ClearCache"),
            "transfer": self._transfer(ref, slots)}

  def _require_idle(self):
    if self._params.get(DOWNLOAD_REF) is not None or self._params.get_bool("ModelManager_ClearCache"):
      raise PermissionError("Wait for the comma's model manager to finish")

  def select(self, handle, can_write):
    if handle not in self._choices:
      raise ValueError("Load the comma's available models first")
    source, origin, ref = self._choices[handle]
    if origin != self._origin(source):
      raise ValueError("The model catalog changed. Reload it and choose again")
    if source == "chestnut":
      cached = self._cache(source)
      if is_jetlinks(cached) != lists_jetlink(cached):
        raise ValueError("The big-model hardware changed. Refresh the model catalog")
    self._require_idle()
    catalogs = {key: get_cached_bundles(self._params, key) for key in SOURCES}
    resolved = resolve_bundle_by_ref(ref, catalogs) if ref else None
    if not catalogs[source] or (ref and (resolved is None or resolved[1] != source)):
      raise ValueError("The model is no longer selectable for this hardware")
    selected = get_selected_bundle(self._params, source)
    self._require_idle()
    if not can_write():
      raise PermissionError("Park and pair before changing models")
    if ref == (selected.ref if selected is not None else ""):
      return
    if ref:
      self._request = (ref, time.monotonic_ns(), handle)
      self._params.put(DOWNLOAD_REF, ref, block=True)
    else:
      self._request = None
      self._params.remove(ACTIVE_BUNDLE_KEYS[source])

  def refresh(self, source, can_write):
    self._require_idle()
    if not can_write():
      raise PermissionError("Park and pair before refreshing models")
    self._params.put(f"ModelManager_LastSyncTime{ModelFetcher.MODEL_SOURCES[source][1]}", 0, block=True)
