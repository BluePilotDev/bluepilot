"""Search a stable Companion route catalog for the lifetime of the Bluetooth link."""
from datetime import datetime
import re
import unicodedata

from bluepilot.backend.companion import CAMERAS

SEARCH_HANDLE_BASE = 1 << 23
MAX_NAMES_PER_QUERY = 24


def search_tokens(value):
  folded = unicodedata.normalize("NFKD", value.casefold())
  return re.findall(r"[^\W_]+", "".join(char for char in folded if not unicodedata.combining(char)))


def _search_terms(route):
  terms = search_tokens(route["baseName"] + " " + route["timestamp"])
  try:
    recorded = datetime.fromisoformat(route["timestamp"])
  except ValueError:
    return terms
  parts = recorded.strftime("%A %a %B %b %Y %m %d %H %I %M %p")
  return [*terms, *search_tokens(parts), str(recorded.month), str(recorded.day), str(recorded.hour % 12 or 12)]


def _word_matches(term, words):
  return term in words if term.isdigit() else any(word.startswith(term) for word in words)


class RouteSearch:
  def __init__(self, routes):
    self._handles = {}
    self.refresh(routes)

  def refresh(self, routes):
    # Keep a name's handle for the lifetime of the link, including after unplugging its disk.
    self._rows = {}
    for position, row in enumerate(routes):
      index = self._handles.setdefault(row["baseName"], len(self._handles))
      self._rows[index] = position, row, _search_terms(row)

  def name(self, handle):
    entry = self._rows.get(handle - SEARCH_HANDLE_BASE)
    if entry is None:
      raise ValueError("Route is not in the Bluetooth catalog")
    return entry[1]["baseName"]

  def matches(self, request):
    if not isinstance(request, dict) or set(request) - {"text", "camera", "oldest", "names", "offset"}:
      raise ValueError("Invalid route search")
    text = request.get("text", "")
    camera = request.get("camera")
    oldest = request.get("oldest", False)
    names = request.get("names")
    offset = request.get("offset", 0)
    if (not isinstance(text, str) or len(text) > 128 or (camera is not None and
        (not isinstance(camera, str) or camera not in CAMERAS)) or type(oldest) is not bool or
        type(offset) is not int or not 0 <= offset < SEARCH_HANDLE_BASE or (names is not None and
        (not isinstance(names, list) or len(names) > MAX_NAMES_PER_QUERY or
         any(not isinstance(name, str) or len(name) > 255 for name in names)))):
      raise ValueError("Invalid route search filter")
    terms = search_tokens(text)
    date_prefix = text if re.fullmatch(r"\d{4}-\d{2}(?:-\d{2})?", text) else None
    if names is None:
      indexes = reversed(self._rows) if oldest else iter(self._rows)
    else:
      requested = {self._handles.get(name) for name in names}
      indexes = sorted(requested.intersection(self._rows), key=lambda index: self._rows[index][0], reverse=oldest)
    matched = []
    for index in indexes:
      _, row, words = self._rows[index]
      if camera is not None and camera not in row["cameras"]:
        continue
      if date_prefix is not None:
        if not row["timestamp"].startswith(date_prefix):
          continue
      elif text and (not terms or not all(_word_matches(term, words) for term in terms)):
        continue
      matched.append(index)
    return matched, offset

  def row(self, index):
    _, route, _ = self._rows[index]
    return {**route, "cameras": sorted(route["cameras"]), "catalogIndex": index + SEARCH_HANDLE_BASE}
