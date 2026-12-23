"""Remove identifying values from log text before it leaves the comma.

The phone applies the same rules again before copying or sharing (src/logRedaction.ts). Keep the two in step.
"""
import re

KEY_VALUE = r"""(["']?\b(?:{keys})["']?\s*[:=]\s*)(?:"[^"]*"|'[^']*'|\[[^\]]*\]|[^\s,;}}\]]+)"""
_RULES = (
  (re.compile(r"\bBearer\s+[\w.~+/=-]+", re.I), "Bearer <secret>"),
  (re.compile(r"\beyJ[\w-]{8,}\.[\w-]{8,}\.[\w-]{8,}"), "<token>"),
  # Key/value pairs next, so the generic patterns below do not split them.
  (re.compile(KEY_VALUE.format(keys=r"lat|lng|lon|latitude|longitude|bearing|position|location|destination"), re.I),
   r"\1<location>"),
  (re.compile(KEY_VALUE.format(keys=r"vin|car_vin|carvin"), re.I), r"\1<vin>"),
  (re.compile(KEY_VALUE.format(keys=r"dongle_?id|dongle"), re.I), r"\1<dongle-id>"),
  (re.compile(KEY_VALUE.format(keys=r"ssid|wifi_?name|network_?name|bssid"), re.I), r"\1<wifi-name>"),
  (re.compile(KEY_VALUE.format(keys=r"token|secret|password|passwd|api_?key|cookie|imei|serial_?(?:number|no)|hardware_?serial"), re.I),
   r"\1<secret>"),
  # A route or segment name starts with the dongle ID: 0123456789abcdef|2026-01-01--10-00-00
  (re.compile(r"\b[0-9a-f]{16}(?=[|_/]|--\d)"), "<dongle-id>"),
  (re.compile(r"(?<![\w.])-?\d{1,2}\.\d{4,}\s*,\s*-?\d{1,3}\.\d{4,}(?![\w.])"), "<location>"),
  (re.compile(r"\b(?=[A-HJ-NPR-Z0-9]{17}\b)(?=(?:[A-HJ-NPR-Z]*\d){2})(?=(?:\d*[A-HJ-NPR-Z]){2})[A-HJ-NPR-Z0-9]{17}\b"), "<vin>"),
  (re.compile(r"\b(?:[0-9A-Fa-f]{2}:){5}[0-9A-Fa-f]{2}\b"), "<mac>"),
  (re.compile(r"\b[\w.+-]+@[\w-]+(?:\.[\w-]+)+\b"), "<email>"),
)


def redact(text, identifiers=()):
  """Return text without locations, VINs, dongle IDs, Wi-Fi names, addresses or secrets.

  identifiers are exact values known on this comma (its dongle IDs), removed wherever they appear.
  """
  for value in identifiers:
    if isinstance(value, str) and len(value) >= 8:
      text = text.replace(value, "<dongle-id>")
  for pattern, replacement in _RULES:
    text = pattern.sub(replacement, text)
  return text


def device_identifiers(params):
  """The comma's own identifiers, read once per session."""
  values = []
  for key in ("DongleId", "SunnylinkDongleId", "HardwareSerial"):
    try:
      value = params.get(key)
    except Exception:  # an undeclared key raises UnknownKeyName
      continue
    if isinstance(value, bytes):
      value = value.decode(errors="ignore")
    if isinstance(value, str) and value.strip():
      values.append(value.strip())
  return tuple(values)
