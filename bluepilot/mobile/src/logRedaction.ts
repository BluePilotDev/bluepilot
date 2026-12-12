/**
 * The comma redacts log text before sending it (bluepilot/system/bluetooth/log_redaction.py). The phone applies the
 * same rules again before copying or sharing, so an older comma or a pasted terminal transcript is covered too.
 * Keep the two in step. No lookbehind: older iOS WebKit rejects it.
 */
const keyValue = (keys: string) => new RegExp(`(["']?\\b(?:${keys})["']?\\s*[:=]\\s*)(?:"[^"]*"|'[^']*'|\\[[^\\]]*\\]|[^\\s,;}\\]]+)`, 'gi')

const RULES: readonly [RegExp, string][] = [
  [/\bBearer\s+[\w.~+/=-]+/gi, 'Bearer <secret>'],
  [/\beyJ[\w-]{8,}\.[\w-]{8,}\.[\w-]{8,}/g, '<token>'],
  [keyValue('lat|lng|lon|latitude|longitude|bearing|position|location|destination'), '$1<location>'],
  [keyValue('vin|car_vin|carvin'), '$1<vin>'],
  [keyValue('dongle_?id|dongle'), '$1<dongle-id>'],
  [keyValue('ssid|wifi_?name|network_?name|bssid'), '$1<wifi-name>'],
  [keyValue('token|secret|password|passwd|api_?key|cookie|imei|serial_?(?:number|no)|hardware_?serial'), '$1<secret>'],
  [/\b[0-9a-f]{16}(?=[|_/]|--\d)/g, '<dongle-id>'],
  [/(^|[^\w.])-?\d{1,2}\.\d{4,}\s*,\s*-?\d{1,3}\.\d{4,}(?![\w.])/g, '$1<location>'],
  [/\b(?=[A-HJ-NPR-Z0-9]{17}\b)(?=(?:[A-HJ-NPR-Z]*\d){2})(?=(?:\d*[A-HJ-NPR-Z]){2})[A-HJ-NPR-Z0-9]{17}\b/g, '<vin>'],
  [/\b(?:[0-9A-Fa-f]{2}:){5}[0-9A-Fa-f]{2}\b/g, '<mac>'],
  [/\b[\w.+-]+@[\w-]+(?:\.[\w-]+)+\b/g, '<email>'],
]

export function redactLog(text: string) {
  return RULES.reduce((value, [pattern, replacement]) => value.replace(pattern, replacement), text)
}
