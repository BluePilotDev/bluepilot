export type AcceleratorLogEntry = {
  code: string
  severity: 'warning' | 'error'
  message: string
  timestamp: number | null
}

type AcceleratorLog = { entries: AcceleratorLogEntry[]; alerts: AcceleratorLogEntry[] }

export type AcceleratorDiagnostics = {
  revision: 1
  logAvailable: boolean
  jetlink: AcceleratorLog
  chestnut: AcceleratorLog
}

function isRecord(value: unknown): value is Record<string, unknown> {
  return value !== null && typeof value === 'object'
}

function isEntry(value: unknown): value is AcceleratorLogEntry {
  return isRecord(value) && typeof value.code === 'string' && typeof value.message === 'string' &&
    (value.severity === 'error' || value.severity === 'warning') &&
    (value.timestamp === null || (typeof value.timestamp === 'number' && Number.isSafeInteger(value.timestamp) &&
      value.timestamp > 0 && value.timestamp < 253402300800))
}

function isLog(value: unknown): value is AcceleratorLog {
  return isRecord(value) && Array.isArray(value.alerts) && value.alerts.every(isEntry) &&
    Array.isArray(value.entries) && value.entries.every(isEntry)
}

export function parseAcceleratorDiagnostics(value: unknown): AcceleratorDiagnostics {
  if (!isRecord(value) || value.revision !== 1 || typeof value.logAvailable !== 'boolean' ||
      !isLog(value.jetlink) || !isLog(value.chestnut)) {
    throw new Error('Unsupported Big Model diagnostics from the comma.')
  }
  return { revision: 1, logAvailable: value.logAvailable, jetlink: value.jetlink, chestnut: value.chestnut }
}
