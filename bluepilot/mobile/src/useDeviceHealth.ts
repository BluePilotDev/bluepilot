import { useCallback, useEffect, useRef, useState } from 'react'
import { parseHealth } from './diagnosticsProtocol'
import type { DeviceHealth, LogLink } from './diagnosticsProtocol'
import { openDiagnosticsReader, sessionReader } from './diagnosticsTransport'
import type { DiagnosticsLink, DiagnosticsReader } from './diagnosticsTransport'

export const HEALTH_REFRESH_MS = 5_000
const TREND_SAMPLES = 24 // two minutes at the refresh rate

/**
 * Reads Diagnostics over the comma's media listener when it offers one, otherwise over the session. `link` belongs to
 * one session: when the session changes transport it changes too, and the reader opens again on the new session.
 */
export function useDiagnosticsReader(link: DiagnosticsLink | null, demo: boolean, transport: LogLink = 'ble') {
  const [reader, setReader] = useState<DiagnosticsReader | null>(null)
  useEffect(() => {
    if (!link) {
      setReader(null)
      return
    }
    if (demo) {
      setReader({ link: 'wifi', read: link.read, close: () => {} })
      return
    }
    const controller = new AbortController()
    let opened: DiagnosticsReader | null = null
    // Read over the session as soon as it connects, so the status shows at once; move to the media listener if offered.
    setReader(sessionReader(link, transport))
    void openDiagnosticsReader(link, controller.signal, transport).then(value => {
      opened = value
      if (controller.signal.aborted) value.close()
      else if (value.link === 'wifi') setReader(value)
    }).catch(() => {})
    return () => {
      controller.abort()
      opened?.close()
    }
    // The transport is read once per link: a session keeps its transport, and a new session brings a new link.
  }, [link, demo])
  const fallBack = useCallback(() => {
    const fallback = sessionReader(link as DiagnosticsLink, transport)
    setReader(previous => {
      previous?.close()
      return fallback
    })
    return fallback
  }, [link, transport])
  return { reader, fallBack }
}

export type HealthTrend = { cpuTemp: number[]; cpuLoad: number[] }

export const average = (values: readonly (number | null)[]) => {
  const numbers = values.filter((value): value is number => typeof value === 'number' && Number.isFinite(value))
  return numbers.length ? numbers.reduce((sum, value) => sum + value, 0) / numbers.length : null
}
export const maximum = (values: readonly (number | null)[]) => {
  const numbers = values.filter((value): value is number => typeof value === 'number' && Number.isFinite(value))
  return numbers.length ? Math.max(...numbers) : null
}

function advance(trend: HealthTrend, health: DeviceHealth): HealthTrend {
  const device = health.device
  const temp = device ? maximum(device.cpuTemp) : null
  const load = device ? average(device.cpu) : null
  const push = (series: number[], value: number | null) =>
    value === null ? series : [...series, value].slice(-TREND_SAMPLES)
  return { cpuTemp: push(trend.cpuTemp, temp), cpuLoad: push(trend.cpuLoad, load) }
}

export type DeviceHealthState = {
  health: DeviceHealth | null; trend: HealthTrend; loading: boolean; error: string; checkedAt: number | null; refresh: () => void
}

/** Polls the comma's health while `active` and the app is in front. One reader serves Home, Device and Logs. */
export function useDeviceHealth(reader: DiagnosticsReader | null, active: boolean): DeviceHealthState {
  const [health, setHealth] = useState<DeviceHealth | null>(null)
  const [trend, setTrend] = useState<HealthTrend>({ cpuTemp: [], cpuLoad: [] })
  const [loading, setLoading] = useState(false)
  const [error, setError] = useState('')
  const [checkedAt, setCheckedAt] = useState<number | null>(null)
  // The reader in use for the read in flight. A read on a reader that was replaced (Bluetooth, then Wi-Fi) neither
  // blocks the new reader nor writes its result.
  const reading = useRef<DiagnosticsReader | null>(null)
  const connected = reader !== null

  useEffect(() => {
    // Only a lost link clears the readings: moving the same link from Bluetooth to Wi-Fi keeps them on screen.
    if (connected) return
    setHealth(null)
    setTrend({ cpuTemp: [], cpuLoad: [] })
    setError('')
  }, [connected])

  const refresh = useCallback(async () => {
    if (!reader || reading.current === reader) return
    reading.current = reader
    setLoading(true)
    try {
      const next = parseHealth(await reader.read('health', 0))
      if (reading.current !== reader) return
      setHealth(next)
      setTrend(previous => advance(previous, next))
      setCheckedAt(Date.now())
      setError('')
    } catch {
      if (reading.current === reader) setError('Could not read device health.')
    } finally {
      if (reading.current === reader) {
        reading.current = null
        setLoading(false)
      }
    }
  }, [reader])

  useEffect(() => {
    if (!reader || !active) return
    void refresh()
    const timer = setInterval(() => { if (!document.hidden) void refresh() }, HEALTH_REFRESH_MS)
    return () => clearInterval(timer)
  }, [reader, active, refresh])

  return { health, trend, loading, error, checkedAt, refresh: () => void refresh() }
}
