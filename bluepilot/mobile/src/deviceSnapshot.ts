import { useEffect, useRef, useState } from 'react'
import type { CompanionConnection } from './bluetooth'
import type { DeviceStatus } from './companionApi'

export type DeviceSnapshot = { data: DeviceStatus; checkedAt: number }

export function useDeviceSnapshot(connection: CompanionConnection | null, identity: string | null, active: boolean) {
  const latest = useRef<{ source: CompanionConnection; snapshot: DeviceSnapshot } | null>(null)
  const [snapshot, setSnapshot] = useState<DeviceSnapshot | null>(null)
  const [loading, setLoading] = useState(false)
  const [error, setError] = useState('')
  const [revision, setRevision] = useState(0)
  const checkedRevision = useRef(-1)

  useEffect(() => {
    setError('')
    setLoading(false)
    const stored = latest.current
    if (stored?.source.identity !== identity) {
      latest.current = null
      setSnapshot(null)
    } else if (stored) {
      setSnapshot(stored.snapshot)
    }
    if (!connection || !active) return
    if (stored?.source === connection && revision === checkedRevision.current &&
        Date.now() - stored.snapshot.checkedAt < 30_000) return

    const request = new AbortController()
    setLoading(true)
    connection.getDeviceStatus(request.signal).then(data => {
      if (request.signal.aborted) return
      const result = { data, checkedAt: Date.now() }
      latest.current = { source: connection, snapshot: result }
      checkedRevision.current = revision
      setSnapshot(result)
    }).catch(() => {
      if (!request.signal.aborted) setError('Could not refresh the comma status over Bluetooth.')
    }).finally(() => {
      if (!request.signal.aborted) setLoading(false)
    })
    return () => request.abort()
  }, [active, connection, identity, revision])

  return { snapshot: latest.current?.source.identity === identity ? snapshot : null,
    loading, error, refresh: () => setRevision(value => value + 1) }
}
