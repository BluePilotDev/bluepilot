import { useEffect, useState } from 'react'
import { advanceAcceleratorTrend } from './acceleratorOverview'
import type { AcceleratorOverview, AcceleratorTrend } from './acceleratorOverview'
import type { CompanionConnection } from './bluetooth'

type Status = { owner: CompanionConnection; data?: AcceleratorOverview; trend: AcceleratorTrend | null; failed: boolean }

export function useAcceleratorOverview(connection: CompanionConnection | null) {
  const [current, setCurrent] = useState<Status | null>(null)
  useEffect(() => {
    if (!connection) return
    const owner = connection
    let closed = false
    let request: AbortController | null = null
    let pollTimer: ReturnType<typeof setTimeout> | undefined
    let expiry: ReturnType<typeof setTimeout> | undefined
    const visible = () => !closed && document.visibilityState === 'visible'

    async function poll() {
      if (!visible() || request) return
      const task = request = new AbortController()
      const startedAt = performance.now()
      let delay = 1000
      try {
        const data = await owner.getAcceleratorOverview(task.signal)
        if (task.signal.aborted || !visible()) return
        const receivedAt = performance.now()
        const transferMs = receivedAt - startedAt
        setCurrent(previous => ({
          owner, data, failed: false,
          trend: advanceAcceleratorTrend(previous?.owner === owner ? previous.trend : null, data, receivedAt, transferMs),
        }))
        clearTimeout(expiry)
        if (data.readings) {
          expiry = setTimeout(() => setCurrent(previous => previous?.data === data ? { ...previous, trend: null } : previous),
            Math.max(0, 8000 - data.readings.ageMs - transferMs))
        }
      } catch {
        delay = 4000
        if (!task.signal.aborted) setCurrent({ owner, failed: true, trend: null })
      } finally {
        request = null
        if (visible()) pollTimer = setTimeout(() => void poll(), Math.max(0, delay - (performance.now() - startedAt)))
      }
    }

    function visibility() {
      clearTimeout(pollTimer)
      clearTimeout(expiry)
      request?.abort()
      setCurrent(null)
      if (visible()) void poll()
    }

    document.addEventListener('visibilitychange', visibility)
    void poll()
    return () => {
      closed = true
      request?.abort()
      clearTimeout(pollTimer)
      clearTimeout(expiry)
      document.removeEventListener('visibilitychange', visibility)
    }
  }, [connection])
  return current?.owner === connection ? current : null
}
