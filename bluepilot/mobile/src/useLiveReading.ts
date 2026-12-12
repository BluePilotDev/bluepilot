import { useEffect, useState } from 'react'
import type { LiveConnection } from './bluetooth'
import { freshLiveReading } from './liveTelemetry'
import type { LiveReading } from './liveTelemetry'

export function useLiveReading(connection: LiveConnection | null) {
  const [current, setCurrent] = useState<{ source: LiveConnection; reading: LiveReading | null } | null>(null)

  useEffect(() => {
    setCurrent(null)
    if (!connection) return
    let stopped = false
    let requesting = false
    let generation = 0
    let lastDeviceTime = -1
    let next: ReturnType<typeof setTimeout>
    let expiry: ReturnType<typeof setTimeout>
    const visible = () => !stopped && document.visibilityState === 'visible'

    async function poll() {
      if (!connection || !visible() || requesting) return
      requesting = true
      const requestGeneration = generation
      const start = performance.now()
      let delay = 100
      try {
        const frame = await connection.getLiveSnapshot()
        if (!visible() || requestGeneration !== generation) return
        if (frame.deviceTime < lastDeviceTime) throw new Error('Live telemetry moved backwards.')
        lastDeviceTime = frame.deviceTime
        clearTimeout(expiry)
        function display() {
          if (!connection || !visible()) return
          const { reading, expiresIn } = freshLiveReading(frame, performance.now() - start)
          setCurrent({ source: connection, reading })
          if (reading) expiry = setTimeout(display, Math.ceil(expiresIn))
        }
        display()
      } catch {
        delay = 350
      } finally {
        requesting = false
        if (visible()) next = setTimeout(() => void poll(), Math.max(0, delay - (performance.now() - start)))
      }
    }

    function visibility() {
      generation++
      clearTimeout(next)
      clearTimeout(expiry)
      setCurrent(null)
      if (visible()) void poll()
    }

    document.addEventListener('visibilitychange', visibility)
    void poll()
    return () => {
      stopped = true
      clearTimeout(next)
      clearTimeout(expiry)
      document.removeEventListener('visibilitychange', visibility)
    }
  }, [connection])

  return connection && current?.source === connection ? current.reading : null
}
