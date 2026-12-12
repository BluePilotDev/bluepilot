import { useEffect, useState } from 'react'
import type { CompanionConnection } from './bluetooth'
import type { CatalogRoute, ClipTiming, RouteOverview } from './companionApi'
import type { RecentDrive } from './recentDrives'

export function useDriveIndex(connection: CompanionConnection | null, route: CatalogRoute, overview: RouteOverview | null,
                              active: boolean, saved?: RecentDrive) {
  const [timing, setTiming] = useState(() => new Map<number, ClipTiming>(saved?.timing.map(clip => [clip.number, clip])))
  const [state, setState] = useState<'idle' | 'loading' | 'complete' | 'failed'>(saved?.timingComplete ? 'complete' : 'idle')
  const [refresh, setRefresh] = useState(0)

  useEffect(() => {
    if (!connection || !active || !overview?.timeline) return
    const task = new AbortController()
    async function load() {
      if (!connection) return
      const known = new Set(overview?.clips.map(clip => clip.number))
      let offset: number | null = 0
      let started = Date.now()
      setState('loading')
      while (offset !== null && !task.signal.aborted) {
        const page = await connection.getRouteTiming(route, offset, task.signal)
        if (task.signal.aborted) return
        if (page.pending) {
          if (Date.now() - started > 15_000) throw new Error('Drive index timed out.')
          await new Promise(resolve => setTimeout(resolve, 240))
          continue
        }
        setTiming(previous => {
          const updated = new Map(previous)
          for (const clip of page.clips) if (known.has(clip.number)) updated.set(clip.number, clip)
          return updated
        })
        offset = page.nextOffset
        started = Date.now()
      }
      if (!task.signal.aborted) setState('complete')
    }
    // The first clip request gets the Bluetooth queue before route-wide indexing.
    const start = setTimeout(() => {
      void load().catch(() => {
        if (!task.signal.aborted) setState('failed')
      })
    }, 120)
    return () => { clearTimeout(start); task.abort() }
  }, [active, connection, overview, refresh, route])

  return { timing, state, retry: () => setRefresh(value => value + 1) }
}
