import type { CompanionConnection } from './bluetooth'
import type { ClipTiming } from './companionApi'
import type { RecentDrive } from './recentDrives'

/** Indexes every demo drive up front, so the demo list shows the duration, distance and engagement a phone keeps for recent drives. */
export async function demoRecentDrives(connection: CompanionConnection, signal: AbortSignal): Promise<RecentDrive[]> {
  const { routes } = await connection.getRouteSearch({}, 0, signal) ?? { routes: [] }
  return Promise.all(routes.map(async route => {
    const overview = await connection.getRouteOverview(route, signal)
    const timing: ClipTiming[] = []
    for (let offset: number | null = 0; offset !== null;) {
      const page = await connection.getRouteTiming(route, offset, signal)
      timing.push(...page.clips)
      offset = page.nextOffset
    }
    return { route, overview, timing, timingComplete: true, checkedAt: Date.now(), logs: [] }
  }))
}
