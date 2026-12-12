import type { ClipTiming, RouteClip, RouteDetails } from './companionApi'
import type { RecentDrive } from './recentDrives'
import { buildDriveTimeline } from './routeTimeline.ts'

export function summarizeDriveMetrics(clips: RouteClip[], timing: ReadonlyMap<number, ClipTiming>, metric: boolean) {
  let meters = 0
  let speedSeconds = 0
  let topMps = 0
  let assistSeconds = 0
  let engaged = 0
  let disengagements = 0
  let alerts = 0
  let laneChanges = 0
  let stops = 0
  const coverage = { clips: 0, speed: 0, assist: 0, alerts: 0, laneChanges: 0, stops: 0 }

  for (const clip of clips) {
    const metrics = timing.get(clip.number)?.metrics
    if (!metrics) continue
    coverage.clips++
    if (metrics.speed) {
      const speed = metrics.speed
      if (speed.seconds > 0) coverage.speed++
      speedSeconds += speed.seconds
      meters += speed.meters
      topMps = Math.max(topMps, speed.topMps)
    }
    if (metrics.assist) {
      coverage.assist++
      assistSeconds += metrics.assist.seconds
      engaged += metrics.assist.engaged
      disengagements += metrics.assist.disengagements
    }
    if (metrics.alerts !== undefined) {
      coverage.alerts++
      alerts += metrics.alerts
    }
    if (metrics.laneChanges !== undefined) {
      coverage.laneChanges++
      laneChanges += metrics.laneChanges
    }
    if (metrics.stops !== undefined) {
      coverage.stops++
      stops += metrics.stops
    }
  }

  const speed = (mps: number) => `${(mps * (metric ? 3.6 : 2.23694)).toFixed(1)} ${metric ? 'km/h' : 'mph'}`
  const details: RouteDetails = {
    distance: speedSeconds > 0 ? `${(meters / (metric ? 1000 : 1609.344)).toFixed(1)} ${metric ? 'km' : 'mi'}` : undefined,
    avgSpeed: speedSeconds > 0 ? speed(meters / speedSeconds) : undefined,
    topSpeed: speedSeconds > 0 || topMps > 0 ? speed(topMps) : undefined,
    driveStats: {
      opEngagedPercent: assistSeconds > 0 ? Math.round(engaged / assistSeconds * 1000) / 10 : undefined,
      disengagementCount: assistSeconds > 0 ? disengagements : undefined,
      alertCount: coverage.alerts ? alerts : undefined,
      laneChanges: coverage.laneChanges ? laneChanges : undefined,
      stops: coverage.stops ? stops : undefined,
    },
  }
  return { details, coverage }
}

export function recentDriveSummary(drive: RecentDrive) {
  const { overview, timing, timingComplete } = drive
  const measured = new Map(timing.map(clip => [clip.number, clip]))
  const timeline = buildDriveTimeline(overview.clips, measured)
  const { details, coverage } = summarizeDriveMetrics(overview.clips, measured, overview.metric)
  const complete = (count: number) => timingComplete && count > 0 && count === overview.clips.length
  const cached = overview.details
  return {
    duration: timingComplete && !timeline.estimated && timeline.duration > 0 ? timeline.duration : undefined,
    distance: (complete(coverage.speed) ? details.distance : undefined) ?? cached.distance,
    avgSpeed: (complete(coverage.speed) ? details.avgSpeed : undefined) ?? cached.avgSpeed,
    topSpeed: (complete(coverage.speed) ? details.topSpeed : undefined) ?? cached.topSpeed,
    engaged: (complete(coverage.assist) ? details.driveStats?.opEngagedPercent : undefined) ?? cached.driveStats?.opEngagedPercent,
    alerts: (complete(coverage.alerts) ? details.driveStats?.alertCount : undefined) ?? cached.driveStats?.alertCount,
    start: cached.startLocation,
    end: cached.endLocation,
    keepLonger: overview.keepLonger,
  }
}
