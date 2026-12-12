import assert from 'node:assert/strict'
import test from 'node:test'
import { recentDriveSummary, summarizeDriveMetrics } from './routeMetrics.ts'
import type { ClipTiming, RouteClip } from './companionApi'
import type { RecentDrive } from './recentDrives'

test('combines observed distances and weights speed and assistance by their own recorded durations', () => {
  const clips: RouteClip[] = [0, 1, 3].map(number => ({ number, cameras: ['lq'] }))
  const timing = new Map<number, ClipTiming>([
    [0, { number: 0, metrics: {
      speed: { seconds: 10, meters: 100, topMps: 18 }, assist: { seconds: 10, engaged: 0, disengagements: 0 }, alerts: 0, stops: 2,
    } }],
    [3, { number: 3, metrics: {
      speed: { seconds: 30, meters: 900, topMps: 31 }, assist: { seconds: 30, engaged: 30, disengagements: 2 }, laneChanges: 1, stops: 1,
    } }],
    [2, { number: 2, metrics: { speed: { seconds: 60, meters: 4000, topMps: 80 } } }],
  ])
  const metric = summarizeDriveMetrics(clips, timing, true)
  assert.deepEqual(metric.coverage, { clips: 2, speed: 2, assist: 2, alerts: 1, laneChanges: 1, stops: 2 })
  assert.deepEqual(metric.details, {
    distance: '1.0 km', avgSpeed: '90.0 km/h', topSpeed: '111.6 km/h',
    driveStats: { opEngagedPercent: 75, disengagementCount: 2, alertCount: 0, laneChanges: 1, stops: 3 },
  })
  assert.equal(summarizeDriveMetrics(clips, timing, false).details.avgSpeed, '55.9 mph')
})

test('a readable clip index with no recorded metrics keeps unknown values distinct from zero', () => {
  const result = summarizeDriveMetrics([{ number: 5, cameras: [] }], new Map([[5, { number: 5 }]]), true)
  assert.equal(result.coverage.clips, 0)
  assert.equal(result.details.distance, undefined)
  assert.equal(result.details.driveStats?.alertCount, undefined)
  assert.equal(result.details.driveStats?.opEngagedPercent, undefined)
})

test('route rows show recorded bounds and whole-drive metrics only where coverage supports them', () => {
  const route = { baseName: 'sample', timestamp: '2026-05-26T08:14:00', catalogIndex: 0, segments: 2, cameras: ['lq'] as const }
  const drive: RecentDrive = {
    route: { ...route, cameras: [...route.cameras] }, checkedAt: 1, logs: [], timingComplete: true,
    overview: { route: route.baseName, clips: [{ number: 0, cameras: ['lq'] }, { number: 1, cameras: ['lq'] }],
      metric: true, details: { startLocation: 'Sample area' } },
    timing: [
      { number: 0, startMs: 2000, endMs: 62000, metrics: { speed: { seconds: 40, meters: 500, topMps: 22 }, alerts: 0 } },
      { number: 1, startMs: 62000, endMs: 81000, metrics: { speed: { seconds: 10, meters: 70, topMps: 14 } } },
    ],
  }
  const ready = recentDriveSummary(drive)
  assert.equal(ready.duration, 79)
  assert.equal(ready.distance, '0.6 km')
  assert.equal(ready.alerts, undefined)
  assert.equal(ready.start, 'Sample area')
  const incomplete = recentDriveSummary({ ...drive, timing: drive.timing.slice(0, 1), timingComplete: false })
  assert.equal(incomplete.duration, undefined)
  assert.equal(incomplete.distance, undefined)
  assert.equal(incomplete.start, 'Sample area')
})
