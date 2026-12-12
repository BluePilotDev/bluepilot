type ByteCount = { count: number; bytes: number }
export type StorageReport = {
  revision: 1
  disk: { total: number; free: number }
  previews: ByteCount & { limit: number }
  readyExports: ByteCount
  busy?: true
  cleared?: ByteCount
}

const validSize = (value: unknown): value is number => typeof value === 'number' && Number.isSafeInteger(value) && value >= 0
const validCount = (value: ByteCount | undefined) => value && validSize(value.count) && validSize(value.bytes)

export function parseStorageReport(value: unknown): StorageReport {
  const data = value as StorageReport | null
  if (data?.revision !== 1 || !validSize(data.disk?.total) || !validSize(data.disk?.free) || data.disk.free > data.disk.total ||
      !validCount(data.previews) || !validSize(data.previews.limit) || data.previews.bytes > data.previews.limit ||
      !validCount(data.readyExports) || (data.cleared !== undefined && !validCount(data.cleared)) ||
      (data.busy !== undefined && data.busy !== true)) throw new Error('Invalid storage data from the comma.')
  return data
}

export type RouteStorageReview = {
  route: string
  segments: number
  missing: number
  partial: boolean
  sources: { source: 'internal' | 'external'; copies: number; bytes: number; locked: number }[]
}

export function parseRouteStorageReview(value: unknown, route: string): RouteStorageReview | { route: string; pending: true } {
  const data = value as (RouteStorageReview & { pending?: true }) | null
  if (data?.route !== route) throw new Error('Reopen this recording to check its storage.')
  if (data.pending === true) return { route, pending: true }
  if (data.pending !== undefined || !validSize(data.segments) || !validSize(data.missing) || typeof data.partial !== 'boolean' ||
      (data.missing > 0 && !data.partial) || !Array.isArray(data.sources) || data.sources.length > 2 ||
      data.sources.some(item => (item?.source !== 'internal' && item?.source !== 'external') ||
        !validSize(item.copies) || item.copies === 0 || !validSize(item.bytes) || !validSize(item.locked) || item.locked > item.copies) ||
      new Set(data.sources.map(item => item.source)).size !== data.sources.length) {
    throw new Error('Invalid recording storage data from the comma.')
  }
  const copies = data.sources.reduce((total, item) => total + item.copies, 0)
  if (!validSize(copies) || data.segments > copies || data.sources.some(item => item.copies > 0 && data.segments === 0)) {
    throw new Error('Invalid recording storage data from the comma.')
  }
  return data
}

export type RemovalReview = { route: string; token: number; segments: number; copies: number; bytes: number; expiresIn: number }
export type RemovalReceipt = { route: string; removed: number; reviewed: number }
export type PendingRemoval = { route: string; pending: true }

export function parseRecordingRemoval(value: unknown, route: string, stage: 'review'): RemovalReview | PendingRemoval
export function parseRecordingRemoval(value: unknown, route: string, stage: 'confirm'): RemovalReceipt | PendingRemoval
export function parseRecordingRemoval(value: unknown, route: string, stage: 'review' | 'confirm') {
  const data = value as Partial<RemovalReview & RemovalReceipt & PendingRemoval & { error: string }> | null
  if (data?.route !== route) throw new Error('Reopen this recording before removing it.')
  if (typeof data.error === 'string' && data.error.length <= 160) throw new Error(data.error)
  if (data.pending === true) return { route, pending: true } as const
  if (stage === 'review' && validSize(data.token) && data.token > 0 && data.token < 2 ** 24 &&
      validSize(data.segments) && data.segments > 0 && validSize(data.copies) && data.copies >= data.segments &&
      validSize(data.bytes) && validSize(data.expiresIn) && data.expiresIn > 0 && data.expiresIn <= 60) {
    return { route, token: data.token, segments: data.segments, copies: data.copies, bytes: data.bytes, expiresIn: data.expiresIn }
  }
  if (stage === 'confirm' && validSize(data.removed) && validSize(data.reviewed) && data.reviewed > 0 && data.removed <= data.reviewed) {
    return { route, removed: data.removed, reviewed: data.reviewed }
  }
  throw new Error('Recording removal could not be verified.')
}
