import type { ExportJob } from './companionApi'
import type { ClipInfo, SavedClip } from './downloads'

const RETENTION_MS = 24 * 60 * 60 * 1000
type Draft = { id: number; created: number; info: ClipInfo }

const storage = (demo: boolean) => demo ? sessionStorage : localStorage
const key = (identity: string) => `companion-exports:${identity}`

export function savedExportCopy(saved: readonly SavedClip[], device: string, job: ExportJob) {
  const matching = saved.filter(clip => clip.export?.device === device && clip.export.id === job.id &&
    clip.number === job.first && clip.span?.last === job.last && (clip.span.camera ?? 'lq') === job.camera &&
    Boolean(clip.span.drivingOverlay) === job.drivingOverlay && Boolean(clip.span.onroad) === Boolean(job.onroad))
  if (matching.some(clip => clip.export?.created === job.created)) return 'confirmed'
  return matching.some(clip => clip.export?.created === undefined ||
    (job.receipt === undefined && Math.floor(clip.export.created) === job.created)) ? 'legacy' : null
}

export function exportDrafts(identity: string, demo: boolean): Draft[] {
  try {
    const raw = storage(demo).getItem(key(identity))
    const value: unknown = raw ? JSON.parse(raw) : []
    return Array.isArray(value) ? value.filter((item): item is Draft =>
      typeof item?.created === 'number' && Number.isSafeInteger(item.id) && Date.now() - item.created < RETENTION_MS && item.info) : []
  } catch {
    return []
  }
}

export function createExportDraft(identity: string, demo: boolean, info: ClipInfo) {
  const drafts = exportDrafts(identity, demo)
  let id: number
  do {
    id = crypto.getRandomValues(new Uint32Array(1))[0] & 0xffffff
  } while (!id || drafts.some(item => item.id === id))
  const draft: Draft = { id, created: Date.now(), info: { ...info, export: { device: identity, id } } }
  storage(demo).setItem(key(identity), JSON.stringify([draft, ...drafts].slice(0, 24)))
  return id
}

export function removeExportDraft(identity: string, demo: boolean, id: number) {
  const drafts = exportDrafts(identity, demo)
  const remaining = drafts.filter(item => item.id !== id)
  if (remaining.length !== drafts.length) storage(demo).setItem(key(identity), JSON.stringify(remaining))
}
