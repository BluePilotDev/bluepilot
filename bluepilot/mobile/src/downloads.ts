import { Capacitor } from '@capacitor/core'
import { FileTransfer } from '@capacitor/file-transfer'
import { Directory, Encoding, Filesystem } from '@capacitor/filesystem'
import { Share } from '@capacitor/share'
import { sha256 } from '@noble/hashes/sha2.js'
import { bytesToHex, utf8ToBytes } from '@noble/hashes/utils.js'
import { CAMERA_NAMES, commaOrigin } from './companionApi.ts'
import type { Camera, ClipRange, ClipTelemetry, RouteLogFile } from './companionApi.ts'
import { decodeClip, decodeRouteLog, MAX_CLIP_BYTES } from './protocol.ts'
import { ClipNetworkError, verifyMediaEndpoint } from './mediaConnection.ts'
import { androidMediaFor } from './hotspotBridge.ts'
import { readSavedRecording, savedCamera, savedDriveKey } from './savedReplay.ts'
import type { SavedRecording } from './savedReplay'
import { downloadLimit } from './downloadLimit.ts'
import { embedClipTimeline, extractClipTimeline, MAX_PORTABLE_BYTES, portableClipInfo } from './portableClip.ts'

const DIRECTORY = Directory.LibraryNoCloud
const FOLDER = 'recordings'
const FILE_ID = /^[0-9a-f]{32}$/
const LIBRARY_FILE = /^([0-9a-f]{32})\.(mp4|json)$/
const TEMPORARY_CLIP = /^companion-[0-9a-f]{32}\.(sealed|preview\.mp4)$/
const LOG_CACHE = 'companion-route-logs'
const CLIP_SHARE_CACHE = 'companion-clip-shares'
const DRIVE_SHARE_CACHE = 'companion-drive-shares'
const OVERLAY_READ_TIMEOUT = 95_000
let clipCacheReady: Promise<void> | undefined
let libraryWrites = Promise.resolve()
let stagingDriveShare = false

export type ClipDownload = {
  address: string; token: string; key: string; proofKey?: string; render?: true; parts?: number[][]; camera?: Camera
  log?: RouteLogFile
} | { address: null }
export type SavedClip = {
  id: string; timestamp: string; number: number; metric: boolean; telemetry: ClipTelemetry
  camera?: Camera; range?: ClipRange; span?: { last: number; camera?: Camera; drivingOverlay?: true; onroad?: true }; bytes?: number
  export?: { device: string; id: number; created?: number }
  recording?: SavedRecording
}

const videoPath = (id: string) => `${FOLDER}/${id}.mp4`
const infoPath = (id: string) => `${FOLDER}/${id}.json`

async function ensureFolder() {
  try {
    await Filesystem.mkdir({ path: FOLDER, directory: DIRECTORY, recursive: true })
  } catch (error) {
    const info = await Filesystem.stat({ path: FOLDER, directory: DIRECTORY })
    if (info.type !== 'directory') throw error
  }
}

export async function phoneLibraryUsage() {
  await ensureFolder()
  const { files } = await Filesystem.readdir({ path: FOLDER, directory: DIRECTORY })
  let bytes = 0
  const videos = new Set<string>()
  const metadata = new Set<string>()
  for (const file of files) {
    const entry = file.type === 'file' && LIBRARY_FILE.exec(file.name)
    if (!entry) continue
    if (!Number.isSafeInteger(file.size) || file.size < 0) throw new Error('Could not measure a saved file.')
    bytes += file.size
    if (entry[2] === 'mp4') videos.add(entry[1])
    else metadata.add(entry[1])
  }
  return { bytes, count: [...videos].filter(id => metadata.has(id)).length }
}

function changeLibrary<T>(work: () => Promise<T>) {
  const result = libraryWrites.then(work)
  libraryWrites = result.then(() => {}, () => {})
  return result
}

function base64(bytes: Uint8Array) {
  const parts: string[] = []
  const chunk = 24_576
  for (let offset = 0; offset < bytes.length; offset += chunk) {
    parts.push(btoa(String.fromCharCode(...bytes.subarray(offset, offset + chunk))))
  }
  return parts.join('')
}

function recordingId() {
  return Array.from(crypto.getRandomValues(new Uint8Array(16)), byte => byte.toString(16).padStart(2, '0')).join('')
}

async function clearAbandonedClipFiles() {
  const directory = Directory.Cache
  try {
    const { files } = await Filesystem.readdir({ directory, path: '' })
    await Promise.allSettled(files.filter(file => file.type === 'file' && TEMPORARY_CLIP.test(file.name))
      .map(file => Filesystem.deleteFile({ directory, path: file.name })))
  } catch {
    // Downloads can still use the cache if its previous contents could not be listed.
  }
}

async function readRecording(grant: ClipDownload, connectTimeout: number, signal?: AbortSignal,
                             { log, onTransfer }: { log?: RouteLogFile; onTransfer?: () => void } = {}) {
  signal?.throwIfAborted()
  const media = log ? 'log' : 'video'
  if (!grant.address) throw new ClipNetworkError(`Turn on Wi-Fi and join the comma’s network to load the ${media}.`)
  if (!/^[A-Za-z0-9_-]{43}$/.test(grant.token) || !/^[0-9a-f]{64}$/.test(grant.key)) {
    throw new Error('Could not authorize the download.')
  }
  const origin = commaOrigin(grant.address)
  if (log && (!grant.proofKey || grant.log?.name !== log.name || grant.log.bytes !== log.bytes)) {
    throw new Error('The recording log changed. Refresh the log list before sharing it.')
  }
  const readTimeout = grant.render ? OVERLAY_READ_TIMEOUT : 30_000
  // The iOS file-transfer plugin uses connectTimeout for the entire URL request.
  const requestTimeout = Capacitor.getPlatform() === 'ios' && grant.render ? readTimeout : connectTimeout
  const androidMedia = androidMediaFor(origin)
  if (grant.proofKey !== undefined) {
    await verifyMediaEndpoint(origin, grant.proofKey, Math.min(connectTimeout, 5_000), signal)
  }
  signal?.throwIfAborted()
  clipCacheReady ??= clearAbandonedClipFiles()
  await clipCacheReady
  signal?.throwIfAborted()
  const temporary = { path: `companion-${recordingId()}.sealed`, directory: Directory.Cache }
  try {
    signal?.throwIfAborted()
    onTransfer?.()
    if (androidMedia) {
      await androidMedia.download({ address: origin, token: grant.token, cacheName: temporary.path, readTimeout })
    } else {
      const { uri } = await Filesystem.getUri(temporary)
      signal?.throwIfAborted()
      await FileTransfer.downloadFile({
        url: origin + '/api/companion/download',
        path: uri,
        headers: { Authorization: `Bearer ${grant.token}` },
        disableRedirects: true,
        connectTimeout: grant.proofKey ? Math.max(30_000, requestTimeout) : requestTimeout,
        readTimeout,
      })
    }
    signal?.throwIfAborted()
    const size = (await Filesystem.stat(temporary)).size
    if (size <= 28 || size > MAX_CLIP_BYTES + 28) throw new Error('Unexpected download length.')
    const { data } = await Filesystem.readFile(temporary)
    if (typeof data !== 'string') throw new Error('Could not read the download.')
    const sealed = Uint8Array.from(atob(data), character => character.charCodeAt(0))
    return log ? decodeRouteLog(grant.key, sealed, log.name, log.bytes) : decodeClip(grant.key, sealed)
  } catch (error) {
    signal?.throwIfAborted()
    if (error && typeof error === 'object' && 'code' in error) {
      if (error.code === 'OS-PLUG-FLTR-0008') throw new ClipNetworkError('The comma did not respond over Wi-Fi.')
      if (error.code === 'OS-PLUG-FLTR-0010' && 'data' in error && error.data &&
          typeof error.data === 'object' && 'httpStatus' in error.data) {
        if (error.data.httpStatus === 403) throw new Error('The download expired. Keep the comma parked and try again.')
        if (error.data.httpStatus === 404) throw new Error(log ?
          'That log is no longer available on the comma.' : 'That recording is no longer available on the comma.')
        if (error.data.httpStatus === 409) throw new Error(log ? 'Could not prepare this log on the comma.' : grant.render ?
          'The comma could not render this range. Try a shorter selection or different footage.' :
          'The comma could not prepare the clip. Try again or choose a different segment.')
      }
    }
    throw new Error(`Could not read or verify the downloaded ${media}.`)
  } finally {
    await Filesystem.deleteFile(temporary).catch(() => {})
  }
}

export type ClipInfo = Omit<SavedClip, 'id'>
export type ClipPreview = { url: string; bytes: number; save: (info: ClipInfo | Promise<ClipInfo>) => Promise<void>; release: () => Promise<void> }

export async function loadClipPreview(grant: ClipDownload, connectTimeout: number, signal: AbortSignal,
                                      onTransfer?: () => void): Promise<ClipPreview> {
  const bytes = await readRecording(grant, connectTimeout, signal, { onTransfer })
  signal.throwIfAborted()
  const byteCount = bytes.length
  const movie = { path: `companion-${recordingId()}.preview.mp4`, directory: Directory.Cache }
  const saving = new Set<Promise<void>>()
  let releasing: Promise<void> | undefined
  function release() {
    return releasing ??= Promise.allSettled(saving).then(async () => {
      await Filesystem.deleteFile(movie).catch(() => {})
    })
  }

  try {
    const { uri } = await Filesystem.writeFile({ ...movie, data: base64(bytes) })
    signal.throwIfAborted()
    return {
      url: Capacitor.convertFileSrc(uri),
      bytes: byteCount,
      save: info => {
        const available = releasing === undefined
        const save = Promise.resolve(info).then(value => {
          if (!available) throw new Error('This video preview is no longer available.')
          return changeLibrary(() => writeLibraryClip(recordingId(), value, byteCount, async destination => {
            await Filesystem.copy({ from: movie.path, directory: movie.directory, to: destination, toDirectory: DIRECTORY })
          }))
        }).finally(() => { saving.delete(save) })
        if (available) saving.add(save)
        return save
      },
      release,
    }
  } catch (error) {
    await release()
    signal.throwIfAborted()
    throw new Error('Could not open a local preview of the video.', { cause: error })
  }
}

async function writeLibraryClip(id: string, info: ClipInfo, bytes: number, writeVideo: (path: string) => Promise<void>) {
  const video = videoPath(id)
  const metadata = { path: infoPath(id), directory: DIRECTORY }
  const saved: SavedClip = { ...info, id, bytes }
  const data = JSON.stringify(saved)
  const limit = downloadLimit()
  if (limit !== null) {
    const usage = await phoneLibraryUsage()
    if (usage.bytes + bytes + new TextEncoder().encode(data).length > limit) {
      throw new Error('This clip would exceed the phone’s download limit. Remove a saved clip or raise the limit in Transfers › Storage.')
    }
  } else {
    await ensureFolder()
  }
  try {
    await writeVideo(video)
    await Filesystem.writeFile({ ...metadata, data, encoding: Encoding.UTF8 })
  } catch (error) {
    await Filesystem.deleteFile({ path: video, directory: DIRECTORY }).catch(() => {})
    await Filesystem.deleteFile(metadata).catch(() => {})
    throw new Error('Could not save this clip on the phone.', { cause: error })
  }
}

export async function saveClip(grant: ClipDownload, info: ClipInfo, connectTimeout = 30_000) {
  const bytes = await readRecording(grant, connectTimeout)
  await changeLibrary(() => writeLibraryClip(recordingId(), info, bytes.length, async path => {
    await Filesystem.writeFile({ path, directory: DIRECTORY, data: base64(bytes) })
  }))
}

export async function saveCloudClip(bytes: Uint8Array, info: ClipInfo, signal: AbortSignal) {
  const recording = readSavedRecording(info.recording)
  if (!recording || bytes.length <= 0 || bytes.length > MAX_CLIP_BYTES) throw new Error('Invalid uploaded clip.')
  const key = JSON.stringify(['BluePilot uploaded road video', recording.device, recording.route, info.number])
  const id = bytesToHex(sha256(utf8ToBytes(key)).subarray(0, 16))
  return changeLibrary(async () => {
    signal.throwIfAborted()
    const existing = await readLibraryClip(id)
    signal.throwIfAborted()
    if (existing) return { existing: true, events: existing.telemetry.events.length }
    await writeLibraryClip(id, info, bytes.length, async path => {
      await Filesystem.writeFile({ path, directory: DIRECTORY, data: base64(bytes) })
    })
    return { existing: false, events: info.telemetry.events.length }
  })
}

async function prepareShareFolder(folder: string, keep: number) {
  const directory = Directory.Cache
  const { files } = await Filesystem.readdir({ path: folder, directory }).catch(() => ({ files: [] }))
  const older = files.filter(file => file.type === 'directory' && FILE_ID.test(file.name))
    .sort((a, b) => b.mtime - a.mtime).slice(keep)
  await Promise.allSettled(older.map(file => Filesystem.rmdir({ path: `${folder}/${file.name}`, directory, recursive: true })))
  return `${folder}/${recordingId()}`
}

async function writeSharedFile(folder: string, name: string, data: Uint8Array) {
  const { uri } = await Filesystem.writeFile({
    path: `${folder}/${name}`, directory: Directory.Cache, data: base64(data), recursive: true,
  })
  return uri
}

export async function downloadRouteLog(grant: ClipDownload, log: RouteLogFile, connectTimeout: number, signal: AbortSignal) {
  const data = await readRecording(grant, connectTimeout, signal, { log })
  const folder = await prepareShareFolder(LOG_CACHE, 3)
  signal.throwIfAborted()
  return writeSharedFile(folder, `bluepilot-${log.name}`, data)
}

async function shareFiles(files: string[], dialogTitle: string) {
  try {
    await Share.share({ files, dialogTitle })
    return true
  } catch (error) {
    if (error instanceof Error && error.message === 'Share canceled') return false
    throw error
  }
}

export function shareRouteLog(uri: string, clip: number) {
  return shareFiles([uri], `Share log for clip ${clip + 1}`)
}

async function readLibraryClip(id: string): Promise<SavedClip | null> {
  try {
    const { data } = await Filesystem.readFile({ path: infoPath(id), directory: DIRECTORY, encoding: Encoding.UTF8 })
    const clip = typeof data === 'string' ? JSON.parse(data) as SavedClip : null
    if (clip?.id !== id || typeof clip.timestamp !== 'string' || !Number.isInteger(clip.number) || clip.number < 0 ||
        !Number.isFinite(clip.telemetry?.duration) || clip.telemetry.duration < 0 ||
        !Array.isArray(clip.telemetry.points) || !Array.isArray(clip.telemetry.events)) return null
    const file = await Filesystem.stat({ path: videoPath(id), directory: DIRECTORY })
    if (file.type !== 'file' || !Number.isSafeInteger(file.size) || file.size <= 0 ||
        (clip.bytes !== undefined && clip.bytes !== file.size)) return null
    return { ...clip, recording: readSavedRecording(clip.recording), bytes: file.size }
  } catch {
    return null
  }
}

export async function savedClips() {
  await ensureFolder()
  const { files } = await Filesystem.readdir({ path: FOLDER, directory: DIRECTORY })
  const ids = files.filter(file => /^([0-9a-f]{32})\.json$/.test(file.name)).map(file => file.name.slice(0, -5))
  const clips: SavedClip[] = []
  for (const id of ids) {
    const clip = await readLibraryClip(id)
    if (clip) clips.push(clip)
  }
  return clips.sort((a, b) => b.timestamp.localeCompare(a.timestamp) || a.number - b.number)
}

async function savedClipUri(id: string) {
  if (!FILE_ID.test(id)) throw new Error('Invalid saved clip.')
  const { uri } = await Filesystem.stat({ path: videoPath(id), directory: DIRECTORY })
  return uri
}

export async function savedClipUrl(id: string) {
  return Capacitor.convertFileSrc(await savedClipUri(id))
}

async function readTimelineVideo(clip: SavedClip) {
  const { id } = clip
  if (!FILE_ID.test(id)) throw new Error('Invalid saved clip.')
  const path = { path: videoPath(id), directory: DIRECTORY }
  const { size } = await Filesystem.stat(path)
  if (size > MAX_CLIP_BYTES) throw new Error('This clip exceeds the 16 MiB video limit.')
  const { data } = await Filesystem.readFile(path)
  if (typeof data !== 'string') throw new Error('Could not read the saved video.')
  const body = atob(data)
  const video = new Uint8Array(body.length)
  for (let offset = 0; offset < body.length; offset++) video[offset] = body.charCodeAt(offset)
  return embedClipTimeline(video, clip)
}

export async function shareSavedClip(clip: SavedClip, includeTimeline = false) {
  if (!includeTimeline) return shareFiles([await savedClipUri(clip.id)], 'Share road clip')
  const video = await readTimelineVideo(clip)
  const folder = await prepareShareFolder(CLIP_SHARE_CACHE, 3)
  const uri = await writeSharedFile(folder, 'bluepilot-clip-with-timeline.mp4', video)
  return shareFiles([uri], 'Share clip with timeline')
}

export async function shareSavedDrive(clips: SavedClip[], signal: AbortSignal, progress: (completed: number) => void) {
  signal.throwIfAborted()
  const key = clips.length > 1 ? savedDriveKey(clips[0]) : null
  if (!key || !clips.every(clip => savedDriveKey(clip) === key)) throw new Error('Select clips from one saved drive.')
  if (stagingDriveShare) throw new Error('A saved drive share is already in progress.')
  stagingDriveShare = true
  let folder: string | undefined
  let shared = false
  try {
    folder = await prepareShareFolder(DRIVE_SHARE_CACHE, 1)
    const ordered = [...clips].sort((a, b) => a.number - b.number || savedCamera(a).localeCompare(savedCamera(b)) || a.id.localeCompare(b.id))
    const files: string[] = []
    const copies = new Map<string, number>()
    for (const clip of ordered) {
      signal.throwIfAborted()
      const camera = savedCamera(clip)
      const number = clip.number + 1
      const base = `bluepilot-${String(number).padStart(6, '0')}-${camera}`
      const occurrence = (copies.get(base) ?? 0) + 1
      copies.set(base, occurrence)
      const name = `${base}${occurrence > 1 ? `-copy-${occurrence}` : ''}.mp4`
      try {
        const video = await readTimelineVideo(clip)
        signal.throwIfAborted()
        files.push(await writeSharedFile(folder, name, video))
      } catch (cause) {
        signal.throwIfAborted()
        const reason = cause instanceof Error ? ` ${cause.message}` : ''
        throw new Error(`Could not prepare clip ${number} (${CAMERA_NAMES[camera]}) for sharing.${reason}`, { cause })
      }
      progress(files.length)
    }
    signal.throwIfAborted()
    shared = await shareFiles(files, 'Share saved drive')
    return shared
  } finally {
    // A recipient may still be reading these files after the share sheet returns.
    if (folder && !shared) await Filesystem.rmdir({ path: folder, directory: Directory.Cache, recursive: true }).catch(() => {})
    stagingDriveShare = false
  }
}

type ClipFileIndex = Pick<SavedClip, 'id' | 'timestamp' | 'number' | 'bytes'>

async function importSavedClip(file: File, otherClips: () => Promise<ClipFileIndex[]>, signal: AbortSignal) {
  if (file.size > MAX_PORTABLE_BYTES) throw new Error('This file exceeds the Companion clip size limit.')
  const data = new Uint8Array(await file.arrayBuffer())
  signal.throwIfAborted()
  const { id, video, info } = extractClipTimeline(data)
  return changeLibrary(async () => {
    signal.throwIfAborted()
    if (await readLibraryClip(id)) return 'existing'
    const encoded = base64(video)
    const signature = JSON.stringify(info)
    // Earlier imports and direct downloads used random filenames.
    for (const candidate of await otherClips()) {
      signal.throwIfAborted()
      if (candidate.timestamp !== info.timestamp || candidate.number !== info.number || candidate.bytes !== video.length) continue
      const current = await readLibraryClip(candidate.id)
      if (!current) continue
      try {
        if (JSON.stringify(portableClipInfo(current)) !== signature) continue
        const { data } = await Filesystem.readFile({ path: videoPath(current.id), directory: DIRECTORY })
        if (data === encoded) return 'existing'
      } catch {
        // An unreadable earlier copy cannot confirm an exact match.
      }
    }
    signal.throwIfAborted()
    await writeLibraryClip(id, info, video.length, async path => {
      await Filesystem.writeFile({ path, directory: DIRECTORY, data: encoded })
    })
    return 'added'
  })
}

export type ClipImportResult = { added: number; existing: number; failures: { name: string; message: string }[]; cancelled: boolean }

export async function importSavedClips(files: File[], signal: AbortSignal, progress: (completed: number) => void): Promise<ClipImportResult> {
  const result: ClipImportResult = { added: 0, existing: 0, failures: [], cancelled: false }
  let library: Promise<ClipFileIndex[]> | undefined
  for (const [index, file] of files.entries()) {
    if (signal.aborted) break
    try {
      const outcome = await importSavedClip(file, () => library ??= savedClips().then(clips =>
        clips.map(({ id, timestamp, number, bytes }) => ({ id, timestamp, number, bytes }))).catch(error => {
        library = undefined
        throw error
      }), signal)
      result[outcome]++
    } catch (cause) {
      if (signal.aborted) break
      result.failures.push({ name: file.name, message: cause instanceof Error ? cause.message : 'Could not import this clip.' })
    }
    progress(index + 1)
  }
  return { ...result, cancelled: signal.aborted && result.added + result.existing + result.failures.length < files.length }
}

export async function removeSavedClip(id: string) {
  if (!FILE_ID.test(id)) throw new Error('Invalid saved clip.')
  return changeLibrary(async () => {
    await Filesystem.deleteFile({ path: videoPath(id), directory: DIRECTORY })
    await Filesystem.deleteFile({ path: infoPath(id), directory: DIRECTORY })
  })
}
