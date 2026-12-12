import { useEffect, useMemo, useRef, useState } from 'react'
import type { CompanionConnection } from './bluetooth'
import type { Camera } from './companionApi'
import { cameraWindow } from './routeTimeline'
import type { DriveTimeline } from './routeTimeline'
import type { TimelineFrame } from './RouteScrubber'

export const FILMSTRIP_FRAME_COUNT = 6
const DEMO_FRAME = new URL('./assets/demo-road.jpg', import.meta.url).href

export function useDriveFilmstrip(drive: DriveTimeline, route: string, connection: CompanionConnection | null, demo: boolean,
                                  video: { number: number; camera: Camera; url: string } | null) {
  const samples = useMemo(() => Array.from({ length: FILMSTRIP_FRAME_COUNT }, (_, index) => {
    const second = (index + .5) * drive.duration / FILMSTRIP_FRAME_COUNT
    const segment = drive.segments.find(item => item.start <= second && item.end > second)
    return { second, segment }
  }), [drive])
  const key = [...new Set(samples.flatMap(({ segment }) => segment ? [segment.clip.number] : []))].join(',')
  const images = useRef(new Map<number, string | null>())
  const [, refresh] = useState(0)
  const videoFrames = useLocalFilmstrip(video?.url)
  useEffect(() => {
    if (!connection || !key) return
    const controller = new AbortController()
    async function load(source: CompanionConnection) {
      for (const number of key.split(',').map(Number)) {
        if (controller.signal.aborted) return
        if (images.current.has(number)) continue
        try {
          const image = await source.getClipThumbnail(route, number, controller.signal)
          if (controller.signal.aborted) return
          images.current.set(number, image)
          refresh(revision => revision + 1)
        } catch {
          // A missing preview must not interrupt the drive timeline.
        }
      }
    }
    void load(connection)
    return () => controller.abort()
  }, [connection, key, route])

  const frames: TimelineFrame[] = []
  let previousNumber: number | undefined
  for (const { second, segment } of samples) {
    const number = segment?.clip.number
    let image = demo && segment ? DEMO_FRAME : number === undefined ? null : images.current.get(number)
    if (segment && video && video.number === number && videoFrames.length > 0) {
      const camera = cameraWindow(segment, video.camera)
      if (second >= camera.start && second <= camera.end) {
        const index = Math.min(videoFrames.length - 1, Math.floor((second - camera.start) / (camera.end - camera.start) * videoFrames.length))
        image = videoFrames[index] ?? image
      }
    }
    const previous = frames.at(-1)
    if (!demo && previous && previousNumber === number && previous.image === image) previous.span = (previous.span ?? 1) + 1
    else frames.push({ image })
    previousNumber = number
  }
  return frames
}

function waitForVideo(video: HTMLVideoElement, event: 'loadedmetadata' | 'seeked', signal: AbortSignal, start: () => void) {
  return new Promise<void>((resolve, reject) => {
    signal.throwIfAborted()
    const stop = new AbortController()
    const finish = (error?: unknown) => {
      stop.abort()
      if (error) reject(error)
      else resolve()
    }
    video.addEventListener(event, () => finish(), { signal: stop.signal })
    video.addEventListener('error', () => finish(new Error('Video frame unavailable.')), { signal: stop.signal })
    signal.addEventListener('abort', () => finish(signal.reason), { signal: stop.signal })
    try {
      start()
    } catch (error) {
      finish(error)
    }
  })
}

export function useLocalFilmstrip(source?: string | null) {
  const [result, setResult] = useState<{ source: string; images: string[] }>()
  useEffect(() => {
    if (!source) return
    const controller = new AbortController()
    const timeout = setTimeout(() => controller.abort(), 12_000)
    const video = document.createElement('video')
    video.muted = true
    video.playsInline = true
    video.preload = 'auto'
    async function capture(url: string) {
      try {
        await waitForVideo(video, 'loadedmetadata', controller.signal, () => { video.src = url; video.load() })
        if (!Number.isFinite(video.duration) || video.duration <= 0 || !video.videoWidth || !video.videoHeight) return
        const canvas = document.createElement('canvas')
        canvas.width = 180
        canvas.height = Math.max(1, Math.round(canvas.width * video.videoHeight / video.videoWidth))
        const context = canvas.getContext('2d')
        if (!context) return
        const images: string[] = []
        for (let index = 0; index < FILMSTRIP_FRAME_COUNT; index++) {
          await waitForVideo(video, 'seeked', controller.signal, () => { video.currentTime = (index + .5) * video.duration / FILMSTRIP_FRAME_COUNT })
          context.drawImage(video, 0, 0, canvas.width, canvas.height)
          images.push(canvas.toDataURL('image/jpeg', .7))
        }
        if (!controller.signal.aborted) setResult({ source: url, images })
      } catch {
        // A device's video decoder may not allow canvas capture.
      } finally {
        clearTimeout(timeout)
        video.removeAttribute('src')
        video.load()
      }
    }
    void capture(source)
    return () => controller.abort()
  }, [source])
  return result?.source === source ? result?.images ?? [] : []
}

const posters = new Map<string, string | null>()
let posterQueue: Promise<unknown> = Promise.resolve()

/** One small frame from a saved video for list cards. Captures run one at a time and are kept for the app session. */
export function captureVideoPoster(key: string, source: () => Promise<string>, signal: AbortSignal): Promise<string | null> {
  if (posters.has(key)) return Promise.resolve(posters.get(key) ?? null)
  const task = posterQueue.catch(() => {}).then(async () => {
    signal.throwIfAborted()
    if (posters.has(key)) return posters.get(key) ?? null
    const video = document.createElement('video')
    video.muted = true
    video.playsInline = true
    video.preload = 'auto'
    const controller = new AbortController()
    const stop = controller.signal
    const abort = () => controller.abort()
    const timer = setTimeout(abort, 8_000)
    signal.addEventListener('abort', abort, { once: true })
    try {
      const url = await source()
      await waitForVideo(video, 'loadedmetadata', stop, () => { video.src = url; video.load() })
      if (!Number.isFinite(video.duration) || video.duration <= 0 || !video.videoWidth || !video.videoHeight) throw new Error('No frame.')
      await waitForVideo(video, 'seeked', stop, () => { video.currentTime = Math.min(2, video.duration / 2) })
      const canvas = document.createElement('canvas')
      canvas.width = 240
      canvas.height = Math.max(1, Math.round(canvas.width * video.videoHeight / video.videoWidth))
      canvas.getContext('2d')?.drawImage(video, 0, 0, canvas.width, canvas.height)
      const image = canvas.toDataURL('image/jpeg', .72)
      posters.set(key, image)
      return image
    } catch (cause) {
      if (signal.aborted) throw cause
      // A decoder that refuses canvas capture keeps the placeholder.
      posters.set(key, null)
      return null
    } finally {
      clearTimeout(timer)
      signal.removeEventListener('abort', abort)
      video.removeAttribute('src')
      video.load()
    }
  })
  posterQueue = task
  return task
}
