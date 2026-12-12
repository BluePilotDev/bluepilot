import { CapacitorHttp } from '@capacitor/core'
import { summarizeCloudSegment } from './cloudTimeline.ts'
import type { CloudEvent } from './cloudTimeline'
import { MAX_CLIP_BYTES } from './protocol.ts'

const API = 'https://api.comma.ai'
const DEVICE = /^[a-zA-Z0-9]{16}$/
const ROUTE = /^[a-zA-Z0-9]{16}\|(?:\d{4}-\d{2}-\d{2}--\d{2}-\d{2}-\d{2}|[0-9a-f]{8}--[0-9a-f]{10})$/
const EVENT_HOSTS = new Set(['chffrprivate.blob.core.windows.net', 'chffrprivate.azureedge.net'])
const VIDEO_HOSTS = new Set([...EVENT_HOSTS, 'commadata2.blob.core.windows.net'])
export const EVENT_BATCH = 8
const ROUTES_PER_PAGE = 30

export type CloudDevice = { dongle_id: string; alias?: string | null }
export type CloudRouteMetadata = {
  fullname: string
  start_time_utc_millis: number
  end_time_utc_millis: number
  segment_numbers?: number[]
}
export type CloudRoute = CloudRouteMetadata & {
  url?: string
  share_exp?: number
  share_sig?: string
}

export class CloudSessionExpired extends Error {}

export function isCommaToken(token: string) {
  return token.length <= 4096 && /^[A-Za-z0-9_-]+\.[A-Za-z0-9_-]+\.[A-Za-z0-9_-]+$/.test(token)
}

async function commaJson(path: string, token: string): Promise<unknown> {
  if (!isCommaToken(token)) throw new CloudSessionExpired()
  const response = await CapacitorHttp.get({
    url: API + path, headers: { Authorization: 'JWT ' + token, Accept: 'application/json' },
    connectTimeout: 8000, readTimeout: 15000, disableRedirects: true, responseType: 'json', webFetchExtra: { redirect: 'error' },
  }).catch(() => { throw new Error('Could not reach comma connect. Check your internet connection and try again.') })
  if (response.status === 401 || response.status === 403) throw new CloudSessionExpired()
  if (response.status === 429) throw new Error('comma connect is limiting requests. Try again in a minute.')
  if (response.status !== 200) throw new Error('Could not reach the comma cloud.')
  return response.data
}

async function commaList<T>(path: string, token: string) {
  const data = await commaJson(path, token)
  if (!Array.isArray(data)) throw new Error('Unexpected response from comma connect.')
  return data as T[]
}

export async function commaDevices(token: string) {
  const devices = await commaList<CloudDevice>('/v1/me/devices/', token)
  return devices.flatMap(device => typeof device?.dongle_id === 'string' && DEVICE.test(device.dongle_id) ?
    [{ dongle_id: device.dongle_id, alias: typeof device.alias === 'string' ? device.alias.trim().slice(0, 80) : null }] : [])
}

export function cloudMetadata(route: CloudRoute, device: string): CloudRouteMetadata | null {
  const start = route?.start_time_utc_millis
  const end = route?.end_time_utc_millis
  if (typeof route?.fullname !== 'string' || !ROUTE.test(route.fullname) || !route.fullname.startsWith(device + '|') ||
      !Number.isSafeInteger(start) || start <= 0 || start > 8.64e15) return null
  return {
    fullname: route.fullname,
    start_time_utc_millis: start,
    end_time_utc_millis: Number.isSafeInteger(end) && end >= start && end - start <= 7 * 86_400_000 ? end : start,
    segment_numbers: Array.isArray(route.segment_numbers) ?
      [...new Set(route.segment_numbers.filter(number => Number.isInteger(number) && number >= 0 && number <= 99999))].sort((a, b) => a - b).slice(0, 10_080) : [],
  }
}

export async function commaRoutes(token: string, device: string, before: number) {
  if (!DEVICE.test(device)) throw new Error('Invalid cloud device.')
  const query = new URLSearchParams({ start: '0', end: String(before), limit: String(ROUTES_PER_PAGE) })
  const received = await commaList<CloudRoute>(`/v1/devices/${device}/routes_segments?${query}`, token)
  const routes = received.map(route => cloudMetadata(route, device))
    .filter((route): route is CloudRouteMetadata => route !== null && route.start_time_utc_millis <= before)
    .sort((a, b) => b.start_time_utc_millis - a.start_time_utc_millis)
  const next = routes.at(-1)?.start_time_utc_millis
  return { routes, next: received.length >= ROUTES_PER_PAGE && next !== undefined ? next - 1 : null }
}

export async function commaRoute(token: string, fullname: string): Promise<CloudRoute | null> {
  if (!ROUTE.test(fullname)) throw new Error('Invalid cloud route.')
  const device = fullname.split('|')[0]
  const query = new URLSearchParams({ route_str: fullname })
  const routes = await commaList<CloudRoute>(`/v1/devices/${device}/routes_segments?${query}`, token)
  const route = routes.find(item => item?.fullname === fullname)
  const metadata = route && cloudMetadata(route, device)
  return route && metadata ? { ...metadata, url: route.url, share_exp: route.share_exp, share_sig: route.share_sig } : null
}

export function commaConnectRoute(route: CloudRouteMetadata) {
  if (!ROUTE.test(route.fullname)) throw new Error('Invalid cloud route.')
  return 'https://connect.comma.ai/' + route.fullname.split('|').join('/')
}

export function commaVideo(route: CloudRoute) {
  if (!ROUTE.test(route.fullname) || !Number.isFinite(route.share_exp) ||
      typeof route.share_sig !== 'string' || !route.share_sig) return ''
  const query = new URLSearchParams({ exp: String(route.share_exp), sig: route.share_sig })
  return `${API}/v1/route/${encodeURIComponent(route.fullname)}/qcamera.m3u8?${query}`
}

export function cloudVideoFiles(data: unknown, fullname: string) {
  const files = new Map<number, string>()
  if (!ROUTE.test(fullname) || !data || typeof data !== 'object' || !('qcameras' in data) || !Array.isArray(data.qcameras)) return files
  const [device, route] = fullname.split('|')
  for (const value of data.qcameras) {
    if (typeof value !== 'string' || value.length > 4096) continue
    let url: URL
    try {
      url = new URL(value)
    } catch {
      continue
    }
    if (url.protocol !== 'https:' || !VIDEO_HOSTS.has(url.hostname) || url.username || url.password || url.port || url.hash) continue
    const [owner, name, segment, file] = url.pathname.split('/').slice(-4)
    const validRoute = name === route || (name?.endsWith('_' + route) && /^[a-f0-9]+$/i.test(name.slice(0, -(route.length + 1))))
    if (file !== 'qcamera.ts' || owner !== device || !validRoute || !/^(0|[1-9]\d{0,4})$/.test(segment)) continue
    if (!files.has(Number(segment))) files.set(Number(segment), url.href)
  }
  return files
}

export async function commaVideoFiles(token: string, fullname: string) {
  if (!ROUTE.test(fullname)) throw new Error('Invalid cloud route.')
  const data = await commaJson(`/v1/route/${encodeURIComponent(fullname)}/files`, token)
  return cloudVideoFiles(data, fullname)
}

export async function commaVideoSegment(url: string) {
  const response = await CapacitorHttp.get({
    url, headers: { Range: `bytes=0-${MAX_CLIP_BYTES}` },
    connectTimeout: 10000, readTimeout: 45000, disableRedirects: true, responseType: 'arraybuffer',
    webFetchExtra: { redirect: 'error', credentials: 'omit' },
  }).catch(() => { throw new Error('Could not download the video. Check your internet connection and retry.') })
  if (response.status === 401 || response.status === 403) throw new Error('The video link expired. Refresh the uploaded segments and retry.')
  if (response.status !== 200 && response.status !== 206) throw new Error('Could not retrieve this uploaded segment.')
  const range = Object.entries(response.headers).find(([name]) => name.toLowerCase() === 'content-range')
  const size = range?.[1].match(/^bytes 0-(\d+)\/(\d+)$/i)
  if (typeof response.data !== 'string' || response.data.length > Math.ceil(MAX_CLIP_BYTES / 3) * 4 + 1_000_000 ||
      (response.status === 206 && (!size || Number(size[2]) > MAX_CLIP_BYTES || Number(size[1]) + 1 !== Number(size[2])))) {
    throw new Error('This segment exceeds the 16 MiB clip limit or was incomplete.')
  }
  const decoded = atob(response.data)
  if (!decoded.length || decoded.length > MAX_CLIP_BYTES || (size && decoded.length !== Number(size[2]))) {
    throw new Error('The uploaded segment is incomplete or exceeds the 16 MiB clip limit.')
  }
  const bytes = new Uint8Array(decoded.length)
  for (let index = 0; index < decoded.length; index++) bytes[index] = decoded.charCodeAt(index)
  return bytes
}

export function cloudEventUrl(base: unknown, segment: number) {
  if (typeof base !== 'string' || !Number.isInteger(segment) || segment < 0 || segment > 99999) return null
  try {
    const url = new URL(base)
    if (url.protocol !== 'https:' || !EVENT_HOSTS.has(url.hostname) || url.username || url.password || url.port) return null
    url.pathname = url.pathname.replace(/\/$/, '') + `/${segment}/events.json`
    url.hash = ''
    return url.href
  } catch {
    return null
  }
}

export async function commaRouteEvents(route: CloudRoute, segments: number[]) {
  const files = await Promise.all(segments.map(async segment => {
    const url = cloudEventUrl(route.url, segment)
    if (!url) return null
    try {
      const result = await CapacitorHttp.get({
        url, connectTimeout: 5000, readTimeout: 8000, disableRedirects: true, responseType: 'json',
      })
      return result.status === 200 && Array.isArray(result.data) ? summarizeCloudSegment(segment, result.data as CloudEvent[]) : null
    } catch {
      return null
    }
  }))
  return { files: files.filter(file => file !== null), unavailable: segments.filter((_, index) => files[index] === null) }
}
