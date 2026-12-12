import { sha256 } from '@noble/hashes/sha2.js'
import { bytesToHex, hexToBytes, utf8ToBytes } from '@noble/hashes/utils.js'
import { ACTIVITY_TRACKS } from './clipRange.ts'
import { CAMERAS } from './companionApi.ts'
import type { ActivityChange, Camera, ClipTelemetry, Point, RouteEvent } from './companionApi'
import type { ClipInfo } from './downloads'
import { MAX_CLIP_BYTES } from './protocol.ts'
import { portableRecording, PORTABLE_RECORDING_ID, readSavedRecording } from './savedReplay.ts'
import type { SavedRecording } from './savedReplay'

const BOX_ID = hexToBytes('3931ab914e8f45f7b050187dbfe49a65')
const BOX_HEADER = 24
const MAX_TIMELINE_BYTES = 1024 * 1024
const EVENT_KINDS = new Set<unknown>(['alert', 'disengagement', 'tag', 'laneChange', 'stop'])
export const MAX_PORTABLE_BYTES = MAX_CLIP_BYTES + BOX_HEADER + MAX_TIMELINE_BYTES
const ISO_TYPE = { file: 0x66747970, media: 0x6d646174, movie: 0x6d6f6f76, uuid: 0x75756964 }

function inspectMp4(video: Uint8Array) {
  const view = new DataView(video.buffer, video.byteOffset, video.byteLength)
  const invalid = () => new Error('This file is not a complete MP4.')
  let metadata: { offset: number; start: number; end: number } | undefined
  let unbounded: number | undefined
  let movie = false
  let media = false
  for (let offset = 0; offset < video.length;) {
    const remaining = video.length - offset
    if (remaining < 8) throw invalid()
    let size = view.getUint32(offset)
    const type = view.getUint32(offset + 4)
    const header = size === 1 ? 16 : 8
    if (remaining < header) throw invalid()
    if (size === 1) size = Number(view.getBigUint64(offset + 8))
    else if (size === 0) {
      size = remaining
      unbounded = offset
    }
    if (size < header || size > remaining || (offset === 0 && (type !== ISO_TYPE.file || size < header + 8))) throw invalid()
    const end = offset + size
    if (type === ISO_TYPE.movie) movie = true
    if (type === ISO_TYPE.media) media = true
    if (type === ISO_TYPE.uuid && size >= header + BOX_ID.length &&
        BOX_ID.every((value, index) => value === video[offset + header + index])) {
      if (metadata || end !== video.length) throw invalid()
      metadata = { offset, start: offset + header + BOX_ID.length, end }
    }
    offset = end
  }
  if (!movie || !media) throw invalid()
  return { metadata, unbounded }
}

const record = (value: unknown): value is Record<string, unknown> =>
  value !== null && typeof value === 'object' && !Array.isArray(value)
const bounded = (value: unknown, min: number, max: number): value is number =>
  typeof value === 'number' && Number.isFinite(value) && value >= min && value <= max
const integer = (value: unknown, min: number, max: number): value is number => bounded(value, min, max) && Number.isInteger(value)
const camera = (value: unknown): value is Camera => CAMERAS.some(name => name === value)
const invalidTimeline = () => new Error('This MP4 has an invalid Companion timeline.')

function parseTelemetry(value: unknown): ClipTelemetry {
  if (!record(value) || !bounded(value.duration, 0, 180) || !Array.isArray(value.points) || !Array.isArray(value.events)) {
    throw invalidTimeline()
  }
  const { duration } = value
  const points = value.points.map((item: unknown): Point => {
    if (!record(item) || !bounded(item.time, 0, duration)) throw invalidTimeline()
    const { time, speedMps, steeringDeg, engaged, brakePressed, gasPressed, position } = item
    const point: Point = { time }
    if (bounded(speedMps, 0, 500)) point.speedMps = speedMps
    if (bounded(steeringDeg, -2000, 2000)) point.steeringDeg = steeringDeg
    if (typeof engaged === 'boolean') point.engaged = engaged
    if (typeof brakePressed === 'boolean') point.brakePressed = brakePressed
    if (typeof gasPressed === 'boolean') point.gasPressed = gasPressed
    if (Array.isArray(position) && position.length === 2 && bounded(position[0], -90, 90) && bounded(position[1], -180, 180)) {
      point.position = [position[0], position[1]]
    }
    return point
  })
  const events = value.events.map((item: unknown): RouteEvent => {
    if (!record(item) || !bounded(item.time, 0, duration) || typeof item.name !== 'string' || item.name.length > 128 ||
        !EVENT_KINDS.has(item.kind) || (item.detail !== undefined && (typeof item.detail !== 'string' || item.detail.length > 128))) {
      throw invalidTimeline()
    }
    return { time: item.time, name: item.name, kind: item.kind as RouteEvent['kind'], ...(item.detail ? { detail: item.detail } : {}) }
  })
  const telemetry: ClipTelemetry = { duration, points, events }
  if (integer(value.startMs, 0, Number.MAX_SAFE_INTEGER)) telemetry.startMs = value.startMs
  if (record(value.activity)) {
    telemetry.activity = {}
    for (const track of ACTIVITY_TRACKS) {
      const changes = value.activity[track]
      if (!Array.isArray(changes)) continue
      telemetry.activity[track] = changes.map((item: unknown): ActivityChange => {
        if (!Array.isArray(item) || item.length !== 2 || !bounded(item[0], 0, duration) ||
            (item[1] !== null && !integer(item[1], 0, 255))) throw invalidTimeline()
        return [item[0], item[1]]
      })
    }
  }
  return telemetry
}

function parseClipInfo(value: unknown): ClipInfo {
  if (!record(value) || typeof value.timestamp !== 'string' || value.timestamp.length > 48 ||
      !Number.isFinite(Date.parse(value.timestamp)) || !integer(value.number, 0, 99_999) || typeof value.metric !== 'boolean') {
    throw invalidTimeline()
  }
  const { timestamp, number, metric } = value
  const result: ClipInfo = { timestamp, number, metric, telemetry: parseTelemetry(value.telemetry) }
  if (camera(value.camera)) result.camera = value.camera
  if (record(value.range) && bounded(value.range.start, 0, 180) && bounded(value.range.end, value.range.start, 180) &&
      value.range.end > value.range.start) {
    result.range = { start: value.range.start, end: value.range.end, drivingOverlay: value.range.drivingOverlay === true ? true : undefined }
  }
  if (record(value.span) && integer(value.span.last, number, 99_999)) {
    result.span = { last: value.span.last, camera: camera(value.span.camera) ? value.span.camera : undefined,
      drivingOverlay: value.span.drivingOverlay === true ? true : undefined,
      ...(value.span.onroad === true ? { onroad: true as const } : {}) }
  }
  const recording = readSavedRecording(value.recording as SavedRecording | undefined)
  if (recording && recording.last >= number && PORTABLE_RECORDING_ID.test(recording.device) && PORTABLE_RECORDING_ID.test(recording.route)) {
    result.recording = recording
  }
  return result
}

export function portableClipInfo(info: ClipInfo) {
  const recording = readSavedRecording(info.recording)
  return parseClipInfo({ ...info, recording: recording && portableRecording(recording) })
}

export function embedClipTimeline(original: Uint8Array, info: ClipInfo) {
  if (original.length > MAX_CLIP_BYTES) throw new Error('This clip exceeds the 16 MiB video limit.')
  const { metadata, unbounded } = inspectMp4(original)
  if (metadata) throw new Error('This clip already has a Companion timeline.')
  let video = original
  if (unbounded !== undefined) {
    // A zero-length box extends through EOF, so give it a fixed size before appending.
    video = new Uint8Array(original)
    new DataView(video.buffer).setUint32(unbounded, video.length - unbounded)
  }
  const clip = portableClipInfo(info)
  const packed = utf8ToBytes(JSON.stringify({ version: 1, videoDigest: bytesToHex(sha256(video)), clip }))
  if (packed.length > MAX_TIMELINE_BYTES) throw new Error('This clip’s timeline is too large to share.')
  const output = new Uint8Array(video.length + BOX_HEADER + packed.length)
  output.set(video)
  const header = new DataView(output.buffer, video.length, BOX_HEADER)
  header.setUint32(0, BOX_HEADER + packed.length)
  header.setUint32(4, ISO_TYPE.uuid)
  output.set(BOX_ID, video.length + 8)
  output.set(packed, video.length + BOX_HEADER)
  return output
}

export function extractClipTimeline(file: Uint8Array) {
  if (file.length > MAX_PORTABLE_BYTES) throw new Error('This file exceeds the Companion clip size limit.')
  const { metadata } = inspectMp4(file)
  if (!metadata) throw new Error('Choose an MP4 shared from Companion using “Share with timeline”.')
  if (metadata.offset > MAX_CLIP_BYTES || metadata.end - metadata.start > MAX_TIMELINE_BYTES) throw invalidTimeline()
  let data: unknown
  try {
    data = JSON.parse(new TextDecoder('utf-8', { fatal: true }).decode(file.subarray(metadata.start, metadata.end)))
  } catch {
    throw invalidTimeline()
  }
  if (!record(data) || data.version !== 1) throw new Error('This Companion timeline format is unsupported.')
  const video = file.subarray(0, metadata.offset)
  const videoDigest = bytesToHex(sha256(video))
  if (videoDigest !== data.videoDigest) throw new Error('This MP4 does not match its Companion timeline.')
  const info = parseClipInfo(data.clip)
  const id = bytesToHex(sha256(utf8ToBytes(JSON.stringify([videoDigest, info]))).subarray(0, 16))
  return { id, video, info }
}
