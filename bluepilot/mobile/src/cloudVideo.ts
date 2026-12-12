import { MAX_CLIP_BYTES } from './protocol.ts'

type Bytes = Uint8Array<ArrayBuffer>
type Track = 'video' | 'audio'
type Fragment = { track: Track; data: Bytes; offset: number }

const invalid = () => new Error('Could not prepare this road recording for offline playback.')

function boxes(data: Bytes) {
  const items = new Map<string, Bytes>()
  const view = new DataView(data.buffer, data.byteOffset, data.byteLength)
  for (let offset = 0; offset < data.length;) {
    if (offset + 8 > data.length) throw invalid()
    const size = view.getUint32(offset)
    const type = String.fromCharCode(...data.subarray(offset + 4, offset + 8))
    if (size < 8 || size > data.length - offset || items.has(type)) throw invalid()
    items.set(type, data.subarray(offset, offset + size))
    offset += size
  }
  return items
}

function join(parts: Bytes[]) {
  const size = parts.reduce((total, part) => total + part.byteLength, 0)
  if (size > MAX_CLIP_BYTES) throw new Error('This segment exceeds the 16 MiB clip limit.')
  const output = new Uint8Array(size)
  let offset = 0
  for (const part of parts) {
    output.set(part, offset)
    offset += part.byteLength
  }
  return output
}

function box(type: 'moov' | 'mvex', payload: Bytes[]) {
  const output = join([new Uint8Array(8), ...payload])
  new DataView(output.buffer).setUint32(0, output.length)
  output.set(new TextEncoder().encode(type), 4)
  return output
}

function required(parsed: Map<string, Bytes>, key: string, minimum = 8) {
  const value = parsed.get(key)
  if (!value || value.length < minimum) throw invalid()
  return value
}

function clearDuration(header: Bytes, trackHeader = false) {
  const version = header[8]
  if (version !== 0 && version !== 1) throw invalid()
  const offset = (version === 1 ? 32 : 24) + (trackHeader ? 4 : 0)
  const end = offset + (version === 1 ? 8 : 4)
  if (header.length < end) throw invalid()
  header.fill(0, offset, end)
}

function trackMovie(init: Map<string, Bytes>) {
  const movie = boxes(required(init, 'moov').subarray(8))
  const track = boxes(required(movie, 'trak').subarray(8))
  const media = boxes(required(track, 'mdia').subarray(8))
  // The synthetic playlist's duration is only a loading hint. The fragments
  // contain the actual durations for short or interrupted recordings.
  clearDuration(required(movie, 'mvhd'))
  clearDuration(required(track, 'tkhd'), true)
  const header = required(media, 'mdhd')
  clearDuration(header)
  const timescale = new DataView(header.buffer, header.byteOffset, header.byteLength).getUint32(header[8] === 1 ? 28 : 20)
  if (!timescale) throw invalid()
  return { movie, timescale }
}

// hls.js emits an init segment per SourceBuffer. An offline MP4 needs one movie
// header with both tracks and both fragment defaults, followed by the media.
function assemble(init: Map<Track, Bytes>, media: Fragment[]) {
  const video = init.get('video')
  if (!video || !media.length) throw invalid()
  const videoInit = boxes(video)
  const ftyp = required(videoInit, 'ftyp')
  const videoTrack = trackMovie(videoInit)
  const movie = videoTrack.movie
  const audio = init.get('audio')
  const audioTrack = audio && trackMovie(boxes(audio))
  if (audioTrack) {
    const audioMovie = audioTrack.movie
    const trex = (header: Map<string, Bytes>) => required(boxes(required(header, 'mvex').subarray(8)), 'trex')
    videoInit.set('moov', box('moov', [required(movie, 'mvhd'), required(movie, 'trak'), required(audioMovie, 'trak'),
      box('mvex', [trex(movie), trex(audioMovie)])]))
  }
  media.forEach(({ data, track, offset }, index) => {
    const fragment = boxes(required(boxes(data), 'moof').subarray(8))
    const mfhd = required(fragment, 'mfhd', 16)
    new DataView(mfhd.buffer, mfhd.byteOffset, mfhd.byteLength).setUint32(12, index + 1)
    const traf = boxes(required(fragment, 'traf').subarray(8))
    // Each fragment has its own data offset relative to the start of moof.
    required(traf, 'tfhd', 16)[9] |= 2
    // In streaming playback the SourceBuffer applies this offset. For a file
    // the base decode time must be rebased using that track's timescale.
    const timescale = track === 'video' ? videoTrack.timescale : audioTrack?.timescale
    const tfdt = required(traf, 'tfdt', 20)
    if (!timescale || !Number.isFinite(offset) || tfdt[8] !== 1) throw invalid()
    const view = new DataView(tfdt.buffer, tfdt.byteOffset, tfdt.byteLength)
    const baseTime = view.getBigUint64(12) + BigInt(Math.round(offset * timescale))
    if (baseTime < -1n) throw invalid()
    view.setBigUint64(12, baseTime < 0n ? 0n : baseTime)
  })
  return join([ftyp, required(videoInit, 'moov'), ...media.map(fragment => fragment.data)])
}

export async function prepareCloudVideo(input: Bytes, signal: AbortSignal) {
  signal.throwIfAborted()
  const { default: Hls } = await import('hls.js')
  signal.throwIfAborted()
  let timeout: ReturnType<typeof setTimeout> | undefined
  let cancel: () => void = () => {}
  const source = URL.createObjectURL(new Blob([input], { type: 'video/mp2t' }))
  const playlist = URL.createObjectURL(new Blob([
    '#EXTM3U\n#EXT-X-VERSION:3\n#EXT-X-TARGETDURATION:60\n#EXTINF:60,\n', source, '\n#EXT-X-ENDLIST\n',
  ], { type: 'application/vnd.apple.mpegurl' }))
  const hls = new Hls({ startFragPrefetch: true })
  const init = new Map<Track, Bytes>()
  const media: Fragment[] = []
  const mediaTracks = new Set<Track>()
  try {
    const timing = await new Promise<{ duration: number; videoStart: number }>((resolve, reject) => {
      timeout = setTimeout(() => reject(invalid()), 20_000)
      cancel = () => reject(signal.reason)
      signal.addEventListener('abort', cancel, { once: true })
      hls.on(Hls.Events.ERROR, (_, info) => {
        if (info.fatal) reject(invalid())
      })
      hls.on(Hls.Events.BUFFER_APPENDING, (_, { type, data, offset }) => {
        if (type !== 'video' && type !== 'audio') return
        // The first data for a track is its ftyp/moov, followed by moof/mdat pairs.
        if (!init.has(type)) init.set(type, data)
        else {
          if (offset === undefined) {
            reject(invalid())
            return
          }
          media.push({ track: type, data, offset })
          mediaTracks.add(type)
        }
      })
      hls.on(Hls.Events.FRAG_PARSED, (_, { frag }) => {
        const { video, audio } = frag.elementaryStreams
        const duration = Math.max(video?.endPTS ?? 0, audio?.endPTS ?? 0)
        if (!video || !mediaTracks.has('video') || (init.has('audio') && !mediaTracks.has('audio')) ||
            !Number.isFinite(video.startPTS) || !Number.isFinite(duration) || duration <= 0 || duration > 180) {
          reject(invalid())
        } else {
          resolve({ duration, videoStart: video.startPTS })
        }
      })
      hls.loadSource(playlist)
    })
    return { bytes: assemble(init, media), ...timing }
  } finally {
    clearTimeout(timeout)
    signal.removeEventListener('abort', cancel)
    hls.destroy()
    URL.revokeObjectURL(playlist)
    URL.revokeObjectURL(source)
  }
}
