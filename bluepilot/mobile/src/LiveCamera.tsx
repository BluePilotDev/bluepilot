import { useEffect, useRef, useState } from 'react'
import type { LiveConnection } from './bluetooth'
import { CameraNetworkError, offerRoadCamera } from './cameraSignaling'
import type { CameraGrant } from './cameraSignaling'
import { HOTSPOT_DISCONNECTED, supportsHotspot } from './hotspot'

export function LiveCamera({ connection, preview }: { connection: LiveConnection | null; preview?: boolean }) {
  const video = useRef<HTMLVideoElement>(null)
  const [watch, setWatch] = useState(false)
  const [playing, setPlaying] = useState(false)
  const [problem, setProblem] = useState('')
  const [progress, setProgress] = useState('')

  useEffect(() => {
    if (!watch || !connection || !video.current) return
    if (typeof RTCPeerConnection === 'undefined') {
      setProblem('This phone does not support the live camera connection.')
      setWatch(false)
      return
    }
    const camera = connection
    const element = video.current
    const controller = new AbortController()
    let peer: RTCPeerConnection | null = null
    let lastProgress = Infinity
    let previousTime = -1
    let hadFrame = false
    let waitingForSystemJoin = false
    let usingHotspot = false

    function fail(message: string) {
      if (controller.signal.aborted) return
      setProblem(message)
      setPlaying(false)
      setWatch(false)
    }

    const stopIfHidden = () => {
      if (document.visibilityState !== 'visible' && !waitingForSystemJoin) {
        setPlaying(false)
        setWatch(false)
      }
    }
    const hotspotLost = () => { if (usingHotspot) fail('The comma hotspot disconnected.') }
    document.addEventListener('visibilitychange', stopIfHidden)
    globalThis.addEventListener(HOTSPOT_DISCONNECTED, hotspotLost)

    function closePeer() {
      if (peer) {
        peer.ontrack = null
        peer.onconnectionstatechange = null
        peer.close()
      }
      peer = null
      element.srcObject = null
    }

    async function connect(grant: CameraGrant) {
      controller.signal.throwIfAborted()
      const next = peer = new RTCPeerConnection({ iceServers: [], bundlePolicy: 'max-bundle' })
      next.ontrack = event => {
        if (event.track.kind !== 'video' || next !== peer) return
        element.srcObject = new MediaStream([event.track])
        void element.play().catch(() => {
          if (next === peer) fail('This phone could not play the camera video.')
        })
      }
      await offerRoadCamera(next, grant, controller.signal)
      controller.signal.throwIfAborted()
      lastProgress = performance.now()
      next.onconnectionstatechange = () => {
        if (['failed', 'closed', 'disconnected'].includes(next.connectionState)) fail('The camera connection ended.')
      }
      next.onconnectionstatechange(new Event('connectionstatechange'))
    }

    async function start() {
      try {
        setProgress('Checking shared Wi-Fi…')
        await connect(await camera.openCamera(controller.signal))
      } catch (error) {
        if (controller.signal.aborted || !(error instanceof CameraNetworkError) || !supportsHotspot()) throw error
        closePeer()
        setProgress('Joining the comma hotspot…')
        waitingForSystemJoin = true
        let grant: CameraGrant
        try {
          grant = await camera.openCameraHotspot(controller.signal)
          if (document.visibilityState !== 'visible') await new Promise(resolve => setTimeout(resolve, 750))
        } finally {
          waitingForSystemJoin = false
        }
        controller.signal.throwIfAborted()
        if (document.visibilityState !== 'visible') {
          stopIfHidden()
          return
        }
        usingHotspot = true
        setProgress('Connecting to the road camera…')
        await connect(grant)
      }
    }

    const timer = setInterval(() => {
      const now = performance.now()
      if (element.readyState >= HTMLMediaElement.HAVE_CURRENT_DATA && element.currentTime !== previousTime) {
        hadFrame = true
        previousTime = element.currentTime
        lastProgress = now
        setPlaying(true)
      } else if (now - lastProgress > (hadFrame ? 1_500 : 20_000)) {
        fail(hadFrame ? 'The camera stopped delivering fresh frames.' : 'The comma is not sending road camera frames.')
      }
    }, 200)

    void start().catch(cause => {
      fail(cause instanceof Error ? cause.message : 'Could not open the road camera.')
    })
    return () => {
      controller.abort()
      clearInterval(timer)
      document.removeEventListener('visibilitychange', stopIfHidden)
      globalThis.removeEventListener(HOTSPOT_DISCONNECTED, hotspotLost)
      closePeer()
      void camera.closeCamera().catch(() => {})
    }
  }, [connection, watch])

  return <section className="camera-session" aria-label="Road camera">
    <div className="road-stage camera-stage" hidden={!watch || !playing}>
      <video ref={video} playsInline muted aria-label="Live road camera from the comma" />
      <span className="stage-label">Road camera · Wi-Fi</span>
    </div>
    {(!watch || !playing) && <div className="view-waiting">
      <strong>Road camera</strong>
      <p role="status">{problem || (watch ? progress || 'Connecting to the road camera…' :
        connection ? 'Companion uses shared Wi-Fi or joins the comma hotspot.' :
          preview === false ? 'Road camera preview is off on this comma.' : 'The camera becomes available on road.')}</p>
    </div>}
    <div className="button-row">
      {watch ? <button className="secondary" type="button" onClick={() => { setPlaying(false); setWatch(false) }}>Stop camera</button> :
        <button type="button" disabled={!connection} onClick={() => { setProblem(''); setProgress(''); setWatch(true) }}>Start camera</button>}
    </div>
  </section>
}
