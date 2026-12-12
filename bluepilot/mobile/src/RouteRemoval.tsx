import { useEffect, useRef, useState } from 'react'
import type { CompanionConnection } from './bluetooth'
import type { CatalogRoute } from './companionApi'
import type { PendingRemoval, RemovalReview } from './companionStorage'
import { ConfirmAction, displayBytes } from './ScreenUI'

async function waitForRemoval<T extends { route: string }>(read: () => Promise<T | PendingRemoval>, signal: AbortSignal, timeout: number) {
  const deadline = Date.now() + timeout
  do {
    signal.throwIfAborted()
    const reply = await read()
    signal.throwIfAborted()
    if (!('pending' in reply)) return reply
    await new Promise(resolve => setTimeout(resolve, 250))
  } while (Date.now() < deadline)
  throw new Error('The comma did not finish in time. Refresh the drive to confirm its storage.')
}

export function RouteRemoval({ connection, route, onRemoved, onPartial }: {
  connection: CompanionConnection | null; route: CatalogRoute; onRemoved: () => void; onPartial: () => void
}) {
  const current = useRef<AbortController | null>(null)
  const [status, setStatus] = useState<'checking' | 'removing' | null>(null)
  const [draft, setDraft] = useState<{ owner: CompanionConnection; review: RemovalReview; expires: number } | null>(null)
  const [error, setError] = useState('')
  const approved = draft && draft.owner === connection && draft.review.route === route.baseName ? draft : null

  useEffect(() => () => current.current?.abort(), [connection, route.catalogIndex, route.baseName])

  useEffect(() => {
    if (!approved || status === 'removing') return
    const timer = setTimeout(() => {
      setDraft(null)
      setError('The review expired. Review the drive again.')
    }, Math.max(0, approved.expires - Date.now()))
    return () => clearTimeout(timer)
  }, [approved, status])

  async function reviewRemoval() {
    if (!connection || current.current) return
    const request = current.current = new AbortController()
    setDraft(null)
    setError('')
    setStatus('checking')
    try {
      const review = await waitForRemoval(() => connection.prepareRecordingRemoval(route, request.signal), request.signal, 15_000)
      setDraft({ owner: connection, review, expires: Date.now() + review.expiresIn * 1_000 })
    } catch (cause) {
      if (!request.signal.aborted) setError(cause instanceof Error ? cause.message : 'Could not review recording storage.')
    } finally {
      current.current = null
      setStatus(null)
    }
  }

  async function remove() {
    if (!connection || !approved || current.current || Date.now() >= approved.expires) return
    const request = current.current = new AbortController()
    setStatus('removing')
    setError('')
    try {
      const receipt = await waitForRemoval(() => connection.confirmRecordingRemoval(route, approved.review.token, request.signal), request.signal, 120_000)
      if (receipt.reviewed !== approved.review.copies) throw new Error('The comma did not confirm the reviewed copies. Refresh the drive to check storage.')
      if (receipt.removed === receipt.reviewed) onRemoved()
      else {
        onPartial()
        setError(`Removed ${receipt.removed} of ${receipt.reviewed} reviewed copies. Check the drive’s storage before trying again.`)
      }
    } catch (cause) {
      setError(request.signal.aborted ? 'Removal could not be confirmed. Refresh the drive to check its storage.' :
        cause instanceof Error ? cause.message : 'Removal could not be confirmed. Refresh the drive to check its storage.')
    } finally {
      current.current = null
      setStatus(null)
      setDraft(null)
    }
  }

  return <section aria-label="Remove recording">
    <h3>Remove recording</h3>
    {approved ? <ConfirmAction title="Permanently remove this drive?" action="Remove from comma" busy={status !== null}
      description={`${approved.review.copies} ${approved.review.copies === 1 ? 'copy' : 'copies'} across the comma’s storage · ${displayBytes(approved.review.bytes)}`}
      onCancel={() => setDraft(null)} onConfirm={() => void remove()} /> :
      <button className="secondary danger compact" type="button" disabled={!connection || status !== null} onClick={() => void reviewRemoval()}>
        Review removal
      </button>}
    {status && <p role="status">{status === 'checking' ? 'Checking which files would be removed…' : 'Removing reviewed copies from the comma…'}</p>}
    {error && <p role="alert" className="error">{error}</p>}
  </section>
}
