import type { ReactNode } from 'react'

export function ScreenBack({ title, onBack }: { title: string; onBack: () => void }) {
  return <button className="text-button" type="button" onClick={onBack}><span aria-hidden="true">‹</span> {title}</button>
}

export function Segments<T extends string>({ label, options, value, onChange }: {
  label: string; options: readonly (readonly [T, string])[]; value: T; onChange: (key: T) => void
}) {
  return <div className="segments" role="group" aria-label={label}>
    {options.map(([key, text]) => <button key={key} className="compact" type="button" aria-pressed={value === key}
                                          onClick={() => onChange(key)}>{text}</button>)}
  </div>
}

export function ScreenMessage({ title, children, kind }: {
  title: string; children: ReactNode; kind?: 'warning' | 'neutral'
}) {
  return <div className={`screen-message ${kind ?? 'neutral'}`}>
    <strong>{title}</strong>{children}
  </div>
}

export function ActionRow({ kind, title, description, onOpen }: {
  kind: 'live' | 'console' | 'diagnostics' | 'software' | 'transfers' | 'big-model' | 'models'; title: string; description: string; onOpen: () => void
}) {
  return <button type="button" className={`action-row secondary tool-${kind}`} onClick={onOpen}>
    <span><strong>{title}</strong><small>{description}</small></span><span className="chevron" aria-hidden="true">›</span>
  </button>
}

export function ConfirmAction({ title, description, action, busy, onCancel, onConfirm }: {
  title: string; description: string; action: string; busy?: boolean; onCancel: () => void; onConfirm: () => void
}) {
  return <div className="confirmation" role="group" aria-label={title}>
    <strong>{title}</strong>
    <p>{description}</p>
    <div className="button-row">
      <button className="secondary compact" type="button" disabled={busy} onClick={onCancel}>Cancel</button>
      <button className="compact" type="button" disabled={busy} onClick={onConfirm}>{action}</button>
    </div>
  </div>
}

export function displayBytes(bytes: number) {
  return bytes >= 1e9 ? `${(bytes / 1e9).toFixed(1)} GB` : `${(bytes / 1e6).toFixed(1)} MB`
}
