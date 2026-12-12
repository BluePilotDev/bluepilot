import { useState } from 'react'
import type { FormEvent } from 'react'
import { addSnippet, DEFAULT_SNIPPETS, deleteSnippet, groupSnippets, loadSnippets, moveSnippet, restoreDefaults, saveSnippets,
  updateSnippet } from './snippets'
import type { Snippet, SnippetDraft } from './snippets'

const BLANK: SnippetDraft = { name: '', command: '', group: '', enter: true }

function storage() {
  try {
    return localStorage
  } catch {
    const values = new Map<string, string>()
    return { getItem: (key: string) => values.get(key) ?? null, setItem: (key: string, value: string) => { values.set(key, value) } }
  }
}

export function ConsoleSnippets({ open, running, onRun }: { open: boolean; running: boolean; onRun: (snippet: Snippet) => void }) {
  const [snippets, setSnippets] = useState(() => loadSnippets(storage()))
  const [editing, setEditing] = useState<string | null>(null)
  const [draft, setDraft] = useState<SnippetDraft>(BLANK)
  const [error, setError] = useState('')
  const [removing, setRemoving] = useState<string | null>(null)
  const groups = groupSnippets(snippets)
  const knownGroups = [...new Set(snippets.map(snippet => snippet.group).filter(Boolean))]
  const missingDefaults = DEFAULT_SNIPPETS.some(snippet => !snippets.some(saved => saved.id === snippet.id))

  function persist(next: Snippet[]) {
    setSnippets(next)
    try {
      saveSnippets(storage(), next)
    } catch {
      setError('This phone could not save the snippets.')
    }
  }

  function edit(snippet: Snippet | null) {
    setError('')
    setRemoving(null)
    setEditing(snippet ? snippet.id : 'new')
    setDraft(snippet ? { name: snippet.name, command: snippet.command, group: snippet.group, enter: snippet.enter } : BLANK)
  }

  function submit(event: FormEvent<HTMLFormElement>) {
    event.preventDefault()
    try {
      persist(editing === 'new' ? addSnippet(snippets, draft) : updateSnippet(snippets, editing ?? '', draft))
      setEditing(null)
      setError('')
    } catch (problem) {
      setError(problem instanceof Error ? problem.message : 'Check the snippet.')
    }
  }

  return <div className="console-snippets">
    {snippets.length > 0 ? <div className="snippet-run" aria-label="Run a snippet">
      {groups.map(({ group, snippets: list }) => <div className="snippet-group" key={group || 'other'} role="group" aria-label={group || 'Other'}>
        <span className="snippet-group-name">{group || 'Other'}</span>
        <div className="snippet-chips">
          {list.map(snippet => <button key={snippet.id} type="button" className="snippet-chip" disabled={!running} title={snippet.command}
                                       onClick={() => onRun(snippet)}>{snippet.name}</button>)}
        </div>
      </div>)}
      {!running && <p className="console-note">Open the console to run a snippet.</p>}
    </div> : <p className="console-note">No snippets yet. Tap Edit snippets to add one.</p>}

    {open && <div className="snippet-manager" aria-label="Manage snippets">
      <div className="snippet-manager-heading">
        <h3>Snippets</h3>
        <div className="button-row">
          <button type="button" className="compact" onClick={() => edit(null)}>Add snippet</button>
          {missingDefaults && <button type="button" className="secondary compact" onClick={() => persist(restoreDefaults(snippets))}>Restore defaults</button>}
        </div>
      </div>
      <p className="console-note">Snippets are saved on this phone only. Tapping one types it into the console.</p>
      {editing && <form className="snippet-form" onSubmit={submit}>
        <label className="field">Name<input value={draft.name} maxLength={60} required autoComplete="off"
          onChange={event => setDraft({ ...draft, name: event.target.value })} /></label>
        <label className="field">Command<textarea value={draft.command} rows={3} maxLength={2000} required spellCheck={false}
          autoCapitalize="none" autoCorrect="off" onChange={event => setDraft({ ...draft, command: event.target.value })} /></label>
        <label className="field">Group (optional)<input value={draft.group} maxLength={40} list="snippet-groups" autoComplete="off"
          onChange={event => setDraft({ ...draft, group: event.target.value })} /></label>
        <datalist id="snippet-groups">{knownGroups.map(group => <option key={group} value={group} />)}</datalist>
        <label className="snippet-toggle"><input type="checkbox" checked={draft.enter}
          onChange={event => setDraft({ ...draft, enter: event.target.checked })} /> Press Return after typing it</label>
        {error && <p className="error" role="alert">{error}</p>}
        <div className="button-row">
          <button type="submit" className="compact">{editing === 'new' ? 'Add' : 'Save'}</button>
          <button type="button" className="secondary compact" onClick={() => setEditing(null)}>Cancel</button>
        </div>
      </form>}
      <ol className="snippet-list">
        {snippets.map((snippet, index) => {
          const sameGroup = snippets.filter(entry => entry.group === snippet.group)
          const position = sameGroup.indexOf(snippet)
          return <li key={snippet.id}>
            <div className="snippet-text">
              <strong>{snippet.name}</strong>
              <code>{snippet.command}</code>
              <small>{snippet.group || 'Other'}{snippet.enter ? '' : ' · waits for Return'}</small>
            </div>
            {removing === snippet.id ? <div className="snippet-actions" role="group" aria-label={`Delete ${snippet.name}?`}>
              <button type="button" className="secondary compact danger" onClick={() => { persist(deleteSnippet(snippets, snippet.id)); setRemoving(null) }}>Delete</button>
              <button type="button" className="secondary compact" onClick={() => setRemoving(null)}>Keep</button>
            </div> : <div className="snippet-actions">
              <button type="button" className="secondary compact" aria-label={`Move ${snippet.name} up`} disabled={position === 0}
                      onClick={() => persist(moveSnippet(snippets, snippet.id, -1))}>↑</button>
              <button type="button" className="secondary compact" aria-label={`Move ${snippet.name} down`} disabled={position === sameGroup.length - 1}
                      onClick={() => persist(moveSnippet(snippets, snippet.id, 1))}>↓</button>
              <button type="button" className="secondary compact" onClick={() => edit(snippet)}>Edit</button>
              <button type="button" className="secondary compact" aria-label={`Delete ${snippet.name}`} onClick={() => setRemoving(snippet.id)}>Delete</button>
            </div>}
            <span className="visually-hidden">{index + 1} of {snippets.length}</span>
          </li>
        })}
      </ol>
    </div>}
  </div>
}
