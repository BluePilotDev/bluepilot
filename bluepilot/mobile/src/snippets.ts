/** Saved console commands. They live only on this phone, in local storage. */
export type Snippet = { id: string; name: string; command: string; group: string; enter: boolean }
export type SnippetDraft = Omit<Snippet, 'id'>
export type SnippetGroup = { group: string; snippets: Snippet[] }
export type KeyValueStore = Pick<Storage, 'getItem' | 'setItem'>

export const SNIPPETS_KEY = 'companion-console-snippets'
export const MAX_SNIPPETS = 200
export const NAME_LIMIT = 60
export const GROUP_LIMIT = 40
export const COMMAND_LIMIT = 2000
const UNGROUPED = ''

// Defaults read state; none changes the comma, and none holds a secret. Each can be edited or deleted.
export const DEFAULT_SNIPPETS: readonly Snippet[] = [
  { id: 'default-manager', name: 'Watch manager (read-only)', command: 'tmux attach -r -t comma', group: 'openpilot', enter: true },
  { id: 'default-offroad', name: 'Is it offroad?', command: 'cat /data/params/d/IsOffroad; echo', group: 'openpilot', enter: true },
  { id: 'default-version', name: 'Branch and commit', command: 'git -C /data/openpilot log -1 --format="%h %d %s"', group: 'openpilot', enter: true },
  { id: 'default-dmesg', name: 'Kernel messages', command: 'dmesg | tail -n 40', group: 'System', enter: true },
  { id: 'default-disk', name: 'Disk usage', command: 'df -h /data /', group: 'System', enter: true },
  { id: 'default-top', name: 'Busiest processes', command: 'top -b -n 1 | head -n 20', group: 'System', enter: true },
  { id: 'default-uptime', name: 'Uptime and load', command: 'uptime', group: 'System', enter: true },
]

function validSnippet(value: unknown): value is Snippet {
  if (!value || typeof value !== 'object') return false
  const { id, name, command, group, enter } = value as Record<string, unknown>
  return typeof id === 'string' && /^[\w-]{1,64}$/.test(id) && typeof name === 'string' && typeof command === 'string' &&
    typeof group === 'string' && typeof enter === 'boolean' && validDraft({ name, command, group, enter }) === null
}

/** null when the draft can be saved, otherwise what to fix. */
export function validDraft(draft: SnippetDraft): string | null {
  const name = draft.name.trim(), command = draft.command, group = draft.group.trim()
  if (!name) return 'Give the snippet a name.'
  if (name.length > NAME_LIMIT) return `Keep the name under ${NAME_LIMIT} characters.`
  if (!command.trim()) return 'Enter a command.'
  if (command.length > COMMAND_LIMIT) return `Keep the command under ${COMMAND_LIMIT} characters.`
  if (/[\u0000]/.test(command)) return 'The command contains a character the console cannot send.'
  if (group.length > GROUP_LIMIT) return `Keep the group name under ${GROUP_LIMIT} characters.`
  return null
}

export function loadSnippets(store: KeyValueStore): Snippet[] {
  const saved = store.getItem(SNIPPETS_KEY)
  if (saved === null) return DEFAULT_SNIPPETS.map(snippet => ({ ...snippet }))
  try {
    const value: unknown = JSON.parse(saved)
    const list = (value as { snippets?: unknown })?.snippets
    if ((value as { revision?: unknown })?.revision === 1 && Array.isArray(list)) {
      const ids = new Set<string>()
      return list.filter((item): item is Snippet => validSnippet(item) && !ids.has(item.id) && Boolean(ids.add(item.id)))
        .slice(0, MAX_SNIPPETS)
    }
  } catch {
    // Unreadable storage falls back to the defaults below; the next save replaces it.
  }
  return DEFAULT_SNIPPETS.map(snippet => ({ ...snippet }))
}

export function saveSnippets(store: KeyValueStore, snippets: Snippet[]) {
  store.setItem(SNIPPETS_KEY, JSON.stringify({ revision: 1, snippets: snippets.slice(0, MAX_SNIPPETS) }))
}

function clean(draft: SnippetDraft): SnippetDraft {
  return { name: draft.name.trim(), command: draft.command.replace(/\r\n?/g, '\n').replace(/\n+$/, ''), group: draft.group.trim(), enter: draft.enter }
}

export function addSnippet(snippets: Snippet[], draft: SnippetDraft, id: string = crypto.randomUUID()): Snippet[] {
  const problem = validDraft(draft)
  if (problem) throw new Error(problem)
  if (snippets.length >= MAX_SNIPPETS) throw new Error(`Keep up to ${MAX_SNIPPETS} snippets.`)
  return [...snippets, { id, ...clean(draft) }]
}

export function updateSnippet(snippets: Snippet[], id: string, draft: SnippetDraft): Snippet[] {
  const problem = validDraft(draft)
  if (problem) throw new Error(problem)
  return snippets.map(snippet => snippet.id === id ? { id, ...clean(draft) } : snippet)
}

export function deleteSnippet(snippets: Snippet[], id: string) {
  return snippets.filter(snippet => snippet.id !== id)
}

/** Moves a snippet up or down among the snippets of its own group. */
export function moveSnippet(snippets: Snippet[], id: string, direction: -1 | 1): Snippet[] {
  const index = snippets.findIndex(snippet => snippet.id === id)
  if (index < 0) return snippets
  const group = snippets[index].group
  let target = index + direction
  while (target >= 0 && target < snippets.length && snippets[target].group !== group) target += direction
  if (target < 0 || target >= snippets.length) return snippets
  const next = snippets.slice()
  ;[next[index], next[target]] = [next[target], next[index]]
  return next
}

/** Groups in the order they first appear; snippets without a group come last. */
export function groupSnippets(snippets: Snippet[]): SnippetGroup[] {
  const groups = new Map<string, Snippet[]>()
  for (const snippet of snippets) {
    const list = groups.get(snippet.group) ?? []
    list.push(snippet)
    groups.set(snippet.group, list)
  }
  const ordered = [...groups.entries()].map(([group, list]) => ({ group, snippets: list }))
  return [...ordered.filter(entry => entry.group !== UNGROUPED), ...ordered.filter(entry => entry.group === UNGROUPED)]
}

export function restoreDefaults(snippets: Snippet[]): Snippet[] {
  const present = new Set(snippets.map(snippet => snippet.id))
  return [...snippets, ...DEFAULT_SNIPPETS.filter(snippet => !present.has(snippet.id)).map(snippet => ({ ...snippet }))]
}

/** What a tap types into the shell: the command, then Return unless the snippet is set to wait for editing. */
export function snippetInput(snippet: Snippet) {
  return snippet.command.replace(/\n/g, '\r') + (snippet.enter ? '\r' : '')
}
