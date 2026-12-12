import assert from 'node:assert/strict'
import test from 'node:test'
import {
  addSnippet, DEFAULT_SNIPPETS, deleteSnippet, groupSnippets, loadSnippets, moveSnippet, restoreDefaults, saveSnippets, snippetInput,
  SNIPPETS_KEY, updateSnippet, validDraft,
} from './snippets.ts'
import type { KeyValueStore } from './snippets.ts'

function memory(initial?: string): KeyValueStore & { value: string | null } {
  const store = { value: initial ?? null, getItem: () => store.value, setItem: (_key: string, value: string) => { store.value = value } }
  return store
}

test('a phone with no saved snippets starts with the defaults, and they stay deletable', () => {
  const store = memory()
  const snippets = loadSnippets(store)
  assert.deepEqual(snippets, DEFAULT_SNIPPETS)
  assert.ok(snippets.some(snippet => snippet.command === 'tmux attach -r -t comma'), 'the manager attach is read-only')
  assert.ok(snippets.every(snippet => !/token|password|secret|key=/i.test(snippet.command)), 'defaults carry no secrets')
  saveSnippets(store, [])
  assert.deepEqual(loadSnippets(store), [], 'deleting every default is kept')
  assert.equal(restoreDefaults([]).length, DEFAULT_SNIPPETS.length)
})

test('snippets save, edit, reorder within a group and delete', () => {
  const store = memory()
  let snippets = addSnippet([], { name: ' Logs ', command: 'ls /data/log\n', group: 'Mine', enter: true }, 'a')
  snippets = addSnippet(snippets, { name: 'Free', command: 'free -m', group: '', enter: false }, 'b')
  snippets = addSnippet(snippets, { name: 'Ping', command: 'ping -c 1 1.1.1.1', group: 'Mine', enter: true }, 'c')
  assert.deepEqual(snippets[0], { id: 'a', name: 'Logs', command: 'ls /data/log', group: 'Mine', enter: true })
  snippets = moveSnippet(snippets, 'c', -1)
  assert.deepEqual(snippets.map(snippet => snippet.id), ['c', 'b', 'a'], 'moving skips snippets of other groups')
  assert.deepEqual(moveSnippet(snippets, 'c', -1), snippets)
  snippets = updateSnippet(snippets, 'b', { name: 'Memory', command: 'free -m', group: 'System', enter: true })
  assert.deepEqual(groupSnippets(snippets).map(group => [group.group, group.snippets.map(snippet => snippet.id)]),
    [['Mine', ['c', 'a']], ['System', ['b']]])
  saveSnippets(store, snippets)
  assert.equal(JSON.parse(store.value ?? '').revision, 1)
  assert.deepEqual(loadSnippets(store), snippets)
  assert.deepEqual(deleteSnippet(snippets, 'c').map(snippet => snippet.id), ['b', 'a'])
})

test('ungrouped snippets are listed after named groups', () => {
  const snippets = [
    { id: 'x', name: 'x', command: 'x', group: '', enter: true },
    { id: 'y', name: 'y', command: 'y', group: 'Named', enter: true },
  ]
  assert.deepEqual(groupSnippets(snippets).map(group => group.group), ['Named', ''])
})

test('invalid drafts and damaged storage are refused', () => {
  assert.match(validDraft({ name: '', command: 'ls', group: '', enter: true }) ?? '', /name/)
  assert.match(validDraft({ name: 'x', command: '   ', group: '', enter: true }) ?? '', /command/)
  assert.match(validDraft({ name: 'x', command: 'a\u0000b', group: '', enter: true }) ?? '', /character/)
  assert.throws(() => addSnippet([], { name: 'x'.repeat(61), command: 'ls', group: '', enter: true }))
  assert.deepEqual(loadSnippets(memory('not json')), DEFAULT_SNIPPETS)
  const mixed = JSON.stringify({ revision: 1, snippets: [
    { id: 'ok', name: 'ok', command: 'ls', group: '', enter: true },
    { id: 'ok', name: 'duplicate', command: 'ls', group: '', enter: true },
    { id: 'bad id!', name: 'bad', command: 'ls', group: '', enter: true },
    { id: 'n', name: 'n', command: 'ls', group: '', enter: 'yes' },
  ] })
  assert.deepEqual(loadSnippets(memory(mixed)).map(snippet => snippet.name), ['ok'])
  assert.equal(SNIPPETS_KEY, 'companion-console-snippets')
})

test('running a snippet types it into the shell with Return as a carriage return', () => {
  assert.equal(snippetInput({ id: 'a', name: 'a', command: 'cd /data\nls', group: '', enter: true }), 'cd /data\rls\r')
  assert.equal(snippetInput({ id: 'a', name: 'a', command: 'vim ', group: '', enter: false }), 'vim ')
})
