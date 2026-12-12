/** The comma's Software repairs over the paired session (bluepilot/system/bluetooth/repairs.py). */

export const REPAIRS = { status: 89, arm: 90, confirm: 91, preview: 92 } as const
export type RepairAction = 'restart_updater' | 'ownership' | 'discard' | 'rebuild' | 'reset'
/** In the comma's order: an arm's argument is the place in this list, counted from 1. */
export const REPAIR_ACTIONS: readonly RepairAction[] = ['restart_updater', 'ownership', 'discard', 'rebuild', 'reset']
export type RepairJobAction = Exclude<RepairAction, 'restart_updater'> | 'preview'
export type RepairResult = {
  branch?: string; url?: string; backup?: string; head?: string; target?: string
  ahead?: number; behind?: number; changed?: number; submodules?: number; paths?: number; staged?: boolean
}
export type RepairJob = {
  action: RepairJobAction; state: 'running' | 'done' | 'failed'; step: string
  started: number | null; finished: number | null; error: string; result: RepairResult
}
export type RepairsStatus = {
  revision: 1; job: RepairJob | null; busy: boolean; prebuilt: boolean; downloaded: boolean
  /** Why each repair is unavailable now, or null when it can run. */
  actions: Record<RepairAction, string | null>
}
export type RepairArmed = { action: RepairAction; token: number; expiresIn: number; preview?: RepairResult }
export type RepairReply = { action: RepairAction; done?: true; detail?: string; error?: string }
export type RepairsLink = {
  get: (signal?: AbortSignal) => Promise<RepairsStatus>
  /** Asks origin which commit a reset goes to; the answer arrives in the next status. */
  preview: () => Promise<void>
  arm: (action: RepairAction) => Promise<RepairArmed | RepairReply>
  confirm: (token: number) => Promise<RepairReply>
}

const JOB_ACTIONS: readonly RepairJobAction[] = ['ownership', 'discard', 'rebuild', 'reset', 'preview']
const COMMIT = /^[0-9a-f]{40}$/

function fail(what: string): never {
  throw new Error(`Unexpected ${what} from the comma.`)
}

const isObject = (value: unknown): value is Record<string, unknown> => Boolean(value) && typeof value === 'object' && !Array.isArray(value)
const isText = (value: unknown, limit = 300): value is string => typeof value === 'string' && value.length <= limit
const isCount = (value: unknown): value is number => Number.isInteger(value) && (value as number) >= 0
const time = (value: unknown) => typeof value === 'number' && Number.isFinite(value) && value >= 0 ? value : null

export const repairArgument = (action: RepairAction) => REPAIR_ACTIONS.indexOf(action) + 1

function parseResult(value: unknown): RepairResult {
  if (!isObject(value)) return {}
  const result: RepairResult = {}
  for (const key of ['branch', 'url', 'backup'] as const) if (isText(value[key], 200)) result[key] = value[key]
  for (const key of ['head', 'target'] as const) if (typeof value[key] === 'string' && COMMIT.test(value[key])) result[key] = value[key]
  for (const key of ['ahead', 'behind', 'changed', 'submodules', 'paths'] as const) if (isCount(value[key])) result[key] = value[key]
  if (typeof value.staged === 'boolean') result.staged = value.staged
  return result
}

function parseJob(value: unknown): RepairJob | null {
  if (value === null) return null
  if (!isObject(value) || !JOB_ACTIONS.includes(value.action as RepairJobAction) ||
      !['running', 'done', 'failed'].includes(value.state as string)) fail('repair job')
  return {
    action: value.action as RepairJobAction, state: value.state as RepairJob['state'],
    step: isText(value.step) ? value.step : '', error: isText(value.error) ? value.error : '',
    started: time(value.started), finished: time(value.finished), result: parseResult(value.result),
  }
}

export function parseRepairs(value: unknown): RepairsStatus {
  if (!isObject(value) || value.revision !== 1 || typeof value.busy !== 'boolean' || typeof value.prebuilt !== 'boolean' ||
      typeof value.downloaded !== 'boolean' || !isObject(value.actions)) fail('repair status')
  const actions = {} as Record<RepairAction, string | null>
  for (const action of REPAIR_ACTIONS) {
    const reason = value.actions[action]
    if (reason !== null && !isText(reason)) fail('repair list')
    actions[action] = reason
  }
  return { revision: 1, job: parseJob(value.job ?? null), busy: value.busy, prebuilt: value.prebuilt, downloaded: value.downloaded, actions }
}

export function parseRepairArmed(value: unknown): RepairArmed | RepairReply {
  if (!isObject(value) || !REPAIR_ACTIONS.includes(value.action as RepairAction)) fail('repair reply')
  const action = value.action as RepairAction
  if (isText(value.error)) return { action, error: value.error }
  if (!Number.isInteger(value.token) || (value.token as number) <= 0 || (value.token as number) >= 2 ** 24 ||
      typeof value.expiresIn !== 'number') fail('repair reply')
  if (action === 'reset' && !COMMIT.test(parseResult(value.preview).target ?? '')) fail('reset reply')
  return { action, token: value.token as number, expiresIn: value.expiresIn,
    ...(action === 'reset' ? { preview: parseResult(value.preview) } : {}) }
}

export function parseRepairReply(value: unknown): RepairReply {
  if (!isObject(value) || !REPAIR_ACTIONS.includes(value.action as RepairAction)) fail('repair result')
  return {
    action: value.action as RepairAction,
    ...(value.done === true ? { done: true as const } : {}),
    ...(isText(value.detail) ? { detail: value.detail } : {}),
    ...(isText(value.error) ? { error: value.error } : {}),
  }
}

/** What a reset to this preview removes, in short lines; empty when the checkout already matches origin. */
export function resetRemoves(preview: RepairResult) {
  const plural = (count: number, one: string, many: string) => `${count} ${count === 1 ? one : many}`
  return [
    preview.ahead ? `${plural(preview.ahead, 'local commit', 'local commits')} origin doesn’t have` : '',
    preview.changed ? `${plural(preview.changed, 'changed or untracked file', 'changed or untracked files')}` : '',
    preview.submodules
      ? `work in ${plural(preview.submodules, 'submodule', 'submodules')}, saved on a bp-backup branch in each`
      : '',
    preview.staged ? 'the downloaded update' : '',
  ].filter(Boolean)
}

/** The last job in a line, or null when there's nothing worth showing. */
export function jobText(job: RepairJob | null, now = Date.now() / 1000) {
  if (!job || (job.state !== 'running' && (job.finished === null || now - job.finished > 15 * 60))) return null
  const name = { ownership: 'File ownership repair', discard: 'Discard', rebuild: 'Rebuild', reset: 'Reset to origin', preview: 'Asking origin' }[job.action]
  if (job.state === 'running') return `${name}: ${job.step || 'working'}…`
  if (job.state === 'failed') return `${name} failed: ${job.error || 'unknown error'}`
  if (job.action === 'ownership') return job.result.paths ? `Fixed ownership of ${job.result.paths} files.` : 'No files needed fixing.'
  if (job.action === 'discard') return 'The downloaded update was removed.'
  if (job.action === 'preview') return null
  return 'Done. The comma is rebooting.'
}
