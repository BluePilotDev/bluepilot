export type ModelSlot = 'small' | 'big'
export type AvailableModel = { handle: number; name: string; group: string; builtIn: boolean; favorite: boolean }
export type ModelPage = { revision: 1; slot: ModelSlot; total: number; items: AvailableModel[]; nextOffset: number | null }
export type ModelSlotStatus = { selectedName: string; selectedHandle: number | null; origin: string; sync: string }
export type ModelsStatus = { revision: 1; slots: Record<ModelSlot, ModelSlotStatus>; busy: boolean }

function record(value: unknown): value is Record<string, unknown> {
  return value !== null && typeof value === 'object' && !Array.isArray(value)
}

function natural(value: unknown): value is number {
  return typeof value === 'number' && Number.isSafeInteger(value) && value >= 0
}

function handle(value: unknown): value is number {
  return natural(value) && value > 0 && value < 2 ** 24
}

function isModel(value: unknown): value is AvailableModel {
  return record(value) && handle(value.handle) && typeof value.name === 'string' && value.name.length > 0 &&
    typeof value.group === 'string' && typeof value.builtIn === 'boolean' && typeof value.favorite === 'boolean'
}

function isSlotStatus(value: unknown): value is ModelSlotStatus {
  return record(value) && typeof value.selectedName === 'string' && typeof value.origin === 'string' &&
    typeof value.sync === 'string' && /^\d+$/.test(value.sync) && (value.selectedHandle === null || handle(value.selectedHandle))
}

export function parseModelPage(value: unknown, slot: ModelSlot, offset: number): ModelPage {
  if (!record(value) || value.revision !== 1 || value.slot !== slot || !natural(value.total) ||
      !Array.isArray(value.items) || !value.items.every(isModel)) {
    throw new Error('Unsupported model catalog from the comma.')
  }
  const end = offset + value.items.length
  const nextOffset = end < value.total ? end : null
  if (end > value.total || value.nextOffset !== nextOffset ||
      (end < value.total && offset === end) || new Set(value.items.map(model => model.handle)).size !== value.items.length) {
    throw new Error('Model catalog page changed. Reload the list.')
  }
  return { revision: 1, slot, total: value.total, items: value.items, nextOffset }
}

export function parseModelsStatus(value: unknown): ModelsStatus {
  if (!record(value) || value.revision !== 1 || typeof value.busy !== 'boolean' ||
      !record(value.slots) || !isSlotStatus(value.slots.small) || !isSlotStatus(value.slots.big)) {
    throw new Error('Unsupported model status from the comma.')
  }
  return { revision: 1, busy: value.busy, slots: { small: value.slots.small, big: value.slots.big } }
}

export function modelSlotArgument(slot: ModelSlot) {
  return slot === 'small' ? 0 : 1
}
