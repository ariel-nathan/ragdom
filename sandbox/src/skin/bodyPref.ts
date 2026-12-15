/**
 * The "Body" choice: how characters are drawn. Shared by live mode and the recording player, remembered in the
 * playground's localStorage entry (`body`). Default: the raw physics shapes.
 *   shapes  the physics shapes as they are (the honest view)
 *   ivory   procedural dummy, one warm ivory material
 *   tint    procedural dummy, left blue / right orange / centre green
 *   model   a user-supplied glTF/GLB (only when one is configured; see skinLayer.ts)
 */
export type BodyStyle = 'shapes' | 'ivory' | 'tint' | 'model';
export const BODY_STYLES: readonly { id: BodyStyle; label: string }[] = [
  { id: 'shapes', label: 'shapes' },
  { id: 'ivory', label: 'mannequin' },
  { id: 'tint', label: 'mannequin (colours)' },
  { id: 'model', label: 'model' },
];

const STORE_KEY = 'ragdom.playground';
const listeners: ((s: BodyStyle) => void)[] = [];

function read(): Record<string, unknown> {
  try { return JSON.parse(localStorage.getItem(STORE_KEY) ?? '{}') as Record<string, unknown>; } catch { return {}; }
}

export function bodyStyle(): BodyStyle {
  const q = new URLSearchParams(location.search).get('body');
  const v = q ?? read().body;
  return BODY_STYLES.some((s) => s.id === v) ? (v as BodyStyle) : 'shapes';
}

export function setBodyStyle(s: BodyStyle): void {
  try { localStorage.setItem(STORE_KEY, JSON.stringify({ ...read(), body: s })); } catch { /* private mode */ }
  for (const fn of listeners) fn(s);
}

/** Call `fn` now and on every change; returns the unsubscribe. */
export function watchBodyStyle(fn: (s: BodyStyle) => void): () => void {
  listeners.push(fn);
  fn(bodyStyle());
  return () => { const i = listeners.indexOf(fn); if (i >= 0) listeners.splice(i, 1); };
}
