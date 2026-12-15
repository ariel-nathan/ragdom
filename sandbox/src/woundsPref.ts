/**
 * The one "Wounds" switch (wound dots on the body), shared by live mode and the recording player.
 * Remembered in the playground's localStorage entry; on unless switched off.
 */
const STORE_KEY = 'ragdom.playground';
const listeners: ((on: boolean) => void)[] = [];

function read(): Record<string, unknown> {
  try { return JSON.parse(localStorage.getItem(STORE_KEY) ?? '{}') as Record<string, unknown>; } catch { return {}; }
}

export function woundsShown(): boolean {
  return read().wounds !== false;
}

export function setWoundsShown(on: boolean): void {
  try { localStorage.setItem(STORE_KEY, JSON.stringify({ ...read(), wounds: on })); } catch { /* private mode */ }
  for (const fn of listeners) fn(on);
}

/** Call `fn` now and on every change; returns the unsubscribe. */
export function watchWoundsShown(fn: (on: boolean) => void): () => void {
  listeners.push(fn);
  fn(woundsShown());
  return () => { const i = listeners.indexOf(fn); if (i >= 0) listeners.splice(i, 1); };
}

/** Bind a checkbox to the switch. */
export function bindWoundsCheckbox(box: HTMLInputElement): void {
  watchWoundsShown((on) => { box.checked = on; });
  box.addEventListener('change', () => { setWoundsShown(box.checked); box.blur(); });
}
