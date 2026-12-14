/**
 * One call wires the visual body layer into a View: `installBodySkins(view)`. Binds the "Body" selects
 * (#sel-body in the Developer drawer, #rp-body in the recording player) when they exist, follows the remembered
 * choice, and hides the raw character shapes while a skin is shown (the shapes stay the physics truth: picking and
 * hit tests still use them).
 */
import type { View } from '../view';
import { BODY_STYLES, bodyStyle, setBodyStyle, watchBodyStyle } from './bodyPref';
import type { BodyStyle } from './bodyPref';
import { SkinLayer, loadModelSource } from './skinLayer';

const DEFAULT_MODEL_URL = '/reports/models/character.glb';

function bindSelect(sel: HTMLSelectElement, layer: SkinLayer): void {
  const fill = (): void => {
    const cur = bodyStyle();
    sel.replaceChildren(...BODY_STYLES.filter((s) => s.id !== 'model' || layer.hasModel).map((s) => new Option(s.label, s.id)));
    sel.value = layer.hasModel || cur !== 'model' ? cur : 'shapes';
  };
  fill();
  sel.addEventListener('change', () => { setBodyStyle(sel.value as BodyStyle); sel.blur(); });
  watchBodyStyle((s) => { if (sel.value !== s) { fill(); sel.value = s; } });
  (sel as HTMLSelectElement & { refill?: () => void }).refill = fill;
}

const installed = new WeakMap<View, SkinLayer>();

/** The skin layer installed on a View, if any (the wound dots sit on its drawn surface). */
export function skinLayerOf(view: View): SkinLayer | undefined {
  return installed.get(view);
}

export function installBodySkins(view: View): SkinLayer {
  const layer = new SkinLayer(view.scene);
  installed.set(view, layer);
  view.addLayer(layer);
  const selects = ['sel-body', 'rp-body'].map((id) => document.getElementById(id)).filter((e): e is HTMLSelectElement => e instanceof HTMLSelectElement);
  for (const s of selects) bindSelect(s, layer);
  const apply = (s: BodyStyle): void => {
    const shown = layer.setStyle(s);
    view.setCharacterShapesVisible(!shown || s === 'shapes');
  };
  watchBodyStyle(apply);

  // Optional user-supplied model (never committed: reports/ is git-ignored).
  const url = new URLSearchParams(location.search).get('skinModel') ?? DEFAULT_MODEL_URL;
  fetch(url, { method: 'HEAD' })
    .then((r) => (r.ok && !(r.headers.get('content-type') ?? '').includes('text/html') ? loadModelSource(url, layer.rig) : undefined))
    .then((src) => {
      if (!src) return;
      console.info(`[skin] model ${url}: ${src.report}`);
      layer.setModel(src);
      for (const s of selects) (s as HTMLSelectElement & { refill?: () => void }).refill?.();
      if (bodyStyle() === 'model') apply('model');
    })
    .catch((e) => console.warn(`[skin] model ${url} not loaded:`, e));

  (window as unknown as Record<string, unknown>).skins = layer;
  return layer;
}
