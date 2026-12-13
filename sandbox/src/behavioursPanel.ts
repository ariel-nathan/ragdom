/**
 * Behaviours panel: running layers of the selected character (id, priority, weight, stop),
 * start any behaviour of the library, and a parameter form generated from the ParamSpecs
 * (slider with min/max/unit and the doc as tooltip, select for options, checkbox for booleans)
 * that live-edits the running layer.
 */
import type { LiveSession, LayerInfo } from './liveWorld';
import { behaviourLibrary } from './liveWorld';
import type { ParamSpec } from '../../src/behaviours/types';

function el<T extends HTMLElement>(id: string): T {
  const e = document.getElementById(id);
  if (!e) throw new Error(`missing element #${id}`);
  return e as T;
}

function h<K extends keyof HTMLElementTagNameMap>(tag: K, props: Partial<HTMLElementTagNameMap[K]> & { className?: string } = {}, ...children: (Node | string)[]): HTMLElementTagNameMap[K] {
  const e = document.createElement(tag);
  Object.assign(e, props);
  e.append(...children);
  return e;
}

const fmtNum = (v: number): string => (Number.isInteger(v) ? String(v) : String(Number(v.toPrecision(3))));

export class BehavioursPanel {
  private readonly list = el<HTMLDivElement>('layers');
  private readonly form = el<HTMLDivElement>('params');
  private readonly pick = el<HTMLSelectElement>('sel-behaviour');
  private readonly defs = behaviourLibrary();
  private signature = '';
  private selectedLayer: LayerInfo | undefined;
  private weightCells = new Map<number, HTMLElement>();

  constructor(private readonly getSession: () => LiveSession, private readonly getCharacter: () => number) {
    this.pick.replaceChildren(...this.defs.map((d) => { const o = new Option(d.id, d.id); o.title = d.doc; return o; }));
    el('btn-start-beh').addEventListener('click', () => this.start());
    el('btn-stop-all').addEventListener('click', () => { this.getSession().stopAllLayers(this.getCharacter()); this.selectedLayer = undefined; this.refresh(true); });
  }

  /** Start the picked behaviour with its defaults on the selected character and open its parameters. */
  start(id = this.pick.value): LayerInfo | undefined {
    const def = this.defs.find((d) => d.id === id);
    if (!def) return undefined;
    const info = this.getSession().startBehaviour(this.getCharacter(), def, {}, { priority: this.defaultPriority(def.id) });
    if (info) this.selectedLayer = info;
    this.refresh(true);
    return info;
  }

  /** Layers that modify the pose of the upper body or add reflexes go above the balance layer. */
  private defaultPriority(id: string): number {
    return id === 'bodyBalance' || id === 'holdPose' || id === 'relax' || id === 'limp' ? 0 : 10;
  }

  /** Call every HUD tick; rebuilds the DOM only when the set of layers or the selected character changed. */
  refresh(force = false): void {
    const session = this.getSession();
    const ci = this.getCharacter();
    const layers = session.layersOf(ci);
    const sig = `${ci}:${layers.map((l) => l.handle.id).join(',')}:${this.selectedLayer?.handle.id ?? '-'}`;
    if (force || sig !== this.signature) {
      this.signature = sig;
      this.rebuild(layers);
    }
    for (const { handle } of layers) {
      const cell = this.weightCells.get(handle.id);
      if (cell) cell.textContent = `${handle.weight.toFixed(2)} ${handle.status}`;
    }
  }

  private rebuild(layers: ReturnType<LiveSession['layersOf']>): void {
    this.weightCells = new Map();
    if (this.selectedLayer && !layers.some((l) => l.info === this.selectedLayer)) this.selectedLayer = undefined;
    const rows = layers.map(({ info, handle }) => {
      const row = h('div', { className: 'layer' + (info && info === this.selectedLayer ? ' sel' : '') });
      const name = h('button', { className: 'layer-name', textContent: `#${handle.id} ${handle.behaviour}`, title: 'show parameters' });
      name.addEventListener('click', () => { if (info) { this.selectedLayer = info; this.refresh(true); } });
      const prio = h('span', { className: 'unit', textContent: `prio ${info?.options.priority ?? '?'}` });
      const w = h('input', { type: 'range', min: '0', max: '1', step: '0.05', value: '1', title: 'layer weight' });
      w.addEventListener('input', () => handle.setWeight(Number(w.value)));
      const cell = h('span', { className: 'unit layer-w' });
      this.weightCells.set(handle.id, cell);
      const stop = h('button', { textContent: 'Stop', title: 'stop this layer' });
      stop.addEventListener('click', () => { if (info) this.getSession().stopLayer(info); else handle.stop(); this.refresh(true); });
      row.append(name, prio, w, cell, stop);
      return row;
    });
    this.list.replaceChildren(...(rows.length ? rows : [h('div', { className: 'unit', textContent: 'no layers running' })]));
    this.buildForm();
  }

  private buildForm(): void {
    const info = this.selectedLayer;
    if (!info) { this.form.replaceChildren(); return; }
    const specs = Object.entries(info.def.params as Record<string, ParamSpec>);
    const head = h('div', { className: 'unit', textContent: `${info.def.id}: ${info.def.doc}` });
    const live = typeof info.handle.setParams === 'function';
    const note = h('div', { className: 'unit', textContent: live ? 'edits apply live' : 'edits restart the layer (setParams not available)' });
    const rows = specs.map(([key, spec]) => this.paramRow(info, key, spec));
    this.form.replaceChildren(head, note, ...(rows.length ? rows : [h('div', { className: 'unit', textContent: '(no parameters)' })]));
  }

  private paramRow(info: LayerInfo, key: string, spec: ParamSpec): HTMLElement {
    const session = this.getSession();
    const value = info.params[key] ?? spec.default;
    const label = h('label', { textContent: key, title: spec.doc });
    const row = h('div', { className: 'row param', title: spec.doc });
    row.append(label);
    if (typeof spec.default === 'boolean') {
      const c = h('input', { type: 'checkbox', checked: Boolean(value) });
      c.addEventListener('change', () => session.setLayerParam(info, key, c.checked));
      row.append(c);
    } else if (spec.options) {
      const s = h('select');
      s.replaceChildren(...spec.options.map((o) => new Option(o, o)));
      s.value = String(value);
      s.addEventListener('change', () => session.setLayerParam(info, key, s.value));
      row.append(s);
    } else if (typeof spec.default === 'number') {
      const min = spec.min ?? Math.min(0, spec.default * 2);
      const max = spec.max ?? Math.max(1, spec.default * 2);
      const range = h('input', { type: 'range', min: String(min), max: String(max), step: String((max - min) / 200), value: String(value) });
      const out = h('span', { className: 'val', textContent: fmtNum(Number(value)) });
      range.addEventListener('input', () => {
        const v = Number(range.value);
        out.textContent = fmtNum(v);
        session.setLayerParam(info, key, v);
      });
      row.append(range, out);
      if (spec.unit) row.append(h('span', { className: 'unit', textContent: spec.unit }));
    } else {
      const t = h('input', { type: 'text', value: String(value) });
      t.addEventListener('change', () => session.setLayerParam(info, key, t.value));
      row.append(t);
    }
    return row;
  }
}
