/**
 * Binds the static markup in index.html.
 *  - Always visible: the state pill (+ condition chips and non-default flags) and the toolbar
 *    (reset, pause, step, speed, ground).
 *  - On demand: keyboard help, the first-use hint, the hover label.
 *  - Developer drawer: everything else (balance implementation, tone, pin, overlays, readouts,
 *    behaviours, recording, scenarios). Its open state and overlay choices persist in localStorage.
 */
import type { Check } from '../../src/harness/types';
import { formatCheck } from '../../src/harness/report';
import type { OverlayFlags } from './overlays';
import { TOOLS, groundWord, type CharacterState } from './words';

function el<T extends HTMLElement>(id: string): T {
  const e = document.getElementById(id);
  if (!e) throw new Error(`missing element #${id}`);
  return e as T;
}

const STORE_KEY = 'sinew.playground';
interface Stored { dev?: boolean; overlays?: Partial<OverlayFlags & { steps: boolean }>; pushed?: boolean }
function load(): Stored {
  try { return JSON.parse(localStorage.getItem(STORE_KEY) ?? '{}') as Stored; } catch { return {}; }
}
function save(patch: Partial<Stored>): void {
  try { localStorage.setItem(STORE_KEY, JSON.stringify({ ...load(), ...patch })); } catch { /* private mode */ }
}

export const SPEEDS = [1, 0.5, 0.25, 0.1] as const;

export interface UiHandlers {
  onTogglePause(): void;
  onStep(): void;
  onReset(): void;
  onTimeScale(scale: number): void;
  onFollow(enabled: boolean): void;
  onTone(tone: number): void;
  onPin(pinned: boolean): void;
  onSelect(character: number): void;
  onOverlay(flags: Partial<OverlayFlags>): void;
  onFootsteps(on: boolean): void;
  onRecordToggle(): void;
  onRecordReplay(): void;
  onRecordDownload(): void;
  onRunScenario(name: string, seed: number): void;
  onTerrain(preset: string): void;
  onBalance(choice: string): void;
  onTool?(id: string): void;
}

export interface HudData {
  characters: number;
  bodies: number;
  simTime: number;
  stepMs: number;
  fps: number;
  sensors: string;
  timings: string;
  diagnostics: string;
  events: string;
}

/** Non-default settings named next to the state, so nobody watches a different setup by accident. */
export interface Flags {
  paused: boolean;
  speed: number;
  balance: string; // 'A' | 'B' | '0'
  tone: number;
  pinned: boolean;
}

const SPEED_WORDS: Record<string, string> = { '0.5': '½ speed', '0.25': '¼ speed', '0.1': '⅒ speed' };

export class Ui {
  private readonly pauseBtn = el<HTMLButtonElement>('btn-pause');
  private readonly followChk = el<HTMLInputElement>('chk-follow');
  private readonly impulseRng = el<HTMLInputElement>('rng-impulse');
  private readonly maxPushRng = el<HTMLInputElement>('rng-maxpush');
  private readonly forceRng = el<HTMLInputElement>('rng-force');
  private readonly toneRng = el<HTMLInputElement>('rng-tone');
  private readonly pinChk = el<HTMLInputElement>('chk-pin');
  private readonly banner = el<HTMLDivElement>('banner');
  private readonly tooltip = el<HTMLDivElement>('tooltip');
  private readonly select = el<HTMLSelectElement>('sel-char');
  private readonly recBtn = el<HTMLButtonElement>('btn-record');
  private readonly dev = el<HTMLElement>('dev');
  private readonly help = el<HTMLElement>('help');
  private readonly hint = el<HTMLElement>('hint');
  private readonly statePill = el<HTMLElement>('st-state');
  private readonly stateText = el<HTMLElement>('st-text');
  private readonly conditions = el<HTMLElement>('st-conditions');
  private readonly flagsBox = el<HTMLElement>('st-flags');
  private readonly speedBtns: HTMLButtonElement[];
  private lastState = '';
  private lastConditions = '';
  private lastFlags = '';
  tool = TOOLS[0]!.id;

  constructor(handlers: UiHandlers, scenarios: readonly { name: string; description: string }[], terrains: readonly string[] = [], currentTerrain = 'flat', currentBalance = 'B', openDev = false) {
    const click = (id: string, fn: () => void): void => {
      const b = el<HTMLButtonElement>(id);
      b.addEventListener('click', () => { fn(); b.blur(); });
    };
    const stored = load();

    // --- toolbar ---
    click('btn-pause', () => handlers.onTogglePause());
    click('btn-step', () => handlers.onStep());
    click('btn-reset', () => handlers.onReset());
    this.speedBtns = Array.from(el('speeds').querySelectorAll('button'));
    for (const b of this.speedBtns) b.addEventListener('click', () => { handlers.onTimeScale(Number(b.dataset.speed)); b.blur(); });
    const ter = el<HTMLSelectElement>('sel-terrain');
    ter.replaceChildren(...terrains.map((t) => new Option(groundWord(t), t)));
    ter.value = currentTerrain;
    ter.addEventListener('change', () => { handlers.onTerrain(ter.value); ter.blur(); });
    const tools = el('tools');
    if (TOOLS.length > 1) {
      tools.hidden = false;
      tools.replaceChildren(...TOOLS.map((t) => {
        const b = document.createElement('button');
        b.textContent = t.label;
        b.dataset.tool = t.id;
        b.addEventListener('click', () => { this.setTool(t.id); handlers.onTool?.(t.id); b.blur(); });
        return b;
      }));
      this.setTool(this.tool);
    }

    // --- corner: help and developer ---
    click('btn-help', () => this.toggleHelp());
    click('btn-dev', () => this.toggleDev());
    click('btn-dev-close', () => this.toggleDev(false));
    this.toggleDev(openDev || stored.dev === true, false);
    if (stored.pushed) this.hint.classList.add('gone');

    // --- developer drawer ---
    click('btn-record', () => handlers.onRecordToggle());
    click('btn-rec-replay', () => handlers.onRecordReplay());
    click('btn-rec-download', () => handlers.onRecordDownload());
    this.select.addEventListener('change', () => { handlers.onSelect(Number(this.select.value)); this.select.blur(); });
    this.followChk.addEventListener('change', () => { handlers.onFollow(this.followChk.checked); this.followChk.blur(); });
    this.pinChk.addEventListener('change', () => { handlers.onPin(this.pinChk.checked); this.pinChk.blur(); });
    const slider = (rng: HTMLInputElement, out: string): void => {
      rng.addEventListener('input', () => { el(out).textContent = rng.value; });
    };
    slider(this.impulseRng, 'val-impulse');
    slider(this.maxPushRng, 'val-maxpush');
    slider(this.forceRng, 'val-force');
    this.toneRng.addEventListener('input', () => {
      const v = Number(this.toneRng.value);
      el('val-tone').textContent = v.toFixed(2);
      handlers.onTone(v);
    });
    const ov = stored.overlays ?? {};
    for (const [id, key] of [['chk-ov-com', 'com'], ['chk-ov-capture', 'capture'], ['chk-ov-support', 'support'], ['chk-ov-feet', 'feet']] as const) {
      const c = el<HTMLInputElement>(id);
      c.checked = ov[key] ?? false;
      c.addEventListener('change', () => { handlers.onOverlay({ [key]: c.checked }); save({ overlays: { ...load().overlays, [key]: c.checked } }); c.blur(); });
    }
    const steps = el<HTMLInputElement>('chk-ov-steps');
    steps.checked = ov.steps ?? false;
    steps.addEventListener('change', () => { handlers.onFootsteps(steps.checked); save({ overlays: { ...load().overlays, steps: steps.checked } }); steps.blur(); });
    const bal = el<HTMLSelectElement>('sel-balance');
    bal.value = currentBalance;
    bal.addEventListener('change', () => { handlers.onBalance(bal.value); bal.blur(); });
    const sc = el<HTMLSelectElement>('sel-scenario');
    sc.replaceChildren(...scenarios.map((s) => { const o = new Option(s.name, s.name); o.title = s.description; return o; }));
    click('btn-run', () => handlers.onRunScenario(sc.value, Number(el<HTMLInputElement>('inp-seed').value) || 1));
  }

  /** Overlay choices restored from the last visit (apply once the scene exists). */
  get overlayChoice(): { flags: OverlayFlags; steps: boolean } {
    const on = (id: string): boolean => el<HTMLInputElement>(id).checked;
    return { flags: { com: on('chk-ov-com'), capture: on('chk-ov-capture'), support: on('chk-ov-support'), feet: on('chk-ov-feet') }, steps: on('chk-ov-steps') };
  }

  // ---- push strength ----------------------------------------------------------------------------------------

  /** Impulse (N·s) of a plain click. */
  get clickImpulse(): number {
    return Number(this.impulseRng.value);
  }

  /** Impulse (N·s) for a drag of strength t (0..1): quadratic, so short drags give fine control. */
  dragImpulse(t: number): number {
    return Math.max(5, Math.round(Number(this.maxPushRng.value) * t * t));
  }

  /** Sustained force (N) for a Shift-drag of strength t; a Shift-click without a drag uses t = 0.55. */
  holdForce(t: number | undefined): number {
    const s = t ?? 0.55;
    return Math.max(10, Math.round(Number(this.forceRng.value) * s * s));
  }

  /** Share (0..1) of the strongest drag that a click corresponds to (arrow length before a drag). */
  get clickShare(): number {
    return Math.sqrt(Math.min(1, this.clickImpulse / Number(this.maxPushRng.value)));
  }

  // ---- state ----------------------------------------------------------------------------------------------------

  setState(state: CharacterState | undefined): void {
    const key = state ? `${state.tone}:${state.label}` : '';
    if (key === this.lastState) return;
    this.lastState = key;
    this.stateText.textContent = state?.label ?? '—';
    this.statePill.className = `pill state-${state?.tone ?? 'idle'}`;
  }

  setConditions(list: readonly string[]): void {
    const key = list.join('|');
    if (key === this.lastConditions) return;
    this.lastConditions = key;
    this.conditions.replaceChildren(...list.map((c) => chip(c, 'cond')));
  }

  setFlags(f: Flags): void {
    const out: [string, string, string?][] = [];
    if (f.paused) out.push(['Paused', 'flag']);
    const sp = SPEED_WORDS[String(f.speed)];
    if (sp) out.push([sp, 'flag']);
    if (f.balance === 'A') out.push(['Old balance controller', 'warn', 'Developer > Balance: the previous implementation (bodyBalance) is running']);
    if (f.balance === '0') out.push(['Balance off', 'warn', 'Developer > Balance is off']);
    if (f.tone !== 1) out.push([`Muscle tone ${f.tone.toFixed(2)}`, 'warn']);
    if (f.pinned) out.push(['Pelvis pinned', 'warn']);
    const key = out.map((o) => o[0]).join('|');
    if (key === this.lastFlags) return;
    this.lastFlags = key;
    this.flagsBox.replaceChildren(...out.map(([t, cls, title]) => chip(t, cls, title)));
  }

  /** Hide the first-use hint for good once the user has pushed. */
  pushed(): void {
    if (this.hint.classList.contains('gone')) return;
    this.hint.classList.add('gone');
    save({ pushed: true });
  }

  // ---- toolbar state ----------------------------------------------------------------------------------------

  setPaused(paused: boolean): void {
    el('pause-ico').innerHTML = paused ? '&#9654;' : '&#10074;&#10074;';
    el('pause-lbl').textContent = paused ? 'Play' : 'Pause';
    this.pauseBtn.classList.toggle('active', paused);
  }

  setSpeed(scale: number): void {
    for (const b of this.speedBtns) b.classList.toggle('on', Number(b.dataset.speed) === scale);
  }

  setTool(id: string): void {
    this.tool = id;
    for (const b of el('tools').querySelectorAll<HTMLButtonElement>('button')) b.classList.toggle('on', b.dataset.tool === id);
    const t = TOOLS.find((x) => x.id === id);
    if (t) this.hint.textContent = t.hint;
  }

  toggleHelp(open: boolean = this.help.hidden === true): void {
    this.help.hidden = !open;
    el('btn-help').classList.toggle('on', open);
  }

  toggleDev(open: boolean = this.dev.hidden === true, persist = true): void {
    this.dev.hidden = !open;
    document.body.classList.toggle('dev-open', open);
    el('btn-dev').classList.toggle('on', open);
    if (persist) save({ dev: open });
  }

  get devOpen(): boolean {
    return this.dev.hidden !== true;
  }

  // ---- developer drawer ---------------------------------------------------------------------------------------

  setCharacters(n: number): void {
    this.select.replaceChildren(...Array.from({ length: n }, (_v, i) => new Option(`character ${i}`, String(i))));
    el('row-char').hidden = n < 2;
  }

  setSelected(i: number): void {
    this.select.value = String(i);
  }

  setTone(v: number): void {
    this.toneRng.value = String(v);
    el('val-tone').textContent = v.toFixed(2);
  }

  setPin(on: boolean): void {
    this.pinChk.checked = on;
  }

  setFollow(enabled: boolean): void {
    this.followChk.checked = enabled;
  }

  setRecording(recording: boolean, steps: number): void {
    this.recBtn.textContent = recording ? `Stop (${steps} steps)` : 'Record';
    this.recBtn.classList.toggle('active', recording);
  }

  setRecordingReady(ready: boolean, note = ''): void {
    el('rec-actions').hidden = !ready;
    el('rec-note').textContent = note;
  }

  setRunStatus(text: string, checks?: readonly Check[]): void {
    el('run-status').textContent = text;
    void checks;
  }

  showBanner(message: string, detail?: string): void {
    this.banner.replaceChildren(document.createTextNode(message));
    if (detail) {
      const small = document.createElement('small');
      small.textContent = detail;
      this.banner.appendChild(small);
    }
    this.banner.hidden = false;
  }

  updateHud(d: HudData): void {
    el('hud-counts').textContent = `${d.characters} / ${d.bodies}`;
    el('hud-time').textContent = `${d.simTime.toFixed(2)} s`;
    el('hud-step').textContent = `${d.stepMs.toFixed(3)} ms`;
    el('hud-fps').textContent = d.fps.toFixed(0);
    el('hud-sensors').textContent = d.sensors;
    el('hud-timings').textContent = d.timings;
    el('hud-diag').textContent = d.diagnostics;
    el('hud-events').textContent = d.events;
  }

  showTooltip(text: string, x: number, y: number): void {
    this.tooltip.textContent = text;
    this.tooltip.style.left = `${Math.min(x + 16, window.innerWidth - 180)}px`;
    this.tooltip.style.top = `${y + 18}px`;
    this.tooltip.hidden = false;
  }

  hideTooltip(): void {
    this.tooltip.hidden = true;
  }
}

function chip(text: string, cls: string, title?: string): HTMLElement {
  const s = document.createElement('span');
  s.className = `chip ${cls}`;
  s.textContent = text;
  if (title) s.title = title;
  return s;
}

export { formatCheck };
