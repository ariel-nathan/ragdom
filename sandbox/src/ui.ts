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
import { KIND_WORDS, TOOLS, groundWord, type CharacterState, type ToolDef } from './words';
import { HIT_KINDS, KIND_SPECS, type HitKind } from '../../src/behaviours/library/injury/index';
import { bindWoundsCheckbox } from './woundsPref';

function el<T extends HTMLElement>(id: string): T {
  const e = document.getElementById(id);
  if (!e) throw new Error(`missing element #${id}`);
  return e as T;
}

const STORE_KEY = 'ragdom.playground';
interface Stored { arms?: string; falls?: string; walking?: boolean; tire?: boolean; getUp?: boolean; dev?: boolean; overlays?: Partial<OverlayFlags & { steps: boolean }>; pushed?: boolean }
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
  onTool?(id: ToolDef['id']): void;
  onBandage(): void;
  onHeal(): void;
  onBleedTimeScale(x: number): void;
  onFreezeInjury(on: boolean): void;
  onArms(choice: string): void;
  onFalls(choice: string): void;
  onWalking(on: boolean): void;
  onTire(on: boolean): void;
  onGetUp(on: boolean): void;
  onWalk(speed: number): void;
  /** Lift the selected character `h` m and let go. */
  onDrop(h: number): void;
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
  injury: string;
}

/** Non-default settings named next to the state, so nobody watches a different setup by accident. */
export interface Flags {
  paused: boolean;
  speed: number;
  balance: string; // 'A' | 'B' | '0'
  arms: string; // 'natural' | 'classic' | 'off'
  falls: string; // 'protective' | 'old'
  walking: boolean;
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
  tool: ToolDef['id'] = TOOLS[0]!.id;
  /** Weapon of the Hit tool. */
  kind: HitKind = 'bullet';
  private readonly injuryRow = el<HTMLElement>('injury');
  private readonly bloodFill = el<HTMLElement>('blood-fill');
  private lastInjury = '';
  private walkBtns: HTMLButtonElement[] = [];
  /** Speed W walks at (the last speed picked; default 1.4 m/s). */
  walkSpeed = 1.4;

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
      el('tools-sep').hidden = false;
      tools.replaceChildren(...TOOLS.map((t) => {
        const b = document.createElement('button');
        b.textContent = t.label;
        b.dataset.tool = t.id;
        b.addEventListener('click', () => { this.setTool(t.id); handlers.onTool?.(t.id); b.blur(); });
        return b;
      }));
      this.setTool(this.tool);
    }
    const kinds = el('kinds');
    kinds.replaceChildren(...HIT_KINDS.map((k) => {
      const b = document.createElement('button');
      b.textContent = KIND_WORDS[k];
      b.dataset.kind = k;
      b.addEventListener('click', () => { this.setKind(k); b.blur(); });
      return b;
    }));
    this.setKind(this.kind);
    click('btn-bandage', () => handlers.onBandage());
    click('btn-heal', () => handlers.onHeal());
    const bleed = el<HTMLInputElement>('rng-bleed');
    bleed.addEventListener('input', () => { el('val-bleed').textContent = bleed.value; handlers.onBleedTimeScale(Number(bleed.value)); });
    const freeze = el<HTMLInputElement>('chk-freeze');
    freeze.addEventListener('change', () => { handlers.onFreezeInjury(freeze.checked); freeze.blur(); });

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
    bindWoundsCheckbox(el<HTMLInputElement>('chk-ov-wounds'));
    const arms = el<HTMLSelectElement>('sel-arms');
    arms.addEventListener('change', () => { save({ arms: arms.value }); handlers.onArms(arms.value); arms.blur(); });
    const walkChk = el<HTMLInputElement>('chk-walking');
    walkChk.addEventListener('change', () => { save({ walking: walkChk.checked }); handlers.onWalking(walkChk.checked); walkChk.blur(); });
    const tireChk = el<HTMLInputElement>('chk-tire');
    tireChk.addEventListener('change', () => { save({ tire: tireChk.checked }); handlers.onTire(tireChk.checked); tireChk.blur(); });
    const guChk = el<HTMLInputElement>('chk-getup');
    guChk.addEventListener('change', () => { save({ getUp: guChk.checked }); handlers.onGetUp(guChk.checked); guChk.blur(); });
    this.walkBtns = Array.from(el('walk').querySelectorAll('button'));
    for (const b of this.walkBtns) b.addEventListener('click', () => { const v = Number(b.dataset.walk); if (v > 0) this.walkSpeed = v; handlers.onWalk(v); b.blur(); });
    for (const b of el('drop').querySelectorAll<HTMLButtonElement>('button')) b.addEventListener('click', () => { handlers.onDrop(Number(b.dataset.drop)); b.blur(); });
    const falls = el<HTMLSelectElement>('sel-falls');
    falls.addEventListener('change', () => { save({ falls: falls.value }); handlers.onFalls(falls.value); falls.blur(); });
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

  /** Arms choice remembered from the last visit (undefined if none). */
  get storedArms(): string | undefined {
    return load().arms;
  }

  setArms(choice: string): void {
    el<HTMLSelectElement>('sel-arms').value = choice;
  }

  /** Walking switch remembered from the last visit. */
  get storedWalking(): boolean {
    return load().walking === true;
  }

  /** Show the walk control (and tick the switch) when walking is on. */
  setWalking(on: boolean): void {
    el<HTMLInputElement>('chk-walking').checked = on;
    el('walk').hidden = !on;
    el('walk-sep').hidden = !on;
  }

  /** "Tire in long staggers" remembered from the last visit. */
  get storedTire(): boolean {
    return load().tire === true;
  }

  /** Get-up switch remembered from the last visit. */
  get storedGetUp(): boolean {
    return load().getUp === true;
  }

  setGetUp(on: boolean): void {
    el<HTMLInputElement>('chk-getup').checked = on;
  }

  /** Tick the switch; `available` false (balance not B) greys it out. */
  setTire(on: boolean, available: boolean): void {
    const c = el<HTMLInputElement>('chk-tire');
    c.checked = on;
    c.disabled = !available;
  }

  /** Highlight the commanded speed (0 = Stand). */
  setWalkCommand(speed: number): void {
    for (const b of this.walkBtns) b.classList.toggle('on', Number(b.dataset.walk) === speed);
  }

  /** Falls choice remembered from the last visit (undefined if none). */
  get storedFalls(): string | undefined {
    return load().falls;
  }

  setFalls(choice: string): void {
    el<HTMLSelectElement>('sel-falls').value = choice;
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

  // ---- hit strength --------------------------------------------------------------------------------------------

  /**
   * Impulse (N·s) of a hit of the current kind, scaled to the kind's reference impulse (the one that gives
   * severity 1): a click is half of it (a serious wound), a drag goes from a tenth to one and a half times
   * (quadratic in the drag strength t). The developer override wins.
   */
  hitImpulse(t: number | undefined): number {
    const o = el<HTMLInputElement>('inp-hit-impulse').value.trim();
    if (o !== '' && Number.isFinite(Number(o))) return Math.max(0, Number(o));
    const ref = KIND_SPECS[this.kind].refImpulse;
    const j = t === undefined ? 0.5 * ref : Math.max(0.1 * ref, 1.5 * ref * t * t);
    return Math.round(j * 10) / 10;
  }

  /** Developer severity override (0..1), or undefined. */
  get hitDamage(): number | undefined {
    const o = el<HTMLInputElement>('inp-hit-damage').value.trim();
    return o !== '' && Number.isFinite(Number(o)) ? Math.min(1, Math.max(0, Number(o))) : undefined;
  }

  /** Severity the module will give a hit of `impulse` with the current kind (its rule: impulse / reference, capped). */
  severityOf(impulse: number): number {
    return this.hitDamage ?? Math.min(1, impulse / KIND_SPECS[this.kind].refImpulse);
  }

  setKind(k: HitKind): void {
    this.kind = k;
    for (const b of el('kinds').querySelectorAll<HTMLButtonElement>('button')) b.classList.toggle('on', b.dataset.kind === k);
  }

  /** Blood indicator and recovery buttons: shown only once hurt. `blood` is the share of a fatal loss. */
  setInjury(show: boolean, blood: number): void {
    const key = show ? (Math.round(blood * 200) / 200).toFixed(3) : '-';
    if (key === this.lastInjury) return;
    this.lastInjury = key;
    this.injuryRow.hidden = !show;
    this.bloodFill.style.width = `${(100 * blood).toFixed(1)}%`;
    this.bloodFill.className = blood >= 0.64 ? 'bad' : blood >= 0.3 ? 'warn' : '';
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
    if (f.balance !== '0' && f.arms === 'classic') out.push(['Old arms', 'warn', 'Developer > Arms: held (old), the classic armsCounterbalance']);
    if (f.balance !== '0' && f.arms === 'off') out.push(['Arms layer off', 'warn', 'Developer > Arms: off (the balance holds the arms)']);
    if (f.walking) out.push(['Animated walking', 'warn', 'Developer > Walking: W / S walk and stop, A / D turn; the animation poses the body until a hit hands it to physics, then it blends back once balanced']);
    if (f.falls === 'old') out.push(['Old falls', 'warn', 'Developer > Falls: old (the balance gives up and holds its pose; limp when unconscious)']);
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

  setTool(id: ToolDef['id']): void {
    this.tool = id;
    el('subbar').hidden = id !== 'hit';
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
    el('hud-injury').textContent = d.injury;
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
