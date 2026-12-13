/** Binds the static markup in index.html: buttons, sliders, HUD, banner and tooltip. */
import type { Check } from '../../src/harness/types';
import { formatCheck } from '../../src/harness/report';
import type { OverlayFlags } from './overlays';

function el<T extends HTMLElement>(id: string): T {
  const e = document.getElementById(id);
  if (!e) throw new Error(`missing element #${id}`);
  return e as T;
}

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
  onRecordToggle(): void;
  onRecordReplay(): void;
  onRecordDownload(): void;
  onRunScenario(name: string, seed: number): void;
  onTerrain(preset: string): void;
  onBalance(choice: string): void;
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

export class Ui {
  private readonly pauseBtn = el<HTMLButtonElement>('btn-pause');
  private readonly followChk = el<HTMLInputElement>('chk-follow');
  private readonly impulseRng = el<HTMLInputElement>('rng-impulse');
  private readonly toneRng = el<HTMLInputElement>('rng-tone');
  private readonly pinChk = el<HTMLInputElement>('chk-pin');
  private readonly banner = el<HTMLDivElement>('banner');
  private readonly tooltip = el<HTMLDivElement>('tooltip');
  private readonly select = el<HTMLSelectElement>('sel-char');
  private readonly recBtn = el<HTMLButtonElement>('btn-record');

  private readonly forceRng = el<HTMLInputElement>('rng-force');

  constructor(handlers: UiHandlers, scenarios: readonly { name: string; description: string }[], terrains: readonly string[] = [], currentTerrain = 'flat', currentBalance = 'A') {
    const click = (id: string, fn: () => void): void => {
      const b = el<HTMLButtonElement>(id);
      b.addEventListener('click', () => { fn(); b.blur(); });
    };
    this.pauseBtn.addEventListener('click', () => { handlers.onTogglePause(); this.pauseBtn.blur(); });
    click('btn-step', () => handlers.onStep());
    click('btn-reset', () => handlers.onReset());
    click('btn-record', () => handlers.onRecordToggle());
    click('btn-rec-replay', () => handlers.onRecordReplay());
    click('btn-rec-download', () => handlers.onRecordDownload());
    const speed = el<HTMLSelectElement>('sel-speed');
    speed.addEventListener('change', () => { handlers.onTimeScale(Number(speed.value)); speed.blur(); });
    this.select.addEventListener('change', () => { handlers.onSelect(Number(this.select.value)); this.select.blur(); });
    this.followChk.addEventListener('change', () => { handlers.onFollow(this.followChk.checked); this.followChk.blur(); });
    this.pinChk.addEventListener('change', () => { handlers.onPin(this.pinChk.checked); this.pinChk.blur(); });
    this.impulseRng.addEventListener('input', () => { el('val-impulse').textContent = this.impulseRng.value; });
    this.toneRng.addEventListener('input', () => {
      const v = Number(this.toneRng.value);
      el('val-tone').textContent = v.toFixed(2);
      handlers.onTone(v);
    });
    for (const [id, key] of [['chk-ov-com', 'com'], ['chk-ov-capture', 'capture'], ['chk-ov-support', 'support'], ['chk-ov-feet', 'feet']] as const) {
      const c = el<HTMLInputElement>(id);
      c.addEventListener('change', () => { handlers.onOverlay({ [key]: c.checked }); c.blur(); });
    }
    this.forceRng.addEventListener('input', () => { el('val-force').textContent = this.forceRng.value; });
    const ter = el<HTMLSelectElement>('sel-terrain');
    ter.replaceChildren(...terrains.map((t) => new Option(t, t)));
    ter.value = currentTerrain;
    ter.addEventListener('change', () => { handlers.onTerrain(ter.value); ter.blur(); });
    const bal = el<HTMLSelectElement>('sel-balance');
    bal.value = currentBalance;
    bal.addEventListener('change', () => { handlers.onBalance(bal.value); bal.blur(); });
    const sc = el<HTMLSelectElement>('sel-scenario');
    sc.replaceChildren(...scenarios.map((s) => { const o = new Option(s.name, s.name); o.title = s.description; return o; }));
    click('btn-run', () => handlers.onRunScenario(sc.value, Number(el<HTMLInputElement>('inp-seed').value) || 1));
  }

  get impulseMagnitude(): number {
    return Number(this.impulseRng.value);
  }

  /** Sustained push force (N) for Shift+drag. */
  get holdForce(): number {
    return Number(this.forceRng.value);
  }

  setCharacters(n: number): void {
    this.select.replaceChildren(...Array.from({ length: n }, (_v, i) => new Option(`character ${i}`, String(i))));
    this.select.parentElement!.hidden = n < 2;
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

  setPaused(paused: boolean): void {
    this.pauseBtn.textContent = paused ? 'Resume' : 'Pause';
    this.pauseBtn.classList.toggle('active', paused);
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
    this.tooltip.style.left = `${x + 14}px`;
    this.tooltip.style.top = `${y + 14}px`;
    this.tooltip.hidden = false;
  }

  hideTooltip(): void {
    this.tooltip.hidden = true;
  }
}

export { formatCheck };
