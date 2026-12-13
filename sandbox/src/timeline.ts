/**
 * Canvas widgets for replay mode: the timeline (posture bands, event markers,
 * scrubbing) and a small line chart of one track with a playhead.
 */
import type { Posture } from '../../src/sensors/types';
import type { RecordedEvent, Recording } from '../../src/harness/types';

export const POSTURE_COLOURS: Record<Posture, string> = {
  upright: '#2f8f5b',
  crouched: '#5aa05a',
  kneeling: '#a8a23c',
  seated: '#c08a3a',
  allFours: '#b8693a',
  prone: '#a14a4a',
  supine: '#8f3f6a',
  side_l: '#6a4a9f',
  side_r: '#4a5a9f',
  other: '#4a5058',
};

const LINE = '#4aa3ff';
const PLAYHEAD = '#ffe066';
const MARKER = '#ffb347';

interface Fitted {
  ctx: CanvasRenderingContext2D;
  w: number;
  h: number;
}

/** Size the canvas backing store to its CSS box (device pixels) and return a CSS-pixel context. */
function fit(canvas: HTMLCanvasElement): Fitted | null {
  const w = canvas.clientWidth;
  const h = canvas.clientHeight;
  if (w === 0 || h === 0) return null;
  const dpr = Math.min(window.devicePixelRatio || 1, 2);
  const bw = Math.round(w * dpr);
  const bh = Math.round(h * dpr);
  if (canvas.width !== bw || canvas.height !== bh) {
    canvas.width = bw;
    canvas.height = bh;
  }
  const ctx = canvas.getContext('2d');
  if (!ctx) return null;
  ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
  return { ctx, w, h };
}

export function describeEvent(e: RecordedEvent, dt: number): string {
  const data = e.data ? ' ' + Object.entries(e.data).map(([k, v]) => `${k}=${typeof v === 'number' ? Number(v.toPrecision(4)) : v}`).join(' ') : '';
  return `${(e.step * dt).toFixed(2)} s  ${e.type}  [${e.source}]${data}`;
}

export interface TimelineHandlers {
  /** User scrubbed to this (fractional) step. */
  onSeek(step: number): void;
  onSeekStart(): void;
  /** Hover text for a marker (null to hide). */
  onHover(text: string | null, clientX: number, clientY: number): void;
}

export class Timeline {
  private position = 0;
  private dragging = false;
  private dirty = true;
  private readonly markerSteps: number[];

  constructor(private readonly canvas: HTMLCanvasElement, private readonly rec: Recording, private readonly handlers: TimelineHandlers) {
    this.markerSteps = rec.events.map((e) => e.step);
    canvas.addEventListener('pointerdown', this.down);
    canvas.addEventListener('pointermove', this.move);
    canvas.addEventListener('pointerup', this.up);
    canvas.addEventListener('pointercancel', this.up);
    canvas.addEventListener('pointerleave', this.leave);
  }

  setPosition(step: number): void {
    if (step !== this.position) {
      this.position = step;
      this.dirty = true;
    }
  }

  invalidate(): void {
    this.dirty = true;
  }

  private xOfStep(step: number, w: number): number {
    const n = Math.max(1, this.rec.steps - 1);
    return 6 + (step / n) * (w - 12);
  }

  private stepOfX(clientX: number): number {
    const r = this.canvas.getBoundingClientRect();
    const n = Math.max(1, this.rec.steps - 1);
    return Math.min(n, Math.max(0, ((clientX - r.left - 6) / Math.max(1, r.width - 12)) * n));
  }

  private readonly down = (e: PointerEvent): void => {
    if (e.button !== 0) return;
    this.dragging = true;
    this.canvas.setPointerCapture(e.pointerId);
    this.handlers.onSeekStart();
    this.handlers.onHover(null, 0, 0);
    this.handlers.onSeek(this.stepOfX(e.clientX));
  };

  private readonly move = (e: PointerEvent): void => {
    if (this.dragging) {
      this.handlers.onSeek(this.stepOfX(e.clientX));
      return;
    }
    const r = this.canvas.getBoundingClientRect();
    const lines: string[] = [];
    let best = 6;
    for (let i = 0; i < this.markerSteps.length; i++) {
      const d = Math.abs(this.xOfStep(this.markerSteps[i]!, r.width) - (e.clientX - r.left));
      if (d < best - 1e-9) {
        best = d;
        lines.length = 0;
      }
      if (Math.abs(d - best) < 1e-9) lines.push(describeEvent(this.rec.events[i]!, this.rec.dt));
    }
    this.handlers.onHover(lines.length > 0 ? lines.slice(0, 8).join('\n') + (lines.length > 8 ? `\n... +${lines.length - 8} more` : '') : null, e.clientX, e.clientY);
  };

  private readonly up = (e: PointerEvent): void => {
    this.dragging = false;
    if (this.canvas.hasPointerCapture(e.pointerId)) this.canvas.releasePointerCapture(e.pointerId);
  };

  private readonly leave = (): void => this.handlers.onHover(null, 0, 0);

  draw(): void {
    const f = fit(this.canvas);
    if (!f) return;
    if (!this.dirty && f.w === this.lastW) return;
    this.lastW = f.w;
    this.dirty = false;
    const { ctx, w, h } = f;
    const rec = this.rec;
    ctx.clearRect(0, 0, w, h);
    const bandTop = 16;
    const bandH = h - bandTop - 4;
    ctx.fillStyle = '#20252d';
    ctx.fillRect(6, bandTop, w - 12, bandH);
    // posture bands
    let start = 0;
    for (let i = 1; i <= rec.posture.length; i++) {
      if (i === rec.posture.length || rec.posture[i] !== rec.posture[start]) {
        const x0 = this.xOfStep(start, w);
        const x1 = i === rec.posture.length ? this.xOfStep(rec.steps - 1, w) : this.xOfStep(i, w);
        ctx.fillStyle = POSTURE_COLOURS[rec.posture[start]!] ?? '#444';
        ctx.fillRect(x0, bandTop, Math.max(1, x1 - x0), bandH);
        if (x1 - x0 > 46) {
          ctx.fillStyle = 'rgba(255,255,255,0.85)';
          ctx.font = '10px system-ui, sans-serif';
          ctx.fillText(rec.posture[start]!, x0 + 3, bandTop + bandH - 4);
        }
        start = i;
      }
    }
    // time ticks
    const total = rec.steps * rec.dt;
    ctx.fillStyle = '#8a93a3';
    ctx.font = '10px system-ui, sans-serif';
    const tickEvery = total > 20 ? 5 : total > 8 ? 2 : total > 3 ? 1 : 0.5;
    for (let t = 0; t <= total; t += tickEvery) {
      const x = this.xOfStep(t / rec.dt, w);
      ctx.fillRect(x, bandTop - 3, 1, 3);
      ctx.fillText(`${t}s`, x + 2, 10);
    }
    // event markers
    ctx.fillStyle = MARKER;
    for (const s of this.markerSteps) {
      const x = this.xOfStep(s, w);
      ctx.beginPath();
      ctx.moveTo(x - 4, bandTop - 1);
      ctx.lineTo(x + 4, bandTop - 1);
      ctx.lineTo(x, bandTop + 6);
      ctx.closePath();
      ctx.fill();
      ctx.fillRect(x - 0.5, bandTop, 1, bandH);
    }
    // playhead
    const px = this.xOfStep(this.position, w);
    ctx.fillStyle = PLAYHEAD;
    ctx.fillRect(px - 1, 2, 2, h - 4);
  }

  private lastW = -1;

  dispose(): void {
    this.canvas.removeEventListener('pointerdown', this.down);
    this.canvas.removeEventListener('pointermove', this.move);
    this.canvas.removeEventListener('pointerup', this.up);
    this.canvas.removeEventListener('pointercancel', this.up);
    this.canvas.removeEventListener('pointerleave', this.leave);
  }
}

export class TrackChart {
  private data: ArrayLike<number> = new Float32Array(0);
  private name = '';
  private lo = 0;
  private hi = 1;
  private position = 0;
  private dirty = true;
  private lastW = -1;
  private lastH = -1;

  constructor(private readonly canvas: HTMLCanvasElement, private readonly rec: Recording, private readonly onSeek: (step: number) => void) {
    canvas.addEventListener('pointerdown', this.down);
    canvas.addEventListener('pointermove', this.move);
    canvas.addEventListener('pointerup', this.up);
  }

  setTrack(name: string, data: ArrayLike<number>): void {
    this.name = name;
    this.data = data;
    let lo = Infinity;
    let hi = -Infinity;
    for (let i = 0; i < data.length; i++) {
      const v = data[i]!;
      if (Number.isFinite(v)) {
        if (v < lo) lo = v;
        if (v > hi) hi = v;
      }
    }
    if (!(lo <= hi)) {
      lo = 0;
      hi = 1;
    }
    if (hi - lo < 1e-9) {
      lo -= 0.5;
      hi += 0.5;
    }
    const pad = (hi - lo) * 0.06;
    this.lo = lo - pad;
    this.hi = hi + pad;
    this.dirty = true;
  }

  setPosition(step: number): void {
    if (step !== this.position) {
      this.position = step;
      this.dirty = true;
    }
  }

  private dragging = false;
  private stepOf(clientX: number): number {
    const r = this.canvas.getBoundingClientRect();
    const n = Math.max(1, this.rec.steps - 1);
    return Math.min(n, Math.max(0, ((clientX - r.left) / Math.max(1, r.width)) * n));
  }
  private readonly down = (e: PointerEvent): void => {
    if (e.button !== 0) return;
    this.dragging = true;
    this.canvas.setPointerCapture(e.pointerId);
    this.onSeek(this.stepOf(e.clientX));
  };
  private readonly move = (e: PointerEvent): void => {
    if (this.dragging) this.onSeek(this.stepOf(e.clientX));
  };
  private readonly up = (e: PointerEvent): void => {
    this.dragging = false;
    if (this.canvas.hasPointerCapture(e.pointerId)) this.canvas.releasePointerCapture(e.pointerId);
  };

  draw(): void {
    const f = fit(this.canvas);
    if (!f) return;
    if (!this.dirty && f.w === this.lastW && f.h === this.lastH) return;
    this.lastW = f.w;
    this.lastH = f.h;
    this.dirty = false;
    const { ctx, w, h } = f;
    ctx.clearRect(0, 0, w, h);
    ctx.fillStyle = '#1b2027';
    ctx.fillRect(0, 0, w, h);
    const n = this.data.length;
    if (n < 2) return;
    const x = (i: number): number => (i / (n - 1)) * w;
    const y = (v: number): number => h - 4 - ((v - this.lo) / (this.hi - this.lo)) * (h - 8);
    if (this.lo < 0 && this.hi > 0) {
      ctx.strokeStyle = '#3a424e';
      ctx.beginPath();
      ctx.moveTo(0, y(0));
      ctx.lineTo(w, y(0));
      ctx.stroke();
    }
    ctx.strokeStyle = LINE;
    ctx.lineWidth = 1.2;
    ctx.beginPath();
    let pen = false;
    for (let i = 0; i < n; i++) {
      const v = this.data[i]!;
      if (!Number.isFinite(v)) {
        pen = false;
        continue;
      }
      if (pen) ctx.lineTo(x(i), y(v));
      else ctx.moveTo(x(i), y(v));
      pen = true;
    }
    ctx.stroke();
    ctx.lineWidth = 1;
    const px = x(Math.min(n - 1, this.position));
    ctx.fillStyle = PLAYHEAD;
    ctx.fillRect(px - 0.5, 0, 1.5, h);
    ctx.fillStyle = '#aeb7c6';
    ctx.font = '10px ui-monospace, Consolas, monospace';
    const fmt = (v: number): string => (Number.isFinite(v) ? Number(v.toPrecision(3)).toString() : String(v));
    ctx.fillText(fmt(this.hi), 3, 10);
    ctx.fillText(fmt(this.lo), 3, h - 3);
    const cur = this.data[Math.min(n - 1, Math.round(this.position))]!;
    const label = `${this.name} = ${fmt(cur)}`;
    ctx.fillStyle = PLAYHEAD;
    const tw = ctx.measureText(label).width;
    ctx.fillText(label, Math.min(w - tw - 3, Math.max(3, px + 5)), 10);
  }

  dispose(): void {
    this.canvas.removeEventListener('pointerdown', this.down);
    this.canvas.removeEventListener('pointermove', this.move);
    this.canvas.removeEventListener('pointerup', this.up);
  }
}
