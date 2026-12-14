/**
 * Replay mode: plays a `.rec` file (see src/harness/serialize.ts) in the sandbox view.
 * Entry points: `?replay=<url>` (handled in main.ts) and dropping a `.rec` file on the page.
 */
import { POSE_STRIDE } from '../../src/core/types';
import { decodeRecordingDetailed } from '../../src/harness/serialize';
import { trackNames, trackOf } from '../../src/harness/metrics';
import type { Check, RecordedEvent, Recording } from '../../src/harness/types';
import { formatCheck } from '../../src/harness/report';
import { FootMarkers } from './footMarkers';
import type { FootEvent } from './footMarkers';
import { Timeline, TrackChart, describeEvent } from './timeline';
import type { View, ViewBody } from './view';
import { WoundMarkers } from './woundMarkers';
import { skinLayerOf } from './skin/index';
import { hasWoundMarks, recConditions, woundEventsOf, woundStateAt } from './recordedWounds';
import { bindWoundsCheckbox, setWoundsShown, woundsShown } from './woundsPref';

export type ReplaySource = { readonly url: string } | { readonly file: File };

export interface LoadedRecording {
  readonly recording: Recording;
  readonly label: string;
  readonly approximatedBodies: readonly number[];
  /** Check results to list in the panel (scenario runs). */
  readonly checks?: readonly Check[];
}

function el<T extends HTMLElement>(id: string): T {
  const e = document.getElementById(id);
  if (!e) throw new Error(`missing element #${id}`);
  return e as T;
}

/** Fetch/read and decode a recording. Throws an Error with a user-readable message. */
export async function loadRecording(source: ReplaySource): Promise<LoadedRecording> {
  let bytes: ArrayBuffer;
  let label: string;
  if ('file' in source) {
    bytes = await source.file.arrayBuffer();
    label = source.file.name;
  } else {
    let res: Response;
    try {
      res = await fetch(source.url);
    } catch (err) {
      throw new Error(`Could not fetch ${source.url}: ${err instanceof Error ? err.message : String(err)}`);
    }
    if (!res.ok) throw new Error(`Could not fetch ${source.url}: HTTP ${res.status}`);
    bytes = await res.arrayBuffer();
    label = source.url.split('/').pop() ?? source.url;
  }
  try {
    const d = decodeRecordingDetailed(bytes);
    return { recording: d.recording, label, approximatedBodies: d.approximatedBodies };
  } catch (err) {
    const msg = err instanceof Error ? err.message : String(err);
    throw new Error(`${label}: ${msg}${/bad magic/.test(msg) ? ' (is the URL a .rec file? Vite returns index.html for unknown paths)' : ''}`);
  }
}

/** Drag-and-drop of .rec files anywhere on the page. */
export function installDropTarget(onFile: (file: File) => void): void {
  const overlay = el<HTMLDivElement>('drop-overlay');
  let depth = 0;
  const hasFiles = (e: DragEvent): boolean => Array.from(e.dataTransfer?.types ?? []).includes('Files');
  window.addEventListener('dragenter', (e) => {
    if (!hasFiles(e)) return;
    e.preventDefault();
    depth++;
    overlay.hidden = false;
  });
  window.addEventListener('dragover', (e) => {
    if (hasFiles(e)) e.preventDefault();
  });
  window.addEventListener('dragleave', () => {
    depth = Math.max(0, depth - 1);
    if (depth === 0) overlay.hidden = true;
  });
  window.addEventListener('drop', (e) => {
    if (!hasFiles(e)) return;
    e.preventDefault();
    depth = 0;
    overlay.hidden = true;
    const file = e.dataTransfer?.files[0];
    if (file) onFile(file);
  });
}

const SPEEDS = [1, 0.5, 0.25, 0.1];

function slerpInto(out: Float32Array, o: number, a: Float32Array, ao: number, b: Float32Array, bo: number, t: number): void {
  let ax = a[ao]!, ay = a[ao + 1]!, az = a[ao + 2]!, aw = a[ao + 3]!;
  let bx = b[bo]!, by = b[bo + 1]!, bz = b[bo + 2]!, bw = b[bo + 3]!;
  let dot = ax * bx + ay * by + az * bz + aw * bw;
  if (dot < 0) {
    bx = -bx; by = -by; bz = -bz; bw = -bw; dot = -dot;
  }
  let s0: number, s1: number;
  if (dot > 0.9995) {
    s0 = 1 - t; s1 = t;
  } else {
    const th = Math.acos(Math.min(1, dot));
    const sin = Math.sin(th);
    s0 = Math.sin((1 - t) * th) / sin;
    s1 = Math.sin(t * th) / sin;
  }
  ax = s0 * ax + s1 * bx; ay = s0 * ay + s1 * by; az = s0 * az + s1 * bz; aw = s0 * aw + s1 * bw;
  const len = Math.hypot(ax, ay, az, aw) || 1;
  out[o] = ax / len; out[o + 1] = ay / len; out[o + 2] = az / len; out[o + 3] = aw / len;
}

/** Footstep markers from the recording's behaviour events (step = target, footDown = landing); ground height from the foot's pose at the event. */
export function footEventsOf(rec: Recording): FootEvent[] {
  const out: FootEvent[] = [];
  const foot: Record<'l' | 'r', number> = {
    l: rec.bodies.findIndex((b) => b.character === 0 && /(^|\.)foot_l$/.test(b.name)),
    r: rec.bodies.findIndex((b) => b.character === 0 && /(^|\.)foot_r$/.test(b.name)),
  };
  for (const e of rec.events) {
    if ((e.type !== 'step' && e.type !== 'footDown') || !e.data) continue;
    const x = e.data.x;
    const z = e.data.z;
    if (typeof x !== 'number' || typeof z !== 'number') continue;
    const side = e.data.foot === 'r' ? 'r' : 'l';
    const bi = foot[side];
    const stepIdx = Math.min(rec.steps - 1, Math.max(0, e.step));
    const y = bi >= 0 && rec.steps > 0 ? rec.poses[stepIdx * rec.bodies.length * POSE_STRIDE + bi * POSE_STRIDE + 1]! - 0.035 : 0;
    out.push({ type: e.type, foot: side, x, z, y: Number.isFinite(y) ? y : 0, time: e.step * rec.dt });
  }
  return out;
}

/** One loaded recording being played. */
class Session {
  readonly n: number;
  private readonly frame: Float32Array;
  private readonly timeline: Timeline;
  private readonly chart: TrackChart;
  private readonly tracks: string[];
  private readonly markers: FootMarkers;
  private readonly footEvents: FootEvent[];
  private readonly wounds: WoundMarkers;
  private readonly woundEvents: RecordedEvent[];
  private readonly hasWounds: boolean;
  private woundStep = -1;
  private woundState: ReturnType<typeof woundStateAt> = { wounds: [], stage: new Map() };
  private lastCond = '';
  position = 0; // fractional step
  playing = false;
  speed = 1;
  private lastNow = -1;
  private scrubbing = false;
  private wasPlaying = false;

  constructor(readonly view: View, readonly rec: Recording, readonly info: LoadedRecording, private readonly tip: (text: string | null, x: number, y: number) => void) {
    this.n = rec.bodies.length;
    this.frame = new Float32Array(this.n * POSE_STRIDE);
    const bodies: ViewBody[] = rec.bodies.map((b, i) => ({ id: i, name: b.name, role: b.role, character: b.character, shape: b.shape, mass: b.mass }));
    view.setBodies(bodies);
    this.timeline = new Timeline(el('rp-timeline'), rec, {
      onSeek: (s) => this.seek(s),
      onSeekStart: () => {
        this.scrubbing = true;
        this.wasPlaying = false;
        this.playing = false;
        window.addEventListener('pointerup', () => { this.scrubbing = false; }, { once: true });
        this.syncButtons();
      },
      onHover: tip,
    });
    this.chart = new TrackChart(el('rp-chart'), rec, (s) => { this.playing = false; this.seek(s); this.syncButtons(); });
    this.tracks = trackNames(rec);
    const sel = el<HTMLSelectElement>('rp-track');
    sel.replaceChildren(...this.tracks.map((t) => new Option(t, t)));
    const preferred = ['comHeight', 'stabilityMargin'].find((t) => this.tracks.includes(t)) ?? this.tracks[0];
    if (preferred) this.setTrack(preferred);
    sel.value = preferred ?? '';
    this.markers = new FootMarkers(view.scene);
    this.footEvents = footEventsOf(rec);
    this.wounds = new WoundMarkers(view.scene, skinLayerOf(view));
    this.hasWounds = hasWoundMarks(rec);
    this.woundEvents = this.hasWounds ? woundEventsOf(rec) : [];
    el('rp-cond-row').hidden = !this.hasWounds;
    this.fillInfo();
    this.frameCamera();
    this.seek(0);
  }

  setTrack(name: string): void {
    this.chart.setTrack(name, trackOf(this.rec, name));
  }

  get steps(): number {
    return this.rec.steps;
  }

  get currentStep(): number {
    return Math.min(this.steps - 1, Math.max(0, Math.round(this.position)));
  }

  private fillInfo(): void {
    const r = this.rec;
    const approx = this.info.approximatedBodies.length > 0 ? `  (${this.info.approximatedBodies.length} shape(s) approximated by boxes)` : '';
    el('rp-title').textContent = `Replay: ${r.scenario}`;
    el('rp-file').textContent = this.info.label;
    el('rp-seed').textContent = String(r.seed);
    el('rp-len').textContent = `${r.steps} steps, ${(r.steps * r.dt).toFixed(2)} s @ ${Math.round(1 / r.dt)} Hz`;
    el('rp-bodies').textContent = `${r.bodies.length}${approx}`;
    el('rp-events').textContent = String(r.events.length);
    el('rp-meta').textContent = r.meta ? Object.entries(r.meta).map(([k, v]) => `${k}: ${String(v)}`).join('\n') : '';
    const checks = el('rp-checks');
    checks.replaceChildren(
      ...(this.info.checks ?? []).map((c) => {
        const li = document.createElement('li');
        li.className = c.pass ? 'ok' : 'bad';
        li.textContent = `${c.pass ? 'PASS' : 'FAIL'} ${formatCheck(c)}`;
        return li;
      }),
    );
    const list = el('rp-eventlist');
    list.replaceChildren(
      ...r.events.slice(0, 200).map((e) => {
        const li = document.createElement('li');
        li.textContent = describeEvent(e, r.dt);
        li.addEventListener('click', () => { this.playing = false; this.seek(e.step); this.syncButtons(); });
        return li;
      }),
    );
  }

  private frameCamera(): void {
    const first = this.rec.bodies.findIndex((b) => b.character === 0);
    const i = first >= 0 ? first : 0;
    if (this.rec.steps === 0 || this.n === 0) return;
    const o = i * POSE_STRIDE;
    const p = this.rec.poses;
    const c = this.view.controls;
    c.target.set(p[o]!, p[o + 1]! * 0.8 + 0.2, p[o + 2]!);
    this.view.camera.position.set(p[o]! + 2.4, 1.5, p[o + 2]! + 3.6);
    c.update();
  }

  /** Jump to a (fractional) step. */
  seek(step: number): void {
    this.position = Math.min(Math.max(0, this.steps - 1), Math.max(0, step));
    this.apply();
  }

  togglePlay(): void {
    if (this.steps < 2) return;
    if (!this.playing && this.position >= this.steps - 1) this.position = 0;
    this.playing = !this.playing;
    this.lastNow = -1;
    this.syncButtons();
  }

  /** Step by whole frames (pauses). */
  stepBy(d: number): void {
    this.playing = false;
    this.seek(Math.round(this.position) + d);
    this.syncButtons();
  }

  setSpeed(s: number): void {
    this.speed = s;
    el<HTMLSelectElement>('rp-speed').value = String(s);
  }

  /** Per rendered frame. */
  tick(nowMs: number): void {
    if (this.playing && !this.scrubbing) {
      if (this.lastNow >= 0) {
        const wall = Math.min((nowMs - this.lastNow) / 1000, 0.1);
        this.position += (wall * this.speed) / this.rec.dt;
        if (this.position >= this.steps - 1) {
          this.position = this.steps - 1;
          this.playing = false;
          this.syncButtons();
        }
        this.apply();
      }
      this.lastNow = nowMs;
    } else {
      this.lastNow = -1;
    }
    this.timeline.draw();
    this.chart.draw();
  }

  private apply(): void {
    const rec = this.rec;
    if (rec.steps === 0 || this.n === 0) return;
    const f = Math.min(rec.steps - 1, Math.floor(this.position));
    const a = this.position - f;
    const f1 = Math.min(rec.steps - 1, f + 1);
    const size = this.n * POSE_STRIDE;
    const p0 = f * size;
    if (a < 1e-4 || f1 === f) {
      this.frame.set(rec.poses.subarray(p0, p0 + size));
    } else {
      const p1 = f1 * size;
      const out = this.frame;
      const poses = rec.poses;
      for (let b = 0; b < this.n; b++) {
        const o = b * POSE_STRIDE;
        for (let k = 0; k < 3; k++) {
          const x0 = poses[p0 + o + k]!;
          out[o + k] = x0 + (poses[p1 + o + k]! - x0) * a;
        }
        slerpInto(out, o + 3, poses, p0 + o + 3, poses, p1 + o + 3, a);
      }
    }
    this.view.update(this.frame);
    this.markers.setEvents(this.footEvents, this.position * rec.dt);
    this.applyWounds(f);
    this.timeline.setPosition(this.position);
    this.chart.setPosition(this.position);
    const cs = this.currentStep;
    const t = this.position * rec.dt;
    el('rp-time').textContent = `${t.toFixed(2)} / ${(rec.steps * rec.dt).toFixed(2)} s`;
    el('rp-step').textContent = `step ${cs} / ${rec.steps - 1}`;
    el('rp-posture').textContent = rec.posture[cs] ?? '-';
  }

  /** Wounds and conditions at the playhead, rebuilt from the recorded marks (exact in both directions). */
  private applyWounds(step: number): void {
    if (!this.hasWounds) return;
    if (step !== this.woundStep) {
      this.woundStep = step;
      this.woundState = woundStateAt(this.rec, this.woundEvents, step);
      const chars = [...new Set(this.rec.bodies.filter((b) => b.character >= 0).map((b) => b.character))];
      const lines = chars.map((c) => ({ c, words: recConditions(this.woundState, c) })).filter((x) => x.words.length > 0);
      const key = lines.map((x) => `${x.c}:${x.words.join('|')}`).join(';');
      if (key !== this.lastCond) {
        this.lastCond = key;
        const box = el('rp-cond');
        box.replaceChildren(...lines.flatMap((x) => [
          ...(chars.length > 1 ? [Object.assign(document.createElement('span'), { className: 'rp-who', textContent: `#${x.c}` })] : []),
          ...x.words.map((w) => Object.assign(document.createElement('span'), { className: 'chip cond', textContent: w })),
        ]));
        if (lines.length === 0) box.textContent = '-';
      }
    }
    this.wounds.updateRecorded(this.woundState.wounds, this.frame, this.position * this.rec.dt);
  }

  syncButtons(): void {
    const b = el<HTMLButtonElement>('rp-play');
    b.textContent = this.playing ? 'Pause' : 'Play';
    b.classList.toggle('active', this.playing);
  }

  dispose(): void {
    this.markers.dispose();
    this.wounds.dispose();
    this.timeline.dispose();
    this.chart.dispose();
  }
}

/** Owns the replay UI and frame loop; reuses an existing View. */
export class ReplayApp {
  private session: Session | undefined;
  private raf = 0;
  private disposed = false;
  private hoverX = 0;
  private hoverY = 0;
  private hoverDirty = false;
  private hoverInside = false;

  constructor(private readonly canvas: HTMLCanvasElement, private readonly view: View, private readonly onBackToLive: () => void) {
    el('rp-live').addEventListener('click', onBackToLive);
    el('rp-play').addEventListener('click', () => { this.session?.togglePlay(); el('rp-play').blur(); });
    el('rp-prev').addEventListener('click', () => { this.session?.stepBy(-1); el('rp-prev').blur(); });
    el('rp-next').addEventListener('click', () => { this.session?.stepBy(1); el('rp-next').blur(); });
    el<HTMLSelectElement>('rp-speed').addEventListener('change', (e) => { this.session?.setSpeed(Number((e.target as HTMLSelectElement).value)); (e.target as HTMLElement).blur(); });
    el<HTMLSelectElement>('rp-track').addEventListener('change', (e) => { this.session?.setTrack((e.target as HTMLSelectElement).value); (e.target as HTMLElement).blur(); });
    bindWoundsCheckbox(el<HTMLInputElement>('rp-wounds'));
    el<HTMLInputElement>('rp-follow').addEventListener('change', (e) => { view.followEnabled = (e.target as HTMLInputElement).checked; (e.target as HTMLElement).blur(); });
    window.addEventListener('keydown', this.onKey);
    canvas.addEventListener('pointermove', (e) => {
      this.hoverX = e.clientX; this.hoverY = e.clientY; this.hoverInside = true; this.hoverDirty = e.buttons === 0;
      if (e.buttons !== 0) this.tip(null, 0, 0);
    });
    canvas.addEventListener('pointerleave', () => { this.hoverInside = false; this.hoverDirty = false; this.tip(null, 0, 0); });
  }

  /** Switch the page to replay mode showing `loaded`. */
  show(loaded: LoadedRecording): void {
    this.session?.dispose();
    document.getElementById('live')!.hidden = true;
    el('replay-panel').hidden = false;
    el('replay-bar').hidden = false;
    this.session = new Session(this.view, loaded.recording, loaded, (t, x, y) => this.tip(t, x, y));
    this.view.followEnabled = true;
    el<HTMLInputElement>('rp-follow').checked = true;
    this.session.setSpeed(1);
    this.session.syncButtons();
    if (!this.raf && !this.disposed) this.raf = requestAnimationFrame(this.frame);
    (window as unknown as Record<string, unknown>).replay = this;
  }

  get current(): Session | undefined {
    return this.session;
  }

  private readonly frame = (now: number): void => {
    if (this.disposed) return;
    this.raf = requestAnimationFrame(this.frame);
    this.session?.tick(now);
    this.view.follow();
    if (this.hoverDirty && this.hoverInside) {
      this.hoverDirty = false;
      const hit = this.view.pick(this.hoverX, this.hoverY);
      const s = this.session;
      const b = hit && s ? s.rec.bodies[hit.bodyId] : undefined;
      if (b) this.tip(`${b.name}  ·  ${b.mass.toFixed(2)} kg  ·  ${b.shape.kind}`, this.hoverX, this.hoverY);
      else this.tip(null, 0, 0);
    }
    this.view.render();
  };

  private tip(text: string | null, x: number, y: number): void {
    const t = el<HTMLDivElement>('tooltip');
    if (text === null) {
      t.hidden = true;
      return;
    }
    t.textContent = text;
    t.style.whiteSpace = 'pre';
    const tooLow = y + 14 + 20 > window.innerHeight;
    t.style.left = `${Math.min(x + 14, window.innerWidth - 320)}px`;
    t.style.top = tooLow ? `${Math.max(0, y - 14 - (text.split('\n').length * 16 + 8))}px` : `${y + 14}px`;
    t.hidden = false;
  }

  private readonly onKey = (e: KeyboardEvent): void => {
    const s = this.session;
    if (!s || e.ctrlKey || e.metaKey || e.altKey) return;
    if (e.target instanceof HTMLSelectElement || e.target instanceof HTMLInputElement) return;
    const big = e.shiftKey ? 10 : 1;
    switch (e.key) {
      case ' ': e.preventDefault(); if (!e.repeat) s.togglePlay(); break;
      case 'ArrowRight': e.preventDefault(); s.stepBy(big); break;
      case 'ArrowLeft': e.preventDefault(); s.stepBy(-big); break;
      case '.': s.stepBy(1); break;
      case ',': s.stepBy(-1); break;
      case 'Home': s.playing = false; s.seek(0); s.syncButtons(); break;
      case 'End': s.playing = false; s.seek(s.steps - 1); s.syncButtons(); break;
      case 'r': case 'R': s.seek(0); break;
      case 'f': case 'F': this.view.followEnabled = !this.view.followEnabled; el<HTMLInputElement>('rp-follow').checked = this.view.followEnabled; break;
      case '1': case '2': case '3': case '4': s.setSpeed(SPEEDS[Number(e.key) - 1]!); break;
      case 'o': case 'O': setWoundsShown(!woundsShown()); break;
    }
  };

  dispose(): void {
    this.disposed = true;
    cancelAnimationFrame(this.raf);
    window.removeEventListener('keydown', this.onKey);
    this.session?.dispose();
  }
}

/** URL of the same page without the `replay` parameter (live mode). */
export function liveUrl(): string {
  const u = new URL(location.href);
  u.searchParams.delete('replay');
  return u.toString();
}
