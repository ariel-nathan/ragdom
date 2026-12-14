/**
 * Live mode on the real World: terrain preset + N characters running bodyBalance by default,
 * a tone-override layer, user-started behaviour layers, pushing tools, pinning, recording
 * with the harness Recorder, and the text for the HUD.
 */
import { FIXED_DT } from '../../src/core/types';
import { createWorld } from '../../src/world/index';
import type { Character, World } from '../../src/world/types';
import type { BehaviourDef, LayerHandle, LayerOptions } from '../../src/behaviours/types';
import * as library from '../../src/behaviours/library/index';
import { bodyBalance } from '../../src/behaviours/library/balance/index';
import { bodyBalanceB } from '../../src/behaviours/library/balance2/index';
import { balanceDef, type BalanceImpl } from '../../src/harness/scenarios/phase2/balanceImpl';
import { Recorder } from '../../src/harness/recorder';
import { LIMP_NUDGE, createToneController, createToneOverride, spawnStanding } from '../../src/harness/scenarios/kit';
import { buildTerrain, type Terrain, type TerrainPreset } from '../../src/harness/scenarios/terrain';
import type { Recording } from '../../src/harness/types';
import type { FootEvent } from './footMarkers';
import { characterState, type CharacterState } from './words';

const SPACING = 1.6;
const EVENT_LOG = 60;
const DIAG_INTERVAL_MS = 200;

function fmt(x: number, digits = 3): string {
  if (!Number.isFinite(x)) return String(x);
  if (x === 0) return '0';
  return Number(x.toPrecision(digits)).toString();
}

export interface LiveOptions {
  readonly characters: number;
  readonly seed: number;
  readonly tone: number;
  readonly pin: boolean;
  readonly terrain: TerrainPreset;
  /** Start the balance behaviour on every character (default true; `?balance=0` disables). */
  readonly balance: boolean;
  /** Which implementation: A = bodyBalance, B = bodyBalanceB (`?balance=B`). */
  readonly balanceImpl: BalanceImpl;
}

type AnyDef = BehaviourDef<Record<string, number | boolean | string>>;

/** A layer started from the sandbox (we remember what is needed to restart it with other params). */
export interface LayerInfo {
  readonly character: number;
  handle: LayerHandle;
  readonly def: AnyDef;
  params: Record<string, number | boolean | string>;
  readonly options: LayerOptions;
}

/** Every behaviour the sandbox can start: the library's `LIBRARY` array when it exists, else the defs known to exist. */
export function behaviourLibrary(): AnyDef[] {
  const lib = (library as unknown as Record<string, unknown>).LIBRARY;
  let defs: AnyDef[];
  if (Array.isArray(lib)) defs = lib as AnyDef[];
  else {
    const l = library as unknown as Record<string, unknown>;
    defs = ['holdPose', 'relax', 'limp'].map((k) => l[k]).filter((d): d is AnyDef => typeof d === 'object' && d !== null && 'create' in d);
  }
  const all = [...defs];
  if (!all.some((d) => d.id === bodyBalance.id)) all.unshift(bodyBalance as unknown as AnyDef);
  if (!all.some((d) => d.id === bodyBalanceB.id)) all.splice(1, 0, bodyBalanceB as unknown as AnyDef);
  return all;
}

function defaultsOf(def: AnyDef): Record<string, number | boolean | string> {
  const out: Record<string, number | boolean | string> = {};
  for (const [k, spec] of Object.entries(def.params as Record<string, { default: number | boolean | string }>)) out[k] = spec.default;
  return out;
}

export class LiveSession {
  readonly tone = createToneOverride(1);
  readonly eventLog: string[] = [];
  readonly userLayers: LayerInfo[] = [];
  terrain!: Terrain;
  private toneLayers: LayerHandle[] = [];
  private recorder: Recorder | undefined;
  private pinnedFlag = false;
  private diagText = '';
  private diagAt = -Infinity;
  private diagFor = -1;
  /** Footstep events produced since the last `takeFootEvents()`. */
  private foot: FootEvent[] = [];
  private sustained: { character: Character; part: number | string; vector: readonly [number, number, number] } | undefined;
  /** Per character, from the balance behaviour's events: gave up (balanceLost) and time of the last step. */
  private track: { lost: boolean; lastStep: number }[] = [];

  private constructor(readonly world: World, readonly seed: number, private readonly opts: LiveOptions) {}

  static async create(opts: LiveOptions): Promise<LiveSession> {
    const world = await createWorld({ seed: opts.seed });
    const s = new LiveSession(world, opts.seed, opts);
    s.terrain = buildTerrain(world, opts.terrain);
    for (let i = 0; i < opts.characters; i++) spawnStanding(world, { position: s.terrain.spawnAt(i * SPACING, 0) });
    s.tone.tone = opts.tone;
    s.startBase();
    if (opts.pin) s.setPinned(true);
    return s;
  }

  get characters(): readonly Character[] {
    return this.world.characters;
  }

  get balanceEnabled(): boolean {
    return this.opts.balance;
  }

  /** 'A' | 'B' when balance is on, '0' when off (the `?balance=` value). */
  get balanceChoice(): string {
    return this.opts.balance ? this.opts.balanceImpl : '0';
  }

  get pinned(): boolean {
    return this.pinnedFlag;
  }

  /** What the character is doing, in plain words (status pill). */
  stateOf(ci: number): CharacterState | undefined {
    const c = this.characters[ci];
    if (!c) return undefined;
    const s = c.sensors;
    const t = this.track[ci] ?? { lost: false, lastStep: -Infinity };
    return characterState({
      posture: s.posture,
      postureTime: s.postureTime,
      airborne: s.airborne,
      footContactL: s.footL.contact,
      footContactR: s.footR.contact,
      balanceOn: this.opts.balance,
      balanceLost: t.lost,
      sinceStep: this.world.time - t.lastStep,
    });
  }

  /**
   * Conditions to show next to the state (e.g. 'Wounded', 'Bleeding', 'Unconscious'). Empty today:
   * the injury behaviours (src/behaviours/library/injury/) will report them, read them here.
   */
  conditionsOf(ci: number): string[] {
    void ci;
    return [];
  }

  private startBase(): void {
    this.toneLayers = [];
    for (const c of this.characters) {
      if (this.opts.balance) this.startBehaviour(c.id, balanceDef(this.opts.balanceImpl) as unknown as AnyDef, {}, { priority: 0 }, false);
      else c.behaviours.start(createToneController(1).def, {}, { fadeIn: 0, priority: 0 }); // rest pose at nominal tone
      const h = c.behaviours.start(this.tone.def, {}, { fadeIn: 0, priority: 100 });
      h.setWeight(this.tone.tone === 1 ? 0 : 1);
      this.toneLayers.push(h);
    }
  }

  // ---- behaviour layers (the behaviours panel) ------------------------------------------------------------

  /** Start `def` on a character and remember it. `params` are merged over the defaults. */
  startBehaviour(character: number, def: AnyDef, params: Record<string, number | boolean | string> = {}, options: LayerOptions = {}, fadeIn = true): LayerInfo | undefined {
    const c = this.characters[character];
    if (!c) return undefined;
    const merged = { ...defaultsOf(def), ...params };
    const handle = c.behaviours.start(def, merged, fadeIn ? options : { fadeIn: 0, ...options });
    const info: LayerInfo = { character, handle, def, params: merged, options };
    this.userLayers.push(info);
    return info;
  }

  /** Change a parameter of a running layer: `setParams` when the stack has it, otherwise restart the layer. */
  setLayerParam(info: LayerInfo, key: string, value: number | boolean | string): void {
    info.params = { ...info.params, [key]: value };
    if (typeof info.handle.setParams === 'function') {
      info.handle.setParams({ [key]: value });
      return;
    }
    const c = this.characters[info.character];
    if (!c) return;
    info.handle.stop(0);
    info.handle = c.behaviours.start(info.def, info.params, { fadeIn: 0, ...info.options });
  }

  stopLayer(info: LayerInfo): void {
    info.handle.stop();
    const i = this.userLayers.indexOf(info);
    if (i >= 0) this.userLayers.splice(i, 1);
  }

  /** Stop every user layer of a character (the tone override stays). */
  stopAllLayers(character: number): void {
    for (const info of [...this.userLayers]) if (info.character === character) this.stopLayer(info);
  }

  /** Layers of the selected character: sandbox-started ones with their def, others (tone override hidden) as plain handles. */
  layersOf(character: number): { info?: LayerInfo; handle: LayerHandle }[] {
    const c = this.characters[character];
    if (!c) return [];
    const out: { info?: LayerInfo; handle: LayerHandle }[] = [];
    for (const handle of c.behaviours.layers) {
      if (handle.behaviour === this.tone.def.id) continue;
      out.push({ info: this.userLayers.find((u) => u.handle === handle || u.handle.id === handle.id), handle });
    }
    return out;
  }

  // ---- tone, pin, reset --------------------------------------------------------------------------------------------

  /** Set the muscle tone (0 = limp). Dropping to ~0 adds the spike's 2 N·s chest nudge: a perfectly symmetric limp body can stay balanced on passive friction. */
  setTone(t: number): void {
    const wasOn = this.tone.tone >= 0.05;
    this.tone.tone = t;
    for (const h of this.toneLayers) h.setWeight(t === 1 ? 0 : 1);
    if (t < 0.05 && wasOn) for (const c of this.characters) c.applyImpulse('spine_upper', LIMP_NUDGE);
  }

  setPinned(on: boolean): void {
    this.pinnedFlag = on;
    for (const c of this.characters) c.setPinned('pelvis', on);
  }

  reset(): void {
    this.userLayers.length = 0;
    this.sustained = undefined;
    this.characters.forEach((c, i) => c.reset(this.terrain.spawnAt(i * SPACING, 0), 0));
    this.startBase();
    if (this.pinnedFlag) for (const c of this.characters) c.setPinned('pelvis', true);
    this.eventLog.length = 0;
    this.foot.length = 0;
    this.track = [];
  }

  // ---- pushes --------------------------------------------------------------------------------------------------------------

  /** Begin a sustained force (N) on a part; `null` ends it. Applied as force * dt each step. */
  setSustained(s: { character: Character; part: number | string; vector: readonly [number, number, number] } | null): void {
    this.sustained = s ?? undefined;
  }

  /** Called before every world.step(). */
  beforeStep(): void {
    const s = this.sustained;
    if (!s) return;
    const dt = FIXED_DT;
    s.character.applyImpulse(s.part, [s.vector[0] * dt, s.vector[1] * dt, s.vector[2] * dt]);
  }

  /** Called after every world.step(): record, collect behaviour events. */
  afterStep(): void {
    this.recorder?.capture();
    for (const c of this.characters) {
      const evs = c.behaviours.events;
      for (let i = 0; i < evs.length; i++) {
        const e = evs[i]!;
        const d = e.data ? ' ' + Object.entries(e.data).map(([k, v]) => `${k}=${typeof v === 'number' ? fmt(v, 3) : String(v)}`).join(' ') : '';
        this.eventLog.push(`${e.time.toFixed(2)}s c${c.id} ${e.behaviour}: ${e.type}${d}`);
        if (this.eventLog.length > EVENT_LOG) this.eventLog.shift();
        const tr = (this.track[c.id] ??= { lost: false, lastStep: -Infinity });
        if (e.type === 'balanceLost') tr.lost = true;
        else if (e.type === 'balanceRecovered') tr.lost = false;
        else if (e.type === 'step' || e.type === 'footDown') tr.lastStep = e.time;
        if ((e.type === 'step' || e.type === 'footDown') && e.data && c.id === 0) {
          const x = e.data.x;
          const z = e.data.z;
          if (typeof x === 'number' && typeof z === 'number') {
            this.foot.push({ type: e.type, foot: e.data.foot === 'r' ? 'r' : 'l', x, z, y: this.terrain.heightAt(x, z), time: e.time });
          }
        }
      }
    }
  }

  takeFootEvents(): FootEvent[] {
    const out = this.foot;
    this.foot = [];
    return out;
  }

  // ---- recording -------------------------------------------------------------------------------------------------------------

  get recording(): boolean {
    return this.recorder !== undefined;
  }

  startRecording(): void {
    this.recorder = new Recorder(this.world, { scenario: 'live-session', seed: this.seed, diagnosticsEvery: 5, expectedSteps: 3600 });
    this.recorder.setMeta({ source: 'sandbox live', characters: this.characters.length, tone: this.tone.tone, pinned: this.pinnedFlag, terrain: this.opts.terrain, balance: this.opts.balance ? this.opts.balanceImpl : 'off' });
  }

  /** Mark an event on the recording timeline (e.g. a click-to-shoot hit). */
  mark(type: string, data?: Readonly<Record<string, number | string | boolean>>): void {
    this.recorder?.mark(type, data);
  }

  get recordedSteps(): number {
    return this.recorder?.steps ?? 0;
  }

  stopRecording(): Recording | undefined {
    const r = this.recorder;
    this.recorder = undefined;
    return r && r.steps > 0 ? r.finish() : undefined;
  }

  /** Abort recording (error path). */
  discardRecording(): void {
    this.recorder = undefined;
  }

  /** One sample for the strip chart: stability margin, COM speed, COM height, assist force. */
  stripSample(ci: number): readonly number[] | undefined {
    const c = this.characters[ci];
    if (!c) return undefined;
    const s = c.sensors;
    const v = s.comVel;
    return [s.stabilityMargin, Math.hypot(v[0] ?? 0, v[2] ?? 0), s.comHeight, c.diagnostics().assistForce];
  }

  /** Text list of the layers of a character for the HUD. */
  layersText(ci: number): string {
    return this.layersOf(ci).map(({ handle }) => `#${handle.id} ${handle.behaviour} w=${fmt(handle.weight, 2)} ${handle.status}`).join('\n');
  }

  // ---- HUD -----------------------------------------------------------------------------------------------------------------------

  sensorsText(ci: number): string {
    const c = this.characters[ci];
    if (!c) return '';
    const s = c.sensors;
    return [
      `posture        ${s.posture} (${fmt(s.postureTime, 2)} s)`,
      `comHeight      ${fmt(s.comHeight)} m`,
      `stabilityMargin ${fmt(s.stabilityMargin)} m`,
      `uprightness    ${fmt(s.uprightness)}`,
      `airborne       ${s.airborne}`,
      `foot contact   L ${s.footL.contact ? 'yes' : 'no'}  R ${s.footR.contact ? 'yes' : 'no'}`,
      `restTime       ${fmt(s.restTime, 2)} s`,
    ].join('\n');
  }

  timingsText(): string {
    const t = this.world.timings;
    return [
      `sensors ${fmt(t.sensors, 2)}  behav ${fmt(t.behaviours, 2)}  muscles ${fmt(t.muscles, 2)}`,
      `physics ${fmt(t.physics, 2)}  total ${fmt(t.total, 2)} ms`,
      `substeps (last) ${this.world.backend.lastSubsteps}`,
    ].join('\n');
  }

  /** Diagnostics are not free: refreshed at ~5 Hz. */
  diagnosticsText(ci: number, nowMs: number): string {
    if (ci !== this.diagFor || nowMs - this.diagAt >= DIAG_INTERVAL_MS) {
      const c = this.characters[ci];
      if (c) {
        const d = c.diagnostics();
        this.diagText = Object.entries(d).map(([k, v]) => `${k.padEnd(20)} ${typeof v === 'number' ? fmt(v) : String(v)}`).join('\n');
      }
      this.diagAt = nowMs;
      this.diagFor = ci;
    }
    return this.diagText;
  }

  dispose(): void {
    this.recorder = undefined;
    this.world.dispose();
  }
}
