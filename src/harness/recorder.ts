/**
 * Recorder: attaches to a World and captures, once per step, the poses of every
 * body, character 0's posture, the standard scalar tracks, behaviour events and
 * scenario tracks/marks.
 *
 * Time axis: recording sample `i` is the state at the END of the i-th `world.step()`
 * call (0-based). Metrics treat sample `i` as time `i * dt`. A `track()`/`mark()`
 * made in `onStep` before step `i` therefore belongs to sample `i`.
 *
 * Storage is preallocated (`expectedSteps`) and doubles when exceeded; the hot
 * `capture()` path allocates nothing unless a behaviour event or a new extra
 * track appears.
 */
import { FIXED_DT, POSE_STRIDE } from '../core/types.js';
import type { Posture } from '../sensors/types.js';
import type { BodyView, Character, World } from '../world/types.js';
import { BUILTIN_EXTRA_TRACKS, POSTURES, STANDARD_TRACKS, postureIndex } from './postures.js';
import type { RecordedEvent, Recording, RecordingTracks } from './types.js';

export interface RecorderOptions {
  readonly scenario: string;
  readonly seed: number;
  /** Seconds per step. Default FIXED_DT. */
  readonly dt?: number;
  /** Initial capacity in steps (avoids regrowth). Default 600. */
  readonly expectedSteps?: number;
  /** Call `character.diagnostics()` every N steps and hold the last value in between. Default 1. */
  readonly diagnosticsEvery?: number;
  /** Store poses. Default true; false keeps only tracks/events (poses is an empty array). */
  readonly keepPoses?: boolean;
}

type EventData = Readonly<Record<string, number | string | boolean>>;

const NAN = Number.NaN;

/** Reserved mark type that sets `Recording.meta` instead of adding an event. */
export const META_MARK = 'meta';

export class Recorder {
  readonly bodies: readonly BodyView[];
  private readonly bodyCount: number;
  private readonly bodiesVersion: number;
  private readonly dt: number;
  private readonly diagEvery: number;
  private readonly keepPoses: boolean;
  private capacity: number;
  private count = 0;
  private finished = false;

  private poses: Float32Array;
  private readonly scratch: Float32Array;
  private postures: Uint8Array;
  private std: Float32Array[];
  private readonly extras = new Map<string, Float32Array>();
  private readonly events: RecordedEvent[] = [];
  private readonly meta: Record<string, number | string | boolean> = {};
  private readonly dynamicBodies: Int32Array;

  // Diagnostics hold-last state.
  private dMaxJointSep = 0;
  private dMaxLimit = 0;
  private dAssistForce = 0;
  private dAssistTorque = 0;
  private dMaxPenetration = 0;
  private dRmsPose = 0;
  private dMaxPose = 0;

  constructor(private readonly world: World, private readonly options: RecorderOptions) {
    if (world.characters.length === 0) throw new Error('Recorder: the world has no character to record');
    this.bodies = Object.freeze(world.bodyViews.map((b) => Object.freeze({ ...b })));
    this.bodyCount = this.bodies.length;
    this.bodiesVersion = world.bodiesVersion;
    this.dt = options.dt ?? FIXED_DT;
    this.diagEvery = Math.max(1, Math.floor(options.diagnosticsEvery ?? 1));
    this.keepPoses = options.keepPoses ?? true;
    this.capacity = Math.max(16, Math.floor(options.expectedSteps ?? 600));
    this.scratch = new Float32Array(this.bodyCount * POSE_STRIDE);
    this.dynamicBodies = Int32Array.from(this.bodies.flatMap((b, i) => (b.role === 'static' ? [] : [i])));
    this.poses = this.keepPoses ? new Float32Array(this.capacity * this.bodyCount * POSE_STRIDE) : new Float32Array(0);
    this.postures = new Uint8Array(this.capacity);
    this.std = STANDARD_TRACKS.map(() => new Float32Array(this.capacity).fill(NAN));
    for (const name of BUILTIN_EXTRA_TRACKS) this.extras.set(name, new Float32Array(this.capacity).fill(NAN));
  }

  /** Number of samples captured so far (= index of the sample being built). */
  get steps(): number {
    return this.count;
  }

  /** Record an extra scalar for the sample currently being built. Unset steps read as NaN. */
  track(name: string, value: number): void {
    this.assertOpen();
    this.ensure(this.count + 1);
    let arr = this.extras.get(name);
    if (!arr) {
      arr = new Float32Array(this.capacity).fill(NAN);
      this.extras.set(name, arr);
    }
    arr[this.count] = value;
  }

  /** Merge facts about the run (scenario parameters, hit part, ...) into `Recording.meta`. */
  setMeta(values: Readonly<Record<string, number | string | boolean>>): void {
    this.assertOpen();
    Object.assign(this.meta, values);
  }

  /**
   * Add a scenario marker at the sample currently being built. The reserved type
   * `'meta'` is not an event: its data is merged into `Recording.meta` (this is how
   * scenarios set meta through the unchanged `ScenarioContext.mark`; see kit `setMeta`).
   */
  mark(type: string, data?: EventData): void {
    this.assertOpen();
    if (type === META_MARK) {
      if (data) Object.assign(this.meta, data);
      return;
    }
    this.events.push(data === undefined ? { step: this.count, type, source: 'scenario' } : { step: this.count, type, source: 'scenario', data: { ...data } });
  }

  /** Capture the world state after a `world.step()`. */
  capture(): void {
    this.assertOpen();
    const world = this.world;
    if (world.bodiesVersion !== this.bodiesVersion || world.bodyViews.length !== this.bodyCount) {
      throw new Error(
        `Recorder: bodies changed while recording (bodiesVersion ${this.bodiesVersion} -> ${world.bodiesVersion}, ` +
          `${this.bodyCount} -> ${world.bodyViews.length} bodies). Scenarios must not add or remove bodies after recording starts.`,
      );
    }
    const chars = world.characters;
    const c0 = chars[0];
    if (!c0) throw new Error('Recorder: character 0 disappeared during recording');
    const i = this.count;
    this.ensure(i + 1);

    const src = world.readPoses(this.scratch);
    if (this.keepPoses) this.poses.set(src.length === this.scratch.length ? src : src.subarray(0, this.scratch.length), i * this.bodyCount * POSE_STRIDE);
    let lowest = Infinity;
    let bad = 0;
    for (let k = 0; k < src.length; k++) if (!Number.isFinite(src[k]!)) bad++;
    for (let k = 0; k < this.dynamicBodies.length; k++) {
      const y = src[this.dynamicBodies[k]! * POSE_STRIDE + 1]!;
      if (y < lowest) lowest = y;
    }

    const s = c0.sensors;
    if (i % this.diagEvery === 0) this.readDiagnostics(c0);
    this.postures[i] = postureIndex(s.posture);

    const std = this.std;
    const com = s.comVel;
    std[0]![i] = s.comHeight;
    std[1]![i] = Math.hypot(com[0]!, com[1]!, com[2]!);
    std[2]![i] = s.uprightness;
    std[3]![i] = s.stabilityMargin;
    std[4]![i] = s.maxPartSpeed;
    std[5]![i] = this.dMaxJointSep;
    std[6]![i] = this.dMaxLimit;
    std[7]![i] = this.dAssistForce;
    std[8]![i] = world.timings.total;
    this.extras.get('maxPenetration')![i] = this.dMaxPenetration;
    this.extras.get('rmsPoseErrorDeg')![i] = this.dRmsPose;
    this.extras.get('assistTorque')![i] = this.dAssistTorque;
    this.extras.get('maxPoseErrorDeg')![i] = this.dMaxPose;
    let slip = 0;
    if (s.footL.contact) slip = Math.max(slip, s.footL.slipSpeed);
    if (s.footR.contact) slip = Math.max(slip, s.footR.slipSpeed);
    this.extras.get('footSlip')![i] = slip;
    this.extras.get('lowestBodyY')![i] = lowest;
    this.extras.get('nonFinitePoses')![i] = bad;

    for (let c = 0; c < chars.length; c++) {
      const ch = chars[c]!;
      const evs = ch.behaviours.events;
      for (let e = 0; e < evs.length; e++) {
        const ev = evs[e]!;
        this.events.push(
          ev.data === undefined
            ? { step: i, type: ev.type, source: `char${ch.id}:${ev.behaviour}` }
            : { step: i, type: ev.type, source: `char${ch.id}:${ev.behaviour}`, data: { ...ev.data } },
        );
      }
    }
    this.count = i + 1;
  }

  /** Close the recorder and return an immutable Recording trimmed to the captured steps. */
  finish(): Recording {
    this.assertOpen();
    this.finished = true;
    const n = this.count;
    const trim = (a: Float32Array): Float32Array => a.slice(0, n);
    const extra: Record<string, Float32Array> = {};
    for (const [name, arr] of this.extras) extra[name] = trim(arr);
    const tracks: RecordingTracks = {
      comHeight: trim(this.std[0]!),
      comSpeed: trim(this.std[1]!),
      uprightness: trim(this.std[2]!),
      stabilityMargin: trim(this.std[3]!),
      maxPartSpeed: trim(this.std[4]!),
      maxJointSeparation: trim(this.std[5]!),
      maxLimitViolationDeg: trim(this.std[6]!),
      assistForce: trim(this.std[7]!),
      stepMs: trim(this.std[8]!),
      extra: Object.freeze(extra),
    };
    const posture: Posture[] = new Array<Posture>(n);
    for (let i = 0; i < n; i++) posture[i] = POSTURES[this.postures[i]!] ?? 'other';
    const recording: Recording = {
      scenario: this.options.scenario,
      seed: this.options.seed,
      dt: this.dt,
      steps: n,
      bodies: this.bodies,
      poses: this.keepPoses ? this.poses.slice(0, n * this.bodyCount * POSE_STRIDE) : new Float32Array(0),
      posture: Object.freeze(posture),
      tracks: Object.freeze(tracks),
      events: Object.freeze(this.events.slice()),
      ...(Object.keys(this.meta).length > 0 ? { meta: Object.freeze({ ...this.meta }) } : {}),
    };
    return Object.freeze(recording);
  }

  private readDiagnostics(c: Character): void {
    const d = c.diagnostics();
    this.dMaxJointSep = d.maxJointSeparation;
    this.dMaxLimit = d.maxLimitViolationDeg;
    this.dAssistForce = d.assistForce;
    this.dAssistTorque = d.assistTorque;
    this.dMaxPenetration = d.maxPenetration;
    this.dRmsPose = d.rmsPoseErrorDeg;
    this.dMaxPose = d.maxPoseErrorDeg;
    if (d.hasNaN) {
      this.dMaxJointSep = NAN;
    }
  }

  private ensure(needed: number): void {
    if (needed <= this.capacity) return;
    let cap = this.capacity;
    while (cap < needed) cap *= 2;
    const grow = (a: Float32Array, fill: boolean): Float32Array => {
      const b = new Float32Array(cap);
      if (fill) b.fill(NAN);
      b.set(a);
      return b;
    };
    if (this.keepPoses) {
      const p = new Float32Array(cap * this.bodyCount * POSE_STRIDE);
      p.set(this.poses);
      this.poses = p;
    }
    const post = new Uint8Array(cap);
    post.set(this.postures);
    this.postures = post;
    this.std = this.std.map((a) => grow(a, true));
    for (const [k, a] of this.extras) this.extras.set(k, grow(a, true));
    this.capacity = cap;
  }

  private assertOpen(): void {
    if (this.finished) throw new Error('Recorder: already finished');
  }
}
