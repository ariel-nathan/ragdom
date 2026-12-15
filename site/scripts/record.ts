/**
 * Build step of the site: runs the real library headless (Node, Jolt WASM) through a set of scenarios and records
 * them for the landing page's players (the 3D replays of the feature panels, and their 2D fallback without WebGL). Also renders the favicon, the touch
 * icon and the Open Graph image from one of the recordings, so the site ships no external or hand-drawn assets.
 *
 *   npx tsx site/scripts/record.ts
 *
 * Writes (all git-ignored, regenerated on every `npm run build:site`):
 *   site/src/gen/clips.json          manifest (imported by the page bundle)
 *   site/public/gen/<id>.<hash>.bin  one binary per clip (see site/src/clipcodec.ts)
 *   site/public/og.png, apple-touch-icon.png, favicon.svg
 *
 * Every event label in the manifest comes from an event the library raised during the run (or the action the script
 * took, e.g. "push 50 N·s"), so the captions under the vignettes describe what the simulation actually did.
 */
import { createHash } from 'node:crypto';
import { mkdirSync, rmSync, writeFileSync } from 'node:fs';
import { dirname, resolve } from 'node:path';
import { fileURLToPath } from 'node:url';
import { RagdomSim, addGround, enableGetUp, enableWalking } from '../../src/three/index';
import type { RagdomCharacter, RagdomWalker } from '../../src/three/index';
import { partPointToWorld } from '../../src/behaviours/bodyFrame';
import { POSE_STRIDE } from '../../src/core/types';
import { encodeClip } from '../src/clipcodec';
import type { ClipEvent, ClipManifest, ClipMeta } from '../src/clipcodec';
import { renderBrandAssets } from './brand';

const here = dirname(fileURLToPath(import.meta.url));
const siteDir = resolve(here, '..');
const genPublic = resolve(siteDir, 'public/gen');
const genSrc = resolve(siteDir, 'src/gen');

const FPS = 20;
const STEPS_PER_FRAME = 60 / FPS;

/** Words for part names in captions. */
export function partLabel(name: string): string {
  const side = name.endsWith('_l') ? 'left ' : name.endsWith('_r') ? 'right ' : '';
  const base = name.replace(/_(l|r)$/, '');
  const words: Record<string, string> = {
    pelvis: 'pelvis', spine_lower: 'abdomen', spine_upper: 'chest', spine_lumbar: 'lower back', spine_thoracic: 'upper back',
    neck: 'neck', head: 'head', clavicle: 'shoulder', upperarm: 'upper arm', forearm: 'forearm', hand: 'hand',
    thigh: 'thigh', shin: 'shin', foot: 'foot',
  };
  return side + (words[base] ?? base);
}

interface Ctx {
  sim: RagdomSim;
  hero: RagdomCharacter;
  walker: RagdomWalker | undefined;
  /** Add a caption at the current time. */
  note(text: string, kind?: string): void;
  /** Run n fixed steps (recording as it goes). */
  run(seconds: number): void;
}

interface Scenario {
  id: string;
  /** Seconds of standing before the clip starts (not recorded). */
  settle?: number;
  walk?: boolean;
  camera?: 'fit' | 'follow';
  azimuth?: number;
  /** Stop early this many seconds after a getUpHandover / walkResumed (default: run the whole script). */
  endAfterStand?: number;
  script(c: Ctx): void;
}

const AZ = 0.72; // ~40 degrees from the front toward the character's left

const scenarios: Scenario[] = [
  // ---- balance under pushes ----
  { id: 'push-20', script: (c) => { c.run(0.6); c.hero.push('spine_upper', [0, 0, 20]); c.note('push, 20 N·s at the chest', 'hit'); c.run(3.2); } },
  { id: 'push-50', script: (c) => { c.run(0.6); c.hero.push('spine_upper', [0, 0, 50]); c.note('push, 50 N·s at the chest', 'hit'); c.run(3.6); } },
  { id: 'push-100', endAfterStand: 0.8, script: (c) => { c.run(0.6); c.hero.push('spine_upper', [0, 0, 100]); c.note('push, 100 N·s at the chest', 'hit'); c.run(11); } },
  // ---- hits by location (bullet, from the front) ----
  { id: 'hit-head', script: (c) => { c.run(0.6); shot(c, 'head', 15); c.run(3.8); } },
  { id: 'hit-chest', script: (c) => { c.run(0.6); shot(c, 'spine_upper', 15); c.run(3.4); } },
  { id: 'hit-arm', script: (c) => { c.run(0.6); shot(c, 'upperarm_r', 15); c.run(3.6); } },
  { id: 'hit-thigh', endAfterStand: 0.3, script: (c) => { c.run(0.6); shot(c, 'thigh_l', 30); c.run(11); } },
  { id: 'hit-lethal', script: (c) => { c.run(0.6); shot(c, 'spine_upper', 30); c.run(4.4); } },
  // ---- get-up, by how the body lies ----
  { id: 'getup-front', endAfterStand: 0.8, script: (c) => { c.run(0.5); c.hero.push('spine_upper', [0, 0, 110]); c.note('push from behind, 110 N·s', 'hit'); c.run(13); } },
  { id: 'getup-back', endAfterStand: 0.8, script: (c) => { c.run(0.5); c.hero.push('spine_upper', [0, 0, -110]); c.note('push from the front, 110 N·s', 'hit'); c.run(13); } },
  { id: 'getup-side', endAfterStand: 0.8, script: (c) => { c.run(0.5); c.hero.push('spine_upper', [-110, 0, 0]); c.note('push from the side, 110 N·s', 'hit'); c.run(13); } },
  // ---- free fall ----
  { id: 'drop-1', script: (c) => drop(c, 1, 4.2) },
  { id: 'drop-2', script: (c) => drop(c, 2, 4.4) },
  { id: 'drop-5', script: (c) => drop(c, 5, 5) },
  // ---- walking, interrupted ----
  {
    id: 'walk-light', walk: true, camera: 'follow', azimuth: 1.45,
    script: (c) => { c.walker!.walk(1.3); c.note('walk, 1.3 m/s', 'walk'); c.run(2.2); c.hero.push('spine_upper', [10, 0, 0]); c.note('push from the side, 10 N·s', 'hit'); c.run(3.2); },
  },
  {
    id: 'walk-medium', walk: true, camera: 'follow', azimuth: 1.45,
    script: (c) => { c.walker!.walk(1.3); c.note('walk, 1.3 m/s', 'walk'); c.run(2.2); c.hero.push('spine_upper', [16.5, 0, 0]); c.note('push from the side, 16.5 N·s', 'hit'); c.run(3.6); },
  },
  {
    id: 'walk-heavy', walk: true, camera: 'follow', azimuth: 1.45, endAfterStand: 1.2,
    script: (c) => { c.walker!.walk(1.3); c.note('walk, 1.3 m/s', 'walk'); c.run(2.2); c.hero.push('spine_upper', [70, 0, 0]); c.note('shove from the side, 70 N·s', 'hit'); c.run(13); },
  },
];

function shot(c: Ctx, part: string, impulse: number, dir: [number, number, number] = [0, 0, -1]): void {
  c.hero.hit({ part, direction: dir, impulse, kind: 'bullet' });
}

function drop(c: Ctx, h: number, seconds: number): void {
  c.run(0.3);
  c.hero.reset([0, h, 0], 0);
  c.note(`released ${h} m above the ground`, 'info');
  c.run(seconds);
}

/** Segment (two end points in the body frame) and radius of each rig part, from its physics shape. */
function partSegments(hero: RagdomCharacter): { name: string; r: number; a: [number, number, number]; b: [number, number, number] }[] {
  return hero.rig.def.parts.map((p) => {
    const s = p.shape;
    if (s.kind === 'capsule') return { name: p.name, r: s.radius, a: [0, -s.halfHeight, 0], b: [0, s.halfHeight, 0] };
    if (s.kind === 'sphere') return { name: p.name, r: s.radius, a: [0, 0, 0], b: [0, 0, 0] };
    if (s.kind === 'box') {
      const e = s.halfExtents;
      // trunk boxes read best as a column (their vertical axis); feet along their length
      const trunk = p.name === 'pelvis' || p.name.startsWith('spine');
      const ax = trunk ? 1 : e[0] >= e[1] && e[0] >= e[2] ? 0 : e[1] >= e[2] ? 1 : 2;
      const others = [0, 1, 2].filter((i) => i !== ax).map((i) => e[i]!);
      const r = trunk ? Math.max(e[0]!, e[2]!) * 0.85 : (others[0]! + others[1]!) / 2;
      const hl = trunk ? Math.max(0.012, e[ax]! - r * 0.75) : Math.max(0, e[ax]! - r);
      const a: [number, number, number] = [0, 0, 0], b: [number, number, number] = [0, 0, 0];
      a[ax] = -hl; b[ax] = hl;
      return { name: p.name, r, a, b };
    }
    return { name: p.name, r: 0.05, a: [0, 0, 0], b: [0, 0, 0] };
  });
}

function rotate(q: ArrayLike<number>, o: number, v: readonly number[], out: number[]): void {
  const qx = q[o]!, qy = q[o + 1]!, qz = q[o + 2]!, qw = q[o + 3]!;
  const vx = v[0]!, vy = v[1]!, vz = v[2]!;
  const tx = 2 * (qy * vz - qz * vy), ty = 2 * (qz * vx - qx * vz), tz = 2 * (qx * vy - qy * vx);
  out[0] = vx + qw * tx + (qy * tz - qz * ty);
  out[1] = vy + qw * ty + (qz * tx - qx * tz);
  out[2] = vz + qw * tz + (qx * ty - qy * tx);
}

interface Recording {
  meta: Omit<ClipMeta, 'file' | 'bytes'>;
  /** Per frame: per part position and quaternion (7), then the wound points (3 each). */
  data: Float32Array;
  channels: number;
  /** For the brand renderer: per frame, per part the segment end points [ax, ay, az, bx, by, bz]. */
  segs: Float32Array;
}

async function record(sc: Scenario): Promise<Recording> {
  const sim = await RagdomSim.create({ seed: 1 });
  addGround(sim.world);
  const hero = sim.spawn({ position: [0, 0, 0], injury: { timeScale: 10 } });
  const walker = sc.walk ? enableWalking(hero) : undefined;
  enableGetUp(hero, walker ? { walker } : {});
  const segs = partSegments(hero);
  const P = segs.length;

  // settle (walking needs its start delay to pass before the clip begins)
  const settle = sc.settle ?? (sc.walk ? 1.2 : 1.0);
  for (let i = 0; i < settle * 60; i++) sim.step();

  const t0 = sim.time;
  const events: ClipEvent[] = [];
  const frames: number[][] = [];
  const segFrames: number[][] = [];
  const prevQ = new Float64Array(P * 4);
  const markerDefs: { part: number; local: readonly number[]; frame: number }[] = [];
  let stoodAt = -1;
  let stopAt = Infinity;
  let pendingDrop = false;
  let prevPelvisY = NaN;
  let peakFall = 0;
  let airSeen = false;

  const note = (text: string, kind = 'info'): void => { events.push({ t: +(sim.time - t0).toFixed(3), text, kind }); };
  const offs: (() => void)[] = [];
  const on = sim.on.bind(sim);
  offs.push(on('hit', (e) => note(`bullet hit: ${partLabel(e.part)}`, 'hit')));
  offs.push(on('wound', (e) => { markerDefs.push({ part: e.wound.partIndex, local: [...e.wound.local], frame: frames.length }); }));
  offs.push(on('balanceLost', () => note('balance lost', 'fall')));
  offs.push(on('balanceRecovered', () => note('balance recovered', 'up')));
  offs.push(on('footstep', (e) => { if (e.kind === 'step') note('recovery step', 'step'); }));
  let getUpAt = -1;
  // the get-up hands its body through the fall layer: not a new fall, no caption
  offs.push(on('fallStart', () => { if (sim.time - getUpAt > 0.1) note('protective fall', 'fall'); }));
  offs.push(on('fallSettled', () => note('at rest on the ground', 'rest')));
  offs.push(on('stage', (e) => { if (e.to !== 'healthy') note(`condition: ${e.to}`, 'stage'); }));
  offs.push(on('unconscious', () => note('unconscious', 'stage')));
  offs.push(on('death', () => note('dead', 'stage')));
  offs.push(on('walkTakeover', (e) => note(`physics takes over (${e.reason})`, 'fall')));
  offs.push(on('walkResumed', () => { if (sim.time - t0 > 0.2) { note('walk animation resumes', 'up'); stoodAt = sim.time; } }));
  let refusedOnce = false;
  offs.push(on('getUp', (e) => {
    if (e.phase === 'getUpStart') {
      getUpAt = sim.time;
      const clip = String(e.detail.clip);
      note(`gets up: lying ${String(e.detail.pose).replace('_l', ' (left side)').replace('_r', ' (right side)')}, clip ${clip.replace('~m', '')}${clip.endsWith('~m') ? ' (mirrored)' : ''}`, 'up');
    }
    else if (e.phase === 'getUpHandover') { note('standing again', 'up'); if (!walker) stoodAt = sim.time; }
    else if (e.phase === 'getUpRefused' && !refusedOnce) { refusedOnce = true; note(`stays down (${String(e.detail.reason)})`, 'stage'); }
  }));

  const pelvis = hero.partIndex('pelvis');
  const tmp: number[] = [0, 0, 0];
  const wp = new Float64Array(3);
  const capture = (): void => {
    const f = hero.frame;
    const row: number[] = [];
    const seg: number[] = [];
    for (let i = 0; i < P; i++) {
      const o = i * POSE_STRIDE;
      // the quaternion keeps its sign from frame to frame, so the players can interpolate it component by component
      let dot = 0;
      for (let k = 0; k < 4; k++) dot += f[o + 3 + k]! * prevQ[i * 4 + k]!;
      const sgn = frames.length > 0 && dot < 0 ? -1 : 1;
      row.push(f[o]!, f[o + 1]!, f[o + 2]!);
      for (let k = 0; k < 4; k++) { const q = f[o + 3 + k]! * sgn; prevQ[i * 4 + k] = q; row.push(q); }
      for (const end of [segs[i]!.a, segs[i]!.b]) {
        rotate(f, o + 3, end, tmp);
        seg.push(f[o]! + tmp[0]!, f[o + 1]! + tmp[1]!, f[o + 2]! + tmp[2]!);
      }
    }
    segFrames.push(seg);
    for (const m of markerDefs) {
      partPointToWorld(hero.rig, f, m.part, m.local, wp, POSE_STRIDE);
      row.push(wp[0]!, wp[1]!, wp[2]!);
    }
    frames.push(row);
  };

  const ctx: Ctx = {
    sim, hero, walker, note,
    run(seconds: number) {
      const n = Math.round(seconds * 60);
      for (let i = 0; i < n && sim.time < stopAt; i++) {
        sim.step();
        // measured landing speed after a drop: pelvis speed at the first foot contact
        const py = hero.frame[pelvis * POSE_STRIDE + 1]!;
        if (pendingDrop) {
          const s = hero.core.sensors;
          if (Number.isFinite(prevPelvisY)) peakFall = Math.max(peakFall, (prevPelvisY - py) * 60);
          const touching = s.footL.contact || s.footR.contact;
          if (!touching) airSeen = true;
          if (touching && airSeen) {
            note(`lands feet first, falling at ${peakFall.toFixed(1)} m/s`, 'rest');
            pendingDrop = false;
          }
        }
        prevPelvisY = py;
        if (stoodAt > 0 && sc.endAfterStand !== undefined && stopAt === Infinity) stopAt = stoodAt + sc.endAfterStand;
        if (sim.steps % STEPS_PER_FRAME === 0) capture();
      }
    },
  };
  // the drop script resets the body in the air: watch for the landing from then on
  const origReset = hero.reset.bind(hero);
  hero.reset = (p?: [number, number, number], h?: number) => { origReset(p, h); pendingDrop = !!p && p[1] > 0.05; prevPelvisY = NaN; peakFall = 0; airSeen = false; };

  capture();
  sc.script(ctx);
  for (const off of offs) off();

  // markers: pad rows written before a marker existed with its first position
  const M = markerDefs.length;
  const B = P * POSE_STRIDE;
  const channels = B + M * 3;
  const data = new Float32Array(frames.length * channels);
  for (let f = 0; f < frames.length; f++) {
    const row = frames[f]!;
    for (let c = 0; c < channels; c++) {
      let v = row[c];
      if (v === undefined) {
        const m = Math.floor((c - B) / 3), k = (c - B) % 3;
        const firstRow = frames[markerDefs[m]!.frame]!;
        v = firstRow[B + m * 3 + k]!;
      }
      data[f * channels + c] = v;
    }
  }
  const b = [Infinity, Infinity, Infinity, -Infinity, -Infinity, -Infinity];
  const segData = new Float32Array(frames.length * P * 6);
  for (let f = 0; f < frames.length; f++) segData.set(segFrames[f]!, f * P * 6);
  for (let f = 0; f < frames.length; f++) for (let i = 0; i < P * 2; i++) {
    for (let k = 0; k < 3; k++) {
      const v = segData[f * P * 6 + i * 3 + k]!;
      if (v < b[k]!) b[k] = v;
      if (v > b[k + 3]!) b[k + 3] = v;
    }
  }
  sim.dispose();
  return {
    data, channels, segs: segData,
    meta: {
      id: sc.id, fps: FPS, frames: frames.length, markers: M, markerFrames: markerDefs.map((m) => m.frame),
      bounds: b.map((v) => +v.toFixed(3)), camera: sc.camera ?? 'fit', azimuth: sc.azimuth ?? AZ, events,
    },
  };
}

async function main(): Promise<void> {
  rmSync(genPublic, { recursive: true, force: true });
  mkdirSync(genPublic, { recursive: true });
  mkdirSync(genSrc, { recursive: true });

  // part radii from a throwaway character (same rig as the recordings)
  const probe = await RagdomSim.create({ seed: 1 });
  const parts = partSegments(probe.spawn()).map((s) => ({ name: s.name, r: +s.r.toFixed(4), a: s.a.map((v) => +v.toFixed(4)), b: s.b.map((v) => +v.toFixed(4)) }));
  probe.dispose();

  const manifest: ClipManifest = { parts, clips: {} };
  const recordings: Record<string, Recording> = {};
  let total = 0;
  for (const sc of scenarios) {
    const t = performance.now();
    const rec = await record(sc);
    const bin = encodeClip(rec.data, rec.meta.frames, rec.channels);
    const hash = createHash('sha256').update(bin).digest('hex').slice(0, 10);
    const file = `gen/${sc.id}.${hash}.bin`;
    writeFileSync(resolve(siteDir, 'public', file), bin);
    manifest.clips[sc.id] = { ...rec.meta, file: '/' + file, bytes: bin.length };
    recordings[sc.id] = rec;
    total += bin.length;
    const ev = rec.meta.events.filter((e) => e.kind !== 'step').map((e) => `${e.t.toFixed(1)} ${e.text}`).join(' | ');
    console.log(`[record] ${sc.id.padEnd(12)} ${String(rec.meta.frames).padStart(4)} frames ${(bin.length / 1024).toFixed(1).padStart(5)} kB ${(performance.now() - t).toFixed(0)} ms  ${ev}`);
  }
  writeFileSync(resolve(genSrc, 'clips.json'), JSON.stringify(manifest));
  console.log(`[record] ${scenarios.length} clips, ${(total / 1024).toFixed(1)} kB of clip data`);

  const fall = recordings['getup-front']!;
  renderBrandAssets(resolve(siteDir, 'public'), parts, fall.segs, fall.meta.frames, parts.length * 6);
}

await main();
