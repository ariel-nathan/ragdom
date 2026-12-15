/**
 * Two characters walking into each other, or an animated walker into a crate (docs/EXTERNAL-POSE-NOTES.md, "Contacts
 * between characters"). A walks +Z from z = 0; B starts at z = 4 facing A (lateral offset `dx`): walking toward A,
 * standing animated, or physical (bodyBalanceB); or, for b = 'crate', a dynamic box of `crateMass` kg at z = 2.
 * Used by shadowContacts.real.test.ts and scripts/dev/shadow-contacts.ts.
 */
import { STATE_STRIDE } from '../../../src/core/types.js';
import { createWorld } from '../../../src/world/index.js';
import { flatTerrain } from '../../../src/harness/scenarios/terrain.js';
import { spawnOnTerrain } from '../../../src/harness/scenarios/terrainSpawn.js';
import { bodyBalanceB } from '../../../src/behaviours/library/balance2/index.js';
import { AnimatedLocomotion, type ShadowContactPolicy } from '../../../src/behaviours/library/locomotion/animated/index.js';

export type Kind = 'walk' | 'stand' | 'physical' | 'crate';
export interface ContactCase {
  readonly b: Kind; readonly va: number; readonly vb: number; readonly dx: number;
  readonly params: Record<string, number>; readonly label: string;
  /** AnimatedLocomotion.ignoreContacts(world, A, B) before the run. */
  readonly ignorePair?: boolean;
  readonly crateMass?: number;
  /** Crate half extents (m), default 0.3 cube. */
  readonly crateHalf?: readonly [number, number, number];
}
export interface ContactResult {
  readonly text: string;
  /** Take-overs: [who, time s, reason]. */
  readonly takeovers: readonly (readonly ['A' | 'B', number, string])[];
  readonly fallen: readonly ('A' | 'B')[];
  /** Closing speeds (m/s) of the first touches between the two. */
  readonly touches: readonly number[];
  /** Largest pelvis speed of A / B while physical, m/s. */
  readonly maxV: readonly [number, number];
  readonly modes: readonly [string, string];
  /** Crate: largest speed (m/s) and final distance moved (m). */
  readonly crate?: { readonly maxV: number; readonly moved: number };
}

export async function runCase(k: ContactCase, policy: ShadowContactPolicy, seed = 1): Promise<ContactResult> {
  const w = await createWorld({ seed });
  const t = flatTerrain(w);
  const A = spawnOnTerrain(w, t, { x: 0, z: 0, heading: 0 });
  A.behaviours.start(bodyBalanceB);
  const crateMass = k.crateMass ?? 20;
  const half = k.crateHalf ?? [0.3, 0.3, 0.3];
  const crateY = t.spawnAt(0, 2)[1] + half[1];
  const crate = k.b === 'crate' ? w.addProp({ name: 'crate', shape: { kind: 'box', halfExtents: [half[0], half[1], half[2]] }, position: [k.dx, crateY, 2], mass: crateMass }) : null;
  const crateIds = crate !== null ? Int32Array.of(crate) : null;
  const B = k.b === 'crate' ? null : spawnOnTerrain(w, t, { x: k.dx, z: 4, heading: Math.PI });
  B?.behaviours.start(bodyBalanceB);
  const a = new AnimatedLocomotion(w, A, { params: k.params, shadowContacts: policy });
  const bb = B && (k.b === 'walk' || k.b === 'stand') ? new AnimatedLocomotion(w, B, { params: k.params, seed: 2, shadowContacts: policy }) : null;
  if (k.ignorePair && B) AnimatedLocomotion.ignoreContacts(w, A, B);
  const log: string[] = [];
  const takeovers: ['A' | 'B', number, string][] = [];
  const fallen: ('A' | 'B')[] = [];
  const st = new Float32Array(STATE_STRIDE * 21), cs = new Float32Array(STATE_STRIDE);
  const maxV: [number, number] = [0, 0];
  const own = new Map<number, number>();
  for (const b of A.bodies) own.set(b, 0);
  for (const b of B?.bodies ?? []) own.set(b, 1);
  if (crate !== null) own.set(crate, 1);
  let touching = false, crateV = 0;
  const touches: number[] = [], touchText: string[] = [];
  for (let i = 0; i < 8 * 60; i++) {
    if (i === 10) { a.enable(); bb?.enable(); }
    a.setCommand(i > 30 ? k.va : 0, 0);
    bb?.setCommand(k.b === 'walk' && i > 30 ? k.vb : 0, 0);
    w.step();
    // first touches between A and B (non-speculative), with their largest closing speed
    const c = w.backend.contacts;
    let now = false, vmax = 0;
    for (let n = 0; n < c.count; n++) {
      const oa = own.get(c.bodyA[n]!), ob = own.get(c.bodyB[n]!);
      if (oa === undefined || ob === undefined || oa === ob) continue;
      if ((c.separation?.[n] ?? -c.data[9 * n + 6]!) > 0.001) continue;
      now = true; vmax = Math.max(vmax, c.closingSpeed?.[n] ?? c.data[9 * n + 7]!);
    }
    if (now && !touching) { touches.push(vmax); touchText.push(`${(i / 60).toFixed(2)}s ${vmax.toFixed(2)} m/s (modes ${a.mode}/${bb?.mode ?? (B ? 'physical' : 'crate')})`); }
    touching = now;
    a.update(); bb?.update();
    for (const [n, x] of [['A', a], ['B', bb]] as const) {
      for (const e of x?.events ?? []) {
        if (e.type === 'takeover') { takeovers.push([n, i / 60, e.reason]); log.push(`${(i / 60).toFixed(2)} ${n} takeover ${e.reason} ${e.part}`); }
        else if (e.type === 'fallen') { fallen.push(n); log.push(`${(i / 60).toFixed(2)} ${n} fallen ${e.reason}`); }
      }
    }
    for (const [j, ch] of [A, B].entries()) {
      if (!ch) continue;
      const mode = j === 0 ? a.mode : bb?.mode ?? 'physical';
      if (mode !== 'physical' && mode !== 'fallen') continue;
      w.backend.readStates(ch.bodies, st);
      const o = STATE_STRIDE * ch.rig.pelvis, v = Math.hypot(st[o + 7]!, st[o + 8]!, st[o + 9]!);
      if (i > 60 && v > maxV[j]!) maxV[j] = v;
    }
    if (crateIds !== null) {
      w.backend.readStates(crateIds, cs);
      crateV = Math.max(crateV, Math.hypot(cs[7]!, cs[8]!, cs[9]!));
    }
  }
  let crateRes: ContactResult['crate'];
  if (crateIds !== null) { w.backend.readStates(crateIds, cs); crateRes = { maxV: crateV, moved: Math.hypot(cs[0]! - k.dx, cs[2]! - 2) }; }
  const modes: [string, string] = [a.mode, bb?.mode ?? (B ? 'physical' : 'crate')];
  const comB = B ? B.sensors.com[1]!.toFixed(2) : '-';
  const text = `${k.label} [${policy}] touches: ${touchText.join('; ') || 'none'}\n  ${log.join(' | ') || 'no take-over'}\n  end: A ${modes[0]} B ${modes[1]}; max pelvis speed while physical A ${maxV[0].toFixed(2)} B ${maxV[1].toFixed(2)} m/s; COM y A ${A.sensors.com[1]!.toFixed(2)} B ${comB}`
    + (crateRes ? `; crate max speed ${crateRes.maxV.toFixed(2)} m/s, moved ${crateRes.moved.toFixed(2)} m` : '');
  a.dispose(); bb?.dispose();
  w.dispose();
  return { text, takeovers, fallen, touches, maxV, modes, ...(crateRes ? { crate: crateRes } : {}) };
}

export const CASES: readonly ContactCase[] = [
  { b: 'walk', va: 1.4, vb: 1.4, dx: 0.1, params: {}, label: 'walk 1.4 into walk 1.4 head-on' },
  { b: 'walk', va: 1.4, vb: 1.4, dx: 0.5, params: {}, label: 'walk 1.4 past walk 1.4, 0.5 m apart' },
  { b: 'walk', va: 3.5, vb: 3.5, dx: 0.1, params: {}, label: 'run 3.5 into run 3.5 head-on' },
  { b: 'stand', va: 1.4, vb: 0, dx: 0.1, params: {}, label: 'walk 1.4 into standing animated' },
  { b: 'stand', va: 3.5, vb: 0, dx: 0.1, params: {}, label: 'run 3.5 into standing animated' },
  { b: 'physical', va: 1.4, vb: 0, dx: 0.1, params: {}, label: 'walk 1.4 into standing physical' },
  { b: 'walk', va: 1.4, vb: 1.4, dx: 0.1, params: { contactImpulse: 45, wallDepth: 0.08 }, label: 'walk into walk, host-tuned (contactImpulse 45, wallDepth 0.08)' },
  { b: 'physical', va: 1.4, vb: 0, dx: 0.1, params: { contactImpulse: 45, wallDepth: 0.08 }, label: 'walk into physical, host-tuned' },
  { b: 'crate', va: 1.4, vb: 0, dx: 0, params: {}, crateMass: 40, crateHalf: [0.4, 0.7, 0.2], label: 'walk 1.4 into a 40 kg 0.8 x 1.4 x 0.4 m crate' },
  { b: 'crate', va: 1.4, vb: 0, dx: 0, params: { bumpSpeed: 2 }, crateMass: 40, crateHalf: [0.4, 0.7, 0.2], label: 'walk 1.4 into a 40 kg 0.8 x 1.4 x 0.4 m crate, bumpSpeed 2' },
  { b: 'crate', va: 1.4, vb: 0, dx: 0, params: {}, crateMass: 10, crateHalf: [0.2, 0.2, 0.2], label: 'walk 1.4 into a 10 kg 0.4 m box (kicked)' },
];
