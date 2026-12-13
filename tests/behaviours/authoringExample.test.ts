/**
 * The complete example from src/behaviours/AUTHORING.md, copied verbatim (only
 * the import path differs) so the guide is compiled and exercised.
 */
import { defineBehaviour, Envelope, setJointAngles, TONE_MAX } from '../../src/behaviours/index.js';

const FLINCHED = Object.freeze({ startled: true });
const TUCK = Object.freeze({ flexion: 0.35 }); // chin down (rad)
const SHRUG = Object.freeze({ elevation: 0.2 }); // the same numbers on both sides

export const flinch = defineBehaviour({
  id: 'flinch',
  doc: 'Hunch the shoulders and stiffen the trunk briefly, then succeed.',
  params: {
    strength: { default: 1, min: 0, max: 1, doc: 'Overall magnitude.' },
    duration: { default: 0.6, min: 0.1, max: 3, unit: 's', doc: 'Total time.' },
  },
  create(params, rig) {
    const neck = rig.jointIndex('neck');
    const clavL = rig.jointIndex('clavicle_l'), clavR = rig.jointIndex('clavicle_r');
    const spine = Int32Array.of(rig.jointIndex('lumbar'), rig.jointIndex('thoracic'));
    const env = new Envelope(0.08, params.duration * 0.3, params.duration * 0.6);
    return {
      onStart(ctx) {
        env.trigger(params.strength);
        ctx.emit('flinch', FLINCHED);
      },
      update(ctx) {
        const a = env.update(ctx.dt);
        const out = ctx.out;
        // neck: tuck the chin; the envelope is also the weight, so it eases in and out
        setJointAngles(rig, out.pose, neck, TUCK);
        out.poseWeight[neck] = a;
        // shoulders: shrug (side-safe: no sign flip for the right)
        setJointAngles(rig, out.pose, clavL, SHRUG);
        setJointAngles(rig, out.pose, clavR, SHRUG);
        out.poseWeight[clavL] = a;
        out.poseWeight[clavR] = a;
        // stiffen the spine RELATIVE to what is below (modify, don't replace)
        for (let i = 0; i < spine.length; i++) {
          const j = spine[i]!;
          out.tone[j] = Math.min(TONE_MAX, ctx.below.tone[j]! * (1 + a));
          out.toneWeight[j] = 1;
        }
        return env.active ? 'running' : 'succeeded';
      },
    };
  },
});
// usage: stack.start(flinch, { strength: 0.8 }, { priority: 5, regions: ['spine', 'neck', 'arm_l', 'arm_r'] });

import { describe, expect, it } from 'vitest';
import { createBehaviourStack, createRng as mkRng, getJointAngles } from '../../src/behaviours/index.js';
import { buildRig, DT, neutralSensors, noWorld } from './fixtures.js';

describe('AUTHORING.md example', () => {
  it('flinch runs, emits, stiffens the spine relative to below, then succeeds', () => {
    const rig = buildRig();
    const sensors = neutralSensors(rig);
    const stack = createBehaviourStack(rig, mkRng(1));
    const h = stack.start(flinch, { strength: 0.8 }, { priority: 5, regions: ['spine', 'neck', 'arm_l', 'arm_r'], fadeIn: 0 });
    let f = stack.update(sensors, noWorld, 0, DT);
    expect(stack.events.map((e) => e.type)).toEqual(['started', 'flinch']);
    for (let k = 1; k < 6; k++) f = stack.update(sensors, noWorld, k * DT, DT);
    expect(f.tone[rig.jointIndex('lumbar')]).toBeCloseTo(1.8, 5);
    expect(f.tone[rig.jointIndex('knee_l')]).toBe(1);
    // side-safe shrug: both clavicles elevated by the same anatomical angle
    const eL = getJointAngles(rig, f.pose, 'clavicle_l').elevation, eR = getJointAngles(rig, f.pose, 'clavicle_r').elevation;
    expect(eL).toBeGreaterThan(0.1);
    expect(eR).toBeCloseTo(eL, 5);
    for (let k = 6; k < 60 && h.status === 'running'; k++) stack.update(sensors, noWorld, k * DT, DT);
    expect(h.status).toBe('succeeded');
  });
});
