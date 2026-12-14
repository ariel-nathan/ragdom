/**
 * Mirror audit of the rig definition (src/rig/mirrorAudit.ts): the standard humanoid is exactly
 * left/right symmetric, and the audit catches the mistakes it is meant to catch, including a
 * swing-twist joint whose right side reuses the left side's ranges and a hinge axis with the wrong
 * sign. It also accepts a re-expression that changes nothing, such as a flipped twist axis with
 * symmetric limits.
 */
import { describe, expect, it } from 'vitest';
import { HUMANOID } from '../../src/rig/humanoid.js';
import { auditMirror } from '../../src/rig/mirrorAudit.js';
import type { PartDef, RigDefinition } from '../../src/rig/types.js';

const edit = (name: string, f: (p: PartDef) => PartDef): RigDefinition => ({ ...HUMANOID, parts: HUMANOID.parts.map((p) => (p.name === name ? f(p) : p)) });
const fields = (d: RigDefinition): string[] => auditMirror(d).map((i) => `${i.part}:${i.field}`);
const joint = <T>(p: PartDef): T => p.joint as unknown as T;

describe('mirror audit', () => {
  it('the standard humanoid is exactly mirror symmetric (definition, limits, rest margins, inertia, priorities)', () => {
    expect(auditMirror(HUMANOID)).toEqual([]);
  });

  it('reports a shifted part, an unmirrored rotation and a mass difference (with what follows from it)', () => {
    expect(fields(edit('foot_r', (p) => ({ ...p, position: [p.position[0] - 0.001, p.position[1], p.position[2]] })))).toEqual(['foot_l:position']);
    expect(fields(edit('clavicle_r', (p) => ({ ...p, rotation: HUMANOID.parts.find((q) => q.name === 'clavicle_l')!.rotation })))).toEqual(['clavicle_l:rotation']);
    const m = fields(edit('hand_r', (p) => ({ ...p, mass: p.mass * 1.01 })));
    expect(m).toContain('hand_l:mass');
    expect(m).toContain('upperarm_l:jointChainInertia');
  });

  it('compares joint limits by what they do, not by how the axes are written', () => {
    // right hip given the LEFT side's swing1 range: anatomically wrong
    expect(fields(edit('thigh_r', (p) => ({ ...p, joint: { ...joint<object>(p), swing1: { axis: [-1, 0, 0], range: [-122, 25] } } as unknown as PartDef['joint'] })))).toContain('thigh_l:limits (violation at D vs mirror(D))');
    // right knee hinge axis with the wrong sign: flexes forward
    expect(fields(edit('shin_r', (p) => ({ ...p, joint: { ...joint<object>(p), axis: [-1, 0, 0] } as unknown as PartDef['joint'] })))).toContain('shin_l:limits (violation at D vs mirror(D))');
    // right shoulder twist range not mirrored (asymmetric range about an in-plane axis)
    expect(fields(edit('upperarm_r', (p) => ({ ...p, joint: { ...joint<object>(p), twist: [-85, 115] } as unknown as PartDef['joint'] })))).toContain('upperarm_l:limits (violation at D vs mirror(D))');
    // the same hip twist written about the opposite axis with its (symmetric) range: equivalent, no issue
    expect(fields(edit('thigh_r', (p) => ({ ...p, joint: { ...joint<object>(p), twistAxis: [0, 1, 0], twist: [-50, 50] } as unknown as PartDef['joint'] })))).toEqual([]);
  });
});
