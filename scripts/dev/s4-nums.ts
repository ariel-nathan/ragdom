// @ts-nocheck
// Spine joint numbers of both bodies: stiffness, chain inertia, peak torque, damping multipliers.
import { createHumanoid, spineSplitOf } from '../../src/rig/variants.js';
import { createRigInfo } from '../../src/rig/rigInfo.js';
for (const s of [2, 4]) {
  const r = createRigInfo(createHumanoid({ spineSegments: s }));
  for (const n of ['lumbar', 'lumbar_upper', 'thoracic', 'thoracic_upper']) {
    const j = r.jointIndex(n); if (j < 0) continue;
    console.log(s, n, 'k', r.jointStiffness[j], 'I', r.jointChainInertia[j].toFixed(3), 'tau', r.jointMaxTorque[j]);
  }
}
console.log(spineSplitOf(createHumanoid({ spineSegments: 4 })).dampingScale);
{
  const r = createRigInfo(createHumanoid({ spineSegments: 4 }));
  for (const n of ['pelvis', 'spine_lumbar', 'spine_lower', 'spine_thoracic', 'spine_upper']) { const p = r.partIndex(n); console.log(n, 'rest', Array.from(r.partRestRotation.subarray(4 * p, 4 * p + 4)).join(',')); }
}
