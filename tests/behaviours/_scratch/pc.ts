import { createBehaviourStack, createRng, armsCounterbalance, headLook } from '../../../src/behaviours/index.js';
import { buildRig, neutralSensors, noWorld, DT } from '../fixtures.js';
const rig = buildRig();
const s = createBehaviourStack(rig, createRng(30)); s.start(headLook, { mode: 'point', x: 1, y: 1.7, z: 3 }, {});
const sens = neutralSensors(rig); (sens as any).stabilityMargin = -0.05;
for (let i = 0; i < 40000; i++) s.update(sens, noWorld, 12.5, DT);
