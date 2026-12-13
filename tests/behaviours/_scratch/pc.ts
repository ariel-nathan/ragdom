import { createBehaviourStack, createRng, armsCounterbalance, headLook, breathe, armReach, flinch, PRIORITY } from '../../../src/behaviours/index.js';
import { buildRig, neutralSensors, noWorld, DT } from '../fixtures.js';
const rig = buildRig();
const s = createBehaviourStack(rig, createRng(30));
s.start(breathe, {}, { priority: PRIORITY.idle });
s.start(armsCounterbalance, {}, { priority: PRIORITY.upperBody });
s.start(headLook, { mode: 'point', x: 1, y: 1.7, z: 3 }, { priority: 15 });
s.start(armReach, { part: 'spine_upper', hand: 'left' }, { priority: PRIORITY.upperBodyHigh });
const sens = neutralSensors(rig); (sens as any).stabilityMargin = -0.05;
for (let i = 0; i < 60000; i++) { if (s.layers.length < 5) s.start(flinch, { x: -1, y: 0.2, z: 0.3, hold: 10 }, { priority: PRIORITY.reaction }); s.update(sens, noWorld, 12.5, DT); }
