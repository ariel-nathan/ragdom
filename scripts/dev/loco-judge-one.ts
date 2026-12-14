import { LOCO_SCENARIOS, runLocomotion, COLS } from '../../src/harness/scenarios/locomotion/index.js';
const spec = LOCO_SCENARIOS.find((s) => s.name === process.argv[2])!;
const r = await runLocomotion(spec, Number(process.argv[3] ?? 1), JSON.parse(process.argv[4] ?? '{}'));
console.log(r.modes.map((m) => `${m.t.toFixed(2)}:${m.mode}`).join(' '));
console.log(r.footsteps.map((f) => `${f.t.toFixed(2)}${f.foot}`).join(' '));
for (let i = 0; i < r.n; i += 30) { const o = i * COLS; process.stdout.write(`${r.data[o]!.toFixed(1)}:${r.data[o + 7]!.toFixed(2)} `); }
console.log();
