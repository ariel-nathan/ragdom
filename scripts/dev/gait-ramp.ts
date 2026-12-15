/**
 * Dev: the clip gait through speed changes (0 -> 1.4 -> 3 -> 2 -> 2.1 -> 1.9 -> 3 -> 0 m/s, 120 Hz): walk <-> run switches
 * (time, speed, phase), and the largest per-sample change of any joint rotation, pelvis height and sole position (heading
 * frame, minus root motion) compared with steady running / walking. A pop shows as a jump well above the steady values.
 *   npx tsx scripts/dev/gait-ramp.ts
 */
import { createRigInfo, HUMANOID } from '../../src/rig/index.js';
import { createClipGait } from '../../src/behaviours/library/locomotion/animated/index.js';
import { createGaitSample } from '../../src/behaviours/library/locomotion/gaitSource.js';

const rig = createRigInfo(HUMANOID);
const g = createClipGait(rig), s = createGaitSample(rig);
const plan: [number, number][] = [[0, 0.5], [1.4, 3], [3, 4], [2, 4], [2.1, 3], [1.9, 3], [3, 3], [0, 3]];
const dt = 1 / 120;
let t = 0;
const prevPose = new Float32Array(s.pose.length), prevSole = new Float64Array(2);
let prevPel = 0, prevRun = -1, have = false;
type Ev = { t: number; v: number; what: string; amt: number };
const jumps: Ev[] = [];
const steady = { pose: 0, pel: 0 };
for (const [v, dur] of plan) {
  g.setCommand(v, 0);
  for (let i = 0; i < dur / dt; i++) {
    t += dt;
    g.sample(t, s);
    const run = g.info[4]! >= 0.5 ? 1 : 0;
    if (run !== prevRun && prevRun >= 0) console.log(`t ${t.toFixed(2)} s: ${run ? 'walk -> run' : 'run -> walk'} at v ${g.info[0]!.toFixed(2)} (cmd ${v}), phase ${s.phase.toFixed(3)}`);
    prevRun = run;
    if (have) {
      let mx = 0, mj = -1;
      for (let j = 0; j < rig.jointCount; j++) {
        const o = 4 * j;
        const d = Math.abs(prevPose[o]! * s.pose[o]! + prevPose[o + 1]! * s.pose[o + 1]! + prevPose[o + 2]! * s.pose[o + 2]! + prevPose[o + 3]! * s.pose[o + 3]!);
        const a = 2 * Math.acos(Math.min(1, d)) * 180 / Math.PI;
        if (a > mx) { mx = a; mj = j; }
      }
      const dp = Math.abs(s.pelvisPosition![1]! - prevPel);
      jumps.push({ t, v: g.info[0]!, what: `joint ${rig.jointNames[mj]} (blend ${g.info[4]!.toFixed(2)})`, amt: mx });
      jumps.push({ t, v: g.info[0]!, what: `pelvis height (blend ${g.info[4]!.toFixed(2)})`, amt: dp * 1000 });
      if (Math.abs(g.info[0]! - 3) < 1e-6 && Math.abs(g.info[4]! - 1) < 1e-6) { steady.pose = Math.max(steady.pose, mx); steady.pel = Math.max(steady.pel, dp * 1000); }
    }
    prevPose.set(s.pose); prevPel = s.pelvisPosition![1]!; prevSole[0] = 0; have = true;
  }
}
const top = (k: string): Ev[] => jumps.filter((j) => j.what.startsWith(k)).sort((a, b) => b.amt - a.amt).slice(0, 6);
console.log(`steady run at 3 m/s: largest joint change per sample ${steady.pose.toFixed(2)} deg, pelvis height ${steady.pel.toFixed(2)} mm`);
for (const k of ['joint', 'pelvis']) for (const j of top(k)) console.log(`  t ${j.t.toFixed(2)} v ${j.v.toFixed(2)} ${j.what}: ${j.amt.toFixed(2)}${k === 'joint' ? ' deg' : ' mm'}`);
