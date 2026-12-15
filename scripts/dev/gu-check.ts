// Dev: the getupClips test's numbers for every built-in clip at once (raw bake and a flat-ground play from its own start,
// with the time and part of the fastest step).  npx tsx scripts/dev/gu-check.ts [clip,...]   (RAGDOM_SPINE=4: 21 parts)
import { createRigInfo } from '../../src/rig/rigInfo.js';
import { defaultHumanoid } from '../../src/rig/variants.js';
import { buildClip } from '../../src/behaviours/library/getup/author.js';
import { BUILTIN_CLIPS } from '../../src/behaviours/library/getup/clips.js';
import { createGetUpSample, mirrorGetUpSource, type GetUpPoseSource } from '../../src/behaviours/library/getup/clip.js';
import { GetUpPlayer } from '../../src/behaviours/library/getup/player.js';
import { forwardKinematics } from '../../src/behaviours/kinematics.js';
import { partLowestY } from '../../src/behaviours/library/getup/geom.js';
import { STATE_STRIDE } from '../../src/core/types.js';
import type { QueryHit } from '../../src/backend/types.js';
const rig = createRigInfo(defaultHumanoid());
const only = process.argv[2]?.split(',');
const FLAT = { raycast(o: readonly number[], d: readonly number[], max: number, out: QueryHit): boolean {
  if (d[1]! >= 0) return false; const t = o[1]! / -d[1]!; if (t > max) return false;
  out.point[0] = o[0]! + t * d[0]!; out.point[1] = 0; out.point[2] = o[2]! + t * d[2]!; out.normal[0] = 0; out.normal[1] = 1; out.normal[2] = 0; out.distance = t; return true; } };
function statesOf(src: GetUpPoseSource, yaw: number): Float32Array {
  const smp = createGetUpSample(rig); src.sample(0, smp);
  const q = [0, Math.sin(yaw / 2), 0, Math.cos(yaw / 2)], r = smp.rootRotation;
  const rot = Float64Array.of(q[3]! * r[0]! + q[1]! * r[2]!, q[3]! * r[1]! + q[1]! * r[3]!, q[3]! * r[2]! - q[1]! * r[0]!, q[3]! * r[3]! - q[1]! * r[1]!);
  const p = smp.rootPosition, c = Math.cos(yaw), s = Math.sin(yaw);
  const st7 = new Float64Array(7 * rig.partCount);
  forwardKinematics(rig, smp.pose, [c * p[0]! + s * p[2]!, p[1]!, -s * p[0]! + c * p[2]!], rot, st7, 7);
  const st = new Float32Array(STATE_STRIDE * rig.partCount);
  for (let i = 0; i < rig.partCount; i++) for (let k = 0; k < 7; k++) st[STATE_STRIDE * i + k] = st7[7 * i + k]!;
  return st;
}
console.log('clip            dur  raise  slipH  slipF  ikErr clamp° rawLow@t      | play: pen   blendV playV (t part)   slipH  slipF');
for (const spec of BUILTIN_CLIPS) {
  if (only && !only.includes(spec.name)) continue;
  const { clip, stats } = buildClip(rig, spec);
  const smp = createGetUpSample(rig), st = new Float64Array(7 * rig.partCount);
  let low = Infinity, lowT = 0;
  for (let t = 0; t <= clip.duration; t += 0.05) {
    clip.sample(t, smp); forwardKinematics(rig, smp.pose, smp.rootPosition, smp.rootRotation, st, 7);
    for (let i = 0; i < rig.partCount; i++) { const y = partLowestY(rig, st, 7, i); if (y < low) { low = y; lowT = t; } }
  }
  for (const src of [clip, mirrorGetUpSource(rig, clip)]) {
    const player = new GetUpPlayer(rig, FLAT);
    const pl = player.placement; pl.source = src; pl.yaw = -0.4; pl.ox = 0; pl.oz = 0; pl.groundY = 0;
    player.begin(statesOf(src, -0.4));
    let vmax = 0, vt = 0, vp = '';
    const prev = new Float64Array(player.targets.length);
    let first = true, slipT = 0, lastSlip = 0;
    while (player.step(1 / 60)) {
      if (player.stats.slipHand > lastSlip) { lastSlip = player.stats.slipHand; slipT = player.t; }
      if (!first) for (let i = 0; i < rig.partCount; i++) { const o = 7 * i; const v = Math.hypot(player.targets[o]! - prev[o]!, player.targets[o + 1]! - prev[o + 1]!, player.targets[o + 2]! - prev[o + 2]!) * 60; if (v > vmax) { vmax = v; vt = player.t; vp = rig.partNames[i]!; } }
      prev.set(player.targets); first = false;
    }
    const ps = player.stats;
    console.log(`${src.name.padEnd(15)} ${clip.duration.toFixed(2)} ${stats.maxRaise.toFixed(3)} ${stats.maxSlipHand.toFixed(4)} ${stats.maxSlipFoot.toFixed(4)} ${stats.maxIkError.toFixed(3)} ${(stats.maxClamp * 57.3).toFixed(1).padStart(5)} ${low.toFixed(3)}@${lowT.toFixed(2)} | ${Math.max(ps.playPenetration, ps.blendPenetration).toFixed(4)} ${ps.blendMaxSpeed.toFixed(2)} ${ps.playMaxSpeed.toFixed(2)} (${vt.toFixed(2)} ${vp}) ${ps.slipHand.toFixed(4)}@${slipT.toFixed(2)} ${ps.slipFoot.toFixed(4)}`);
  }
}
