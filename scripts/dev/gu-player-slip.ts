/** Dev: get-up player hand slip (mm/frame) / max kinematic part speed (m/s) of every library clip from its own start pose, both bodies (as getupClips.test). */
import v8 from 'node:v8';
import { HUMANOID } from '../../src/rig/humanoid.js';
import { createRigInfo } from '../../src/rig/rigInfo.js';
import { createHumanoid } from '../../src/rig/variants.js';
import type { RigInfo } from '../../src/rig/types.js';
import { buildClip } from '../../src/behaviours/library/getup/author.js';
import { BUILTIN_CLIPS } from '../../src/behaviours/library/getup/clips.js';
import { createGetUpSample, CONTACT_FOOT_L, CONTACT_FOOT_R, CONTACT_HAND_L, CONTACT_HAND_R, mirrorGetUpSource } from '../../src/behaviours/library/getup/clip.js';
import { baseClipName, builtinLibrary, GetUpSelector, varyOrder } from '../../src/behaviours/library/getup/select.js';
import { rigDims } from '../../src/behaviours/library/getup/author.js';
import { GetUpPlayer } from '../../src/behaviours/library/getup/player.js';
import { forwardKinematics } from '../../src/behaviours/kinematics.js';
import { partLowestY } from '../../src/behaviours/library/getup/geom.js';
import { STATE_STRIDE } from '../../src/core/types.js';
import type { QueryHit } from '../../src/backend/types.js';

/** Bound on the median bytes per step of a whole get-up playback (see the allocation test). */
const ALLOC_BOUND = 1024;

const RIGS: [string, RigInfo][] = [['19 parts', createRigInfo(HUMANOID)], ['21 parts', createRigInfo(createHumanoid({ spineSegments: 4 }))]];

/** A flat ground at y = 0 for the player's rays. */
const FLAT = {
  raycast(o: readonly number[], d: readonly number[], max: number, out: QueryHit): boolean {
    if (d[1]! >= 0) return false;
    const t = o[1]! / -d[1]!;
    if (t > max) return false;
    out.point[0] = o[0]! + t * d[0]!; out.point[1] = 0; out.point[2] = o[2]! + t * d[2]!;
    out.normal[0] = 0; out.normal[1] = 1; out.normal[2] = 0; out.distance = t;
    return true;
  },
};

/** Part states (STATE_STRIDE) of a clip's sample at t, placed at the origin. */
function statesOf(rig: RigInfo, src: ReturnType<typeof builtinLibrary>[number], t: number, yaw = 0, ox = 0, oz = 0): Float32Array {
  const smp = createGetUpSample(rig);
  src.sample(t, smp);
  const q = Float64Array.of(0, Math.sin(yaw / 2), 0, Math.cos(yaw / 2));
  const r = smp.rootRotation;
  const rot = Float64Array.of(
    q[3]! * r[0]! + q[0]! * r[3]! + q[1]! * r[2]! - q[2]! * r[1]!, q[3]! * r[1]! - q[0]! * r[2]! + q[1]! * r[3]! + q[2]! * r[0]!,
    q[3]! * r[2]! + q[0]! * r[1]! - q[1]! * r[0]! + q[2]! * r[3]!, q[3]! * r[3]! - q[0]! * r[0]! - q[1]! * r[1]! - q[2]! * r[2]!,
  );
  const p = smp.rootPosition, c = Math.cos(yaw), s = Math.sin(yaw);
  const pos = Float64Array.of(ox + c * p[0]! + s * p[2]!, p[1]!, oz - s * p[0]! + c * p[2]!);
  const st7 = new Float64Array(7 * rig.partCount);
  forwardKinematics(rig, smp.pose, pos, rot, st7, 7);
  const st = new Float32Array(STATE_STRIDE * rig.partCount);
  for (let i = 0; i < rig.partCount; i++) for (let k = 0; k < 7; k++) st[STATE_STRIDE * i + k] = st7[7 * i + k]!;
  return st;
}

for (const [label, rig] of RIGS) {
  const row: string[] = [];
  for (const src of builtinLibrary(rig)) {
    const player = new GetUpPlayer(rig, FLAT);
    const st = statesOf(rig, src, 0, -0.4, 0, 0);
    const pl = player.placement;
    pl.source = src; pl.yaw = -0.4; pl.ox = 0; pl.oz = 0; pl.groundY = 0;
    player.begin(st);
    while (player.step(1 / 60));
    row.push(`${src.name} ${(1000 * player.stats.slipHand).toFixed(2)}/${Math.max(player.stats.playMaxSpeed, player.stats.blendMaxSpeed).toFixed(2)}`);
  }
  console.log(label, row.join(' '));
}
