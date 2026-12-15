/**
 * External pose source: the animated mode's kinematic body follows a pose the HOST draws with its own skeleton and its
 * own animation system, instead of ragdom's clips. See docs/EXTERNAL-POSE-NOTES.md.
 *
 *   const src = createExternalPoseSource(character.rig, { clock: world });
 *   const anim = new AnimatedLocomotion(world, character, { source: src });
 *   anim.enable();
 *   per rendered frame (after the host animated its skeleton for the time it will draw):
 *     for each bone that stands for a ragdom part: src.setRotation('thigh_l', boneWorldQuat);
 *     src.setPelvisPosition(x, y, z);                 // the hips point (default), world, host coordinates
 *     src.commit(renderTime);                         // world.time clock (seconds)
 *   per physics step: world.step(); anim.update();    // the source predicts the pose to the step's end
 *
 * What the host pushes, per frame (any rate: 30, 60, 144 Hz, irregular):
 *  - world rotations of whichever rig parts it has, by part name or index (`setRotation`). A host bone's rest
 *    orientation need not match ragdom's: `boneRest` gives, per part or for all, the world rotation the host's bone has
 *    when the character stands in ragdom's rest pose at heading 0 (standing, arms hanging, facing +Z); the rest-relative
 *    rotation is W = Q_host · boneRest⁻¹ (a host whose bones rest turned 180° about Y passes that one quaternion).
 *    `boneRest: 'rig'` = the host passes ragdom's own part rotations (rig.partRestRotation included: what
 *    readStates / forwardKinematics give).
 *  - one world position of the pelvis (`setPelvisPosition`): by default the hips point (the midpoint of the two hip joint
 *    centres, where most skeletons put their root / hips bone); `pelvisAnchor: 'com'` for the pelvis centre of mass, or
 *    an offset (m, rest pose at heading 0) from the pelvis centre of mass to the host's point.
 *  - optionally the heading (`setHeading`, rad, 0 = +Z, + toward +X; default: the yaw of the pelvis' forward axis) and
 *    the feet's contact (`setFootContact`; default: a foot whose sole is within contactHeight of the lower sole).
 *  - `commit(time)` closes the frame. time = when the frame is drawn, on world.time's clock (a renderer that
 *    interpolates between physics steps passes its interpolated time).
 * Parts the host did not set in a frame are DERIVED (`derive` overrides, per part):
 *  - parts on the trunk chain (the parts from the pelvis up to the head) between two given chain parts: slerp of the
 *    rest-relative world rotations of the nearest given chain parts below and above, at the fraction of the chain
 *    joints between them (stock rig with pelvis, spine_upper, head given: spine_lumbar / spine_lower / spine_thoracic at
 *    1/4, 2/4, 3/4, neck = slerp(spine_upper, head, 1/2); a two-segment rig: spine_lower = slerp(pelvis, spine_upper, 1/2));
 *  - every other part (clavicles, a hand, a foot, the trunk above the last given chain part): the rest pose relative to
 *    its parent (W = W_parent: the joint at identity; the clavicles move with the chest).
 * Prediction: the physics step being prepared ends at clock.time + FIXED_DT. The pose is extrapolated there from the
 * newest frame and a reference frame at least minSpan older (first order: constant angular velocity per part about a
 * fixed world axis, constant pelvis velocity), at most maxPredict ahead; a host ahead of the physics clock is
 * interpolated back. Frames further apart than maxGap (a pause) are not differentiated, and a step more than maxGap after
 * the newest frame holds it (no extrapolation into a pause). `rebase(dx, dy, dz)`: the host moved its coordinate origin
 * (floating origin): the same physical point is now given at p − (dx, dy, dz); the history is kept in physics
 * coordinates, so nothing jumps. `teleport()` (or a pelvis jump faster than teleportSpeed): frames before the jump are
 * no longer differentiated against, the animated mode places the body at the new pose (GaitPoseSource.takeDiscontinuity)
 * and, until the host's second frame after the jump, the pelvis velocity from before the jump carries on (the jump
 * itself never becomes a velocity). An earlier commit time (a restart) carries no velocity.
 * Output (GaitSample): every joint from the derived / predicted pose (weight 1), an absolute `anchor` at the pelvis
 * (x, z, heading; ground y 0) with pelvisPosition = (0, pelvis y, 0), pelvisRotation in the heading frame, rootVelocity
 * and yawRate from the frames (heading frame), contact from the host or the sole heights. `plantFeet` (default false):
 * the animated mode then does no foot planting or leg IK (the body is the host's pose); true = ragdom plants the feet.
 * Allocation: nothing per part; arrays only at construction and when the set of parts the host gives changes. A few
 * tens of bytes per frame remain (doubles V8 boxes at call boundaries; measured, tests/behaviours/externalPose.test.ts).
 */
import { FIXED_DT } from '../../../../core/types.js';
import type { RigInfo } from '../../../../rig/types.js';
import { conjInto, normalizeAt } from '../../../quat.js';
import type { GaitPoseSource, GaitSample } from '../gaitSource.js';

/** How a part the host did not set is derived: slerp between two parts at t, a copy of a part's rotation, or the rest
 *  pose relative to its parent. Part names of the rig. */
export type DeriveRule =
  | { readonly between: readonly [string, string]; readonly t: number }
  | { readonly copy: string }
  | 'parent';

export interface ExternalPoseOptions {
  /** The physics clock (pass the World): the step being prepared ends at clock.time + FIXED_DT. */
  readonly clock: { readonly time: number };
  /** Plant feet and solve the legs (ragdom's foot locking) instead of taking the legs from the host. Default false. */
  readonly plantFeet?: boolean;
  /** The world rotation the host gives for a part when the body stands in ragdom's rest pose at heading 0: one
   *  quaternion for every part, per part name (others identity), or 'rig' (the host gives ragdom's own part rotations).
   *  Default identity (the host gives rest-relative rotations). */
  readonly boneRest?: ArrayLike<number> | 'rig' | Readonly<Record<string, ArrayLike<number>>>;
  /** Per part name, how it is derived when the host does not set it (overrides the default rules above). */
  readonly derive?: Readonly<Record<string, DeriveRule>>;
  /** What setPelvisPosition gives: 'hips' (default, midpoint of the hip joint centres), 'com' (the pelvis centre of
   *  mass), or an offset (m) from the pelvis centre of mass to the host's point in the rest pose at heading 0. */
  readonly pelvisAnchor?: 'hips' | 'com' | ArrayLike<number>;
  /** Furthest extrapolation (s) past the newest frame. Default 0.1. */
  readonly maxPredict?: number;
  /** Frames further apart (s) are not differentiated; a step this long after the newest frame holds it. Default 0.25. */
  readonly maxGap?: number;
  /** Shortest time (s) between the newest frame and the frame it is differentiated against (a 144 Hz host is
   *  differentiated over two frames, not one: less noise). Default 0.012. */
  readonly minSpan?: number;
  /** A pelvis moving faster than this (m/s) between two frames is a teleport. Default 25 (Infinity: off). */
  readonly teleportSpeed?: number;
  /** Without host contact flags: a foot whose lowest sole point is within this (m) of the other's is down. Default 0.03. */
  readonly contactHeight?: number;
}

export interface ExternalPoseSource extends GaitPoseSource {
  readonly rig: RigInfo;
  readonly plantFeet: boolean;
  /** World rotation (host convention, see boneRest) of a part for the frame being built. */
  setRotation(part: number | string, q: ArrayLike<number>, offset?: number): void;
  /** World position (host coordinates) of the pelvis point (see pelvisAnchor) for the frame being built. */
  setPelvisPosition(x: number, y: number, z: number): void;
  /** Heading (rad) for the frame being built (default: the pelvis' yaw). */
  setHeading(heading: number): void;
  /** Feet down (1) or not (0) for the frame being built (default: from the sole heights). */
  setFootContact(left: number, right: number): void;
  /** Close the frame drawn at `time` (world.time clock, s). A frame at the newest frame's time replaces it; an earlier
   *  time restarts the history (as teleport()). */
  commit(time: number): void;
  /** The host moved its origin: a point given at p before is given at p − (dx, dy, dz) from now on. */
  rebase(dx: number, dy: number, dz: number): void;
  /** The next committed frame is a jump: no velocity across it, the body is placed there. */
  teleport(): void;
  /** Frames committed so far. */
  readonly frames: number;
  /** Last sample: [0] prediction horizon used (s), [1] span differentiated over (s; 0 = held), [2] frames in history,
   *  [3] 1 when held (no reference frame or a pause). */
  readonly info: Float64Array;
}

/** History length (frames). */
const CAP = 16;

export function createExternalPoseSource(rig: RigInfo, options: ExternalPoseOptions): ExternalPoseSource {
  const P = rig.partCount, J = rig.jointCount, clock = options.clock;
  const maxPredict = options.maxPredict ?? 0.1, maxGap = options.maxGap ?? 0.25, minSpan = options.minSpan ?? 0.012;
  const teleportSpeed = options.teleportSpeed ?? 25, contactHeight = options.contactHeight ?? 0.03;
  const plantFeet = options.plantFeet ?? false;
  const rr = rig.partRestRotation, rp = rig.partRestPosition, pel = rig.pelvis;

  // ---- rest mapping: inverse bone rest per part ----
  const restInv = new Float64Array(4 * P);
  for (let i = 0; i < P; i++) restInv[4 * i + 3] = 1;
  const br = options.boneRest;
  const setInv = (i: number, q: ArrayLike<number>, o: number): void => {
    conjInto(restInv, 4 * i, q, o); normalizeAt(restInv, 4 * i);
  };
  if (br === 'rig') for (let i = 0; i < P; i++) setInv(i, rr, 4 * i);
  else if (br !== undefined && typeof (br as ArrayLike<number>).length === 'number') for (let i = 0; i < P; i++) setInv(i, br as ArrayLike<number>, 0);
  else if (br !== undefined) {
    for (const [name, q] of Object.entries(br as Record<string, ArrayLike<number>>)) {
      const i = rig.partIndex(name);
      if (i < 0) throw new Error(`createExternalPoseSource: boneRest names an unknown part '${name}'`);
      setInv(i, q, 0);
    }
  }
  // ---- pelvis anchor offset (rest, world) from the pelvis COM to the host's point ----
  const anchorOff = new Float64Array(3);
  const pa = options.pelvisAnchor ?? 'hips';
  if (pa === 'hips') {
    let n = 0;
    for (const d of rig.def.parts) {
      if (d.parent !== rig.partNames[pel] || !d.joint || (d.region !== 'leg_l' && d.region !== 'leg_r')) continue;
      for (let k = 0; k < 3; k++) anchorOff[k] = anchorOff[k]! + d.joint.anchor[k]!;
      n++;
    }
    if (n > 0) for (let k = 0; k < 3; k++) anchorOff[k] = anchorOff[k]! / n - rp[3 * pel + k]!;
  } else if (pa !== 'com') for (let k = 0; k < 3; k++) anchorOff[k] = pa[k]!;

  // ---- trunk chain (pelvis .. head) and user rules ----
  const chain: number[] = [];
  for (let i = rig.head; i >= 0; i = rig.partParent[i]!) chain.unshift(i);
  const chainPos = new Int32Array(P).fill(-1);
  chain.forEach((i, k) => { chainPos[i] = k; });
  const userKind = new Int8Array(P), userA = new Int32Array(P), userB = new Int32Array(P), userT = new Float64Array(P);
  const pi = (n: string): number => { const i = rig.partIndex(n); if (i < 0) throw new Error(`createExternalPoseSource: unknown part '${n}'`); return i; };
  for (const [name, r] of Object.entries(options.derive ?? {})) {
    const i = pi(name);
    if (r === 'parent') userKind[i] = 1;
    else if ('copy' in r) { userKind[i] = 3; userA[i] = pi(r.copy); }
    else { userKind[i] = 2; userA[i] = pi(r.between[0]); userB[i] = pi(r.between[1]); userT[i] = r.t; }
  }
  // resolved rules for the current set of given parts: kind 0 given, 1 parent, 2 between, 3 copy; and an order
  const kind = new Int8Array(P), ra = new Int32Array(P), rb = new Int32Array(P), rt = new Float64Array(P);
  const order = new Int32Array(P);
  const given = new Uint8Array(P), ruleGiven = new Uint8Array(P);
  let ruled = false;
  const resolveRules = (): void => {
    // only when the set of given parts changes (allocates then)
    let same = ruled;
    for (let i = 0; i < P && same; i++) if (given[i] !== ruleGiven[i]) same = false;
    if (same) return;
    ruled = true;
    ruleGiven.set(given);
    for (let i = 0; i < P; i++) {
      if (given[i]) { kind[i] = 0; continue; }
      if (userKind[i] !== 0) { kind[i] = userKind[i]!; ra[i] = userA[i]!; rb[i] = userB[i]!; rt[i] = userT[i]!; continue; }
      const c = chainPos[i]!;
      kind[i] = 1;
      if (c <= 0) continue;
      let lo = -1, hi = -1;
      for (let k = c - 1; k >= 0; k--) if (given[chain[k]!]) { lo = k; break; }
      for (let k = c + 1; k < chain.length; k++) if (given[chain[k]!]) { hi = k; break; }
      if (lo >= 0 && hi >= 0) { kind[i] = 2; ra[i] = chain[lo]!; rb[i] = chain[hi]!; rt[i] = (c - lo) / (hi - lo); }
    }
    // evaluation order: a part after the parts its rule reads (parents precede children in the rig)
    const done = new Uint8Array(P);
    let n = 0;
    for (let pass = 0; pass <= P && n < P; pass++) {
      for (let i = 0; i < P; i++) {
        if (done[i]) continue;
        const k = kind[i]!, par = rig.partParent[i]!;
        const ready = k === 0 || (k === 1 && (par < 0 || done[par])) || (k === 3 && done[ra[i]!]) || (k === 2 && done[ra[i]!] && done[rb[i]!]);
        if (ready) { done[i] = 1; order[n++] = i; }
      }
    }
    if (n < P) throw new Error('createExternalPoseSource: derive rules form a cycle');
  };

  // ---- the frame being built ----
  const curQ = new Float64Array(4 * P), inQ = new Float64Array(4);
  // scalars written per frame / sample live in typed arrays (a double in a closure variable is a heap number per write)
  // cur: [0..2] pelvis point (NaN = not set), [3] heading, [4] contact left, [5] contact right
  const cur = Float64Array.of(Number.NaN, Number.NaN, Number.NaN, Number.NaN, Number.NaN, Number.NaN);
  // ---- history (ring of CAP frames, physics coordinates) ----
  const hT = new Float64Array(CAP), hW = new Float64Array(CAP * 4 * P), hP = new Float64Array(CAP * 3), hH = new Float64Array(CAP);
  const hC = new Float64Array(CAP * 2), hE = new Int32Array(CAP);
  // ints: [0] newest slot (-1 none), [1] frames in the ring, [2] epoch, [3] frames committed, [4] jump pending (teleport()),
  // [5] jump to report (takeDiscontinuity)
  const st = Int32Array.of(-1, 0, 0, 0, 0, 0);
  const origin = new Float64Array(3);
  // velocity carried over a teleport (world, m/s): the host's motion before the jump, used until the new epoch has a
  // second frame (a restart, time going back, carries none)
  const jv = new Float64Array(3);
  // ---- sample scratch ----
  const W = new Float64Array(4 * P), PP = new Float64Array(3), qh = Float64Array.of(0, 0, 0, 1), t4 = new Float64Array(4), u4 = new Float64Array(4);
  const v3 = new Float64Array(3), w3 = new Float64Array(3), sc = new Float64Array(8), tA = new Float64Array(1);
  const info = new Float64Array(4);
  // contact heuristic: positions of pelvis → thigh → shin → foot from W (rest-relative FK), the sole corners at rest
  const legs = [footChain(rig, rig.footL), footChain(rig, rig.footR)];
  const fpos = new Float64Array(3 * P);

  const src: ExternalPoseSource = {
    rig, plantFeet, info,
    get frames() { return st[3]!; },
    setRotation(part, q, offset = 0) {
      const i = typeof part === 'number' ? part : rig.partIndex(part);
      if (i < 0 || i >= P) throw new Error(`ExternalPoseSource.setRotation: unknown part ${String(part)}`);
      inQ[0] = q[offset]!; inQ[1] = q[offset + 1]!; inQ[2] = q[offset + 2]!; inQ[3] = q[offset + 3]!;
      mul64(curQ, 4 * i, inQ, 0, restInv, 4 * i);
      norm64(curQ, 4 * i);
      given[i] = 1;
    },
    setPelvisPosition(x, y, z) { cur[0] = x + origin[0]!; cur[1] = y + origin[1]!; cur[2] = z + origin[2]!; },
    setHeading(h) { cur[3] = h; },
    setFootContact(l, r) { cur[4] = l; cur[5] = r; },
    rebase(dx, dy, dz) { origin[0] = origin[0]! + dx; origin[1] = origin[1]! + dy; origin[2] = origin[2]! + dz; },
    teleport() { st[4] = 1; },
    commit(time) {
      if (!given[pel]) throw new Error('ExternalPoseSource.commit: the pelvis rotation was not set in this frame');
      resolveRules();
      // derive the parts the host did not set
      for (let n = 0; n < P; n++) {
        const i = order[n]!, k = kind[i]!;
        if (k === 1) {
          const par = rig.partParent[i]!;
          for (let c = 0; c < 4; c++) curQ[4 * i + c] = par < 0 ? (c === 3 ? 1 : 0) : curQ[4 * par + c]!;
        } else if (k === 3) for (let c = 0; c < 4; c++) curQ[4 * i + c] = curQ[4 * ra[i]! + c]!;
        else if (k === 2) slerp64(curQ, 4 * i, curQ, 4 * ra[i]!, curQ, 4 * rb[i]!, rt, i);
      }
      const head = st[0]!, count = st[1]!;
      // pelvis centre of mass = host point − W_pelvis · offset
      if (!(cur[0]! === cur[0]!)) {
        if (count > 0) { const o = 3 * head; cur[0] = hP[o]!; cur[1] = hP[o + 1]!; cur[2] = hP[o + 2]!; }
        else throw new Error('ExternalPoseSource.commit: no pelvis position given yet');
      } else {
        rot64(v3, 0, curQ, 4 * pel, anchorOff, 0);
        cur[0] = cur[0]! - v3[0]!; cur[1] = cur[1]! - v3[1]!; cur[2] = cur[2]! - v3[2]!;
      }
      let slot: number;
      if (count > 0 && st[4] === 0 && time === hT[head]!) slot = head; // a re-commit replaces the newest frame
      else {
        let jump = st[4] === 1 || (count > 0 && time < hT[head]!);
        if (!jump && count > 0 && hE[head] === st[2]) {
          const o = 3 * head, dt = time - hT[head]!;
          const dx = cur[0]! - hP[o]!, dy = cur[1]! - hP[o + 1]!, dz = cur[2]! - hP[o + 2]!, lim = teleportSpeed * (dt > FIXED_DT ? dt : FIXED_DT);
          if (dx * dx + dy * dy + dz * dz > lim * lim) jump = true;
        }
        if (jump && count > 0) {
          jv.fill(0);
          if (time > hT[head]!) {
            for (let k = 1; k < count; k++) {
              const f = (head - k + CAP) % CAP, span = hT[head]! - hT[f]!;
              if (hE[f] !== hE[head] || span > maxGap) break;
              if (span >= minSpan) { for (let c = 0; c < 3; c++) jv[c] = (hP[3 * head + c]! - hP[3 * f + c]!) / span; break; }
            }
          }
          st[2] = st[2]! + 1; st[5] = 1;
        }
        st[4] = 0;
        slot = (head + 1) % CAP;
        st[0] = slot;
        if (count < CAP) st[1] = count + 1;
      }
      hT[slot] = time; hE[slot] = st[2]!; hH[slot] = cur[3]!;
      for (let k = 0, o = slot * 4 * P; k < 4 * P; k++) hW[o + k] = curQ[k]!;
      hP[3 * slot] = cur[0]!; hP[3 * slot + 1] = cur[1]!; hP[3 * slot + 2] = cur[2]!;
      hC[2 * slot] = cur[4]!; hC[2 * slot + 1] = cur[5]!;
      st[3] = st[3]! + 1;
      given.fill(0);
      cur.fill(Number.NaN);
    },
    takeDiscontinuity() { const j = st[5] === 1; st[5] = 0; return j; },
    sample(_time: number, out: GaitSample) {
      const pp = out.pelvisPosition, an = out.anchor, count = st[1]!;
      out.weight.fill(1);
      out.phase = 0;
      if (count === 0) {
        // nothing pushed yet: the rest pose; no anchor (the root stays where the animated mode put it), feet down
        for (let j = 0; j < J; j++) { const o = 4 * j; out.pose[o] = 0; out.pose[o + 1] = 0; out.pose[o + 2] = 0; out.pose[o + 3] = 1; }
        for (let c = 0; c < 4; c++) out.pelvisRotation[c] = rr[4 * pel + c]!;
        if (pp) pp.fill(Number.NaN);
        if (an) an.fill(Number.NaN);
        out.rootVelocity.fill(0);
        out.yawRate = 0; out.contact[0] = 1; out.contact[1] = 1;
        info[0] = 0; info[1] = 0; info[2] = 0; info[3] = 1;
        return;
      }
      const n = st[0]!;
      // sc: [0] horizon, [1] span, [2] slerp parameter s, [3] heading, [4] yaw rate
      sc[0] = clock.time + FIXED_DT - hT[n]!;
      // reference frame: the newest one at least minSpan older, same epoch, within maxGap
      let m = -1;
      for (let k = 1; k < count; k++) {
        const f = (n - k + CAP) % CAP;
        if (hE[f] !== hE[n]) break;
        const span = hT[n]! - hT[f]!;
        if (span > maxGap) break;
        if (span >= minSpan) { m = f; break; }
      }
      const hold = m < 0 || sc[0]! > maxGap;
      // the first frame after a teleport: no span to differentiate yet; carry the velocity from before the jump
      const carry = m < 0 && sc[0]! <= maxGap && hE[n] === st[2] && hE[n]! > 0 && (count < 2 || hE[(n - 1 + CAP) % CAP] !== hE[n]);
      sc[1] = 0; sc[2] = 1;
      if (!hold) {
        sc[1] = hT[n]! - hT[m]!;
        if (sc[0]! > maxPredict) sc[0] = maxPredict;
        if (sc[0]! < -sc[1]!) sc[0] = -sc[1]!;
        sc[2] = 1 + sc[0]! / sc[1]!;
      } else sc[0] = 0;
      info[0] = sc[0]!; info[1] = sc[1]!; info[2] = count; info[3] = hold ? 1 : 0;
      const on = n * 4 * P;
      if (hold) {
        for (let k = 0; k < 4 * P; k++) W[k] = hW[on + k]!;
        PP[0] = hP[3 * n]!; PP[1] = hP[3 * n + 1]!; PP[2] = hP[3 * n + 2]!;
        if (carry) {
          sc[0] = clock.time + FIXED_DT - hT[n]!;
          if (sc[0]! > maxPredict) sc[0] = maxPredict;
          if (sc[0]! < 0) sc[0] = 0;
          info[0] = sc[0]!;
          PP[0] = PP[0]! + jv[0]! * sc[0]!; PP[1] = PP[1]! + jv[1]! * sc[0]!; PP[2] = PP[2]! + jv[2]! * sc[0]!;
        }
      }
      else {
        const om = m * 4 * P;
        tA[0] = sc[2]!;
        for (let i = 0; i < P; i++) slerp64(W, 4 * i, hW, om + 4 * i, hW, on + 4 * i, tA, 0);
        for (let k = 0; k < 3; k++) PP[k] = hP[3 * m + k]! + (hP[3 * n + k]! - hP[3 * m + k]!) * sc[2]!;
      }
      // heading: the host's (extrapolated) or the predicted pelvis' yaw; its rate
      // (results go to sc slots: a double returned from a call V8 does not inline is a heap number)
      const hostHead = hH[n]! === hH[n]!;
      if (hostHead) sc[3] = hH[n]!; else yawInto(sc, 3, hW, on + 4 * pel);
      sc[4] = 0;
      if (!hold) {
        if (hH[m]! === hH[m]!) sc[7] = hH[m]!; else yawInto(sc, 7, hW, m * 4 * P + 4 * pel);
        sc[4] = sc[3]! - sc[7]!;
        wrapAt(sc, 4);
        sc[4] = sc[4]! / sc[1]!;
      }
      if (!hostHead) yawInto(sc, 3, W, 4 * pel);
      else if (!hold) { sc[3] = sc[3]! + sc[4]! * sc[0]!; wrapAt(sc, 3); }
      qh[1] = Math.sin(0.5 * sc[3]!); qh[3] = Math.cos(0.5 * sc[3]!);
      // joint deltas D_j = W_parent⁻¹ · W_child
      for (let j = 0; j < J; j++) {
        const c = rig.jointChild[j]!, p = rig.partParent[c]!;
        conjMul64(t4, W, 4 * p, W, 4 * c);
        norm64(t4, 0);
        const o = 4 * j;
        if (t4[3]! < 0) { out.pose[o] = -t4[0]!; out.pose[o + 1] = -t4[1]!; out.pose[o + 2] = -t4[2]!; out.pose[o + 3] = -t4[3]!; }
        else { out.pose[o] = t4[0]!; out.pose[o + 1] = t4[1]!; out.pose[o + 2] = t4[2]!; out.pose[o + 3] = t4[3]!; }
      }
      // pelvis rotation in the heading frame: R(h)⁻¹ · W_pelvis · R0_pelvis
      mul64(u4, 0, W, 4 * pel, rr64, 4 * pel);
      conjMul64(t4, qh, 0, u4, 0);
      norm64(t4, 0);
      for (let c = 0; c < 4; c++) out.pelvisRotation[c] = t4[c]!;
      if (an) { an[0] = PP[0]!; an[1] = 0; an[2] = PP[2]!; an[3] = sc[3]!; }
      if (pp) { pp[0] = 0; pp[1] = PP[1]!; pp[2] = 0; }
      // root velocity (world → heading frame) and yaw rate
      if (hold) { if (carry) { v3[0] = jv[0]!; v3[2] = jv[2]!; } else v3.fill(0); }
      else for (let k = 0; k < 3; k++) v3[k] = (hP[3 * n + k]! - hP[3 * m + k]!) / sc[1]!;
      v3[1] = 0;
      conjInto64(t4, qh);
      rot64(w3, 0, t4, 0, v3, 0);
      out.rootVelocity[0] = w3[0]!; out.rootVelocity[1] = 0; out.rootVelocity[2] = w3[2]!;
      out.yawRate = sc[4]!;
      // contact: the host's flags, else the sole heights of the predicted pose
      const cl = hC[2 * n]!, cr = hC[2 * n + 1]!;
      if (cl === cl && cr === cr) { out.contact[0] = cl; out.contact[1] = cr; }
      else {
        soleLow(legs[0]!, W, fpos, v3, w3, sc, 5); soleLow(legs[1]!, W, fpos, v3, w3, sc, 6);
        const lo = Math.min(sc[5]!, sc[6]!);
        out.contact[0] = sc[5]! - lo < contactHeight ? 1 : 0; out.contact[1] = sc[6]! - lo < contactHeight ? 1 : 0;
      }
    },
  };
  const rr64 = Float64Array.from(rr);
  return src;
}

/** A leg for the contact heuristic: the parts from the pelvis down to the foot, the rest joint anchors and positions, and
 *  the foot's four sole corners at rest relative to its centre of mass (R0_foot · (±hx, −hy, ±hz)). */
interface FootChain { readonly parts: Int32Array; readonly anchor: Float64Array; readonly pos: Float64Array; readonly corners: Float64Array }

function footChain(rig: RigInfo, foot: number): FootChain {
  const ps: number[] = [];
  for (let i = foot; i >= 0; i = rig.partParent[i]!) ps.unshift(i);
  const anchor = new Float64Array(3 * ps.length), pos = new Float64Array(3 * ps.length);
  ps.forEach((p, k) => {
    for (let c = 0; c < 3; c++) pos[3 * k + c] = rig.partRestPosition[3 * p + c]!;
    const jd = rig.def.parts[p]!.joint;
    if (jd) for (let c = 0; c < 3; c++) anchor[3 * k + c] = jd.anchor[c]!;
  });
  const sh = rig.def.parts[foot]!.shape;
  const hx = sh.kind === 'box' ? sh.halfExtents[0] : 0.04, hz = sh.kind === 'box' ? sh.halfExtents[2] : 0.1;
  const hy = sh.kind === 'box' ? sh.halfExtents[1] : sh.kind === 'capsule' ? sh.halfHeight + sh.radius : sh.kind === 'sphere' ? sh.radius : 0;
  const corners = new Float64Array(12), r0 = Float64Array.from(rig.partRestRotation.subarray(4 * foot, 4 * foot + 4)), v = new Float64Array(3);
  for (let c = 0; c < 4; c++) {
    v[0] = (c & 1 ? -1 : 1) * hx; v[1] = -hy; v[2] = (c & 2 ? -1 : 1) * hz;
    rot64(corners, 3 * c, r0, 0, v, 0);
  }
  return { parts: Int32Array.from(ps), anchor, pos, corners };
}

/** Lowest sole corner (y, relative to the pelvis; into out[oi]) of a leg posed by rest-relative rotations W:
 *  x_child = x_parent + W_parent · (a0 − x0_parent) + W_child · (x0_child − a0). */
function soleLow(L: FootChain, W: Float64Array, x: Float64Array, v: Float64Array, w: Float64Array, out: Float64Array, oi: number): void {
  const ps = L.parts, a = L.anchor, p0 = L.pos;
  x[0] = 0; x[1] = 0; x[2] = 0;
  for (let k = 1; k < ps.length; k++) {
    const pp = ps[k - 1]!, pc = ps[k]!;
    for (let c = 0; c < 3; c++) v[c] = a[3 * k + c]! - p0[3 * (k - 1) + c]!;
    rot64(w, 0, W, 4 * pp, v, 0);
    for (let c = 0; c < 3; c++) x[3 * k + c] = x[3 * (k - 1) + c]! + w[c]!;
    for (let c = 0; c < 3; c++) v[c] = p0[3 * k + c]! - a[3 * k + c]!;
    rot64(w, 0, W, 4 * pc, v, 0);
    for (let c = 0; c < 3; c++) x[3 * k + c] = x[3 * k + c]! + w[c]!;
  }
  const f = ps[ps.length - 1]!, o = 3 * (ps.length - 1);
  out[oi] = Infinity;
  for (let c = 0; c < 4; c++) {
    rot64(w, 0, W, 4 * f, L.corners, 3 * c);
    const y = x[o + 1]! + w[1]!;
    if (y < out[oi]!) out[oi] = y;
  }
}

// ---- monomorphic Float64Array quaternion kernels (quat.ts's generic ones box doubles once their call sites see several
// array types; see qtyped.ts) ----

function mul64(out: Float64Array, o: number, a: Float64Array, ai: number, b: Float64Array, bi: number): void {
  const ax = a[ai]!, ay = a[ai + 1]!, az = a[ai + 2]!, aw = a[ai + 3]!;
  const bx = b[bi]!, by = b[bi + 1]!, bz = b[bi + 2]!, bw = b[bi + 3]!;
  out[o] = aw * bx + ax * bw + ay * bz - az * by;
  out[o + 1] = aw * by - ax * bz + ay * bw + az * bx;
  out[o + 2] = aw * bz + ax * by - ay * bx + az * bw;
  out[o + 3] = aw * bw - ax * bx - ay * by - az * bz;
}

/** out[0..3] = conj(a[ai]) · b[bi]. */
function conjMul64(out: Float64Array, a: Float64Array, ai: number, b: Float64Array, bi: number): void {
  const ax = -a[ai]!, ay = -a[ai + 1]!, az = -a[ai + 2]!, aw = a[ai + 3]!;
  const bx = b[bi]!, by = b[bi + 1]!, bz = b[bi + 2]!, bw = b[bi + 3]!;
  out[0] = aw * bx + ax * bw + ay * bz - az * by;
  out[1] = aw * by - ax * bz + ay * bw + az * bx;
  out[2] = aw * bz + ax * by - ay * bx + az * bw;
  out[3] = aw * bw - ax * bx - ay * by - az * bz;
}

function conjInto64(out: Float64Array, a: Float64Array): void { out[0] = -a[0]!; out[1] = -a[1]!; out[2] = -a[2]!; out[3] = a[3]!; }

function norm64(q: Float64Array, o: number): void {
  const x = q[o]!, y = q[o + 1]!, z = q[o + 2]!, w = q[o + 3]!;
  const l = Math.sqrt(x * x + y * y + z * z + w * w);
  if (l > 1e-12) { q[o] = x / l; q[o + 1] = y / l; q[o + 2] = z / l; q[o + 3] = w / l; } else { q[o] = 0; q[o + 1] = 0; q[o + 2] = 0; q[o + 3] = 1; }
}

function rot64(out: Float64Array, o: number, q: Float64Array, qi: number, v: Float64Array, vi: number): void {
  const qx = q[qi]!, qy = q[qi + 1]!, qz = q[qi + 2]!, qw = q[qi + 3]!;
  const vx = v[vi]!, vy = v[vi + 1]!, vz = v[vi + 2]!;
  const tx = 2 * (qy * vz - qz * vy), ty = 2 * (qz * vx - qx * vz), tz = 2 * (qx * vy - qy * vx);
  out[o] = vx + qw * tx + (qy * tz - qz * ty);
  out[o + 1] = vy + qw * ty + (qz * tx - qx * tz);
  out[o + 2] = vz + qw * tz + (qx * ty - qy * tx);
}

/** out[o] = slerp(a[ai], b[bi], t) with t = tArr[ti] (not clamped: t > 1 extrapolates along the same great circle). */
function slerp64(out: Float64Array, o: number, a: Float64Array, ai: number, b: Float64Array, bi: number, tArr: Float64Array, ti: number): void {
  const t = tArr[ti]!;
  const ax = a[ai]!, ay = a[ai + 1]!, az = a[ai + 2]!, aw = a[ai + 3]!;
  let bx = b[bi]!, by = b[bi + 1]!, bz = b[bi + 2]!, bw = b[bi + 3]!;
  let dot = ax * bx + ay * by + az * bz + aw * bw;
  if (dot < 0) { bx = -bx; by = -by; bz = -bz; bw = -bw; dot = -dot; }
  let wa = 1 - t, wb = t;
  if (dot < 0.9995) {
    const th = Math.acos(dot > 1 ? 1 : dot), s = Math.sin(th);
    wa = Math.sin((1 - t) * th) / s; wb = Math.sin(t * th) / s;
  }
  let x = wa * ax + wb * bx, y = wa * ay + wb * by, z = wa * az + wb * bz, w = wa * aw + wb * bw;
  const l = Math.sqrt(x * x + y * y + z * z + w * w);
  if (l > 1e-12) { x /= l; y /= l; z /= l; w /= l; } else { x = 0; y = 0; z = 0; w = 1; }
  out[o] = x; out[o + 1] = y; out[o + 2] = z; out[o + 3] = w;
}

/** out[k] = yaw (rad, 0 = +Z, + toward +X) of the forward axis of q[o]. */
function yawInto(out: Float64Array, k: number, q: Float64Array, o: number): void {
  const x = q[o]!, y = q[o + 1]!, z = q[o + 2]!, w = q[o + 3]!;
  out[k] = Math.atan2(2 * (x * z + w * y), 1 - 2 * (x * x + y * y));
}

/** a[k] wrapped to [−π, π). */
function wrapAt(a: Float64Array, k: number): void { const v = a[k]!; a[k] = v - 2 * Math.PI * Math.floor((v + Math.PI) / (2 * Math.PI)); }
