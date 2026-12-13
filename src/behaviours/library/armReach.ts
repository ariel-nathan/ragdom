/**
 * armReach — reach one or both hands to a target and hold it there: a world
 * point, or a point on one of the character's own parts (`part` + offset), the
 * core of reaching for a wound (hand to chest / abdomen / thigh / head /
 * opposite arm, pressing on it).
 *
 * Region: arm_l and/or arm_r (only the reaching arm's joints get weight).
 * Recommended priority: PRIORITY.upperBody (10)..upperBodyHigh (20).
 *
 * How it works:
 *  - Hand choice ('auto'): the hand on the target's side of the chest midline;
 *    a target on one arm is reached by the other hand; near the midline, the
 *    hand that is closer. 'both' sends both hands, side by side on the surface.
 *  - Path: planned in the chest's rest space (bodyFrame.ts), so it rides along
 *    with body sway. From the current hand position, via a waypoint `approach`
 *    metres off the surface along its normal (part targets), plus a waypoint in
 *    front of the torso when the straight line would pass through the torso or
 *    head, to the target. The hand moves along it with a minimum-jerk profile
 *    whose peak speed is `speed` (bell-shaped velocity, like human reaching).
 *    The path end follows the live target (moving body parts, setParams).
 *  - Arm joints come from solveArmIK every step (ik/arm.ts), palm facing the
 *    surface for part targets. A closed-loop correction (integral of the
 *    measured hand error once the hand is near the end, `correction` 1/s,
 *    bounded to 6 cm, frozen and leaking while the hand is more than 7 cm from its own command, i.e. blocked) removes the static sag of the position-controlled arm;
 *    for pressing targets the component along the surface normal is excluded so
 *    it does not wind up against the body.
 *  - Contact press: the hand target is set `press` × 3 cm inside the surface;
 *    the muscles push the hand onto the part (self-collision stops it on the
 *    surface). The resulting push is bounded by stiffness × that depth.
 * Events: 'reached' {hand, distance} once the hand point is within `tolerance`
 * of the contact point for 0.1 s; 'unreachable' {hand, residual} if the IK
 * cannot get within 4 cm (joint limits / out of reach) for 0.3 s after the
 * planned arrival (the arm then stays as close as it can get); 'lost'
 * {hand, distance} when a reached hand is pulled away to more than 3 ×
 * tolerance. With `finishOnReach` the behaviour succeeds on reaching (hands go
 * back as the layer fades out); otherwise it holds until stopped.
 * Live params (setParams): changing target / part / hand / approach replans from the
 * current hand positions; moving the point or offset just moves the end of the
 * current path (so a target updated every frame is tracked smoothly). The elbow
 * swivel picked by the IK (limits, keeping the arm out of the trunk) is low-passed
 * (0.25 s) so the elbow never flips between solution branches.
 */
import { HUMANOID } from '../../rig/humanoid.js';
import type { RigInfo } from '../../rig/types.js';
import { partPointToWorld, partRestDirToWorld, partRestToWorld, worldDirToPartRest, worldToPartRest } from '../bodyFrame.js';
import { armChain, createArmIKResult, handPoint, solveArmIKInto, type ArmIKOptions } from '../ik/arm.js';
import { defineBehaviour } from '../params.js';
import { TONE_MAX, type BehaviourContext } from '../types.js';
import { DEG, rateLimitJoint } from './upperBody.js';

const PART_NAMES = HUMANOID.parts.map((p) => p.name);
const HAND_RADIUS = 0.035;

/** Torso + head keep-out in chest rest space (character at rest at the origin), inflated by the hand radius. */
function insideKeepOut(x: number, y: number, z: number): boolean {
  const m = HAND_RADIUS + 0.015;
  if (x > -0.17 - m && x < 0.17 + m && y > 0.9 && y < 1.52 && z > -0.13 - m && z < 0.13 + m) return true;
  const dy = y - 1.68;
  return x * x + dy * dy + z * z < (0.1 + m) * (0.1 + m);
}


export const armReach = defineBehaviour({
  id: 'armReach',
  doc: 'Reach a hand (or both) to a world point or a point on the body, along a natural path, and hold/press it there. Emits reached / unreachable / lost.',
  params: {
    target: { default: 'part', options: ['part', 'point'], doc: "'part': x,y,z is an offset on `part` (its rest axes: X left, Y up, Z forward, from its centre of mass) giving the SURFACE point to touch; 'point': x,y,z is a world point for the hand centre." },
    part: { default: 'spine_upper', options: PART_NAMES, doc: 'Body part for target = part.' },
    x: { default: 0, min: -100, max: 100, unit: 'm', doc: 'Target x (offset or world).' },
    y: { default: 0, min: -100, max: 100, unit: 'm', doc: 'Target y (offset or world).' },
    z: { default: 0.1, min: -100, max: 100, unit: 'm', doc: 'Target z (offset or world).' },
    hand: { default: 'auto', options: ['auto', 'left', 'right', 'both'], doc: 'Which hand reaches.' },
    speed: { default: 1.0, min: 0.1, max: 4, unit: 'm/s', doc: 'Peak hand speed of the minimum-jerk approach.' },
    press: { default: 0.5, min: 0, max: 1, doc: 'Contact press for part targets: the hand aims press × 3 cm inside the surface.' },
    tone: { default: 1.5, min: 0.2, max: TONE_MAX, doc: 'Arm muscle tone while reaching.' },
    swivel: { default: 0, min: -2, max: 2, unit: 'rad', doc: 'Elbow swivel (positive = elbow up/out).' },
    clavicle: { default: 0.5, min: 0, max: 1, doc: 'Clavicle (shoulder girdle) contribution.' },
    approach: { default: 0.1, min: 0, max: 0.4, unit: 'm', doc: 'Final approach distance along the surface normal (part targets).' },
    correction: { default: 2, min: 0, max: 10, unit: '1/s', doc: 'Closed-loop sag correction gain (0 = open loop).' },
    tolerance: { default: 0.04, min: 0.005, max: 0.2, unit: 'm', doc: "Hand-to-target distance counted as 'reached' (about one hand radius)." },
    finishOnReach: { default: false, doc: 'Succeed when reached instead of holding.' },
    maxJointSpeed: { default: 450, min: 50, max: 2000, unit: 'deg/s', doc: 'Cap on the commanded rotation speed of each arm joint (guards against IK branch flips).' },
  },
  create(params, rig: RigInfo) {
    const chestPart = armChain(rig, 'left').chest;
    const cl = armChain(rig, 'left'), cr = armChain(rig, 'right');
    const JOINTS = Int32Array.of(cl.clavicle, cl.shoulder, cl.elbow, cl.wrist, cr.clavicle, cr.shoulder, cr.elbow, cr.wrist);
    // event payloads: per instance, reused (the stack stores data by reference until the next update)
    const evReached: { hand: string; distance: number }[] = [{ hand: 'left', distance: 0 }, { hand: 'right', distance: 0 }];
    const evUnreach: { hand: string; residual: number }[] = [{ hand: 'left', residual: 0 }, { hand: 'right', residual: 0 }];
    const evLost: { hand: string; distance: number }[] = [{ hand: 'left', distance: 0 }, { hand: 'right', distance: 0 }];
    const res = createArmIKResult();
    const prevPose = new Float32Array(rig.jointCount * 4);
    const prevInit = new Uint8Array(2);
    const ikOpts: ArmIKOptions = { swivel: 0, clavicle: 0.5, searchSwivel: true, palmNormal: null, fingers: null, palmOffset: 0, clampToLimits: true };
    const W = new Float64Array(32); // scratch
    // views made once: subarray() allocates a new object per call
    const W_3_6 = W.subarray(3, 6);
    const W_8_11 = W.subarray(8, 11);
    const W_11_14 = W.subarray(11, 14);
    const W_14_17 = W.subarray(14, 17);
    const W_17_20 = W.subarray(17, 20);
    const W_20_23 = W.subarray(20, 23);
    const W_27_30 = W.subarray(27, 30);
    const W_4_7 = W.subarray(4, 7);
    const N = new Float64Array(3); // surface normal (world)
    const NR = new Float64Array(3); // surface normal (chest rest)
    const surfaceRest = new Float64Array(3);
    const offset = new Float64Array(3);
    const negN = new Float64Array(3);
    // per hand (0 left, 1 right)
    const active = new Uint8Array(2);
    const path = new Float64Array(2 * 12); // up to 4 points per hand (chest rest space)
    const pathCount = new Int32Array(2);
    const corr = new Float64Array(6); // correction offset (chest rest)
    const reached = new Uint8Array(2);
    const unreachableSent = new Uint8Array(2);
    const nearTime = new Float64Array(2);
    const badTime = new Float64Array(2);
    const lateral = new Float64Array(2); // 'both': side-by-side shift along the surface (m)
    let part = -1;
    let ownArm = 0; // +1 when the target part is on the left arm, -1 right
    let planTime = 0;
    let duration = 0.5;
    let needPlan = true;
    let finished = false;

    let lastKey = '';
    const swv = new Float64Array(2); // smoothed elbow swivel per hand
    const swvInit = new Uint8Array(2);
    const resolveParams = (): void => {
      // only a change of WHAT is reached (target kind, part, hand, approach) replans; moving the
      // point / offset just moves the live end of the current path (graceful moving targets)
      const key = params.target + '|' + params.part + '|' + params.hand + '|' + params.approach;
      if (key !== lastKey) { lastKey = key; needPlan = true; }
      part = params.target === 'part' ? rig.partIndex(params.part) : -1;
      if (params.target === 'part' && part < 0) throw new RangeError(`armReach: unknown part '${params.part}'`);
      const region = part >= 0 ? rig.partRegion[part]! : null;
      ownArm = region === 'arm_l' ? 1 : region === 'arm_r' ? -1 : 0;
      offset[0] = params.x; offset[1] = params.y; offset[2] = params.z;
      ikOpts.swivel = params.swivel;
      ikOpts.clavicle = params.clavicle;
    };
    resolveParams();

    /** Contact centre for hand h (chest rest space) into W[0..2]; normal (rest) in NR. */
    const contactRest = (ctx: BehaviourContext, h: number): void => {
      const st = ctx.sensors.states;
      if (part >= 0) {
        partPointToWorld(rig, st, part, offset, W);
        const ol = Math.sqrt(offset[0]! * offset[0]! + offset[1]! * offset[1]! + offset[2]! * offset[2]!);
        if (ol > 1e-6) { W[3] = offset[0]! / ol; W[4] = offset[1]! / ol; W[5] = offset[2]! / ol; } else { W[3] = 0; W[4] = 0; W[5] = 1; }
        partRestDirToWorld(rig, st, part, W_3_6, N);
        worldToPartRest(rig, st, chestPart, W, surfaceRest);
        worldDirToPartRest(rig, st, chestPart, N, NR);
        // hand centre sits one hand radius off the surface; 'both' shifts each hand along the surface
        W[0] = surfaceRest[0]! + HAND_RADIUS * NR[0]!;
        W[1] = surfaceRest[1]! + HAND_RADIUS * NR[1]!;
        W[2] = surfaceRest[2]! + HAND_RADIUS * NR[2]!;
        if (lateral[h] !== 0) {
          // tangent: rest X made perpendicular to the normal
          const d = NR[0]!;
          let tx = 1 - d * NR[0]!, ty = -d * NR[1]!, tz = -d * NR[2]!;
          const tl = Math.sqrt(tx * tx + ty * ty + tz * tz) || 1;
          tx /= tl; ty /= tl; tz /= tl;
          W[0] = W[0]! + lateral[h]! * tx; W[1] = W[1]! + lateral[h]! * ty; W[2] = W[2]! + lateral[h]! * tz;
        }
      } else {
        W[3] = params.x; W[4] = params.y; W[5] = params.z;
        worldToPartRest(rig, st, chestPart, W_3_6, W);
        NR[0] = 0; NR[1] = 0; NR[2] = 0;
        if (lateral[h] !== 0) W[0] = W[0]! + lateral[h]!;
      }
    };

    const chooseHands = (ctx: BehaviourContext): void => {
      active[0] = 0; active[1] = 0; lateral[0] = 0; lateral[1] = 0;
      const mode = params.hand;
      if (mode === 'left') active[0] = 1;
      else if (mode === 'right') active[1] = 1;
      else if (mode === 'both') { active[0] = 1; active[1] = 1; lateral[0] = 0.055; lateral[1] = -0.055; }
      else {
        if (ownArm !== 0) {
          active[ownArm > 0 ? 1 : 0] = 1;
        } else {
          contactRest(ctx, 0);
          const x = W[0]!;
          if (x > 0.04) active[0] = 1;
          else if (x < -0.04) active[1] = 1;
          else {
            // nearer hand
            const st = ctx.sensors.states;
            handPoint(rig, 'left', st, W_8_11);
            handPoint(rig, 'right', st, W_11_14);
            worldToPartRest(rig, st, chestPart, W_8_11, W_14_17);
            worldToPartRest(rig, st, chestPart, W_11_14, W_17_20);
            const dl = (W[14]! - W[0]!) ** 2 + (W[15]! - W[1]!) ** 2 + (W[16]! - W[2]!) ** 2;
            const dr = (W[17]! - W[0]!) ** 2 + (W[18]! - W[1]!) ** 2 + (W[19]! - W[2]!) ** 2;
            active[dl <= dr ? 0 : 1] = 1;
          }
        }
      }
    };

    /** Plan hand h from its current position. */
    const plan = (ctx: BehaviourContext, h: number): number => {
      const st = ctx.sensors.states;
      const o = 12 * h;
      handPoint(rig, h === 0 ? 'left' : 'right', st, W_8_11);
      worldToPartRest(rig, st, chestPart, W_8_11, W_20_23);
      path[o] = W[20]!; path[o + 1] = W[21]!; path[o + 2] = W[22]!;
      contactRest(ctx, h);
      let n = 1;
      // waypoint off the surface (part targets)
      const hasW1 = part >= 0 && params.approach > 0;
      const ex = hasW1 ? W[0]! + params.approach * NR[0]! : W[0]!;
      const ey = hasW1 ? W[1]! + params.approach * NR[1]! : W[1]!;
      const ez = hasW1 ? W[2]! + params.approach * NR[2]! : W[2]!;
      // straight segment start → (W1 | end) through the torso or head? then go round the front
      let blocked = false;
      for (let k = 1; k < 10 && !blocked; k++) {
        const t = k / 10;
        blocked = insideKeepOut(path[o]! + (ex - path[o]!) * t, path[o + 1]! + (ey - path[o + 1]!) * t, path[o + 2]! + (ez - path[o + 2]!) * t);
      }
      if (blocked) {
        path[o + 3 * n] = 0.5 * (path[o]! + ex);
        path[o + 3 * n + 1] = Math.max(0.5 * (path[o + 1]! + ey), 1.0);
        path[o + 3 * n + 2] = Math.max(0.33, path[o + 2]!, ez);
        n++;
      }
      if (hasW1) {
        path[o + 3 * n] = ex; path[o + 3 * n + 1] = ey; path[o + 3 * n + 2] = ez;
        n++;
      }
      pathCount[h] = n; // the live end point is appended at evaluation time
      let L = 0;
      let px = path[o]!, py = path[o + 1]!, pz = path[o + 2]!;
      for (let k = 1; k <= n; k++) {
        const qx = k < n ? path[o + 3 * k]! : W[0]!, qy = k < n ? path[o + 3 * k + 1]! : W[1]!, qz = k < n ? path[o + 3 * k + 2]! : W[2]!;
        L += Math.sqrt((qx - px) ** 2 + (qy - py) ** 2 + (qz - pz) ** 2);
        px = qx; py = qy; pz = qz;
      }
      return L;
    };

    /** Point at arc-length fraction u of hand h's path (live end = W[0..2]) → W[24..26]. */
    const evalPath = (h: number, u: number): void => {
      const o = 12 * h, n = pathCount[h]!;
      let L = 0;
      let px = path[o]!, py = path[o + 1]!, pz = path[o + 2]!;
      for (let k = 1; k <= n; k++) {
        const qx = k < n ? path[o + 3 * k]! : W[0]!, qy = k < n ? path[o + 3 * k + 1]! : W[1]!, qz = k < n ? path[o + 3 * k + 2]! : W[2]!;
        L += Math.sqrt((qx - px) ** 2 + (qy - py) ** 2 + (qz - pz) ** 2);
        px = qx; py = qy; pz = qz;
      }
      let s = u * L;
      px = path[o]!; py = path[o + 1]!; pz = path[o + 2]!;
      for (let k = 1; k <= n; k++) {
        const qx = k < n ? path[o + 3 * k]! : W[0]!, qy = k < n ? path[o + 3 * k + 1]! : W[1]!, qz = k < n ? path[o + 3 * k + 2]! : W[2]!;
        const l = Math.sqrt((qx - px) ** 2 + (qy - py) ** 2 + (qz - pz) ** 2);
        if (s <= l || k === n) {
          const t = l > 1e-9 ? Math.min(1, s / l) : 1;
          W[24] = px + (qx - px) * t; W[25] = py + (qy - py) * t; W[26] = pz + (qz - pz) * t;
          return;
        }
        s -= l;
        px = qx; py = qy; pz = qz;
      }
      W[24] = W[0]!; W[25] = W[1]!; W[26] = W[2]!;
    };

    return {
      onParams() {
        resolveParams();
      },
      update(ctx) {
        const out = ctx.out, st = ctx.sensors.states, dt = ctx.dt;
        if (needPlan) {
          chooseHands(ctx);
          let L = 0;
          for (let h = 0; h < 2; h++) {
            if (!active[h]) continue;
            L = Math.max(L, plan(ctx, h));
            corr[3 * h] = 0; corr[3 * h + 1] = 0; corr[3 * h + 2] = 0;
            reached[h] = 0; unreachableSent[h] = 0; nearTime[h] = 0; badTime[h] = 0; swvInit[h] = 0;
          }
          duration = Math.max(0.3, (1.875 * L) / params.speed);
          planTime = ctx.elapsed - dt;
          needPlan = false;
        }
        const t = ctx.elapsed - planTime;
        let tau = t / duration;
        tau = tau > 1 ? 1 : tau;
        const u = tau * tau * tau * (10 + tau * (-15 + 6 * tau));
        const pressDepth = part >= 0 ? 0.03 * params.press : 0;
        let allReached = true;
        for (let h = 0; h < 2; h++) {
          if (!active[h]) continue;
          const side = h === 0 ? 'left' : 'right';
          contactRest(ctx, h);
          evalPath(h, u);
          // aim: path point, pressed into the surface at the end, plus the sag correction
          const pressNow = pressDepth * u;
          W[27] = W[24]! - pressNow * NR[0]! + corr[3 * h]!;
          W[28] = W[25]! - pressNow * NR[1]! + corr[3 * h + 1]!;
          W[29] = W[26]! - pressNow * NR[2]! + corr[3 * h + 2]!;
          partRestToWorld(rig, st, chestPart, W_27_30, W_4_7);
          if (part >= 0) {
            negN[0] = -N[0]!; negN[1] = -N[1]!; negN[2] = -N[2]!;
            ikOpts.palmNormal = negN;
          } else {
            ikOpts.palmNormal = null;
          }
          // elbow swivel: the solver's preferred swivel (searched: limits, body avoidance) is
          // low-passed so the elbow never jumps between solution branches, then solved at that swivel
          ikOpts.swivel = swvInit[h] ? swv[h]! : params.swivel;
          ikOpts.searchSwivel = true;
          // reachability is judged on the best (searched) solution, not the smoothed one
          const searchResidual = solveArmIKInto(rig, side, st, W_4_7, out.pose, ikOpts, res);
          if (!swvInit[h]) { swvInit[h] = 1; swv[h] = res.swivel; }
          else swv[h] = swv[h]! + (res.swivel - swv[h]!) * Math.min(1, dt / 0.25);
          ikOpts.swivel = swv[h]!;
          ikOpts.searchSwivel = false;
          const residual = Math.min(searchResidual, solveArmIKInto(rig, side, st, W_4_7, out.pose, ikOpts, res));
          const maxStep = params.maxJointSpeed * DEG * dt;
          for (let k = 0; k < 4; k++) {
            const j = JOINTS[4 * h + k]!;
            if (j < 0) continue;
            if (!prevInit[h]) { for (let q = 0; q < 4; q++) prevPose[4 * j + q] = ctx.below.pose[4 * j + q]!; }
            rateLimitJoint(prevPose, out.pose, j, maxStep);
            out.poseWeight[j] = 1;
            out.tone[j] = params.tone;
            out.toneWeight[j] = 1;
          }
          prevInit[h] = 1;
          // measured error (chest rest space): contact centre vs actual hand centre
          handPoint(rig, side, st, W_8_11);
          worldToPartRest(rig, st, chestPart, W_8_11, W_11_14);
          let ex = W[0]! - W[11]!, ey = W[1]! - W[12]!, ez = W[2]! - W[13]!;
          const dist = Math.sqrt(ex * ex + ey * ey + ez * ez);
          // anti-windup: a hand far from its own command is blocked (contact, collision), not sagging
          const gap = Math.sqrt((res.hand[0]! - W[8]!) ** 2 + (res.hand[1]! - W[9]!) ** 2 + (res.hand[2]! - W[10]!) ** 2);
          if (gap > 0.07) {
            const leak = 1 - 2 * dt;
            corr[3 * h] = corr[3 * h]! * leak; corr[3 * h + 1] = corr[3 * h + 1]! * leak; corr[3 * h + 2] = corr[3 * h + 2]! * leak;
          } else if (tau > 0.7 && params.correction > 0) {
            if (part >= 0 && params.press > 0) {
              const en = ex * NR[0]! + ey * NR[1]! + ez * NR[2]!;
              ex -= en * NR[0]!; ey -= en * NR[1]!; ez -= en * NR[2]!;
            }
            const k = params.correction * dt;
            let cx = corr[3 * h]! + k * ex, cy = corr[3 * h + 1]! + k * ey, cz = corr[3 * h + 2]! + k * ez;
            const cl = Math.sqrt(cx * cx + cy * cy + cz * cz);
            if (cl > 0.06) { cx *= 0.06 / cl; cy *= 0.06 / cl; cz *= 0.06 / cl; }
            corr[3 * h] = cx; corr[3 * h + 1] = cy; corr[3 * h + 2] = cz;
          }
          // events
          if (tau >= 1) {
            if (dist < params.tolerance) {
              nearTime[h] = nearTime[h]! + dt;
              if (!reached[h] && nearTime[h]! >= 0.1 - 1e-9) {
                reached[h] = 1;
                const e = evReached[h]!;
                e.distance = dist;
                ctx.emit('reached', e);
              }
            } else {
              nearTime[h] = 0;
              if (reached[h] && dist > 3 * params.tolerance) {
                reached[h] = 0;
                const e = evLost[h]!;
                e.distance = dist;
                ctx.emit('lost', e);
              }
            }
            // the IK target includes this behaviour's own sag correction and press depth: discount them
            const own = Math.sqrt(corr[3 * h]! * corr[3 * h]! + corr[3 * h + 1]! * corr[3 * h + 1]! + corr[3 * h + 2]! * corr[3 * h + 2]!) + pressDepth;
            if (residual - own > 0.04) {
              badTime[h] = badTime[h]! + dt;
              if (!unreachableSent[h] && badTime[h]! >= 0.3 - 1e-9) {
                unreachableSent[h] = 1;
                const e = evUnreach[h]!;
                e.residual = residual;
                ctx.emit('unreachable', e);
              }
            } else {
              badTime[h] = 0;
            }
          }
          if (!reached[h]) allReached = false;
        }
        if (params.finishOnReach && allReached && !finished) {
          finished = true;
          return 'succeeded';
        }
        return 'running';
      },
    };
  },
});
