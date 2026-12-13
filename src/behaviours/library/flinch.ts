/**
 * flinch: protective reaction to a threat coming from a world direction or point.
 * The hit-reaction phase reuses it.
 *
 * Region: all upper body. The arms, neck and head are absolute, blended in by the
 * reaction weights. Spine and clavicles are additive on the layers below, so it
 * composes with bodyBalance. Recommended priority: PRIORITY.reaction (30–40),
 * above headLook, armReach and armsCounterbalance.
 *
 * Reaction, scaled by `intensity` (0..1). Each part can be switched off:
 *  - shrug: both clavicles elevate (up to 25°) and protract;
 *  - head: turns away from the threat (up to 40°), tilts away (up to 20°) and
 *    ducks (chin down, up to 25°; more for threats from above or in front);
 *  - crunch: thoracic and lumbar flex slightly (up to 12° + 6°), with a small
 *    twist away;
 *  - shield: the arm on the threat side comes up in front of the face (threat
 *    above chest height) or the torso (lower threat), palm toward the threat,
 *    through the arm IK. A frontal threat with intensity > 0.6 brings both arms
 *    up. The other arm pulls in toward the body (elbow flexed, adducted).
 *  - Muscle tone rises (bracing) on the reacting joints.
 *
 * Timing and speed (human startle / protective responses):
 *  - Onsets are staggered proximal → distal, as in the startle pattern (eyes and
 *    neck first, then shoulders, trunk and arms; Brown et al. 1991, Brain 114;
 *    Carlsen et al. 2011): neck/head at `latency` (default 0.06 s), clavicles
 *    +0.02 s, trunk +0.03 s, shoulders +0.04 s, elbows +0.06 s, wrists +0.08 s.
 *    Left and right differ by a seeded ±12 ms.
 *  - Each joint group moves with a minimum-jerk profile (Flash & Hogan 1985):
 *    weight = 10u³ − 15u⁴ + 6u⁵, u = (t − onset) / T. The duration T of each
 *    group is the larger of `onset` (default 0.1 s) and 1.875·Δ / v_max, Δ being
 *    the angle the joint has to travel (measured when triggered), with v_max
 *    neck/head 350°/s, clavicle 250°/s, trunk 150°/s, shoulder 450°/s,
 *    elbow 600°/s, wrist 600°/s (protective arm raise: elbow ~400–700°/s,
 *    shoulder ≤ ~500°/s).
 *  - All groups hold for `hold` (0.35 s) once the last one has arrived, then
 *    release together with a minimum-jerk profile over `release` (0.6 s).
 * The behaviour succeeds once released. Setting new params while running
 * (setParams) re-triggers it from the current pose.
 * Events: 'flinch' {side: 'left'|'right'|'front', intensity} when the neck
 * starts to move, 'peak' when the hold begins.
 */
import type { RigInfo } from '../../rig/types.js';
import { partPointToWorld, worldDirToPartRest } from '../bodyFrame.js';
import { createArmIKResult, solveArmIKInto, type ArmIKOptions } from '../ik/arm.js';
import { defineBehaviour } from '../params.js';
import { writeJointDofs } from '../anatomy.js';
import { addJointDofs, spineD, clavicleD, shoulderD, hingeD, clavicleAngles, MIN_JERK_PEAK, spineAngles, upperJoints } from './upperBody.js';

/** Local (not imported): under module runners that wrap imports in getters (vitest), every read
 *  of an imported number is a getter call whose double result is boxed (16 B) on hot paths. */
const DEG = Math.PI / 180;

// joint groups (index into the timing arrays)
const G_HEAD = 0, G_CLAV = 1, G_SPINE = 3, G_SHOULDER = 4, G_ELBOW = 6, G_WRIST = 8, G_COUNT = 10;
/** Onset delay of each group after the neck (s). */
const DELAY = [0, 0.02, 0.02, 0.03, 0.04, 0.04, 0.06, 0.06, 0.08, 0.08];
/** Side of each group: 0 left, 1 right, -1 midline. */
const SIDE = [-1, 0, 1, -1, 0, 1, 0, 1, 0, 1];
/** Peak joint speed per group (rad/s). */
const VMAX = [350, 250, 250, 150, 450, 450, 600, 600, 600, 600].map((v) => v * DEG);

/** Rotation angle between two quaternions (rad). */
function quatAngle(a: ArrayLike<number>, ai: number, b: ArrayLike<number>, bi: number): number {
  const d = Math.abs(a[ai]! * b[bi]! + a[ai + 1]! * b[bi + 1]! + a[ai + 2]! * b[bi + 2]! + a[ai + 3]! * b[bi + 3]!);
  return 2 * Math.acos(d > 1 ? 1 : d);
}

export const flinch = defineBehaviour({
  id: 'flinch',
  doc: 'Protective flinch away from a threat direction / point: shrug, head turns away and ducks, slight crunch, threat-side arm shields face or torso. Staggered proximal-to-distal onsets from ~60 ms, minimum-jerk moves at human peak speeds, hold, slower release; succeeds when done.',
  params: {
    mode: { default: 'direction', options: ['direction', 'point'], doc: "'direction': x,y,z is the world direction FROM the character TOWARD the threat; 'point': x,y,z is the threat's world position." },
    x: { default: 0, min: -1000, max: 1000, doc: 'Threat direction / point x.' },
    y: { default: 0.2, min: -1000, max: 1000, doc: 'Threat direction / point y.' },
    z: { default: 1, min: -1000, max: 1000, doc: 'Threat direction / point z.' },
    intensity: { default: 0.8, min: 0, max: 1, doc: 'Reaction size (0 = barely, 1 = full cower).' },
    shield: { default: true, doc: 'Bring the threat-side arm(s) up to shield.' },
    head: { default: true, doc: 'Turn / tilt the head away and duck.' },
    shrug: { default: true, doc: 'Shrug the shoulders (clavicle elevation).' },
    crunch: { default: true, doc: 'Slight spine flexion.' },
    latency: { default: 0.06, min: 0, max: 0.5, unit: 's', doc: 'Delay before the neck starts to move (the other joints follow 20–80 ms later).' },
    onset: { default: 0.1, min: 0.02, max: 1, unit: 's', doc: 'Shortest movement time of a joint group (longer when its peak speed would be exceeded).' },
    hold: { default: 0.35, min: 0, max: 10, unit: 's', doc: 'Hold time at full reaction.' },
    release: { default: 0.6, min: 0.05, max: 5, unit: 's', doc: 'Release time back to the layers below.' },
  },
  create(params, rig: RigInfo) {
    const J = upperJoints(rig);
    if (J.neck < 0 || J.head < 0) throw new RangeError('flinch: rig needs neck and head joints');
    const chest = rig.partParent[rig.jointChild[J.neck]!]!;
    const headPart = rig.jointChild[J.head]!;
    const scratch = new Float32Array(rig.jointCount * 4);
    const peakPose = new Float32Array(rig.jointCount * 4);
    const res = createArmIKResult();
    const palm = new Float64Array(3);
    const ikOpts: ArmIKOptions = { swivel: 0.6, clavicle: 0.3, searchSwivel: true, palmNormal: palm, fingers: null, palmOffset: 0, clampToLimits: true };
    const V = new Float64Array(12);
    // views made once: subarray() allocates a new object per call
    const V_3_6 = V.subarray(3, 6);
    const V_6_9 = V.subarray(6, 9);
    const V_9_12 = V.subarray(9, 12);
    const sp = spineAngles(), cl = clavicleAngles(), hd = spineAngles();
    const elbowIn = { flexion: 0, abduction: 0, rotation: 0 };
    const elbowFlex = { flexion: 0 };
    const evFlinch = { side: 'front', intensity: 0 };
    // timing per group: onset time (s after trigger), duration; weights
    const ON = new Float64Array(G_COUNT), DUR = new Float64Array(G_COUNT), W = new Float64Array(G_COUNT);
    // 0 time since trigger, 1 hold start, 2 release start, 3 side (+1 left / -1 right), 4 above
    const S = new Float64Array(5);
    let frontal = false;
    let low = false;
    let shieldArms = 0; // bit 1 = left, 2 = right
    let triggered = false;
    let flinchSent = false;
    let peakSent = false;
    let needTrigger = true;

    /** Threat direction in chest rest space → V[3..5] (unit). */
    const threatLocal = (st: Float32Array): void => {
      if (params.mode === 'point') {
        const h = 13 * headPart;
        V[0] = params.x - st[h]!; V[1] = params.y - st[h + 1]!; V[2] = params.z - st[h + 2]!;
      } else {
        V[0] = params.x; V[1] = params.y; V[2] = params.z;
      }
      worldDirToPartRest(rig, st, chest, V, V_3_6);
      const l = Math.sqrt(V[3]! * V[3]! + V[4]! * V[4]! + V[5]! * V[5]!) || 1;
      V[3] = V[3]! / l; V[4] = V[4]! / l; V[5] = V[5]! / l;
    };

    /** Head / neck targets into hd for joint m (0 neck, 1 head). (Reads the intensity itself: a double passed as an argument is boxed.) */
    const headTarget = (m: number): void => {
      const I = params.intensity;
      const away = frontal ? 0 : -S[3]!;
      const duck = (15 + 10 * (frontal ? 1 : 0) + 15 * S[4]!) * DEG * I;
      if (m === 0) { hd.flexion = 0.45 * duck; hd.lateralBend = away * 8 * DEG * I; hd.rotation = away * 18 * DEG * I; }
      else { hd.flexion = 0.55 * duck; hd.lateralBend = away * 12 * DEG * I; hd.rotation = away * 22 * DEG * I; }
    };

    /** Shield target (world) for arm k into V[9..11], palm toward the threat. */
    const shieldTarget = (st: Float32Array, k: number): void => {
      const tx = V[3]!, ty = V[4]!, tz = V[5]!;
      const cy = low ? 0.02 : 0.3;
      V[6] = 0.12 * tx + (shieldArms === 3 ? (k === 0 ? 0.06 : -0.06) : 0);
      V[7] = cy + 0.08 * ty;
      V[8] = 0.2 + 0.08 * Math.max(0, tz);
      partPointToWorld(rig, st, chest, V_6_9, V_9_12);
      palm[0] = V[0]!; palm[1] = V[1]!; palm[2] = V[2]!;
    };

    /** Called once at the trigger: classify the threat, plan the onsets and durations. */
    const trigger = (ctx: { sensors: { states: Float32Array }; below: { pose: Float32Array }; rng: { range(a: number, b: number): number } }): void => {
      const st = ctx.sensors.states, I = params.intensity, below = ctx.below.pose;
      threatLocal(st);
      const tx = V[3]!, ty = V[4]!, tz = V[5]!;
      S[3] = tx >= 0 ? 1 : -1;
      frontal = Math.abs(tx) < 0.35 && tz > 0;
      S[4] = ty > 0.3 ? ty : 0;
      low = ty < -0.35;
      shieldArms = 0;
      if (params.shield) {
        shieldArms = S[3]! > 0 ? 1 : 2;
        if (frontal && I > 0.6) shieldArms = 3;
      }
      const skewL = ctx.rng.range(-0.012, 0.012), skewR = ctx.rng.range(-0.012, 0.012);
      for (let g = 0; g < G_COUNT; g++) {
        const side = SIDE[g]!;
        ON[g] = params.latency + DELAY[g]! + (side < 0 ? 0 : side === 0 ? skewL : skewR);
        DUR[g] = params.onset;
      }
      // travel per group → duration from the peak-speed cap
      const need = (g: number, delta: number): void => {
        const t = (MIN_JERK_PEAK * delta) / VMAX[g]!;
        if (t > DUR[g]!) DUR[g] = t;
      };
      // head / neck (absolute targets)
      for (let m = 0; m < 2; m++) {
        headTarget(m);
        const j = m === 0 ? J.neck : J.head;
        writeJointDofs(rig, scratch, j, spineD(hd));
        need(G_HEAD, quatAngle(scratch, 4 * j, below, 4 * j));
      }
      need(G_CLAV, 27 * DEG * I); need(G_CLAV + 1, 27 * DEG * I);
      need(G_SPINE, 20 * DEG * I);
      for (let k = 0; k < 2; k++) {
        const sj = J.shoulder[k]!, ej = J.elbow[k]!, wj = J.wrist[k]!;
        if (sj < 0 || ej < 0) continue;
        if ((shieldArms & (k === 0 ? 1 : 2)) !== 0) {
          shieldTarget(st, k);
          solveArmIKInto(rig, k === 0 ? 'left' : 'right', st, V_9_12, peakPose, ikOpts, res);
          need(G_SHOULDER + k, quatAngle(peakPose, 4 * sj, below, 4 * sj));
          need(G_ELBOW + k, quatAngle(peakPose, 4 * ej, below, 4 * ej));
          if (wj >= 0) need(G_WRIST + k, quatAngle(peakPose, 4 * wj, below, 4 * wj));
        } else {
          need(G_SHOULDER + k, 0.7 * 33 * DEG * I);
          need(G_ELBOW + k, 0.7 * 80 * DEG * I);
        }
      }
      let end = 0;
      for (let g = 0; g < G_COUNT; g++) { const e = ON[g]! + DUR[g]!; if (e > end) end = e; }
      S[0] = 0; S[1] = end; S[2] = end + params.hold;
      triggered = true; flinchSent = false; peakSent = false;
    };

    return {
      onStart() {
        needTrigger = true; triggered = false;
      },
      onParams() {
        needTrigger = true;
      },
      update(ctx) {
        const dt = ctx.dt, out = ctx.out, st = ctx.sensors.states, I = params.intensity;
        if (needTrigger) { needTrigger = false; trigger(ctx); }
        if (!triggered) return 'running';
        const t = (S[0] = S[0]! + dt);
        // release weight (1 → 0)
        // (minimum-jerk inlined: a computed double passed to / returned from a call is boxed)
        let ur = t > S[2]! ? (t - S[2]!) / params.release : 0;
        ur = ur > 1 ? 1 : ur;
        const rel = 1 - ur * ur * ur * (10 - 15 * ur + 6 * ur * ur);
        for (let g = 0; g < G_COUNT; g++) {
          let ug = (t - ON[g]!) / DUR[g]!;
          ug = ug < 0 ? 0 : ug > 1 ? 1 : ug;
          W[g] = ug * ug * ug * (10 - 15 * ug + 6 * ug * ug) * rel;
        }
        if (!flinchSent && t >= ON[G_HEAD]!) {
          flinchSent = true;
          evFlinch.side = frontal ? 'front' : S[3]! > 0 ? 'left' : 'right';
          evFlinch.intensity = I;
          ctx.emit('flinch', evFlinch);
        }
        if (!peakSent && t >= S[1]!) { peakSent = true; ctx.emit('peak'); }
        if (t >= S[2]! + params.release) return 'succeeded';
        threatLocal(st);
        const side = S[3]!, above = S[4]!;

        // ---- spine crunch + twist away (additive) ----
        if (params.crunch) {
          const w = W[G_SPINE]!;
          if (J.thoracic >= 0) {
            sp.flexion = (12 + 6 * above) * DEG * I * w; sp.lateralBend = -side * 4 * DEG * I * w * (frontal ? 0 : 1); sp.rotation = -side * 6 * DEG * I * w * (frontal ? 0 : 1);
            addJointDofs(rig, ctx.below, out, scratch, J.thoracic, spineD(sp));
          }
          if (J.lumbar >= 0) {
            sp.flexion = 6 * DEG * I * w; sp.lateralBend = 0; sp.rotation = 0;
            addJointDofs(rig, ctx.below, out, scratch, J.lumbar, spineD(sp));
          }
        }
        // ---- shrug (additive) ----
        if (params.shrug) {
          for (let k = 0; k < 2; k++) {
            const j = J.clavicle[k]!;
            if (j < 0) continue;
            const w = W[G_CLAV + k]!;
            const threatSide = (k === 0 && side > 0) || (k === 1 && side < 0) || frontal;
            cl.elevation = (threatSide ? 25 : 18) * DEG * I * w; cl.protraction = 10 * DEG * I * w; cl.rotation = 0;
            addJointDofs(rig, ctx.below, out, scratch, j, clavicleD(cl));
          }
        }
        // ---- head: turn away, tilt away, duck (absolute, weighted) ----
        const wh = W[G_HEAD]!;
        if (params.head) {
          headTarget(0);
          writeJointDofs(rig, out.pose, J.neck, spineD(hd));
          out.poseWeight[J.neck] = wh;
          headTarget(1);
          writeJointDofs(rig, out.pose, J.head, spineD(hd));
          out.poseWeight[J.head] = wh;
        }
        // ---- arms ----
        for (let k = 0; k < 2; k++) {
          const sj = J.shoulder[k]!, ej = J.elbow[k]!, wj = J.wrist[k]!;
          if (sj < 0 || ej < 0) continue;
          const ws = W[G_SHOULDER + k]!, we = W[G_ELBOW + k]!, ww = W[G_WRIST + k]!;
          if ((shieldArms & (k === 0 ? 1 : 2)) !== 0) {
            shieldTarget(st, k);
            solveArmIKInto(rig, k === 0 ? 'left' : 'right', st, V_9_12, peakPose, ikOpts, res);
            // shoulder, elbow, wrist from the IK (the clavicle keeps the additive shrug)
            for (let m = 0; m < 3; m++) {
              const jj = m === 0 ? sj : m === 1 ? ej : wj;
              if (jj < 0) continue;
              const o = 4 * jj, w = m === 0 ? ws : m === 1 ? we : ww;
              out.pose[o] = peakPose[o]!; out.pose[o + 1] = peakPose[o + 1]!; out.pose[o + 2] = peakPose[o + 2]!; out.pose[o + 3] = peakPose[o + 3]!;
              out.poseWeight[jj] = w;
              out.tone[jj] = 1 + 0.8 * I;
              out.toneWeight[jj] = w;
            }
          } else {
            // pull in: elbow flexed, arm adducted and slightly forward
            elbowIn.flexion = 25 * DEG * I; elbowIn.abduction = -5 * DEG * I; elbowIn.rotation = 20 * DEG * I;
            writeJointDofs(rig, out.pose, sj, shoulderD(elbowIn));
            out.poseWeight[sj] = 0.7 * ws;
            elbowFlex.flexion = 80 * DEG * I;
            writeJointDofs(rig, out.pose, ej, hingeD(elbowFlex));
            out.poseWeight[ej] = 0.7 * we;
            out.tone[sj] = 1 + 0.5 * I; out.toneWeight[sj] = ws;
            out.tone[ej] = 1 + 0.5 * I; out.toneWeight[ej] = we;
          }
        }
        out.tone[J.neck] = 1 + 0.6 * I; out.toneWeight[J.neck] = wh;
        out.tone[J.head] = 1 + 0.6 * I; out.toneWeight[J.head] = wh;
        return 'running';
      },
    };
  },
});
