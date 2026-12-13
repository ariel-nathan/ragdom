/**
 * armsCounterbalance: when balance is threatened, the arms come out and
 * windmill against the fall, like a person teetering on an edge. They ease back
 * to the hang (the layers below) once stable.
 *
 * Region: arms (clavicle, shoulder, elbow, wrist), plus a light additive
 * thoracic lean. Recommended priority: PRIORITY.upperBody (10–12), over
 * bodyBalance (0), under armReach, headLook and reactions.
 *
 * Threat level `danger` (0..1) is the max of:
 *   capture point: (threshold − stabilityMargin) / 0.15 m;
 *   trunk angular speed: (|trunkAngVel| − 0.6) / 2.4 rad/s;
 *   tilt: (tilt − 0.12) / 0.45 rad.
 * It is scaled by `gain`, rises quickly (0.06 s) and falls slowly (`easeBack`, 0.8 s).
 *
 * Direction comes from sensors.fallDirection in the chest frame: forward (f)
 * and lateral (l, + = toward the character's left).
 *  - Forward/backward component: both arms windmill in the sagittal plane.
 *    Shoulder flexion = base + A·cos θ. For a forward fall, θ advances so that
 *    the downward stroke (flexion decreasing) is done with a straight arm and
 *    the upward return with the elbow bent. That gives the arms angular momentum
 *    about the left axis in the sense that pitches the trunk back. A backward
 *    fall reverses the circle, and the arms also reach forward-up (base flexion
 *    up to 90°) to move mass forward.
 *  - Lateral component: the arm opposite the fall abducts out and up (up to
 *    110°) and paddles in the frontal plane. The arm on the fall side comes out a
 *    little (up to 35°) as a reflex reach.
 * Amplitude (up to `amplitude` degrees) and rate (1.0 → 1.0 + `speedup` Hz)
 * scale with danger. The arms are asymmetric: a phase offset of about 0.5 rad
 * between them, plus seeded smooth noise on each arm's amplitude (±`noise`) and on
 * the rate. Muscle tone rises to `tone` with danger.
 * Speeds and shapes: the arm reaction starts `latency` (0.1 s) after the threat
 * appears (arm responses to balance perturbations begin ~100–150 ms after onset,
 * after the neck / trunk: McIlroy & Maki 1995, Allum et al. 2002). Every joint
 * angle tracks its target through a critically damped filter with capped
 * velocity and acceleration (trackDof): shoulder ≤ 450°/s, elbow ≤ 550°/s,
 * clavicle ≤ 200°/s, 6000°/s² (protective arm movements: shoulder up to ~500°/s,
 * elbow ~400–700°/s). The default windmill (40° at up to 1.4 Hz) peaks at
 * 40·2π·1.4 ≈ 350°/s at the shoulder.
 * Events: 'engaged' {danger} when danger rises above 0.25, 'released' when it
 * drops below 0.05 again.
 */
import type { RigInfo } from '../../rig/types.js';
import { writeJointDofs } from '../anatomy.js';
import { worldDirToPartRest } from '../bodyFrame.js';
import { defineBehaviour } from '../params.js';
import { SmoothNoise } from '../signals.js';
import { addJointDofs, spineD, clavicleD, shoulderD, wristD, hingeD, clavicleAngles, shoulderAngles, spineAngles, trackDof, upperJoints } from './upperBody.js';

/** Local (not imported): under module runners that wrap imports in getters (vitest), every read
 *  of an imported number is a getter call whose double result is boxed (16 B) on hot paths. */
const DEG = Math.PI / 180;

export const armsCounterbalance = defineBehaviour({
  id: 'armsCounterbalance',
  doc: 'Arms windmill / reach out against a threatened fall (direction-aware, scaled by how off-balance, asymmetric and seeded-noisy); ease back to the hang when stable.',
  params: {
    gain: { default: 1, min: 0, max: 3, doc: 'Scale on the danger estimate.' },
    threshold: { default: 0.04, min: -0.2, max: 0.3, unit: 'm', doc: 'Stability margin below which the arms start to respond.' },
    amplitude: { default: 40, min: 0, max: 90, unit: 'deg', doc: 'Peak windmill amplitude (shoulder flexion swing) at full danger.' },
    speedup: { default: 0.4, min: 0, max: 2, unit: 'Hz', doc: 'Extra windmill rate at full danger (base 1.0 Hz).' },
    noise: { default: 0.15, min: 0, max: 0.5, doc: 'Seeded amplitude / rate noise (fraction).' },
    easeBack: { default: 0.8, min: 0.1, max: 5, unit: 's', doc: 'Time for danger to decay back to zero when stable.' },
    latency: { default: 0.1, min: 0, max: 0.5, unit: 's', doc: 'Delay between the threat and the start of the arm reaction.' },
    tone: { default: 1.4, min: 0.2, max: 4, doc: 'Arm muscle tone at full danger.' },
    lean: { default: 1, min: 0, max: 2, doc: 'Scale of the light thoracic lean against the fall.' },
  },
  create(params, rig: RigInfo) {
    const J = upperJoints(rig);
    const chest = J.neck >= 0 ? rig.partParent[rig.jointChild[J.neck]!]! : rig.partIndex('spine_upper');
    const scratch = new Float32Array(rig.jointCount * 4);
    const V = new Float64Array(6);
    // views made once: subarray() allocates a new object per call
    const V_3_6 = V.subarray(3, 6);
    const sh = shoulderAngles();
    const cl = clavicleAngles();
    const sp = spineAngles();
    const elb = { flexion: 0 };
    const wr = { flexion: 0, radialDeviation: 0, pronation: 0 };
    const phase = new Float64Array(2);
    const noise: (SmoothNoise | null)[] = [null, null, null];
    const evEngaged = { danger: 0 };
    // danger, smoothed fall direction fwd / lat (chest frame). A Float64Array, because a mutable
    // double captured by the closure would be re-boxed (allocated) on every write.
    // 3 time the raw threat has been present (latency), 4 gated danger
    const F = new Float64Array(5);
    // tracked DOFs per arm k: 4k+0 shoulder flexion, +1 abduction, +2 elbow, +3 clavicle elevation (value, velocity, target)
    const T = new Float64Array(24);
    const VS = 450 * DEG, VE = 550 * DEG, VC = 200 * DEG, AM = 6000 * DEG, OM = 18;
    let engaged = false;

    return {
      onStart(ctx) {
        noise[0] = new SmoothNoise(ctx.rng.fork(11), 0.7, 1);
        noise[1] = new SmoothNoise(ctx.rng.fork(12), 0.7, 1);
        noise[2] = new SmoothNoise(ctx.rng.fork(13), 0.4, 1);
        phase[0] = ctx.rng.range(0, 0.4);
        phase[1] = phase[0]! + 0.5 + ctx.rng.range(-0.15, 0.15);
        F.fill(0); T.fill(0); engaged = false;
      },
      update(ctx) {
        const s = ctx.sensors, dt = ctx.dt, out = ctx.out;
        // ---- danger ----
        const m = s.supportCount > 0 && Number.isFinite(s.stabilityMargin) ? s.stabilityMargin : -0.2;
        const w = s.trunkAngVel;
        const omega = Math.sqrt(w[0]! * w[0]! + w[1]! * w[1]! * 0.1 + w[2]! * w[2]!); // yaw counts little
        let d = (params.threshold - m) / 0.15;
        const d2 = (omega - 0.6) / 2.4;
        const d3 = (s.tilt - 0.12) / 0.45;
        if (d2 > d) d = d2;
        if (d3 > d) d = d3;
        d *= params.gain;
        d = d < 0 ? 0 : d > 1 ? 1 : d;
        // reaction latency: the threat must persist for `latency` before the arms respond
        F[3] = d > 0.05 ? F[3]! + dt : 0;
        if (F[3]! < params.latency && d > F[0]!) d = F[0]!;
        if (d > F[0]!) F[0] = F[0]! + ((d - F[0]!) * Math.min(1, dt / 0.06));
        else F[0] = Math.max(d, F[0]! - dt / params.easeBack);
        if (!engaged && F[0]! > 0.25) { engaged = true; evEngaged.danger = F[0]!; ctx.emit('engaged', evEngaged); }
        else if (engaged && F[0]! < 0.05) { engaged = false; ctx.emit('released'); }
        if (F[0]! <= 1e-4 && Math.abs(T[0]!) + Math.abs(T[3]!) + Math.abs(T[12]!) + Math.abs(T[15]!) < 1e-3) { T.fill(0); return 'running'; }

        // ---- direction (chest frame); hold the last direction while easing back ----
        V[0] = s.fallDirection[0]!; V[1] = 0; V[2] = s.fallDirection[2]!;
        worldDirToPartRest(rig, s.states, chest, V, V_3_6);
        const hl = Math.sqrt(V[3]! * V[3]! + V[5]! * V[5]!);
        if (hl > 0.1 && d > 0.05) {
          const k = Math.min(1, dt / 0.1);
          F[1] = F[1]! + ((V[5]! / hl - F[1]!) * k);
          F[2] = F[2]! + ((V[3]! / hl - F[2]!) * k);
        }
        const D = F[0]!;
        noise[0]!.step(dt); noise[1]!.step(dt); noise[2]!.step(dt);
        const n0 = noise[0]!.value, n1 = noise[1]!.value, n2 = noise[2]!.value;
        const rate = 2 * Math.PI * (1.0 + params.speedup * D) * (1 + params.noise * 0.5 * n2);
        const dir = F[1]! >= 0 ? 1 : -1; // circle sense
        phase[0] = phase[0]! + dir * rate * dt;
        phase[1] = phase[1]! + dir * rate * dt;
        const A = params.amplitude * DEG * D;
        const af = Math.abs(F[1]!), al = Math.abs(F[2]!);
        // ---- arms ----
        for (let k = 0; k < 2; k++) {
          const sj = J.shoulder[k]!, ej = J.elbow[k]!, wj = J.wrist[k]!, cj = J.clavicle[k]!;
          if (sj < 0) continue;
          const sideSign = k === 0 ? 1 : -1; // + left
          const amp = A * (1 + params.noise * (k === 0 ? n0 : n1));
          const th = phase[k]!;
          const c = Math.cos(th), sn = Math.sin(th);
          // sagittal windmill
          const base = F[1]! >= 0 ? 55 * DEG * D : 90 * DEG * D;
          let flex = (base + amp * c) * af;
          // elbow straight on the power stroke, bent on the return
          const powerStroke = dir * sn > 0; // flexion decreasing for dir>0 when sin>0
          let elbow = (powerStroke ? 10 : 10 + 70 * Math.abs(sn)) * DEG * D * af;
          // lateral: the arm opposite to the fall goes out / up and paddles
          const opposite = F[2]! * sideSign < 0;
          let abd = (opposite ? (70 * DEG * D + 0.45 * amp * (0.5 + 0.5 * c)) : 35 * DEG * D) * al;
          flex += (opposite ? 15 * DEG * D * sn : 10 * DEG * D) * al;
          elbow += 20 * DEG * D * al;
          abd += 20 * DEG * D * af; // keep the windmilling arms clear of the trunk
          if (abd > 110 * DEG) abd = 110 * DEG;
          if (flex > 160 * DEG) flex = 160 * DEG;
          // smooth, speed-capped tracking of every DOF
          const t0 = 4 * k;
          T[3 * t0 + 2] = flex; T[3 * t0 + 5] = abd; T[3 * t0 + 8] = elbow; T[3 * t0 + 11] = (8 + 12 * (opposite ? al : 0)) * DEG * D;
          trackDof(T, t0, dt, OM, VS, AM);
          trackDof(T, t0 + 1, dt, OM, VS, AM);
          trackDof(T, t0 + 2, dt, OM, VE, AM);
          trackDof(T, t0 + 3, dt, OM, VC, AM);
          const wgt = D * 3 > 1 ? 1 : D * 3;
          sh.flexion = T[3 * t0]!; sh.abduction = T[3 * t0 + 3]!; sh.rotation = 0;
          writeJointDofs(rig, out.pose, sj, shoulderD(sh));
          out.poseWeight[sj] = wgt;
          out.tone[sj] = 1 + (params.tone - 1) * D; out.toneWeight[sj] = D;
          if (ej >= 0) {
            elb.flexion = T[3 * t0 + 6]!;
            writeJointDofs(rig, out.pose, ej, hingeD(elb));
            out.poseWeight[ej] = wgt;
            out.tone[ej] = 1 + (params.tone - 1) * D; out.toneWeight[ej] = D;
          }
          if (wj >= 0) {
            wr.flexion = 0; wr.radialDeviation = 0; wr.pronation = 0;
            writeJointDofs(rig, out.pose, wj, wristD(wr));
            out.poseWeight[wj] = 0.5 * wgt;
          }
          if (cj >= 0) {
            cl.elevation = T[3 * t0 + 9]!; cl.protraction = 0; cl.rotation = 0;
            addJointDofs(rig, ctx.below, out, scratch, cj, clavicleD(cl));
          }
        }
        // ---- light thoracic lean against the fall (additive) ----
        if (J.thoracic >= 0 && params.lean > 0) {
          sp.flexion = -6 * DEG * D * F[1]! * params.lean;
          sp.lateralBend = -6 * DEG * D * F[2]! * params.lean; // bend away from the fall side
          sp.rotation = 0;
          addJointDofs(rig, ctx.below, out, scratch, J.thoracic, spineD(sp));
        }
        return 'running';
      },
    };
  },
});
