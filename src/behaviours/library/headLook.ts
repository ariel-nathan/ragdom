/**
 * headLook: gaze at a world point or along a world direction, spread over
 * thoracic, neck and head, with natural limits and speed. Parameters can be changed
 * live (setParams), for example to follow a moving target every frame.
 *
 * Region: spine (thoracic only, a light additive twist / flexion on top of the
 * layers below), neck, head. Recommended priority: PRIORITY.upperBody (10–15),
 * above bodyBalance (0) and breathe (5), below reactions (flinch, 30+).
 *
 * Motion (eye-head-trunk coordination, without eyes):
 *  - The gaze angles (yaw, pitch) are measured in the frame of the part BELOW the
 *    thoracic joint (the lower trunk), so the thoracic share is part of the turn
 *    rather than turning the reference with it.
 *  - The total gaze follows the target with a fast critically damped response
 *    (`saccade` = 2 % settling time, 0.25 s: a 60° turn peaks around 450°/s,
 *    inside the 300–600°/s range of human head saccades; Zangemeister & Stark
 *    1981, Freedman 2008). The thoracic and neck shares follow more slowly
 *    (`settle`, 0.8 s) and the head takes up the difference: the head leads,
 *    then re-centres on the neck as the slower joints catch up.
 *  - Anatomical total: neck + head (cervical) up to ±80° yaw, plus the thoracic
 *    rotation (rig limit 33°): about ±113° in all. Beyond that the eyes would
 *    take over; they are not modelled, so the turn stops there. Yaw split: the
 *    thoracic takes 15 % of the turn, or more once the cervical part would exceed
 *    80°; the cervical part is split 53 % neck / 47 % head. Pitch: +70° up
 *    (45 % neck / 55 % head) to −80° down (15 % thoracic flexion, then 45/55).
 *  - A slow integral correction on the MEASURED head direction (from the sensor
 *    states) removes the steady tracking error of the joints (gravity on the
 *    head, motor compliance), up to ±12°.
 *  - Gaze stabilisation: the target is re-expressed in the trunk's current frame
 *    every step, so the gaze stays fixed in the world while the trunk sways or
 *    turns (`stabilise` = 1). At 0 the gaze is captured relative to the trunk
 *    when the target is set, and moves with it.
 *  - With no target (`mode: 'auto'`) it looks where the body is going: along the
 *    horizontal COM velocity when moving (> 0.3 m/s), toward the fall direction
 *    and down when the capture point leaves the support polygon, else straight
 *    ahead and slightly down. A little seeded drift (`drift`, degrees) keeps
 *    the head from looking frozen.
 * Events: 'onTarget' {error} when the gaze error first drops below 3° after a
 * target change (degrees, commanded vs. requested total, after the anatomical clamp).
 */
import type { RigInfo } from '../../rig/types.js';
import { partRestDirToWorld, worldDirToPartRest } from '../bodyFrame.js';
import { defineBehaviour } from '../params.js';
import { SmoothNoise, SpringSmoother } from '../signals.js';
import { writeJointDofs } from '../anatomy.js';
import { addJointDofs, spineD, DEG, spineAngles, upperJoints } from './upperBody.js';

/** Anatomical gaze limits (degrees) of the cervical spine (neck + head) and in total. */
export const HEAD_LOOK_LIMITS = Object.freeze({ cervicalYaw: 80, thoracicYaw: 33, pitchUp: 70, pitchDown: 80 });

export const headLook = defineBehaviour({
  id: 'headLook',
  doc: 'Gaze at a world point / direction (live via setParams) over thoracic, neck and head (up to ±113° yaw: cervical 80° + thoracic); saccade-like turn then settle; world-stabilised; auto mode looks where the body is heading or falling.',
  params: {
    mode: { default: 'point', options: ['point', 'direction', 'auto'], doc: "'point': look at world point x,y,z; 'direction': look along world direction x,y,z; 'auto': heading / fall direction." },
    x: { default: 0, min: -1000, max: 1000, doc: 'Target x (world point, or direction component).' },
    y: { default: 1.6, min: -1000, max: 1000, doc: 'Target y.' },
    z: { default: 10, min: -1000, max: 1000, doc: 'Target z.' },
    saccade: { default: 0.25, min: 0.05, max: 2, unit: 's', doc: 'Time for the total gaze to get within 2% of a new target (head leads).' },
    settle: { default: 0.8, min: 0.05, max: 4, unit: 's', doc: '2% time of the neck / thoracic share (head re-centres on the neck).' },
    trunk: { default: 1, min: 0, max: 2, doc: 'Scale of the thoracic share (0 = neck and head only, total yaw then ±80°).' },
    stabilise: { default: 1, min: 0, max: 1, doc: '1 = gaze fixed in the world against trunk motion; 0 = gaze moves with the trunk.' },
    drift: { default: 1.5, min: 0, max: 10, unit: 'deg', doc: 'Idle gaze drift amplitude (seeded noise).' },
  },
  create(params, rig: RigInfo) {
    const J = upperJoints(rig);
    if (J.neck < 0 || J.head < 0) throw new RangeError('headLook: rig needs neck and head joints');
    const chest = rig.partParent[rig.jointChild[J.neck]!]!;
    // reference frame: the parent of the thoracic joint's child (lower trunk), else the chest
    const ref = J.thoracic >= 0 ? rig.partParent[rig.jointChild[J.thoracic]!]! : chest;
    const headPart = rig.jointChild[J.head]!;
    const scratch = new Float32Array(rig.jointCount * 4);
    const V = new Float64Array(12);
    // views made once: subarray() allocates a new object per call
    const V_3_6 = V.subarray(3, 6), V_6_9 = V.subarray(6, 9), V_9_12 = V.subarray(9, 12);
    V[6] = 0; V[7] = 0; V[8] = 1; // head forward (rest axes)
    const yawTotal = new SpringSmoother(params.saccade), pitchTotal = new SpringSmoother(params.saccade);
    const yawSlow = new SpringSmoother(params.settle), pitchSlow = new SpringSmoother(params.settle);
    let noiseY: SmoothNoise | null = null, noiseP: SmoothNoise | null = null;
    const ang = spineAngles();
    const thAng = spineAngles();
    const evOnTarget = { error: 0 };
    // doubles live in a typed array (closure `let` doubles are re-boxed on every write)
    // 0 capturedYaw, 1 capturedPitch, 2 integral yaw, 3 integral pitch
    const S = new Float64Array(4);
    let first = true;
    let onTargetSent = false;
    let captured = false;
    const cervY = HEAD_LOOK_LIMITS.cervicalYaw * DEG, thY = HEAD_LOOK_LIMITS.thoracicYaw * DEG;
    const upP = HEAD_LOOK_LIMITS.pitchUp * DEG, dnP = HEAD_LOOK_LIMITS.pitchDown * DEG;
    const J45 = 45 * DEG, I_MAX = 12 * DEG, I_GAIN = 1.5;

    const setTimes = (): void => {
      yawTotal.setResponseTime(params.saccade); pitchTotal.setResponseTime(params.saccade);
      yawSlow.setResponseTime(params.settle); pitchSlow.setResponseTime(params.settle);
    };

    return {
      onStart(ctx) {
        noiseY = new SmoothNoise(ctx.rng.fork(1), 0.35, 1);
        noiseP = new SmoothNoise(ctx.rng.fork(2), 0.3, 1);
        first = true;
        onTargetSent = false;
        captured = false;
        S[2] = 0; S[3] = 0;
      },
      onParams() {
        setTimes();
        onTargetSent = false;
        captured = false;
      },
      update(ctx) {
        const s = ctx.sensors, st = s.states, dt = ctx.dt, out = ctx.out;
        // desired gaze direction (world) into V[0..2]
        const mode = params.mode;
        if (mode === 'point') {
          const h = 13 * headPart;
          V[0] = params.x - st[h]!; V[1] = params.y - st[h + 1]!; V[2] = params.z - st[h + 2]!;
        } else if (mode === 'direction') {
          V[0] = params.x; V[1] = params.y; V[2] = params.z;
        } else {
          const vx = s.comVel[0]!, vz = s.comVel[2]!;
          const sp = Math.sqrt(vx * vx + vz * vz);
          if (s.stabilityMargin < 0 && s.supportCount > 0) {
            V[0] = s.fallDirection[0]!; V[1] = -0.6; V[2] = s.fallDirection[2]!;
          } else if (sp > 0.3) {
            V[0] = vx / sp; V[1] = -0.15; V[2] = vz / sp;
          } else {
            V[0] = s.chestForward[0]!; V[1] = -0.15; V[2] = s.chestForward[2]!;
          }
        }
        worldDirToPartRest(rig, st, ref, V, V_3_6);
        let lx = V[3]!, ly = V[4]!, lz = V[5]!;
        let hz = Math.sqrt(lx * lx + lz * lz);
        let yaw = Math.atan2(lx, lz); // + = toward the character's left
        let pitch = Math.atan2(ly, hz); // + = up
        if (params.stabilise < 1) {
          if (!captured) { S[0] = yaw; S[1] = pitch; captured = true; }
          yaw = S[0]! + (yaw - S[0]!) * params.stabilise;
          pitch = S[1]! + (pitch - S[1]!) * params.stabilise;
        }
        const yMax = cervY + (J.thoracic >= 0 && params.trunk > 0 ? thY : 0);
        if (yaw > yMax) yaw = yMax; else if (yaw < -yMax) yaw = -yMax;
        if (pitch > upP) pitch = upP; else if (pitch < -dnP) pitch = -dnP;
        if (params.drift > 0 && noiseY && noiseP) {
          noiseY.step(dt); noiseP.step(dt);
          yaw += noiseY.value * params.drift * DEG;
          pitch += noiseP.value * params.drift * 0.6 * DEG;
        }
        if (first) {
          // start from the current neutral (below), not a jump: smoothers begin at zero gaze
          yawTotal.reset(0); pitchTotal.reset(0); yawSlow.reset(0); pitchSlow.reset(0);
          S[2] = 0; S[3] = 0;
          first = false;
        }
        yawTotal.step(yaw, dt); pitchTotal.step(pitch, dt);
        yawSlow.step(yaw, dt); pitchSlow.step(pitch, dt);
        const ys = yawSlow.value, ps = pitchSlow.value;
        // measured head direction in the reference frame → slow integral correction
        partRestDirToWorld(rig, st, headPart, V_6_9, V_9_12);
        worldDirToPartRest(rig, st, ref, V_9_12, V_3_6);
        lx = V[3]!; ly = V[4]!; lz = V[5]!; hz = Math.sqrt(lx * lx + lz * lz);
        const mYaw = Math.atan2(lx, lz), mPitch = Math.atan2(ly, hz);
        // integrate only near the settled state (no wind-up during the saccade)
        const settled = Math.abs(yaw - ys) < 3 * DEG && Math.abs(pitch - ps) < 3 * DEG;
        if (settled) {
          let iy = S[2]! + I_GAIN * dt * (yawTotal.value - mYaw), ip = S[3]! + I_GAIN * dt * (pitchTotal.value - mPitch);
          if (iy > I_MAX) iy = I_MAX; else if (iy < -I_MAX) iy = -I_MAX;
          if (ip > I_MAX) ip = I_MAX; else if (ip < -I_MAX) ip = -I_MAX;
          S[2] = iy; S[3] = ip;
        }
        const yt = yawTotal.value + S[2]!, pt = pitchTotal.value + S[3]!;
        // yaw split: thoracic 15 % of the slow signal, or whatever the cervical spine cannot take
        let thYaw = 0;
        if (J.thoracic >= 0 && params.trunk > 0) {
          const a = Math.abs(ys);
          let m = 0.15 * params.trunk * a;
          if (a - cervY > m) m = a - cervY;
          if (m > thY) m = thY;
          thYaw = ys < 0 ? -m : m;
        }
        let neckYaw = 0.53 * (ys - thYaw);
        if (neckYaw > J45) neckYaw = J45; else if (neckYaw < -J45) neckYaw = -J45;
        let headYaw = yt - thYaw - neckYaw;
        if (headYaw > J45) headYaw = J45; else if (headYaw < -J45) headYaw = -J45;
        // pitch split: looking down, the thoracic flexes 15 %
        const thPitch = J.thoracic >= 0 && params.trunk > 0 && ps < 0 ? 0.15 * params.trunk * ps : 0;
        const neckPitch = 0.45 * (ps - thPitch);
        const headPitch = pt - thPitch - neckPitch;
        // thoracic: light additive twist / flexion over the layers below
        if (J.thoracic >= 0 && params.trunk > 0) {
          thAng.flexion = -thPitch; thAng.lateralBend = 0; thAng.rotation = thYaw;
          addJointDofs(rig, ctx.below, out, scratch, J.thoracic, spineD(thAng));
        }
        // neck and head: absolute (pitch up = negative flexion), clamped to the limits
        ang.flexion = -neckPitch; ang.lateralBend = 0; ang.rotation = neckYaw;
        writeJointDofs(rig, out.pose, J.neck, spineD(ang));
        ang.flexion = -headPitch; ang.lateralBend = 0; ang.rotation = headYaw;
        writeJointDofs(rig, out.pose, J.head, spineD(ang));
        out.poseWeight[J.neck] = 1;
        out.poseWeight[J.head] = 1;
        const ey = yaw - yawTotal.value, ep = pitch - pitchTotal.value;
        const err = Math.sqrt(ey * ey + ep * ep) / DEG;
        if (!onTargetSent && err < 3) {
          onTargetSent = true;
          evOnTarget.error = err;
          ctx.emit('onTarget', evOnTarget);
        }
        return 'running';
      },
    };
  },
});
