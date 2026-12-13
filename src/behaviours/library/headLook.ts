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
import type { BehaviourContext, BehaviourStatus } from '../types.js';
import { SmoothNoise, SpringSmoother } from '../signals.js';
import { writeJointDofs } from '../anatomy.js';
import { addJointDofs, upperJoints } from './upperBody.js';

/** Local (not imported): under module runners that wrap imports in getters (vitest), every read
 *  of an imported number is a getter call whose double result is boxed (16 B) on hot paths. */
const DEG = Math.PI / 180;

/** Anatomical gaze limits (degrees) of the cervical spine (neck + head) and in total. */
export const HEAD_LOOK_LIMITS = Object.freeze({ cervicalYaw: 80, thoracicYaw: 33, pitchUp: 70, pitchDown: 80 });

const CERV_Y = HEAD_LOOK_LIMITS.cervicalYaw * DEG, TH_Y = HEAD_LOOK_LIMITS.thoracicYaw * DEG;
const UP_P = HEAD_LOOK_LIMITS.pitchUp * DEG, DN_P = HEAD_LOOK_LIMITS.pitchDown * DEG;
const J45 = 45 * DEG, I_MAX = 12 * DEG, I_GAIN = 1.5;

interface HeadLookParams {
  mode: 'point' | 'direction' | 'auto'; x: number; y: number; z: number; saccade: number; settle: number;
  trunk: number; stabilise: number; drift: number;
}

/**
 * The behaviour instance. A class rather than closures in create(): the methods are one
 * function for all instances, so V8 optimises them fully however many characters run
 * headLook (closures created per instance share feedback but get weaker code after the
 * first, which boxes doubles: measured ~90 B per update).
 */
class HeadLook {
  private readonly J: ReturnType<typeof upperJoints>;
  private readonly ref: number;
  private readonly headPart: number;
  private readonly scratch: Float32Array;
  private readonly V = new Float64Array(12);
  // views made once: subarray() allocates a new object per call
  private readonly V_3_6: Float64Array;
  private readonly V_6_9: Float64Array;
  private readonly V_9_12: Float64Array;
  private readonly yawTotal: SpringSmoother;
  private readonly pitchTotal: SpringSmoother;
  private readonly yawSlow: SpringSmoother;
  private readonly pitchSlow: SpringSmoother;
  private noiseY: SmoothNoise | null = null;
  private noiseP: SmoothNoise | null = null;
  /** Joint DOFs (flexion, lateral bend, rotation). */
  private readonly DV = new Float64Array(3);
  private readonly evOnTarget = { error: 0.5 };
  /** 0 capturedYaw, 1 capturedPitch, 2 integral yaw, 3 integral pitch. */
  private readonly S = new Float64Array(4);
  /**
   * Numeric params copied at start / onParams (x, y, z, trunk, stabilise, drift): reading a
   * double field of a params object whose hidden class varies between instances is a
   * polymorphic load, which boxes the value.
   */
  private readonly P = new Float64Array(6);
  private first = true;
  private onTargetSent = false;
  private captured = false;

  constructor(private readonly params: Readonly<HeadLookParams>, private readonly rig: RigInfo) {
    const J = (this.J = upperJoints(rig));
    if (J.neck < 0 || J.head < 0) throw new RangeError('headLook: rig needs neck and head joints');
    const chest = rig.partParent[rig.jointChild[J.neck]!]!;
    // reference frame: the parent of the thoracic joint's child (lower trunk), else the chest
    this.ref = J.thoracic >= 0 ? rig.partParent[rig.jointChild[J.thoracic]!]! : chest;
    this.headPart = rig.jointChild[J.head]!;
    this.scratch = new Float32Array(rig.jointCount * 4);
    const V = this.V;
    this.V_3_6 = V.subarray(3, 6); this.V_6_9 = V.subarray(6, 9); this.V_9_12 = V.subarray(9, 12);
    V[6] = 0; V[7] = 0; V[8] = 1; // head forward (rest axes)
    this.yawTotal = new SpringSmoother(params.saccade); this.pitchTotal = new SpringSmoother(params.saccade);
    this.yawSlow = new SpringSmoother(params.settle); this.pitchSlow = new SpringSmoother(params.settle);
  }

  private copyParams(): void {
    const p = this.params, P = this.P;
    P[0] = p.x; P[1] = p.y; P[2] = p.z; P[3] = p.trunk; P[4] = p.stabilise; P[5] = p.drift;
  }

  onStart(ctx: BehaviourContext): void {
    this.copyParams();
    this.noiseY = new SmoothNoise(ctx.rng.fork(1), 0.35, 1);
    this.noiseP = new SmoothNoise(ctx.rng.fork(2), 0.3, 1);
    this.first = true;
    this.onTargetSent = false;
    this.captured = false;
    this.S[2] = 0; this.S[3] = 0;
  }

  onParams(): void {
    const p = this.params;
    this.copyParams();
    this.yawTotal.setResponseTime(p.saccade); this.pitchTotal.setResponseTime(p.saccade);
    this.yawSlow.setResponseTime(p.settle); this.pitchSlow.setResponseTime(p.settle);
    this.onTargetSent = false;
    this.captured = false;
  }

  update(ctx: BehaviourContext): BehaviourStatus {
    const params = this.params, P = this.P, rig = this.rig, J = this.J, V = this.V, S = this.S, DV = this.DV;
    const yawTotal = this.yawTotal, pitchTotal = this.pitchTotal, yawSlow = this.yawSlow, pitchSlow = this.pitchSlow;
    const s = ctx.sensors, st = s.states, dt = ctx.dt, out = ctx.out;
    // desired gaze direction (world) into V[0..2]
    const mode = params.mode;
    if (mode === 'point') {
      const h = 13 * this.headPart;
      V[0] = P[0]! - st[h]!; V[1] = P[1]! - st[h + 1]!; V[2] = P[2]! - st[h + 2]!;
    } else if (mode === 'direction') {
      V[0] = P[0]!; V[1] = P[1]!; V[2] = P[2]!;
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
    worldDirToPartRest(rig, st, this.ref, V, this.V_3_6);
    let lx = V[3]!, ly = V[4]!, lz = V[5]!;
    let hz = Math.sqrt(lx * lx + lz * lz);
    let yaw = Math.atan2(lx, lz); // + = toward the character's left
    let pitch = Math.atan2(ly, hz); // + = up
    if (P[4]! < 1) {
      if (!this.captured) { S[0] = yaw; S[1] = pitch; this.captured = true; }
      yaw = S[0]! + (yaw - S[0]!) * P[4]!;
      pitch = S[1]! + (pitch - S[1]!) * P[4]!;
    }
    const yMax = CERV_Y + (J.thoracic >= 0 && P[3]! > 0 ? TH_Y : 0);
    yaw = Math.max(-yMax, Math.min(yMax, yaw));
    pitch = Math.max(-DN_P, Math.min(UP_P, pitch));
    const nY = this.noiseY, nP = this.noiseP;
    if (P[5]! > 0 && nY && nP) {
      nY.step(dt); nP.step(dt);
      yaw += nY.value * P[5]! * DEG;
      pitch += nP.value * P[5]! * 0.6 * DEG;
    }
    if (this.first) {
      // start from the current neutral (below), not a jump: smoothers begin at zero gaze
      yawTotal.reset(0); pitchTotal.reset(0); yawSlow.reset(0); pitchSlow.reset(0);
      S[2] = 0; S[3] = 0;
      this.first = false;
    }
    // inputs through the target field: a computed double passed as an argument is boxed
    yawTotal.target = yaw; pitchTotal.target = pitch; yawSlow.target = yaw; pitchSlow.target = pitch;
    yawTotal.advance(dt); pitchTotal.advance(dt); yawSlow.advance(dt); pitchSlow.advance(dt);
    const ys = yawSlow.value, ps = pitchSlow.value;
    // measured head direction in the reference frame → slow integral correction
    partRestDirToWorld(rig, st, this.headPart, this.V_6_9, this.V_9_12);
    worldDirToPartRest(rig, st, this.ref, this.V_9_12, this.V_3_6);
    lx = V[3]!; ly = V[4]!; lz = V[5]!; hz = Math.sqrt(lx * lx + lz * lz);
    const mYaw = Math.atan2(lx, lz), mPitch = Math.atan2(ly, hz);
    // integrate only near the settled state (no wind-up during the saccade)
    if (Math.abs(yaw - ys) < 3 * DEG && Math.abs(pitch - ps) < 3 * DEG) {
      S[2] = Math.max(-I_MAX, Math.min(I_MAX, S[2]! + I_GAIN * dt * (yawTotal.value - mYaw)));
      S[3] = Math.max(-I_MAX, Math.min(I_MAX, S[3]! + I_GAIN * dt * (pitchTotal.value - mPitch)));
    }
    const yt = yawTotal.value + S[2]!, pt = pitchTotal.value + S[3]!;
    // yaw split: thoracic 15 % of the slow signal, or whatever the cervical spine cannot take
    const trunkOn = J.thoracic >= 0 && P[3]! > 0;
    const ay = Math.abs(ys);
    const m = trunkOn ? Math.min(TH_Y, Math.max(0.15 * P[3]! * ay, ay - CERV_Y)) : 0;
    const thYaw = ys < 0 ? -m : m;
    const neckYaw = Math.max(-J45, Math.min(J45, 0.53 * (ys - thYaw)));
    const headYaw = Math.max(-J45, Math.min(J45, yt - thYaw - neckYaw));
    // pitch split: looking down, the thoracic flexes 15 %
    const thPitch = trunkOn ? 0.15 * P[3]! * Math.min(0, ps) : 0;
    const neckPitch = 0.45 * (ps - thPitch);
    const headPitch = pt - thPitch - neckPitch;
    // thoracic: light additive twist / flexion over the layers below
    if (trunkOn) {
      DV[0] = -thPitch; DV[1] = 0; DV[2] = thYaw;
      addJointDofs(rig, ctx.below, out, this.scratch, J.thoracic, DV);
    }
    // neck and head: absolute (pitch up = negative flexion), clamped to the limits
    DV[0] = -neckPitch; DV[1] = 0; DV[2] = neckYaw;
    writeJointDofs(rig, out.pose, J.neck, DV);
    DV[0] = -headPitch; DV[1] = 0; DV[2] = headYaw;
    writeJointDofs(rig, out.pose, J.head, DV);
    out.poseWeight[J.neck] = 1;
    out.poseWeight[J.head] = 1;
    if (!this.onTargetSent) {
      const ey = yaw - yawTotal.value, ep = pitch - pitchTotal.value;
      const err = Math.sqrt(ey * ey + ep * ep) / DEG;
      if (err < 3) {
        this.onTargetSent = true;
        this.evOnTarget.error = err;
        ctx.emit('onTarget', this.evOnTarget);
      }
    }
    return 'running';
  }
}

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
    return new HeadLook(params, rig);
  },
});
