/**
 * Airborne stage of `bodyFall` (air* params): what the body does while it is unsupported and falling (walked off a ledge,
 * launched, dropped), and how it meets the ground. It runs inside the fall layer's PROTECT phase, before the first impact,
 * and is blended over the protective pose by its own weight (the protective pose and the reach IK are the fallback, and what
 * takes over for a landing that is not feet first). Everything goes through the joint targets and tones: no external force.
 *
 * Stages (mode):
 *  1 FLIGHT  activates once the body has been airborne airDelay s with at least airMinFlight s of fall left (a ballistic
 *            prediction from the clearance of the lowest part over the ground probed under the predicted landing point), and
 *            only for an upright body (pelvis within 30 deg, trunk not tumbling) whose fall began in the air, unless
 *            airLongFlight s of fall are left: a
 *            body tipping over a ledge or down a slope is briefly airborne too, and is left to the protective fall. A
 *            contact while more than AIR_BRUSH_T s of flight were predicted (a foot brushing the ledge) ends the stage
 *            instead of counting as the landing.
 *            - Flail: the arms windmill (shoulder flexion / abduction ellipse, elbow following) in the sense of the trunk's
 *              pitch rate (the arms circling with the rotation take angular momentum from the trunk), the legs pedal in
 *              alternation; seeded frequency, phase and amplitude per limb, amplitude growing with the body's rotation rate.
 *            - Orient: an attitude planner about the horizontal rotation axis. The angle still to turn to upright is compared
 *              with what the current rotation gives by the predicted landing time; a tuck (hips, knees, spine flexed, arms in)
 *              speeds the rotation up (to about AIR_TUCK_GAIN x), a layout (body straight, arms up) slows it. Near upright
 *              the hips (flexion, ab/adduction) are servoed on the predicted pelvis tilt so the legs point down.
 *            - Anticipate: inside airBraceTime of the predicted landing, a feet-first attitude braces: legs reach down with bent
 *              knees at airLegTone, arms forward and out, chin tucked. A landing that cannot be feet first (predicted tilt
 *              past ~55 deg) fades the stage out, so the protective direction pose with the arms reaching for the ground does
 *              the bracing. A long drop (predicted landing speed above airHighSpeed) guards the head with the forearms.
 *  2 LAND    from the first foot contact, by the measured landing speed (COM vertical speed at contact):
 *            - small (< airSmallSpeed), upright, slow sideways (< airRecoverSpeed), airRecover on: absorb with the legs
 *              (overdamped, airLandTone), then rise over AIR_RISE_TIME toward a slight crouch with the centre of mass kept
 *              over the feet (capture-point feedback on ankles and hips; the ankles also take the ground pitch measured under
 *              the feet at contact); once the pelvis is back up (AIR_STAND_HEIGHT of its standing height over the feet) and
 *              the COM slower than airQuietSpeed for airQuietTime, 'airRecovered' is emitted: the host hands the body back to balance
 *              (recoverFromAir). A stand that goes wrong (chest tilt past 55 deg, capture point 0.25 m from the feet midpoint, a
 *              non-foot contact, airStandTime) is given up: the stage fades out and the protective fall carries on.
 *            - medium: deep absorb (airAbsorbTone, overdamped; knees and ankles yield only: their targets never extend past
 *              the measured angle), hips and spine firm (airHipTone) against a jackknife. Trunk, arms and head fade to the
 *              protective pose after airAbsorbTime; the legs keep yielding until the first non-foot impact (controlled
 *              collapse into the fall's own impact / roll / rest).
 *            - high (>= airHighSpeed): crumple: legs and trunk drop to airCrumpleTone (heavily damped), trunk folds forward,
 *              ankles plantarflex so the body sits back off its feet, chin tucked, forearms by the head; the upper body
 *              fades to the protective pose after airAbsorbTime + 0.1 s, the legs at the first impact.
 *            The landing class predicted in flight also sets the leg lead (airLead x AIR_LEAD_MEDIUM for a medium landing,
 *            the full lead for a high one).
 * Events: 'airborne' {timeToLand, landingSpeed} (activation), 'airLanded' {speed, landing: small|medium|high, part}, and with
 * airRecover 'airRecovered' {after}, 'airStandAbandoned' {reason}.
 * Not active: at consciousness 0, in a staged descent, after the first impact. Allocation-free.
 */
import type { RigInfo } from '../../../rig/types.js';
import { legRatio } from '../../rigScale.js';
import { getJointAngles, jointDofs, writeJointDofs } from '../../anatomy.js';
import { measureJoint } from './fall.js';
import type { BehaviourContext } from '../../types.js';
import type { QueryHit } from '../../../backend/types.js';
import type { FallParams } from './fall.js';
import { AIR_BRACE, AIR_CRUMPLE, AIR_GUARD_ARMS, AIR_LAYOUT, AIR_READY, AIR_SOFT, AIR_STAND, AIR_ABSORB, AIR_TUCK, type FallPoseSpec } from './poses.js';

const DEG = Math.PI / 180;
const STRIDE = 13;
const G = 9.81;
/** Rotation rate gain of a full tuck over the extended body (inertia ratio about a horizontal axis, roughly 1.8). */
const AIR_TUCK_GAIN = 1.8;
/** COM height (m above the ground) taken as "landed" for the attitude planner (between feet-first ~0.95 and lying ~0.2). */
const PLAN_COM_H = 0.7;
/** Hand back once the pelvis is this share of its standing height above the feet (balance gives up below ~0.8). */
const AIR_STAND_HEIGHT = 0.9;
/** Capture-point feedback while rising (deg per m of error; as the staged descent's defaults). */
const FB_ANKLE = 150, FB_HIP = 250, FB_LAT = 100;
/** Small landing: the rise from the absorb to the stand (s; 0.3 s nearly unloaded the feet on the 15 deg slope). */
const AIR_RISE_TIME = 0.6;
/** A contact while this much predicted flight (s) was still left is a brush, not the landing. */
const AIR_BRUSH_T = 0.12;
/** Largest horizontal lead of the feet ahead of the COM at landing (m). */
const AIR_LEAD_MAX = 0.45;
/** Share of the lead used for a medium landing (see plan()). */
const AIR_LEAD_MEDIUM = 0.7;

export const AIR_FLIGHT = 1, AIR_LAND = 2;
const L_SMALL = 0, L_MEDIUM = 1, L_HIGH = 2;
const LANDINGS = ['small', 'medium', 'high'] as const;

function table(rig: RigInfo, spec: FallPoseSpec): Float64Array {
  const J = rig.jointCount, t = new Float64Array(3 * J);
  for (let j = 0; j < J; j++) {
    const v = spec[rig.jointNames[j]!];
    if (!v) continue;
    const n = jointDofs(rig, j).length;
    for (let d = 0; d < n; d++) t[3 * j + d] = (v[d] ?? 0) * DEG;
  }
  return t;
}

export class AirborneStage {
  /** Stage weight over the protective pose (0..1) and mode (0 off, AIR_FLIGHT, AIR_LAND). */
  weight = 0;
  mode = 0;
  /** 1 once 'airRecovered' was emitted (the stand is held until the host stops the layer). */
  recovered = 0;
  /** Predicted time to land (s) and landing speed (m/s), updated in flight. */
  tLand = 0;
  vLand = 0;
  private readonly J: number;
  private readonly dof: Int8Array;
  private readonly reg: Int8Array; // 0 arm, 1 leg, 2 spine, 3 neck
  private readonly sd: Int8Array; // 0 left, 1 right, -1 mid
  private readonly kind: Int8Array; // 1 shoulder, 2 elbow, 3 hip, 4 knee, 5 ankle, 0 other
  private readonly tReady: Float64Array; private readonly tTuck: Float64Array; private readonly tLayout: Float64Array;
  private readonly tBrace: Float64Array; private readonly tAbsorb: Float64Array; private readonly tStand: Float64Array;
  private readonly tCrumple: Float64Array; private readonly tGuard: Float64Array; private readonly tSoft: Float64Array;
  private readonly guardMask: Uint8Array;
  private readonly q: Float32Array;
  private readonly mq = new Float64Array(4);
  private readonly mqf: Float32Array;
  private readonly ang: Record<string, number> = { flexion: 0, abduction: 0, rotation: 0, dorsiflexion: 0, inversion: 0 };
  private readonly v = new Float64Array(3);
  private readonly feet: Int32Array;
  private readonly pelvis: number;
  private readonly standH: number;
  private readonly ray: [number, number, number] = [0, 0, 0];
  private readonly down: [number, number, number] = [0, -1, 0];
  private readonly hit: QueryHit = { body: -1, userData: -1, distance: 0, point: [0, 0, 0], normal: [0, 1, 0] };
  /** Per limb (armL, armR, legL, legR): phase, frequency (Hz), amplitude scale, windmill sense. */
  private readonly ph = new Float64Array(4);
  private readonly fq = new Float64Array(4);
  private readonly am = new Float64Array(4);
  private readonly sense = new Float64Array(2);
  private t0 = 0; private tl = 0; private tOut = -1; private landing = 0; private tuck = 0; private layout = 0;
  private brace = 0; private guard = 0; private ff = 1; private hipF = 0; private hipL = 0;
  private vPre = 0; private quiet = 0; private slopeF = 0; private fbF = 0; private fbL = 0; private wIn = 0; private landed = 0; private fx = 0; private fz = 1;

  /** Leg length over the stock leg length (rigScale.legRatio; exactly 1 on the stock body). */
  private readonly kL: number;

  constructor(private readonly rig: RigInfo, private readonly params: FallParams) {
    this.kL = legRatio(rig);
    const J = rig.jointCount;
    this.J = J;
    this.dof = new Int8Array(J); this.reg = new Int8Array(J); this.sd = new Int8Array(J); this.kind = new Int8Array(J);
    for (let j = 0; j < J; j++) {
      const r = rig.jointRegion[j], n = rig.jointNames[j]!;
      this.dof[j] = jointDofs(rig, j).length;
      this.reg[j] = r === 'arm_l' || r === 'arm_r' ? 0 : r === 'leg_l' || r === 'leg_r' ? 1 : r === 'spine' ? 2 : 3;
      this.sd[j] = r === 'arm_l' || r === 'leg_l' ? 0 : r === 'arm_r' || r === 'leg_r' ? 1 : -1;
      this.kind[j] = n.startsWith('shoulder') ? 1 : n.startsWith('elbow') ? 2 : n.startsWith('hip') ? 3 : n.startsWith('knee') ? 4 : n.startsWith('ankle') ? 5 : 0;
    }
    this.tReady = table(rig, AIR_READY); this.tTuck = table(rig, AIR_TUCK); this.tLayout = table(rig, AIR_LAYOUT);
    this.tBrace = table(rig, AIR_BRACE); this.tAbsorb = table(rig, AIR_ABSORB); this.tStand = table(rig, AIR_STAND);
    this.tCrumple = table(rig, AIR_CRUMPLE); this.tSoft = table(rig, AIR_SOFT); this.tGuard = table(rig, AIR_GUARD_ARMS);
    this.guardMask = new Uint8Array(J);
    for (let j = 0; j < J; j++) if (this.reg[j] === 0 || this.reg[j] === 3) this.guardMask[j] = 1;
    this.q = new Float32Array(4 * J);
    this.mqf = new Float32Array(4 * J);
    this.feet = Int32Array.of(rig.footL, rig.footR);
    this.pelvis = rig.pelvis;
    const P = rig.partRestPosition;
    this.standH = P[3 * rig.pelvis + 1]! - 0.5 * (P[3 * rig.footL + 1]! + P[3 * rig.footR + 1]!);
  }

  reset(): void {
    this.weight = 0; this.mode = 0; this.recovered = 0; this.landed = 0; this.tOut = -1; this.wIn = 0;
    this.tuck = 0; this.layout = 0; this.brace = 0; this.guard = 0; this.ff = 1; this.hipF = 0; this.hipL = 0; this.fbF = 0; this.fbL = 0;
  }

  /** Ballistic landing prediction from the lowest part's clearance over the ground under the predicted landing point: tLand, vLand. */
  private predict(ctx: BehaviourContext): void {
    const s = ctx.sensors, st = s.states;
    let low = Infinity;
    for (let i = 0; i < this.rig.partCount; i++) { const y = st[i * STRIDE + 1]!; if (y < low) low = y; }
    const vy = s.comVel[1]!;
    // two passes: ground under the COM, then under the COM's predicted position at that landing time
    let gy = 0, t = 0;
    for (let k = 0; k < 2; k++) {
      this.ray[0] = s.com[0]! + s.comVel[0]! * t; this.ray[1] = s.com[1]!; this.ray[2] = s.com[2]! + s.comVel[2]! * t;
      gy = ctx.world.raycast(this.ray, this.down, 60, this.hit) ? this.hit.point[1] : s.com[1]! - 60;
      const d = Math.max(0, low - 0.05 - gy);
      t = (vy + Math.sqrt(vy * vy + 2 * G * d)) / G;
      this.vLand = Math.sqrt(vy * vy + 2 * G * d);
    }
    this.tLand = t;
  }

  /**
   * One step. phase: the fall's phase; fx, fz: the fall's held heading. Returns nothing; sets weight / mode and emits events.
   * The stand (small landings) runs only with airRecover.
   */
  update(ctx: BehaviourContext, phase: number, fx: number, fz: number, impactSeen: boolean): void {
    const p = this.params, s = ctx.sensors, dt = ctx.dt, t = ctx.elapsed, st = s.states;
    this.fx = fx; this.fz = fz;
    if (!p.air || !(p.consciousness > 0) || phase !== 0 || impactSeen) {
      if (this.mode !== 0 && this.recovered === 0) { this.mode = 0; this.tOut = t; }
      this.fade(dt, 0.1);
      return;
    }
    const footDown = s.partContact[this.feet[0]!] === 1 || s.partContact[this.feet[1]!] === 1 || s.footL.contact || s.footR.contact;
    if (this.mode === 0) {
      if (s.airborne && s.airTime >= p.airDelay) {
        this.predict(ctx);
        // a real flight: upright (pelvis within 30 deg, not tumbling) with a little fall left, or a long fall left whatever
        // the attitude. A body tipping over a ledge or down a slope is briefly airborne too: its protective fall is left alone
        // (measured: without this gate phase 3 lost 19 of 20 ledge runs and 8 slope-up-backward runs, head impulse)
        // Also only for a fall that began in the air (airborne since the layer started): a fall that started on the ground
        // (pushed off a ledge) and then left it is a topple, also left to the protective fall unless the flight is long
        // (the 21-part body's phase 3 ledge-forward lost 2/10 to the stage's short flight otherwise).
        const tw = s.trunkAngVel, upright = s.pelvisUp[1]! > Math.cos(30 * DEG) && tw[0]! * tw[0]! + tw[2]! * tw[2]! < 4 && s.airTime >= t - 2 * dt;
        if (this.tLand >= p.airLongFlight || upright && (this.tLand >= p.airMinFlight || this.landed === 0 && this.tLand >= 0.05 && s.airTime >= 0.2)) {
          this.mode = AIR_FLIGHT; this.t0 = t; this.vPre = Math.max(0, -s.comVel[1]!); this.wIn = 0; this.tOut = -1; this.landed = 0;
          const rng = ctx.rng;
          for (let k = 0; k < 4; k++) { this.ph[k] = 2 * Math.PI * rng.next(); this.fq[k] = p.airFlailFreq * (0.8 + 0.4 * rng.next()); this.am[k] = 0.75 + 0.5 * rng.next(); }
          this.sense[0] = rng.next() < 0.5 ? 1 : -1; this.sense[1] = rng.next() < 0.6 ? this.sense[0]! : -this.sense[0]!;
          ctx.emit('airborne', { timeToLand: this.tLand, landingSpeed: this.vLand });
        }
      }
      if (this.mode === 0) { this.fade(dt, 0.1); return; }
    }
    if (this.mode === AIR_FLIGHT) {
      if ((footDown || !s.airborne) && this.tLand > AIR_BRUSH_T) {
        // touched long before the predicted landing (a foot brushing a ledge's edge, a hand on a wall): not the landing; the
        // stage ends and may start again once the body is airborne again
        this.mode = 0; this.tOut = t; this.fade(dt, 0.1);
        return;
      }
      if (footDown || !s.airborne) {
        // landed: by the measured landing speed (COM vertical) and attitude
        // the COM's downward speed on the last flight step (the contact step's reading is already braked by the contact)
        const vs = Math.max(this.vPre, -s.comVel[1]!);
        const pu = s.pelvisUp[1]!, hs = Math.sqrt(s.comVel[0]! ** 2 + s.comVel[2]! ** 2);
        this.landing = vs >= p.airHighSpeed ? L_HIGH : vs < p.airSmallSpeed && footDown && pu > Math.cos(25 * DEG) && hs < p.airRecoverSpeed && p.airRecover ? L_SMALL : L_MEDIUM;
        if (!footDown) this.landing = L_MEDIUM;
        this.mode = AIR_LAND; this.tl = t; this.landed = 1; this.quiet = 0;
        // ground pitch under the feet along the heading (rising ahead > 0): the ankles take it so the shanks stand vertical
        {
          const fl = this.feet[0]! * STRIDE, fr = this.feet[1]! * STRIDE;
          this.ray[0] = 0.5 * (st[fl]! + st[fr]!); this.ray[1] = Math.max(st[fl + 1]!, st[fr + 1]!) + 0.3; this.ray[2] = 0.5 * (st[fl + 2]! + st[fr + 2]!);
          const n = this.hit.normal;
          this.slopeF = ctx.world.raycast(this.ray, this.down, 1, this.hit) ? Math.atan2(-(n[0] * fx + n[2] * fz), n[1]) : 0;
          this.slopeF = Math.min(25 * DEG, Math.max(-25 * DEG, this.slopeF));
        } this.fbF = 0; this.fbL = 0;
        ctx.emit('airLanded', { speed: vs, landing: LANDINGS[this.landing]!, part: footDown ? 'foot' : 'other' });
      } else {
        this.predict(ctx);
        this.plan(ctx);
        this.vPre = Math.max(0, -s.comVel[1]!);
      }
    }
    if (this.mode === AIR_LAND) {
      const since = t - this.tl;
      if (this.landing === L_SMALL) {
        // stand: capture point relative to the feet midpoint, in the heading frame
        const fl = this.feet[0]! * STRIDE, fr = this.feet[1]! * STRIDE;
        const ex = s.capturePoint[0]! - 0.5 * (st[fl]! + st[fr]!), ez = s.capturePoint[2]! - 0.5 * (st[fl + 2]! + st[fr + 2]!);
        this.fbF = ex * fx + ez * fz; this.fbL = ex * fz - ez * fx;
        const tilt = Math.acos(Math.min(1, Math.max(-1, s.chestUp[1]!)));
        const ph = st[this.pelvis * STRIDE + 1]! - 0.5 * (st[fl + 1]! + st[fr + 1]!);
        if (this.recovered === 0) {
          let why = '';
          if (tilt > 55 * DEG) why = 'tilt';
          else if (Math.sqrt(this.fbF * this.fbF + this.fbL * this.fbL) > 0.25) why = 'capturePoint';
          else if (s.nonFootContact) why = 'contact';
          else if (since > p.airStandTime) why = 'timeout';
          if (why !== '') { ctx.emit('airStandAbandoned', { reason: why }); this.mode = 0; this.tOut = t; this.fade(dt, 0.15); return; }
          const sp = Math.sqrt(s.comVel[0]! ** 2 + s.comVel[1]! ** 2 + s.comVel[2]! ** 2);
          this.quiet = since > 0.25 && ph >= AIR_STAND_HEIGHT * this.standH && sp < p.airQuietSpeed ? this.quiet + dt : 0;
          if (this.quiet >= p.airQuietTime) {
            this.recovered = 1;
            ctx.emit('airRecovered', { after: since });
          }
        }
      } else if (since > p.airStandTime) {
        // medium / high: the knees and ankles keep yielding until the first non-foot impact (the fall's IMPACT phase ends
        // the stage; the protective collapse pose straightened the knees again and held the body in a squat)
        this.mode = 0; this.tOut = t;
      }
    }
    if (this.mode === 0) { this.fade(dt, 0.2); return; }
    this.wIn = Math.min(1, this.wIn + dt / p.airFadeIn);
    const a = this.wIn;
    // a landing that cannot be feet first: the brace is the protective pose's (the stage fades out over the brace window)
    const k = this.mode === AIR_FLIGHT ? 1 - this.brace * (1 - this.ff) : 1;
    this.weight = a * a * (3 - 2 * a) * k;
  }

  /** Weight down to 0 over T s (at once when the stage never ran). */
  private fade(dt: number, T: number): void {
    if (this.weight <= 0) return;
    this.weight = Math.max(0, this.weight - (this.tOut >= 0 ? dt / T : 1));
  }

  /** Flight planner: tuck / layout from the angle still to turn, brace progress, feet-first feasibility, leg servo. */
  private plan(ctx: BehaviourContext): void {
    const s = ctx.sensors, p = this.params;
    const w = s.trunkAngVel, wx = w[0]!, wz = w[2]!;
    const wh = Math.sqrt(wx * wx + wz * wz);
    const ux = s.pelvisUp[0]!, uy = s.pelvisUp[1]!, uz = s.pelvisUp[2]!;
    // time the COM needs to come down to PLAN_COM_H over the ground under it
    const vy = s.comVel[1]!;
    this.ray[0] = s.com[0]!; this.ray[1] = s.com[1]!; this.ray[2] = s.com[2]!;
    const gy = ctx.world.raycast(this.ray, this.down, 60, this.hit) ? this.hit.point[1] : s.com[1]! - 60;
    const d = Math.max(0, s.com[1]! - gy - PLAN_COM_H * this.kL);
    const tc = (vy + Math.sqrt(vy * vy + 2 * G * d)) / G;
    let tuck = 0, layout = 0;
    if (wh > 1) {
      // angle of the pelvis up axis from vertical about the rotation axis n = ω_h / |ω_h|: sin = (Y × u)·n, cos = u·Y
      const nx = wx / wh, nz = wz / wh;
      const sn = uz * nx - ux * nz; // (Y × u) = (uz, 0, -ux)
      let phi = Math.atan2(sn, uy);
      if (phi < 0) phi += 2 * Math.PI;
      let need = 2 * Math.PI - phi; // still to turn (in the sense of the rotation) to upright
      if (need > 2 * Math.PI - 0.35) need = 0; // within ~20 deg past upright: already there
      const wExt = wh / (1 + (AIR_TUCK_GAIN - 1) * this.tuck);
      const r0 = wExt * tc, r1 = AIR_TUCK_GAIN * r0;
      if (need <= r0) layout = Math.min(1, (r0 - need) / 0.8);
      else if (need <= r1 * 1.05) tuck = Math.min(1, (need / Math.max(1e-3, r0) - 1) / (AIR_TUCK_GAIN - 1));
      else {
        // cannot come round: land as far as possible from head-down (phi = pi)
        const e0 = Math.abs(Math.PI - ((phi + r0) % (2 * Math.PI))), e1 = Math.abs(Math.PI - ((phi + r1) % (2 * Math.PI)));
        tuck = e1 > e0 ? 1 : 0; layout = e1 > e0 ? 0 : 0.5;
      }
      // the tuck opens again before the landing (the legs must reach down): at most (tc / 0.25) of it in the last 0.25 s
      tuck *= Math.min(1, tc / 0.25);
    }
    const kr = Math.min(1, ctx.dt / 0.08);
    this.tuck += (tuck - this.tuck) * kr;
    this.layout += (layout - this.layout) * kr;
    // brace progress over the last airBraceTime of the flight
    const tl = this.tLand;
    this.brace = Math.min(1, Math.max(0, 1 - (tl - 0.03) / Math.max(1e-3, p.airBraceTime)));
    // predicted pelvis tilt at the landing (small-angle), in the heading frame: forward (about the left axis), left
    const fx = this.fx, fz = this.fz, lx = fz, lz = -fx;
    const tt = Math.min(0.4, tl);
    const pitchF = Math.atan2(ux * fx + uz * fz, uy) + (wx * lx + wz * lz) * tt;
    const rollL = Math.atan2(ux * lx + uz * lz, uy) - (wx * fx + wz * fz) * tt;
    const tilt = Math.sqrt(pitchF * pitchF + rollL * rollL);
    const ffT = Math.min(1, Math.max(0, (55 * DEG - tilt) / (20 * DEG)));
    this.ff += (ffT - this.ff) * kr;
    // lead: the feet land ahead of the COM along the horizontal velocity, toward the distance that stops the body over them
    // (inverted pendulum: v / omega0, omega0 = sqrt(g / 0.9 m)), at most AIR_LEAD_MAX (the legs' reach)
    const vf = s.comVel[0]! * fx + s.comVel[2]! * fz, vl = s.comVel[0]! * lx + s.comVel[2]! * lz;
    // (stock-leg numbers; per rig the lengths scale by kL = leg length / stock leg length and omega0 by 1 / sqrt(kL))
    const leadMax = AIR_LEAD_MAX * this.kL, omega0 = 3.3 / Math.sqrt(this.kL), lever = 0.85 * this.kL;
    const leadF = Math.atan2(Math.min(leadMax, Math.max(-leadMax, vf / omega0)), lever);
    const leadL = Math.atan2(Math.min(leadMax, Math.max(-leadMax, vl / omega0)), lever);
    // lead share by the predicted landing: AIR_LEAD_MEDIUM for a medium landing (the body stays on its feet and the lead
    // throws it back), the whole lead for a high one (it crumples at once), blended over the last 1 m/s below airHighSpeed
    // (measured on the 3 m/s walk-offs: from 1 m 10/10 at 0.7 x, 5-7/10 at 1 x; from 3 m 3/10 at 0.7 x, 10/10 at 1 x)
    // (a predicted small landing keeps the whole lead too: phase 3 ledge-forward, a short tip off a ledge, lost 2/10 to
    // joint-limit violations with the reduced lead)
    const hk = this.vLand < p.airSmallSpeed ? 1 : Math.min(1, Math.max(0, this.vLand - (p.airHighSpeed - 1)));
    const lk = p.airLead * (AIR_LEAD_MEDIUM + (1 - AIR_LEAD_MEDIUM) * hk);
    this.hipF = Math.min(70 * DEG, Math.max(-15 * DEG, pitchF + lk * leadF));
    this.hipL = Math.min(25 * DEG, Math.max(-25 * DEG, rollL + lk * leadL));
    const gT = Math.min(1, Math.max(0, (this.vLand - p.airSmallSpeed) / Math.max(0.1, p.airHighSpeed - p.airSmallSpeed)));
    this.guard += (gT * Math.min(1, Math.max(this.brace, 1 - tl / 0.6)) - this.guard) * kr;
    // flail phases: arms in the sense of the pitch rate (seeded sense while it is slow), legs alternate
    const wp = wx * lx + wz * lz;
    for (let k = 0; k < 4; k++) {
      let sg = 1;
      if (k < 2) sg = Math.abs(wp) > 0.5 ? (wp > 0 ? 1 : -1) : this.sense[k]!;
      this.ph[k] = this.ph[k]! + sg * 2 * Math.PI * this.fq[k]! * ctx.dt * (1 + 0.15 * Math.min(4, wh));
      if (this.ph[k]! > 1e4 || this.ph[k]! < -1e4) this.ph[k] = this.ph[k]! % (2 * Math.PI);
    }
  }

  /**
   * Blend the stage's pose and tones over the fall's output by weight × joint capability (impaired limbs keep the fall's
   * handling). cap: the fall's per-joint capability; c, str: consciousness and strength.
   */
  write(ctx: BehaviourContext, cap: Float64Array, c: number, str: number): void {
    const wgt = this.weight;
    if (!(wgt > 0)) return;
    const p = this.params, out = ctx.out, J = this.J, v = this.v, t = ctx.elapsed;
    const flight = this.mode === AIR_FLIGHT || (this.mode === 0 && this.landed === 0);
    const since = t - this.tl;
    // LAND sub-blends: small: absorb -> stand (from 0.12 s over AIR_RISE_TIME); medium: absorb; high: crumple
    let uS = 0;
    if (!flight && this.landing === L_SMALL) { const x = (since - 0.12) / AIR_RISE_TIME, q = x <= 0 ? 0 : x >= 1 ? 1 : x; uS = q * q * (3 - 2 * q); }
    const flail = flight ? p.airFlail * (1 - this.brace) * (1 - this.tuck) * (1 - this.guard) : 0;
    // medium / high: after the absorb (crumple) time the arms, trunk and neck go back to the protective pose over 0.2 s
    let uA = 1;
    if (!flight && this.landing !== L_SMALL) { const T = this.landing === L_HIGH ? p.airAbsorbTime + 0.1 : p.airAbsorbTime, x = (since - T) / 0.2; uA = x <= 0 ? 1 : x >= 1 ? 0 : 1 - x; }
    const wspin = Math.min(1, Math.sqrt(ctx.sensors.trunkAngVel[0]! ** 2 + ctx.sensors.trunkAngVel[2]! ** 2) / 3);
    const passive = p.passiveTone;
    for (let j = 0; j < J; j++) {
      const n = this.dof[j]!;
      if (n === 0) continue;
      const rg = this.reg[j]!, sd = this.sd[j]!, kd = this.kind[j]!;
      const kj = wgt * cap[j]! * (rg === 1 ? 1 : uA);
      if (!(kj > 0)) continue;
      for (let d = 0; d < 3; d++) {
        const o = 3 * j + d;
        let x = 0;
        if (d < n) {
          if (flight) {
            x = this.tReady[o]!;
            x += this.tuck * (this.tTuck[o]! - x);
            x += this.layout * (1 - this.tuck) * (this.tLayout[o]! - x);
            x += this.brace * (this.tBrace[o]! - x);
            if (this.guardMask[j] === 1 && rg === 0) x += this.guard * (this.tGuard[o]! - x);
          } else if (this.landing === L_SMALL) {
            x = this.tSoft[o]! + uS * (this.tStand[o]! - this.tSoft[o]!);
          } else if (this.landing === L_MEDIUM) {
            x = this.tAbsorb[o]!;
          } else {
            x = this.tCrumple[o]!;
            if (rg === 0) x = this.tGuard[o]!;
          }
        }
        v[d] = x;
      }
      if (flight) {
        // legs point down: hip flexion follows the predicted forward pelvis tilt, ab/adduction the sideways one
        const lk = (1 - this.tuck) * this.ff;
        if (kd === 3) { v[0] = v[0]! + lk * this.hipF; if (n > 1) v[1] = v[1]! + lk * (sd === 0 ? this.hipL : -this.hipL); }
        if (flail > 0 && sd >= 0) {
          const amp = flail * (0.6 + 0.4 * wspin);
          if (rg === 0) {
            const k = sd, ph = this.ph[k]!, A = this.am[k]! * amp;
            if (kd === 1) { v[0] = v[0]! + A * 55 * DEG * Math.cos(ph); if (n > 1) v[1] = v[1]! + A * 30 * DEG * (1 + Math.sin(ph)); }
            else if (kd === 2) v[0] = v[0]! + A * 25 * DEG * (1 + Math.sin(ph + 1));
          } else if (rg === 1) {
            const k = 2 + sd, ph = this.ph[2]! + (sd === 1 ? Math.PI + 0.4 * Math.sin(this.ph[3]!) : 0), A = this.am[k]! * amp;
            if (kd === 3) v[0] = v[0]! + A * 22 * DEG * Math.sin(ph);
            else if (kd === 4) v[0] = v[0]! + A * 30 * DEG * (1 + Math.sin(ph + 1.4));
          }
        }
      } else if (this.landing === L_SMALL && kd === 5) {
        v[0] = v[0]! + this.slopeF - uS * FB_ANKLE * Math.min(0.15, Math.max(-0.15, this.fbF)) * DEG;
      } else if (this.landing !== L_SMALL && kd >= 4) {
        // yielding knees and ankles: the flexion target never less than the measured flexion (energy into damping, no rebound;
        // a yielding hip folded the trunk down onto the thighs)
        measureJoint(this.rig, ctx.sensors.states, j, this.mq, 0);
        const o4 = 4 * j, M = this.mqf;
        M[o4] = this.mq[0]!; M[o4 + 1] = this.mq[1]!; M[o4 + 2] = this.mq[2]!; M[o4 + 3] = this.mq[3]!;
        getJointAngles(this.rig, M, j, this.ang as never);
        const m = kd === 5 ? this.ang.dorsiflexion! : this.ang.flexion!;
        // (the crumple's plantarflexed ankle is the exception: it tips the body back off its feet onto the buttocks)
        if (m > v[0]! && !(this.landing === L_HIGH && kd === 5)) v[0] = m;
      } else if (this.landing === L_SMALL && uS > 0) {
        // rising: centre of mass over the feet (capture-point feedback on the ankles and hips)
        const e = Math.min(0.15, Math.max(-0.15, this.fbF)), el = Math.min(0.15, Math.max(-0.15, this.fbL));
        if (kd === 3) { v[0] = v[0]! - uS * FB_HIP * e * DEG; if (n > 1) v[1] = v[1]! + uS * FB_LAT * el * DEG * (sd === 0 ? 1 : -1); }
      }
      writeJointDofs(this.rig, this.q, j, v, true);
      const o = 4 * j, Q = this.q, P = out.pose;
      const dq = P[o]! * Q[o]! + P[o + 1]! * Q[o + 1]! + P[o + 2]! * Q[o + 2]! + P[o + 3]! * Q[o + 3]!, sg = dq < 0 ? -1 : 1;
      let qx = P[o]! + (sg * Q[o]! - P[o]!) * kj, qy = P[o + 1]! + (sg * Q[o + 1]! - P[o + 1]!) * kj;
      let qz = P[o + 2]! + (sg * Q[o + 2]! - P[o + 2]!) * kj, qw = P[o + 3]! + (sg * Q[o + 3]! - P[o + 3]!) * kj;
      const l = Math.sqrt(qx * qx + qy * qy + qz * qz + qw * qw) || 1;
      qx /= l; qy /= l; qz /= l; qw /= l;
      P[o] = qx; P[o + 1] = qy; P[o + 2] = qz; P[o + 3] = qw;
      // tones
      let tone: number, zeta: number;
      if (flight) {
        if (rg === 0) { tone = 0.8 + (p.braceTone - 0.8) * Math.max(this.tuck, this.brace, this.guard); zeta = 1.0; }
        else if (rg === 1) { tone = 0.8 + (p.airLegTone - 0.8) * Math.max(this.brace, this.tuck); zeta = 1.0 + 0.5 * this.brace; }
        else if (rg === 2) { tone = p.trunkTone + 0.5 * this.tuck; zeta = 1.2; }
        else { tone = p.headTone; zeta = 1.5; }
      } else if (this.landing === L_SMALL) {
        if (rg === 1) { tone = p.airLandTone; zeta = since < 0.12 ? p.airLandDamping : 1.5; }
        else if (rg === 2) { tone = 1.5; zeta = 1.5; }
        else if (rg === 0) { tone = 1.0; zeta = 1.2; }
        else { tone = p.headTone; zeta = 1.5; }
      } else if (this.landing === L_MEDIUM) {
        // knees and ankles absorb (yielding); hips and spine firm so a forward landing does not jackknife the trunk over the hips
        if (rg === 1) { tone = kd === 3 ? p.airHipTone : p.airAbsorbTone; zeta = kd === 3 ? 1.5 : p.airLandDamping; }
        else if (rg === 2) { tone = p.airHipTone; zeta = 1.5; }
        else if (rg === 0) { tone = p.braceTone; zeta = 1.2; }
        else { tone = p.headTone; zeta = 1.5; }
      } else {
        if (rg === 1 || rg === 2) { tone = p.airCrumpleTone; zeta = p.airLandDamping + 0.5; }
        else if (rg === 0) { tone = p.braceTone; zeta = 1.2; }
        else { tone = p.headTone; zeta = 1.5; }
      }
      const te = passive + c * str * (tone - passive);
      out.tone[j] = out.tone[j]! + (te - out.tone[j]!) * kj;
      out.dampingRatio[j] = out.dampingRatio[j]! + (zeta - out.dampingRatio[j]!) * kj;
    }
  }
}
