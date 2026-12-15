/**
 * The built-in procedural get-up clips (key poses; author.ts solves and bakes them per rig). All are written stepping
 * with the LEFT leg (the right knee stays down in the half-kneel) and, from the back, turning over the LEFT side; the right
 * versions are their mirror images (mirrorGetUpSource). Clip frame: x left, z forward, y up; every clip ends standing
 * facing +Z on the same quiet stance.
 *
 *   prone      lying face down → hands under the shoulders → push up → hands and knees → left foot forward → half-kneel →
 *              rise over the front foot (the back foot comes through) → stand
 *   allFours   the prone clip from hands and knees on
 *   kneeling   upright kneel → left foot forward → half-kneel → rise → stand
 *   supine     lying on the back → sit up turning left, left hand propped → knees down to the left, both hands on the floor
 *              (side sit) → hips up onto hands and knees → (prone tail)
 *   seated     sitting, legs forward, hands propped → (supine clip from the side sit)
 *   sideL      lying on the left side → roll toward the front, hands down → push up → hands and knees → (prone tail)
 * Shared tail keys are the same objects, so the clips meet exactly. Times in seconds.
 */
import type { ClipSpec, KeySpec, PoseSpec, RigDims } from './author.js';
import { rigDims } from './author.js';
import { HUMANOID } from '../../../rig/humanoid.js';
import { createRigInfo } from '../../../rig/rigInfo.js';

let stockStandY = 0;
/**
 * A pelvis height (m) authored on the stock body, for this rig: v x (standing pelvis height / the stock body's). Exactly v
 * on the stock body (ratio 1), so the stock clips are unchanged; on a fitted rig (src/rig/fit.ts) the sit, kneel and rise
 * heights follow its legs.
 */
const Y = (v: number) => (d: RigDims): number => {
  if (stockStandY === 0) stockStandY = rigDims(createRigInfo(HUMANOID)).standY;
  return v * (d.standY / stockStandY);
};

// ---- the common tail: hands and knees → half-kneel → rise → stand ---------------------------------------------------

/**
 * Hands under the shoulders (clip frame x, z, lying face down with the pelvis at the origin): 1.5 cm outside the shoulder
 * joint, 0.9 cm beyond it (rig-relative: they follow the shoulder width and trunk length). Kept planted from the push-up
 * until the trunk rises off them. (With the shoulder joints 0.38 m apart, 3 cm inside them put the hands so close under
 * the chest that the arms could not hold them still while the trunk turned: bake hand slip up to 4.4 mm/frame, now
 * <= 1.6 on both bodies; 1 cm outside left the 21-part player at 2.2 in sideL, 2 cm outside 2.9 in proneQuick's bake.)
 */
const HAND_L = (d: RigDims): readonly [number, number] => [d.shoulderX + 0.015, d.shoulderUp + 0.00896];
const HAND_R = (d: RigDims): readonly [number, number] => [-(d.shoulderX + 0.015), d.shoulderUp + 0.00896];
/** Where the left foot steps (sole centre; 2.2 cm outside the hip joint): the final stance is beside it. */
const FOOT_FWD = (d: RigDims): readonly [number, number] => [d.hipX + 0.0216052, 0.34];

const ALLFOURS_POSE: PoseSpec = {
  lumbar: [5], thoracic: [5], neck: [-30], head: [-10],
  shoulder_l: [80, 10, 0], shoulder_r: [80, 10, 0], elbow_l: [10], elbow_r: [10],
  hip_l: [72, 5], hip_r: [72, 5], knee_l: [100], knee_r: [100], ankle_l: [10], ankle_r: [10],
};
const K_ALLFOURS = (t: number): KeySpec => ({
  t, stage: 'allFours', at: [0, -0.06], rot: [0, 70, 0], pose: ALLFOURS_POSE,
  contacts: ['handL', 'handR', 'kneeL', 'kneeR'], release: ['kneeL'], ik: { handL: 'hold', handR: 'hold' },
});

/** Weight onto the right knee and both hands, the left knee drawn up under the body. */
const K_KNEEUP = (t: number): KeySpec => ({
  t, stage: 'kneeUp', at: [0, -0.06], rot: [0, 62, 0], anchor: 'kneeR',
  pose: { ...ALLFOURS_POSE, lumbar: [15], thoracic: [10], hip_l: [110, 8], knee_l: [135], ankle_l: [20] },
  contacts: ['handL', 'handR', 'kneeR'], ik: { handL: 'hold', handR: 'hold' },
});

const FOOTFWD_POSE: PoseSpec = {
  ...ALLFOURS_POSE, lumbar: [35], thoracic: [20], neck: [-35],
  hip_l: [110, 10], knee_l: [120], ankle_l: [10], hip_r: [30, 3], knee_r: [115], ankle_r: [10],
};
const K_FOOTFWD = (t: number): KeySpec => ({
  t, stage: 'footForward', at: [-0.02, 0.0], rot: [0, 25, 0], pose: FOOTFWD_POSE, anchor: 'kneeR',
  contacts: ['handL', 'handR', 'kneeR', 'footL'], release: ['handL', 'handR'],
  ik: { handL: 'hold', handR: 'hold', footL: (d) => [FOOT_FWD(d)[0], FOOT_FWD(d)[1], 0] },
});

/** Weight back over the right knee, trunk rising, the hands leaving the floor. */
const PUSHOFF_POSE: PoseSpec = {
  lumbar: [30], thoracic: [15], neck: [-20], head: [0],
  shoulder_l: [70, 10, 0], shoulder_r: [70, 10, 0], elbow_l: [10], elbow_r: [10],
  hip_l: [115, 10], knee_l: [120], hip_r: [20, 3], knee_r: [100], ankle_r: [10],
};
const K_PUSHOFF = (t: number): KeySpec => ({
  t, stage: 'pushOff', at: [-0.02, -0.1], rot: [0, 22, 0], pose: PUSHOFF_POSE, anchor: 'kneeR',
  contacts: ['kneeR', 'footR', 'footL'], ik: { footL: 'hold' },
});

const HALFKNEEL_POSE: PoseSpec = {
  lumbar: [5], thoracic: [0], neck: [0], head: [0],
  shoulder_l: [30, 15, 0], shoulder_r: [20, 15, 0], elbow_l: [40], elbow_r: [40],
  hip_l: [90, 8], knee_l: [90], hip_r: [3, 3], knee_r: [100], ankle_r: [10],
};
const K_HALFKNEEL = (t: number): KeySpec => ({
  t, stage: 'halfKneel', at: [-0.02, -0.28], rot: [0, 6, 0], pose: HALFKNEEL_POSE, anchor: 'kneeR',
  contacts: ['kneeR', 'footR', 'footL'], ik: { footL: 'hold' },
});

const RISE_POSE: PoseSpec = {
  lumbar: [15], thoracic: [5], neck: [-10], head: [0],
  shoulder_l: [40, 10, 0], shoulder_r: [35, 10, 0], elbow_l: [30], elbow_r: [30],
};
const K_RISE = (t: number): KeySpec => ({
  t, stage: 'rise', at: [0.04, -0.03], y: Y(0.63), rot: [0, 25, 0], pose: RISE_POSE,
  contacts: ['footL', 'footR'], release: ['footR'], ik: { footL: 'hold', footR: 'hold' },
});

/** Weight over the front foot, the back foot coming through. */
const STEP_POSE: PoseSpec = {
  lumbar: [8], thoracic: [3], neck: [-5], shoulder_l: [15, 10, 0], shoulder_r: [20, 10, 0], elbow_l: [20], elbow_r: [20],
  hip_r: [10, 3], knee_r: [55], ankle_r: [5],
};
const K_STEP = (t: number): KeySpec => ({
  t, stage: 'step', at: (d) => [FOOT_FWD(d)[0] - 0.03, FOOT_FWD(d)[1] - 0.05], y: (d) => d.standY - 0.065, rot: [0, 8, 0, 4], pose: STEP_POSE,
  contacts: ['footL'], ik: { footL: 'hold' },
});

/** Final quiet stance (feet hip width, arms hanging): the animated idle's stance. */
const STAND_POSE: PoseSpec = {
  lumbar: [0], thoracic: [0], neck: [0], head: [0],
  shoulder_l: [5, 8, 0], shoulder_r: [5, 8, 0], elbow_l: [12], elbow_r: [12],
};
/** Standing pelvis height: 1.2 cm below the rest stance (knees soft). */
const STAND_Y = (d: RigDims): number => d.standY - 0.012;
/** Half the stance width (feet under the hip joints). */
const STANCE = (d: RigDims): number => d.hipX - 0.0003948;
const K_STAND = (t: number): KeySpec => ({
  t, stage: 'stand', at: (d) => [FOOT_FWD(d)[0] - STANCE(d), FOOT_FWD(d)[1] - 0.03], y: STAND_Y, rot: [0, 0, 0], pose: STAND_POSE,
  contacts: ['footL', 'footR'], ik: { footL: 'hold', footR: (d) => [FOOT_FWD(d)[0] - 2 * STANCE(d), FOOT_FWD(d)[1], 0] },
});
const K_END = (t: number): KeySpec => ({ ...K_STAND(t), stage: undefined, ik: { footL: 'hold', footR: 'hold' } });

/** The tail from hands and knees, starting at time t0. */
function tail(t0: number): KeySpec[] {
  return [K_ALLFOURS(t0), K_KNEEUP(t0 + 0.25), K_FOOTFWD(t0 + 0.55), K_PUSHOFF(t0 + 0.9), K_HALFKNEEL(t0 + 1.25),
    K_RISE(t0 + 1.75), K_STEP(t0 + 2.15), K_STAND(t0 + 2.5), K_END(t0 + 2.8)];
}

// ---- prone ---------------------------------------------------------------------------------------------------------

const PRONE_POSE: PoseSpec = {
  neck: [-10], shoulder_l: [0, 15, 0], shoulder_r: [0, 15, 0], elbow_l: [10], elbow_r: [10],
  hip_l: [5, 5], hip_r: [5, 5], knee_l: [15], knee_r: [15], ankle_l: [-20], ankle_r: [-20],
};
const K_PRONE: KeySpec = { t: 0, stage: 'start', at: [0, 0], rot: [0, 90, 0], pose: PRONE_POSE, contacts: [] };
const K_HANDS: KeySpec = {
  t: 0.65, stage: 'hands', at: [0, 0], rot: [0, 90, 0], contacts: ['handL', 'handR'],
  pose: { ...PRONE_POSE, neck: [-25], shoulder_l: [60, 40, 0], shoulder_r: [60, 40, 0], elbow_l: [110], elbow_r: [110] },
  ik: { handL: HAND_L, handR: HAND_R },
};
const K_PUSH: KeySpec = {
  t: 1.15, stage: 'pushUp', at: [0, -0.04], rot: [0, 76, 0], contacts: ['handL', 'handR', 'kneeL', 'kneeR'],
  pose: { lumbar: [10], thoracic: [5], neck: [-30], head: [-10], shoulder_l: [70, 15, 0], shoulder_r: [70, 15, 0], elbow_l: [20], elbow_r: [20],
    hip_l: [60, 5], hip_r: [60, 5], knee_l: [90], knee_r: [90], ankle_l: [-40], ankle_r: [-40] },
  ik: { handL: 'hold', handR: 'hold' },
};

export const PRONE_CLIP: ClipSpec = {
  name: 'prone', startPose: 'prone', stepLeg: 'l', supportArm: 'both', standStage: 'stand',
  keys: [K_PRONE, K_HANDS, K_PUSH, ...tail(1.6)],
};

export const ALLFOURS_CLIP: ClipSpec = {
  name: 'allFours', startPose: 'allFours', stepLeg: 'l', supportArm: 'both', standStage: 'stand',
  keys: tail(0).map((k, i) => (i === 0 ? { ...k, stage: 'start', ik: { handL: HAND_L, handR: HAND_R } } : k)),
};

// ---- kneeling ------------------------------------------------------------------------------------------------------

const KNEEL_POSE: PoseSpec = {
  lumbar: [0], thoracic: [0], neck: [0], shoulder_l: [15, 12, 0], shoulder_r: [15, 12, 0], elbow_l: [30], elbow_r: [30],
  hip_l: [0, 5], hip_r: [0, 5], knee_l: [95], knee_r: [95], ankle_l: [10], ankle_r: [10],
};
const K_KNEEL: KeySpec = { t: 0, stage: 'start', at: [0, -0.3], rot: [0, 0, 0], pose: KNEEL_POSE, contacts: ['kneeL', 'kneeR', 'footL', 'footR'] };
/** Weight onto the right knee, the left knee lifting. */
const K_KNEEL_SHIFT: KeySpec = {
  t: 0.3, stage: 'shift', at: [-0.02, -0.3], rot: [0, 4, 0, -4], anchor: 'kneeR', contacts: ['kneeR', 'footR'],
  pose: { ...KNEEL_POSE, lumbar: [3, -6], hip_l: [45, 8], knee_l: [130], ankle_l: [20] },
};
const K_KNEEL_STEP: KeySpec = {
  t: 0.7, stage: 'footForward', at: [-0.03, -0.3], rot: [0, 4, 0, -4], anchor: 'kneeR', contacts: ['kneeR', 'footR'],
  pose: { ...HALFKNEEL_POSE, lumbar: [5, -6], shoulder_l: [40, 25, 0], shoulder_r: [20, 20, 0], hip_l: [70, 10], knee_l: [100] },
};
export const KNEELING_CLIP: ClipSpec = {
  name: 'kneeling', startPose: 'kneeling', stepLeg: 'l', supportArm: 'none', standStage: 'stand',
  keys: [K_KNEEL, K_KNEEL_SHIFT, K_KNEEL_STEP, { ...K_HALFKNEEL(1.15), ik: { footL: (d) => [FOOT_FWD(d)[0], FOOT_FWD(d)[1], 0] } }, K_RISE(1.65),
    K_STEP(2.05), K_STAND(2.4), K_END(2.7)],
};

// ---- lying on the left side; lying on the back (rolls over the left side first) --------------------------------------

const K_SIDE: KeySpec = {
  t: 0, stage: 'start', at: [0, 0], rot: [0, 90, -90], contacts: [],
  pose: { lumbar: [10], thoracic: [5], neck: [0, 10], shoulder_l: [80, 10, 0], elbow_l: [40], shoulder_r: [40, 0, 0], elbow_r: [60],
    hip_l: [20], knee_l: [30], hip_r: [45], knee_r: [60] },
};
const K_SIDE_HANDS = (t: number): KeySpec => ({
  t, stage: 'hands', at: [0, 0], rot: [0, 88, -40], contacts: ['handL', 'handR'],
  pose: { lumbar: [10], thoracic: [5], neck: [-20, 5], shoulder_l: [60, 30, 0], elbow_l: [100], shoulder_r: [70, 20, 0], elbow_r: [90],
    hip_l: [35, 5], knee_l: [60], hip_r: [50, 0], knee_r: [70], ankle_l: [-30], ankle_r: [-30] },
  ik: { handL: HAND_L, handR: HAND_R },
});
export const SIDE_CLIP: ClipSpec = {
  name: 'sideL', startPose: 'side_l', stepLeg: 'l', supportArm: 'both', standStage: 'stand',
  keys: [K_SIDE, K_SIDE_HANDS(0.7), { ...K_PUSH, t: 1.15 }, ...tail(1.6)],
};

const SUPINE_POSE: PoseSpec = {
  neck: [5], shoulder_l: [10, 30, 0], shoulder_r: [10, 30, 0], elbow_l: [20], elbow_r: [20],
  hip_l: [10, 10], hip_r: [10, 10], knee_l: [15], knee_r: [15], ankle_l: [-15], ankle_r: [-15],
};
// on the back, head toward +Z; rolls over the left side: the left arm reaches overhead (out of the way), the right arm and
// the right knee lead the roll across the body
const K_SUPINE: KeySpec = { t: 0, stage: 'start', at: [0, 0], rot: [0, 90, 180], pose: SUPINE_POSE, contacts: [] };
const K_ROLL: KeySpec = {
  t: 0.7, stage: 'roll', at: [0, 0], rot: [0, 90, 225], contacts: [],
  pose: { lumbar: [10, 0, 15], thoracic: [5, 0, 15], neck: [10, 0, 25], shoulder_l: [120, 20, 0], elbow_l: [30],
    shoulder_r: [80, -10, 0], elbow_r: [30], hip_l: [15, 5], knee_l: [25], hip_r: [70, -15], knee_r: [80], ankle_l: [-15], ankle_r: [-15] },
};
export const SUPINE_CLIP: ClipSpec = {
  name: 'supine', startPose: 'supine', stepLeg: 'l', supportArm: 'both', standStage: 'stand',
  keys: [K_SUPINE, K_ROLL, { ...K_SIDE, t: 1.05, stage: 'side' }, K_SIDE_HANDS(1.45),
    { ...K_PUSH, t: 1.85 }, ...tail(2.25)],
};

// ---- sitting on the floor (turns to its left onto hands and knees) -------------------------------------------------

// facing -X (legs toward -X), leaning back on both hands; the clip's +Z is the sitter's left
const K_SEATED: KeySpec = {
  t: 0, stage: 'start', at: [0.15, -0.1], rot: [-90, -20, 0], contacts: ['handL', 'handR'], release: ['handL', 'handR'],
  pose: { lumbar: [20], thoracic: [10], neck: [10], shoulder_l: [-40, 15, 0], shoulder_r: [-40, 15, 0], elbow_l: [10], elbow_r: [10],
    hip_l: [75, 8], hip_r: [75, 8], knee_l: [20], knee_r: [20], ankle_l: [-10], ankle_r: [-10] },
};
const K_SIDESIT: KeySpec = {
  t: 0.85, stage: 'sideSit', at: [0.05, -0.1], rot: [-35, 10, 0, -15], contacts: ['handL', 'handR'], release: ['handL', 'handR'],
  pose: { lumbar: [30, 10, 25], thoracic: [20, 5, 20], neck: [-10, 0, 15], shoulder_l: [80, 10, 0], shoulder_r: [90, -10, 0],
    elbow_l: [15], elbow_r: [15], hip_l: [80, 25, 35], hip_r: [80, -10, -30], knee_l: [120], knee_r: [120], ankle_l: [-20], ankle_r: [-20] },
  ik: { handL: (d) => [HAND_L(d)[0] + 0.05, HAND_L(d)[1] - 0.05], handR: (d) => [HAND_R(d)[0] + 0.05, HAND_R(d)[1] - 0.05] },
};
export const SEATED_CLIP: ClipSpec = {
  name: 'seated', startPose: 'seated', stepLeg: 'l', supportArm: 'both', standStage: 'stand',
  keys: [K_SEATED, K_SIDESIT, { ...K_ALLFOURS(1.45), ik: { handL: HAND_L, handR: HAND_R } }, ...tail(1.45).slice(1)],
};

// ---- the direct routes (no hands and knees) --------------------------------------------------------------------------

/** Resolve a rig-relative value. */
function relv<T>(v: T | ((d: RigDims) => T), d: RigDims): T { return typeof v === 'function' ? (v as (d: RigDims) => T)(d) : v; }

/**
 * Keys turned by yawDeg about the clip origin and moved by (dx, dz): pelvis place and heading, IK targets (x, z and an
 * explicit foot yaw). A tail authored facing +Z reused facing another way.
 */
function placeKeys(keys: readonly KeySpec[], yawDeg: number, dx: number, dz: number): KeySpec[] {
  const c = Math.cos(yawDeg * Math.PI / 180), s = Math.sin(yawDeg * Math.PI / 180);
  const xz = (p: readonly number[]): number[] => [c * p[0]! + s * p[1]! + dx, -s * p[0]! + c * p[1]! + dz];
  return keys.map((k) => {
    const ik: Record<string, KeySpec['ik'] extends infer I ? I extends Record<string, infer V> ? V : never : never> = {};
    for (const [n, v] of Object.entries(k.ik ?? {})) {
      if (v === undefined) continue;
      ik[n] = (d: RigDims) => {
        const t = relv(v, d);
        if (t === 'hold') return t;
        const [x, z] = xz(t);
        return t.length === 2 ? [x!, z!] as const : t.length === 3 ? [x!, z!, t[2]! + yawDeg] as const : [x!, z!, t[2]! + yawDeg, t[3]!] as const;
      };
    }
    const at = k.at;
    return { ...k, at: (d: RigDims) => xz(relv(at, d)) as unknown as readonly [number, number], rot: [k.rot[0] + yawDeg, k.rot[1], k.rot[2], k.rot[3]], ik };
  });
}

/** Standing over feet planted at (±STANCE, fz) (sole centres), facing +Z. */
const standOver = (t: number, fz: number, stage: string | undefined, dy = 0, pose: PoseSpec = STAND_POSE): KeySpec => ({
  t, stage, at: [0, fz - 0.03], y: (d) => STAND_Y(d) + dy, rot: [0, 0, 0], pose, contacts: ['footL', 'footR'], ik: { footL: 'hold', footR: 'hold' },
});

/**
 * The new routes (supineSit ... proneSideSit) are judged on flat ground only: on the 15 deg phase 5 slopes their planted
 * feet and hands slid and the body fell after standing in about half the runs (the rock over the feet and the side sit
 * assume level ground), so selection keeps to the older clips on ground steeper than this (deg).
 */
const FLAT_ONLY = 5;

// ---- lying on the back: sit up, feet in, rock forward over the feet into a squat, stand (no turn-over) -----------------
// Clip frame: lying with the head toward -Z, so the sitter faces +Z. The hands go flat beside the waist while still lying
// and stay planted through the sit-up (they push); the left hand leaves first and reaches forward as a counterweight, the
// right pushes a little longer. Timing: a slow brace (chin to chest), a quick curl up, a breath with the feet drawn in, a
// slow lean (load), a quick rock up and rise, a small rise onto the toes of the stance at the top, a settle.

/** Planted hands beside and behind the hips (sitting) = beside the waist (lying): 4 cm outside the shoulders. */
const SIT_HAND_L = (d: RigDims): readonly [number, number] => [d.shoulderX + 0.04, -0.15];
const SIT_HAND_R = (d: RigDims): readonly [number, number] => [-(d.shoulderX + 0.04), -0.15];
/** Where the drawn-in feet are planted (sole centre z, in front of where the pelvis lay). */
const SIT_FEET_Z = 0.55;

const SS_START: KeySpec = { t: 0, stage: 'start', at: [0, 0], rot: [0, -90, 0], pose: SUPINE_POSE, contacts: [] };
const SS_BRACE = (t: number): KeySpec => ({
  t, stage: 'brace', at: [0, 0], rot: [0, -86, 0], still: true, contacts: ['handL', 'handR'],
  pose: { lumbar: [8], thoracic: [8], neck: [40], head: [10], shoulder_l: [-20, 25, 0], shoulder_r: [-20, 25, 0], elbow_l: [30], elbow_r: [30],
    hip_l: [20, 8], hip_r: [15, 8], knee_l: [35], knee_r: [25], ankle_l: [0], ankle_r: [-5] },
  ik: { handL: SIT_HAND_L, handR: SIT_HAND_R },
});
const SS_CURL = (t: number): KeySpec => ({
  t, stage: 'sitUp', at: [0, 0.02], rot: [0, -62, 0], contacts: ['handL', 'handR'],
  pose: { lumbar: [35], thoracic: [30], neck: [30], head: [5], shoulder_l: [-35, 20, 0], shoulder_r: [-35, 20, 0], elbow_l: [25], elbow_r: [25],
    hip_l: [30, 8], hip_r: [28, 8], knee_l: [12], knee_r: [6], ankle_l: [0], ankle_r: [-5] },
  ik: { handL: 'hold', handR: 'hold' },
});
/** Sitting, legs long, propped on both hands behind the hips (also the seated clip's first key). */
const SIT_PROP_POSE: PoseSpec = {
  lumbar: [25], thoracic: [15], neck: [10], head: [0], shoulder_l: [-40, 15, 0], shoulder_r: [-40, 15, 0], elbow_l: [10], elbow_r: [10],
  hip_l: [70, 8], hip_r: [66, 8], knee_l: [25], knee_r: [15], ankle_l: [-5], ankle_r: [-8],
};
const SS_PROP = (t: number, first = false): KeySpec => ({
  t, stage: first ? 'start' : 'propped', at: [0, 0.04], rot: [0, -30, 0], pose: SIT_PROP_POSE, contacts: ['handL', 'handR'],
  ik: first ? { handL: SIT_HAND_L, handR: SIT_HAND_R } : { handL: 'hold', handR: 'hold' },
});
const SS_FEETIN = (t: number): KeySpec => ({
  t, stage: 'feetIn', at: [0, 0.06], rot: [0, -35, 0], still: true, contacts: ['handL', 'handR', 'footL', 'footR'], release: ['handL', 'handR'],
  pose: { lumbar: [40], thoracic: [25], neck: [5], head: [0], shoulder_l: [-35, 15, 0], shoulder_r: [-35, 15, 0], elbow_l: [15], elbow_r: [15],
    hip_l: [105, 22], hip_r: [105, 22], knee_l: [125], knee_r: [125], ankle_l: [10], ankle_r: [10] },
  ik: { handL: 'hold', handR: 'hold', footL: (d) => [STANCE(d), SIT_FEET_Z, 0], footR: (d) => [-STANCE(d), SIT_FEET_Z, 0] },
});
/** Hands planted beside and ahead of the drawn-in feet (outside them) for the push up into the squat. */
const ROCK_HAND_L = (d: RigDims): readonly [number, number] => [STANCE(d) + 0.21, SIT_FEET_Z + 0.1];
const ROCK_HAND_R = (d: RigDims): readonly [number, number] => [-(STANCE(d) + 0.18), SIT_FEET_Z + 0.03];
const SS_GATHER = (t: number): KeySpec => ({
  t, stage: 'gather', at: [0, 0.06], rot: [0, -33, 0], contacts: ['handL', 'handR', 'footL', 'footR'],
  pose: { lumbar: [45], thoracic: [45], neck: [-15], head: [0], shoulder_l: [80, 15, 0], elbow_l: [20], shoulder_r: [75, 15, 0], elbow_r: [25],
    hip_l: [118, 25], hip_r: [118, 25], knee_l: [130], knee_r: [130], ankle_l: [20], ankle_r: [20] },
  ik: { handL: ROCK_HAND_L, handR: ROCK_HAND_R, footL: 'hold', footR: 'hold' },
});
const SS_LIFT = (t: number): KeySpec => ({
  t, stage: 'rockUp', at: [0, 0.25], y: Y(0.38), rot: [0, 12, 0], contacts: ['handL', 'handR', 'footL', 'footR'], release: ['handL'],
  pose: { lumbar: [30], thoracic: [22], neck: [-20], head: [0], shoulder_l: [90, 15, 0], elbow_l: [20], shoulder_r: [90, 15, 0], elbow_r: [20],
    hip_l: [110, 20], hip_r: [110, 20] },
  ik: { handL: 'hold', handR: 'hold', footL: 'hold', footR: 'hold' },
});
const SS_SQUAT = (t: number): KeySpec => ({
  t, stage: 'squat', at: [0, 0.27], y: Y(0.5), rot: [0, 32, 0], contacts: ['handR', 'footL', 'footR'], release: ['handR'],
  pose: { lumbar: [20], thoracic: [10], neck: [-12], head: [0], shoulder_l: [100, 12, 0], elbow_l: [35], shoulder_r: [95, 12, 0], elbow_r: [20] },
  ik: { handR: 'hold', footL: 'hold', footR: 'hold' },
});
const SS_RISE = (t: number): KeySpec => ({
  t, stage: 'rise', at: [0, 0.44], y: Y(0.88), rot: [0, 8, 0], contacts: ['footL', 'footR'],
  pose: { lumbar: [8], thoracic: [3], neck: [-3], head: [0], shoulder_l: [30, 8, 0], elbow_l: [25], shoulder_r: [25, 8, 0], elbow_r: [20] },
  ik: { footL: 'hold', footR: 'hold' },
});
/** The shared tail from the drawn-in sit (supineSit, seated). */
function rockTail(t0: number): KeySpec[] {
  return [SS_FEETIN(t0), SS_GATHER(t0 + 0.65), SS_LIFT(t0 + 1.0), SS_SQUAT(t0 + 1.3), SS_RISE(t0 + 1.7),
    standOver(t0 + 2.0, SIT_FEET_Z, 'stand', 0.008), standOver(t0 + 2.45, SIT_FEET_Z, undefined)];
}

export const SUPINE_SIT_CLIP: ClipSpec = {
  name: 'supineSit', startPose: 'supine', stepLeg: null, supportArm: 'both', standStage: 'stand', kneeFromPose: true, armFromPrev: true, maxSlope: FLAT_ONLY,
  keys: [SS_START, SS_BRACE(0.7), SS_CURL(1.15), SS_PROP(1.6), ...rockTail(2.1)],
};

export const SEATED_ROCK_CLIP: ClipSpec = {
  name: 'seatedRock', startPose: 'seated', stepLeg: null, supportArm: 'both', standStage: 'stand', kneeFromPose: true, armFromPrev: true, maxSlope: FLAT_ONLY,
  keys: [SS_PROP(0, true), ...rockTail(0.6)],
};

// ---- up onto the right knee turning left: the half-kneel tail placed where the knee is -------------------------------

/** The prone tail's right knee and left foot in the half-kneel (clip frame of the tail; measured on the default rig). */
const TAIL_KNEE: readonly [number, number] = [-0.12, -0.08];
/** Offset that puts the tail (turned by yawDeg) with its right knee at (kx, kz). */
function tailOffset(yawDeg: number, kx: number, kz: number): [number, number] {
  const c = Math.cos(yawDeg * Math.PI / 180), s = Math.sin(yawDeg * Math.PI / 180);
  return [kx - (c * TAIL_KNEE[0] + s * TAIL_KNEE[1]), kz - (-s * TAIL_KNEE[0] + c * TAIL_KNEE[1])];
}
/** Where the left foot is planted for that tail (rig-relative: FOOT_FWD turned and moved). */
function tailFoot(yawDeg: number, kx: number, kz: number): (d: RigDims) => readonly [number, number, number] {
  const [ox, oz] = tailOffset(yawDeg, kx, kz);
  const c = Math.cos(yawDeg * Math.PI / 180), s = Math.sin(yawDeg * Math.PI / 180);
  return (d) => { const f = FOOT_FWD(d); return [c * f[0] + s * f[1] + ox, -s * f[0] + c * f[1] + oz, yawDeg]; };
}
/** Half-kneel (anchored on the right knee) → rise → step → stand → settle, turned by yawDeg, right knee at (kx, kz). */
function kneelTail(t0: number, yawDeg: number, kx: number, kz: number, rise = 0.45, step = 0.35, stand = 0.3, settle = 0.4): KeySpec[] {
  const [ox, oz] = tailOffset(yawDeg, kx, kz);
  return placeKeys([K_HALFKNEEL(t0), K_RISE(t0 + rise), K_STEP(t0 + rise + step), K_STAND(t0 + rise + step + stand),
    K_END(t0 + rise + step + stand + settle)], yawDeg, ox, oz);
}

// ---- lying on the right side: push up on the lower (right) arm to a side sit, top foot down in front, up -------------
// Sitter frame: lying on the right side with the head toward -X and the front toward +Z; sitting up, the legs lie folded
// to the left (+X) with the knees forward. Only the lower arm carries weight: its hand goes flat in front of the chest
// while still lying, pushes the trunk up into the side sit and stays until the hips lift onto the right knee; the top
// arm hangs free. Timing: a slow push up (load), a pause in the side sit, a quicker swing onto the knee and the rise.

/** Yaw of the half-kneel tail and where its right knee is (sitter frame). */
const SD_YAW = 25;
const SD_KNEE: readonly [number, number] = [0.2, 0.34];
/** The lower hand: 14 cm from the shoulder toward the hips, 30 cm in front of the chest. */
const SD_HAND_R = (d: RigDims): readonly [number, number] => [-(d.shoulderUp - 0.14), 0.30];
const SD_START: KeySpec = {
  t: 0, stage: 'start', at: [0, -0.03], y: Y(0.17), rot: [0, 0, 0, 84], contacts: ['handR'], release: ['handR'], ik: { handR: SD_HAND_R },
  pose: { lumbar: [10, 5], thoracic: [5, 5], neck: [0, -20], shoulder_r: [90, -10, 0], elbow_r: [60], shoulder_l: [40, 0, 0], elbow_l: [60],
    hip_r: [35, -12, 0], knee_r: [50], hip_l: [50, 0, 15], knee_l: [70] },
};
const SD_PUSH = (t: number): KeySpec => ({
  t, stage: 'push', at: [0, -0.03], y: Y(0.17), rot: [0, 0, 0, 70], still: true, contacts: ['handR'],
  pose: { lumbar: [12, 12], thoracic: [8, 12], neck: [-5, 25], head: [0, 10], shoulder_r: [90, 20, 0], elbow_r: [30], shoulder_l: [30, 5, 0], elbow_l: [70],
    hip_r: [45, -15, -20], knee_r: [80], hip_l: [55, 0, 25], knee_l: [90] },
  ik: { handR: SD_HAND_R },
});
const SD_SIT = (t: number): KeySpec => ({
  t, stage: 'sideSit', at: [-0.02, -0.03], y: Y(0.18), rot: [0, 0, 0, 60], still: true,
  contacts: ['handR', 'kneeR'],
  pose: { lumbar: [10, 20], thoracic: [5, 20], neck: [0, 12], head: [0, 5], shoulder_r: [20, 35, 0], elbow_r: [15], shoulder_l: [30, 5, 0], elbow_l: [50],
    hip_r: [60, -20, -40], knee_r: [120], ankle_r: [-20], hip_l: [60, 0, 30], knee_l: [110], ankle_l: [-20] },
  ik: { handR: 'hold' },
});
const SD_HIPS = (t: number): KeySpec => ({
  t, stage: 'pushOff', at: [0.02, 0.07], y: Y(0.27), rot: [5, 5, 0, 40], anchor: 'kneeR', contacts: ['handR', 'kneeR'], release: ['handR'],
  pose: { lumbar: [20, 12], thoracic: [10, 10], neck: [-5, 5], head: [0], shoulder_r: [10, 35, 0], elbow_r: [10], shoulder_l: [40, 10, 0], elbow_l: [50],
    hip_r: [45, -15, -25], knee_r: [115], ankle_r: [-30], hip_l: [70, 15, 20], knee_l: [120], ankle_l: [0] },
  ik: { handR: 'hold' },
});
const SD_FOOT = (t: number): KeySpec => ({
  t, stage: 'footDown', at: [0.12, 0.3], y: Y(0.46), rot: [SD_YAW - 10, 18, 0], anchor: 'kneeR', contacts: ['kneeR', 'footL'],
  pose: { lumbar: [25], thoracic: [12], neck: [-10], head: [0], shoulder_r: [20, 20, 0], elbow_r: [30], shoulder_l: [40, 10, 0], elbow_l: [40],
    hip_r: [5, 3], knee_r: [100], ankle_r: [10], hip_l: [100, 10], knee_l: [100] },
  ik: { footL: tailFoot(SD_YAW, SD_KNEE[0], SD_KNEE[1]) },
});
function sideTail(t0: number, slow = 1): KeySpec[] {
  return [SD_SIT(t0), SD_HIPS(t0 + 0.6 * slow), SD_FOOT(t0 + 0.95 * slow), ...kneelTail(t0 + 1.3 * slow, SD_YAW, SD_KNEE[0], SD_KNEE[1], 0.5, 0.35, 0.3, 0.4)];
}
export const SIDE_SIT_CLIP: ClipSpec = {
  name: 'sideSit', startPose: 'side_r', stepLeg: 'l', supportArm: 'r', standStage: 'stand', kneeFromPose: true, armFromPrev: true, maxSlope: FLAT_ONLY,
  keys: [SD_START, SD_PUSH(0.6), ...sideTail(1.25)],
};

// ---- lying on the back: sit up turning onto the right hand, knees drop to the left, up over the right knee -----------
// Sitter frame as supineSit (lying head toward -Z). Only the right arm carries weight: it goes out beside the hip while
// still lying (the head turns and lifts first), the trunk curls up onto it turning right, both knees draw up and drop to
// the left into the side sit of sideSit (the right leg folded under, its knee forward), and from there the same rise over
// the right knee. Asymmetric throughout; a slow brace, a quick curl, the rest as sideSit.

/** The side-sit keys moved so that the sitter sits where it sat up. */
const SK_OFF: readonly [number, number] = [0.02, 0.06];
/**
 * The propping hand: 14 cm from the shoulder toward the hips, 2 cm in from the shoulder joint (after SK_OFF). It was a
 * fixed 0.16 m (1 cm in on 0.46 m shoulders); on 0.38 m shoulders the arm fell short of that at the sit-up and the hand
 * slid (2.6 / 5.2 mm per frame on the 19- / 21-part bodies, 0.7 / 1.6 now). 4 cm in slid less but the player then
 * kicked the forearm free of the ground at 4.8 m/s (4.4 here).
 */
const SK_HAND_R = (d: RigDims): readonly [number, number] => [-(d.shoulderUp - 0.14) + SK_OFF[0], d.shoulderX - 0.08 + SK_OFF[1]];
const SK_BRACE = (t: number): KeySpec => ({
  t, stage: 'brace', at: [0, 0], rot: [0, -88, -6], still: true, contacts: ['handR'],
  pose: { lumbar: [8, 0, -8], thoracic: [8, 0, -6], neck: [38, 0, -25], head: [10], shoulder_r: [-15, 45, 0], elbow_r: [40],
    shoulder_l: [50, -10, 0], elbow_l: [40], hip_l: [40, 5], knee_l: [75], ankle_l: [10], hip_r: [8, 15, 0], knee_r: [10], ankle_r: [-5] },
  ik: { handR: SK_HAND_R },
});
const SK_PROP = (t: number): KeySpec => ({
  t, stage: 'sitUp', at: [0.01, 0.03], rot: [-10, -54, -20], contacts: ['handR'],
  pose: { lumbar: [35, 0, -15], thoracic: [28, 0, -10], neck: [25, 0, -15], head: [0], shoulder_r: [-30, 35, 0], elbow_r: [30],
    shoulder_l: [70, -25, 0], elbow_l: [35], hip_l: [70, 8, 10], knee_l: [110], ankle_l: [10], hip_r: [50, 0, -50], knee_r: [60], ankle_r: [-20] },
  ik: { handR: 'hold' },
});
export const SUPINE_KNEE_CLIP: ClipSpec = {
  name: 'supineKnee', startPose: 'supine', stepLeg: 'l', supportArm: 'r', standStage: 'stand', kneeFromPose: true, armFromPrev: true, maxSlope: FLAT_ONLY,
  keys: [SS_START, SK_BRACE(0.45), SK_PROP(1.0), ...placeKeys(sideTail(1.55), 0, SK_OFF[0], SK_OFF[1])],
};

// ---- face down, quick: push up, pop both feet under (a burpee-like tuck) into a crouch, stand -------------------------
// For a fit, uninjured character (selection gates it). Fast press, an explosive pop with the feet in the air, landing in a
// crouch behind the hands, the hands leave as the hips rise, a quick stand with a small settle.

const PQ_FEET_Z = 0.14;
const PQ_PRESS = (t: number): KeySpec => ({
  t, stage: 'pushUp', at: [0, -0.02], rot: [0, 70, 0], contacts: ['handL', 'handR'],
  pose: { lumbar: [-12], thoracic: [-10], neck: [-30], head: [-10], shoulder_l: [75, 15, 0], shoulder_r: [75, 15, 0], elbow_l: [15], elbow_r: [15],
    hip_l: [-20, 5], hip_r: [-20, 5], knee_l: [10], knee_r: [10], ankle_l: [-40], ankle_r: [-40] },
  ik: { handL: 'hold', handR: 'hold' },
});
export const PRONE_QUICK_CLIP: ClipSpec = {
  name: 'proneQuick', startPose: 'prone', stepLeg: null, supportArm: 'both', standStage: 'stand', demand: 'fit', kneeFromPose: true, armFromPrev: true, maxSlope: FLAT_ONLY,
  keys: [K_PRONE, { ...K_HANDS, t: 0.62 }, PQ_PRESS(0.88),
    { t: 1.12, stage: 'pop', at: [0, -0.1], y: Y(0.5), rot: [0, 98, 0], contacts: ['handL', 'handR'],
      pose: { lumbar: [30], thoracic: [10], neck: [-35], head: [-10], shoulder_l: [90, 15, 0], shoulder_r: [90, 15, 0], elbow_l: [10], elbow_r: [10],
        hip_l: [110, 10], hip_r: [110, 10], knee_l: [130], knee_r: [130], ankle_l: [-10], ankle_r: [-10] },
      ik: { handL: 'hold', handR: 'hold' } },
    { t: 1.45, stage: 'land', at: [0, -0.06], y: Y(0.47), rot: [0, 28, 0], contacts: ['handL', 'handR', 'footL', 'footR'], release: ['handL'],
      pose: { lumbar: [35], thoracic: [20], neck: [-35], head: [-5], shoulder_l: [85, 15, 0], shoulder_r: [85, 15, 0], elbow_l: [15], elbow_r: [15],
        hip_l: [115, 18], hip_r: [115, 18], knee_l: [120], knee_r: [120] },
      ik: { handL: 'hold', handR: 'hold', footL: (d) => [STANCE(d) + 0.03, PQ_FEET_Z + 0.08, 0, 30], footR: (d) => [-(STANCE(d) + 0.03), PQ_FEET_Z + 0.08, 0, 30] } },
    { t: 1.65, stage: 'crouch', at: [0, -0.05], y: Y(0.51), rot: [0, 24, 0], contacts: ['handR', 'footL', 'footR'], release: ['handR'],
      pose: { lumbar: [30], thoracic: [15], neck: [-25], head: [0], shoulder_l: [60, 15, 0], shoulder_r: [80, 15, 0], elbow_l: [30], elbow_r: [15],
        hip_l: [100, 15], hip_r: [100, 15], knee_l: [100], knee_r: [100] },
      ik: { handR: 'hold', footL: 'hold', footR: 'hold' } },
    { t: 2.0, stage: 'rise', at: [0, 0.04], y: Y(0.86), rot: [0, 10, 0], contacts: ['footL', 'footR'],
      pose: { lumbar: [8], thoracic: [3], neck: [-5], head: [0], shoulder_l: [25, 10, 0], shoulder_r: [30, 10, 0], elbow_l: [25], elbow_r: [25] },
      ik: { footL: 'hold', footR: 'hold' } },
    standOver(2.25, PQ_FEET_Z, 'stand', 0.006), standOver(2.65, PQ_FEET_Z, undefined)],
};

// ---- face down, slow: push up, swing the hips round to sit on the right hip, then the side route (tired / hurt) --------
// The side-sit keys of sideSit, turned 90 deg (the sitter faces the prone body's left, +X) and moved so that the right
// hand of the push-up is the side sit's planted hand; the left hand leaves after the press. Slow: long pauses on the
// hands and in the side sit, the side route 10 % slower.

export const PRONE_SIDE_CLIP: ClipSpec = {
  name: 'proneSideSit', startPose: 'prone', stepLeg: 'l', supportArm: 'r', standStage: 'stand', demand: 'tired', kneeFromPose: true, armFromPrev: true, maxSlope: FLAT_ONLY,
  keys: [K_PRONE, { ...K_HANDS, t: 0.7, still: true }, { ...PQ_PRESS(1.35), release: ['handL'] },
    ...placeKeys(sideTail(2.3, 1.1), 90, -0.32, 0.06)],
};

/** Every built-in clip (authored side; the library adds the mirror images). */
export const BUILTIN_CLIPS: readonly ClipSpec[] = [PRONE_CLIP, ALLFOURS_CLIP, KNEELING_CLIP, SUPINE_CLIP, SEATED_CLIP, SIDE_CLIP,
  SUPINE_SIT_CLIP, SEATED_ROCK_CLIP, SUPINE_KNEE_CLIP, SIDE_SIT_CLIP, PRONE_QUICK_CLIP, PRONE_SIDE_CLIP];
