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
import type { ClipSpec, KeySpec, PoseSpec } from './author.js';

// ---- the common tail: hands and knees → half-kneel → rise → stand ---------------------------------------------------

/** Hands under the shoulders (clip frame x, z): kept planted from the push-up until the trunk rises off them. */
const HAND_L: readonly [number, number] = [0.2, 0.48];
const HAND_R: readonly [number, number] = [-0.2, 0.48];
/** Where the left foot steps (sole centre): the final stance is beside it. */
const FOOT_FWD: readonly [number, number] = [0.11, 0.34];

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
  ik: { handL: 'hold', handR: 'hold', footL: [FOOT_FWD[0], FOOT_FWD[1], 0] },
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
  t, stage: 'rise', at: [0.04, -0.03], y: 0.63, rot: [0, 25, 0], pose: RISE_POSE,
  contacts: ['footL', 'footR'], release: ['footR'], ik: { footL: 'hold', footR: 'hold' },
});

/** Weight over the front foot, the back foot coming through. */
const STEP_POSE: PoseSpec = {
  lumbar: [8], thoracic: [3], neck: [-5], shoulder_l: [15, 10, 0], shoulder_r: [20, 10, 0], elbow_l: [20], elbow_r: [20],
  hip_r: [10, 3], knee_r: [55], ankle_r: [5],
};
const K_STEP = (t: number): KeySpec => ({
  t, stage: 'step', at: [FOOT_FWD[0] - 0.03, FOOT_FWD[1] - 0.05], y: 0.92, rot: [0, 8, 0, 4], pose: STEP_POSE,
  contacts: ['footL'], ik: { footL: 'hold' },
});

/** Final quiet stance (feet hip width, arms hanging): the animated idle's stance. */
const STAND_POSE: PoseSpec = {
  lumbar: [0], thoracic: [0], neck: [0], head: [0],
  shoulder_l: [5, 8, 0], shoulder_r: [5, 8, 0], elbow_l: [12], elbow_r: [12],
};
const STAND_Y = 0.973;
const K_STAND = (t: number): KeySpec => ({
  t, stage: 'stand', at: [FOOT_FWD[0] - 0.088, FOOT_FWD[1] - 0.03], y: STAND_Y, rot: [0, 0, 0], pose: STAND_POSE,
  contacts: ['footL', 'footR'], ik: { footL: 'hold', footR: [FOOT_FWD[0] - 0.176, FOOT_FWD[1], 0] },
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
  keys: [K_KNEEL, K_KNEEL_SHIFT, K_KNEEL_STEP, { ...K_HALFKNEEL(1.15), ik: { footL: [FOOT_FWD[0], FOOT_FWD[1], 0] } }, K_RISE(1.65),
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
  ik: { handL: [HAND_L[0] + 0.05, HAND_L[1] - 0.05], handR: [HAND_R[0] + 0.05, HAND_R[1] - 0.05] },
};
export const SEATED_CLIP: ClipSpec = {
  name: 'seated', startPose: 'seated', stepLeg: 'l', supportArm: 'both', standStage: 'stand',
  keys: [K_SEATED, K_SIDESIT, { ...K_ALLFOURS(1.45), ik: { handL: HAND_L, handR: HAND_R } }, ...tail(1.45).slice(1)],
};

/** Every built-in clip (authored side; the library adds the mirror images). */
export const BUILTIN_CLIPS: readonly ClipSpec[] = [PRONE_CLIP, ALLFOURS_CLIP, KNEELING_CLIP, SUPINE_CLIP, SEATED_CLIP, SIDE_CLIP];
