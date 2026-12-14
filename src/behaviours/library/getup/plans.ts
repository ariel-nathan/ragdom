/**
 * Get-up stage tables (data). Every plan is written for one side: the half-kneel steps with the LEFT leg (the right knee
 * stays down as the stance leg) and rolls go onto the LEFT side; the behaviour mirrors a plan (mirrorSpec: _l <-> _r,
 * spine lateral bend and rotation negated) for the other side.
 *
 * A stage: target pose (anatomical degrees per joint; joints left out are driven to 0), tone per region, blend time
 * (minimum-jerk from the measured pose at stage entry), and
 *   plant    the hands are held where they are on the floor by the arm IK (they can carry weight while the body moves)
 *   fb       centre-of-mass feedback: the error between the COM (plus vel·comVel) and the mean of the ref parts, along the
 *            body's heading (fwd, minus off) and to its left (lat, minus latOff), adds gain·error degrees to the listed
 *            joint dofs (fwd gains: flexion dof; lat gains: dof 1, i.e. hip abduction / spine lateral bend), clamped ±40°
 *   done     completion test on the measured body (getup.ts DONE_*), checked from minTime on; maxTime = timeout (failure)
 *   fallY    the upper spine below this height (m) for 0.3 s = the body went down: stage failed
 * Times are seconds at timeScale 1.
 *
 * Measured with scripts/dev/gu-proto.ts (push 150 N·s from 0 deg, seed 1, prone rest): hands -> push (hands and feet)
 * -> sitBack (sitting on the heels, hands planted) -> sitUp (trunk upright, hands off) -> kneelUp (upright kneel, held by
 * the COM-over-shins feedback) was stable; the weight shift and the step to the half-kneel were the open problem
 * (docs/GETUP-NOTES.md).
 */
export type Dofs = readonly [number, number?, number?];
export type PoseSpec = Readonly<Record<string, Dofs>>;

export interface ToneSpec { readonly arm: number; readonly leg: number; readonly spine: number; readonly neck: number }

export interface FbSpec {
  readonly ref: readonly string[];
  readonly off: number;
  readonly latOff?: number;
  readonly vel: number;
  readonly fwd?: Readonly<Record<string, number>>;
  readonly lat?: Readonly<Record<string, number>>;
}

/** Completion tests (see getup.ts). */
export type DoneTest =
  | 'handsDown' | 'raised' | 'kneelSit' | 'trunkUp' | 'highKneel' | 'shifted' | 'swingFree' | 'swingHigh' | 'footDown' | 'halfKneel'
  | 'risen' | 'standing' | 'seatedUp' | 'allFours' | 'proneDown' | 'onSide' | 'time';

export interface StageSpec {
  readonly name: string;
  readonly pose: PoseSpec;
  readonly tone: ToneSpec;
  readonly blend: number;
  readonly minTime: number;
  readonly maxTime: number;
  readonly done: DoneTest;
  readonly zeta?: number;
  readonly plant?: boolean;
  /** plant: the hand targets this far ahead of where the hands are (along the heading; > 0 pushes the body back), m. */
  readonly plantFwd?: number;
  /** plant: the hands let go after this time (s at timeScale 1), blending to the stage's arm pose over 0.4 s. */
  readonly plantTime?: number;
  readonly fb?: FbSpec;
  readonly fallY?: number;
}

const T_PUSH: ToneSpec = { arm: 2.5, leg: 2, spine: 2, neck: 1.2 };
const T_KNEEL: ToneSpec = { arm: 1, leg: 2.5, spine: 2, neck: 1.2 };

/** Upright kneel: arms forward, hips extended, the COM held over the shins. */
const KNEEL_POSE: PoseSpec = {
  lumbar: [-5], thoracic: [0], shoulder_l: [60, 15, 0], shoulder_r: [60, 15, 0], elbow_l: [30], elbow_r: [30],
  hip_l: [-5, 10], hip_r: [-5, 10], knee_l: [100], knee_r: [100], ankle_l: [-45], ankle_r: [-45],
};
const LAT_FB = { hip_l: 150, hip_r: -150 } as const;
const KNEEL_FB: FbSpec = { ref: ['shin_l', 'shin_r'], off: -0.02, vel: 0.25, fwd: { knee_l: 150, knee_r: 150, hip_l: -100, hip_r: -100 }, lat: LAT_FB };
const SIT_FB: FbSpec = { ref: ['shin_l', 'shin_r'], off: 0, vel: 0.25, lat: LAT_FB };
/** Half-kneel stance feedback on the right (stance) shin. */
const STANCE_FB: FbSpec = { ref: ['shin_r'], off: -0.02, vel: 0.25, fwd: { knee_r: 150, hip_r: -100 }, lat: { hip_r: -150 } };
const SHIFT_POSE: PoseSpec = { ...KNEEL_POSE, lumbar: [-5, -15], thoracic: [0, -12], neck: [0, -10], hip_l: [-5, 25], hip_r: [-5, -5] };
const SWING_TRUNK: PoseSpec = { ...SHIFT_POSE, lumbar: [-5, -7.5], thoracic: [0, -6] };

/** Prone to standing (left leg steps): push up, sit back on the heels, sit up, kneel up, shift onto the right knee, step. */
export const PRONE_PLAN: readonly StageSpec[] = [
  {
    name: 'hands', blend: 0.7, minTime: 1.0, maxTime: 2, done: 'handsDown',
    tone: { arm: 1.5, leg: 1, spine: 1.2, neck: 1 },
    pose: { neck: [-20], head: [-10], shoulder_l: [45, 40, 0], shoulder_r: [45, 40, 0], elbow_l: [100], elbow_r: [100], hip_l: [5], hip_r: [5], knee_l: [10], knee_r: [10], ankle_l: [-20], ankle_r: [-20] },
  },
  {
    name: 'push', blend: 1.05, minTime: 1.5, maxTime: 3.5, done: 'raised', tone: T_PUSH,
    pose: { neck: [-25], head: [-10], lumbar: [20], thoracic: [10], shoulder_l: [90, 15, 0], shoulder_r: [90, 15, 0], elbow_l: [10], elbow_r: [10], hip_l: [100, 10], hip_r: [100, 10], knee_l: [115], knee_r: [115], ankle_l: [-40], ankle_r: [-40] },
  },
  {
    name: 'sitBack', blend: 1.4, minTime: 2.0, maxTime: 4, done: 'kneelSit', plant: true, fallY: 0.12,
    tone: { arm: 2.5, leg: 2.5, spine: 2, neck: 1.2 },
    pose: { neck: [-20], lumbar: [20], thoracic: [10], hip_l: [110, 15], hip_r: [110, 15], knee_l: [140], knee_r: [140], ankle_l: [-45], ankle_r: [-45] },
  },
  {
    name: 'sitUp', blend: 1.4, minTime: 2.0, maxTime: 4, done: 'trunkUp', plant: true, plantTime: 1.0, fallY: 0.3, fb: SIT_FB,
    tone: { arm: 3, leg: 2.5, spine: 2, neck: 1.2 },
    pose: { neck: [0], lumbar: [0], thoracic: [0], hip_l: [60, 15], hip_r: [60, 15], knee_l: [140], knee_r: [140], ankle_l: [-45], ankle_r: [-45] },
  },
  {
    name: 'settle', blend: 0.7, minTime: 1.0, maxTime: 2.5, done: 'trunkUp', fallY: 0.4, tone: T_KNEEL, fb: SIT_FB,
    pose: { lumbar: [0], thoracic: [0], shoulder_l: [20, 15, 0], shoulder_r: [20, 15, 0], elbow_l: [30], elbow_r: [30], hip_l: [40, 15], hip_r: [40, 15], knee_l: [140], knee_r: [140], ankle_l: [-45], ankle_r: [-45] },
  },
  { name: 'kneelUp', blend: 1.4, minTime: 2.0, maxTime: 4, done: 'highKneel', fallY: 0.45, tone: T_KNEEL, pose: KNEEL_POSE, fb: KNEEL_FB },
  { name: 'kneel', blend: 0.7, minTime: 1.0, maxTime: 3, done: 'highKneel', fallY: 0.45, tone: T_KNEEL, pose: KNEEL_POSE, fb: KNEEL_FB },
  { name: 'shift', blend: 0.35, minTime: 0.5, maxTime: 3, done: 'shifted', fallY: 0.45, tone: T_KNEEL, pose: SHIFT_POSE, fb: KNEEL_FB },
  {
    name: 'footUp', blend: 0.21, minTime: 0.3, maxTime: 1, done: 'swingFree', fallY: 0.45, tone: T_KNEEL, fb: STANCE_FB,
    pose: { ...SWING_TRUNK, hip_l: [25, 12], knee_l: [140], ankle_l: [-45] },
  },
  {
    name: 'kneeUp', blend: 0.35, minTime: 0.35, maxTime: 1, done: 'swingHigh', fallY: 0.45, tone: T_KNEEL, fb: STANCE_FB,
    pose: { ...SWING_TRUNK, hip_l: [100, 12], knee_l: [140], ankle_l: [-45] },
  },
  {
    name: 'place', blend: 0.28, minTime: 0.2, maxTime: 1.2, done: 'footDown', fallY: 0.45, tone: T_KNEEL, fb: STANCE_FB,
    pose: { ...SWING_TRUNK, hip_l: [85, 12], knee_l: [85], ankle_l: [5] },
  },
  {
    name: 'halfKneel', blend: 1.05, minTime: 1.0, maxTime: 3, done: 'halfKneel', fallY: 0.45, tone: T_KNEEL,
    fb: { ref: ['foot_l', 'shin_r'], off: 0, vel: 0.25, fwd: { hip_r: -60, lumbar: -60 } },
    pose: { ...KNEEL_POSE, lumbar: [0, 0], thoracic: [0, 0], neck: [0, 0], hip_l: [80, 12], hip_r: [-5, 5], knee_l: [85], knee_r: [100], ankle_l: [5], ankle_r: [-45] },
  },
  {
    // lunge rise: the front leg extends, the trunk leans over the front foot, the back leg follows onto its toes
    name: 'rise', blend: 1.4, minTime: 1.2, maxTime: 3, done: 'risen', fallY: 0.5, tone: { arm: 1, leg: 3, spine: 2, neck: 1.2 },
    fb: { ref: ['foot_l', 'foot_r'], off: 0.05, vel: 0.3, fwd: { ankle_l: -80, hip_l: 80 } },
    pose: { ...KNEEL_POSE, lumbar: [15], thoracic: [5], hip_l: [40, 8], hip_r: [5, 5], knee_l: [40], knee_r: [40], ankle_l: [10], ankle_r: [-20] },
  },
  {
    name: 'stand', blend: 1.0, minTime: 0.6, maxTime: 3, done: 'standing', fallY: 0.6, tone: { arm: 1, leg: 2.5, spine: 2, neck: 1.2 },
    fb: { ref: ['foot_l', 'foot_r'], off: 0.03, vel: 0.3, fwd: { ankle_l: -80, ankle_r: -80, hip_l: 60, hip_r: 60 } },
    pose: { shoulder_l: [10, 10, 0], shoulder_r: [10, 10, 0], elbow_l: [20], elbow_r: [20], hip_l: [15, 5], hip_r: [10, 5], knee_l: [20], knee_r: [20], ankle_l: [5], ankle_r: [0], lumbar: [5] },
  },
];

/** Index of the first stage of PRONE_PLAN reached from a hands-and-knees / kneeling start. */
export const PRONE_FROM_ALLFOURS = 2;
export const PRONE_FROM_KNEELING = 4;

const CURL_PREP: StageSpec = {
  name: 'curlPrep', blend: 0.42, minTime: 0.6, maxTime: 1.5, done: 'time', tone: { arm: 1.5, leg: 1.5, spine: 1.5, neck: 1.2 },
  pose: { neck: [20, 0, 40], shoulder_l: [150, 40, 0], shoulder_r: [30, 10, 0], elbow_l: [10], elbow_r: [20], hip_r: [20, 0, 0], knee_r: [40] },
};
/** Twisted sit-up (trunk flexed and turned to the left, right arm across): from supine this sits the body up. */
const SITUP_TWIST: StageSpec = {
  name: 'curlUp', blend: 0.4, minTime: 0.8, maxTime: 3, done: 'seatedUp', tone: { arm: 2.5, leg: 2.5, spine: 2.5, neck: 1.2 },
  pose: { neck: [25, 0, 50], shoulder_l: [150, 40, 0], shoulder_r: [100, -70, 0], elbow_l: [10], elbow_r: [10], hip_r: [80, -35, 0], knee_r: [90], lumbar: [25, 0, 45], thoracic: [20, 0, 45] },
};
/** Seated, turned left: the trunk leans and twists to the left, the left hand goes to the floor. */
const TURN: StageSpec = {
  name: 'turn', blend: 0.84, minTime: 1.2, maxTime: 3, done: 'time', tone: { arm: 2, leg: 2, spine: 2.5, neck: 1.2 },
  pose: { neck: [20, 0, 50], lumbar: [50, 20, 45], thoracic: [30, 20, 40], shoulder_l: [60, 20, 0], shoulder_r: [80, -40, 0], elbow_l: [20], elbow_r: [10], hip_l: [70, -30, 0], hip_r: [70, 40, 0], knee_l: [110], knee_r: [110] },
};
/** Lie down onto the left side, twisted: the left arm goes overhead (the body lies past it, not on it), right knee up and across. */
const LIE_LEFT: StageSpec = {
  name: 'lieLeft', blend: 0.84, minTime: 1.0, maxTime: 3, done: 'onSide', tone: { arm: 2, leg: 2, spine: 2, neck: 1.2 },
  pose: { neck: [-10, 0, 40], lumbar: [0, 0, 45], thoracic: [0, 0, 45], shoulder_l: [150, 40, 0], elbow_l: [10], shoulder_r: [90, -60, 0], elbow_r: [10], hip_r: [60, -38, 40], knee_r: [60] },
};
/** From the left side onto the front: the right arm reaches to the floor ahead, the right knee crosses over. */
const TO_FRONT: StageSpec = {
  name: 'toFront', blend: 0.84, minTime: 1.0, maxTime: 3, done: 'proneDown', tone: { arm: 2, leg: 2.5, spine: 2.5, neck: 1.2 },
  pose: { neck: [-10, 0, 40], lumbar: [0, 0, 45], thoracic: [0, 0, 45], shoulder_l: [150, 40, 0], elbow_l: [10], shoulder_r: [60, -30, 0], elbow_r: [90], hip_r: [90, -38, 40], knee_r: [90] },
};

/**
 * Supine (also lying on the left side, or seated) to prone over the LEFT side: sit up with a twist (curlUp), turn and lie
 * down onto the left side past the left arm, then over onto the front; the prone plan follows. (A straight roll from
 * supine to prone was tried first and did not work: the body rolled back from about 35 deg.)
 */
/** Hook lying: knees bent, feet on the floor, left arm overhead, right arm up. */
const HOOK: StageSpec = {
  name: 'hook', blend: 0.6, minTime: 0.8, maxTime: 2, done: 'time', tone: { arm: 1.5, leg: 2, spine: 1.5, neck: 1.2 },
  pose: { neck: [10, 0, 30], shoulder_l: [150, 40, 0], elbow_l: [10], shoulder_r: [90, 0, 0], elbow_r: [10], hip_l: [55, 5, 0], hip_r: [55, 5, 0], knee_l: [100], knee_r: [100] },
};
/** Both knees fall to the left: the legs' weight rolls the pelvis onto its left side; head and right arm lead. */
const KNEES_LEFT: StageSpec = {
  name: 'kneesLeft', blend: 0.6, minTime: 0.8, maxTime: 2.5, done: 'onSide', tone: { arm: 2, leg: 2, spine: 2, neck: 1.2 },
  pose: { neck: [10, 0, 60], lumbar: [0, 0, 20], thoracic: [0, 0, 20], shoulder_l: [150, 40, 0], elbow_l: [10], shoulder_r: [110, -60, 0], elbow_r: [10], hip_l: [60, 45, -20], hip_r: [60, -35, 30], knee_l: [100], knee_r: [100] },
};
export const ROLL_PLAN: readonly StageSpec[] = [CURL_PREP, SITUP_TWIST, TURN, LIE_LEFT, TO_FRONT];

/** Lying on the left side: straight over onto the front. */
export const SIDE_PLAN: readonly StageSpec[] = [TO_FRONT];

/** Seated: turn, lie down on the left side, over onto the front. */
export const SEATED_PLAN: readonly StageSpec[] = [TURN, LIE_LEFT, TO_FRONT];

/** Low-tone relaxation after a failed stage (the body settles before the plan starts over). */
export const RELAX_STAGE: StageSpec = {
  name: 'relax', blend: 0.6, minTime: 1.0, maxTime: 6, done: 'time', tone: { arm: 0.3, leg: 0.3, spine: 0.4, neck: 0.4 },
  pose: {},
};
