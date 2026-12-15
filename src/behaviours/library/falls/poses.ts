/**
 * Fall poses: anatomical joint angles (degrees, `jointDofs` order) for the protective reactions by fall direction and for
 * the lying rest poses. Written for the humanoid's joint names; a joint missing from a spec is 0 (rest).
 *
 *   hip [flexion, abduction, rotation]   knee [flexion]   ankle [dorsiflexion, inversion, rotation]
 *   shoulder [flexion, abduction, rotation]   elbow [flexion]   wrist [flexion, radialDeviation, pronation]
 *   clavicle [elevation, protraction, rotation]   lumbar/thoracic/neck/head [flexion, lateralBend(+left), rotation(+left)]
 *
 * Sources for the shapes (see the falls README section in index.ts): forward = hands to the ground ahead of the shoulders
 * with the elbows bent and the wrists extended, head extended and turned, knees down first (DeGoede & Ashton-Miller 2002,
 * Hsiao & Robinovitch 1998); backward = chin tucked, trunk rounded, hips and knees flexed to sit down into it, arms back and
 * out (judo ushiro ukemi, Groen et al. 2007); sideways = lower arm braces out to the side, upper arm guards the head, hip
 * then shoulder (yoko ukemi, Weerdesteyn et al. 2008); collapse = a fold at hips and knees.
 */
export type Dofs3 = readonly [number, number?, number?];
export type FallPoseSpec = Readonly<Record<string, Dofs3>>;

const SYM = (spec: Record<string, Dofs3>): FallPoseSpec => {
  const out: Record<string, Dofs3> = {};
  for (const [k, v] of Object.entries(spec)) {
    if (k.endsWith('_')) {
      out[`${k}l`] = v;
      out[`${k}r`] = v;
    } else out[k] = v;
  }
  return out;
};

/** Falling forward: brace on the hands ahead, elbows bent, wrists extended, head back, knees down. */
export const FORWARD: FallPoseSpec = SYM({
  lumbar: [10], thoracic: [5], neck: [-25], head: [-20],
  clavicle_: [0, 10], shoulder_: [75, 15, 0], elbow_: [25], wrist_: [0],
  hip_: [35], knee_: [55], ankle_: [-10],
});

/** Falling backward: chin tucked, back rounded, sit down into it, arms back and out with bent elbows. */
export const BACKWARD: FallPoseSpec = SYM({
  lumbar: [25], thoracic: [25], neck: [35], head: [25],
  shoulder_: [-35, 45, 0], elbow_: [30], wrist_: [0],
  hip_: [80], knee_: [90], ankle_: [10],
});

/**
 * Falling toward the character's LEFT: left (lower) arm braces out, right (upper) arm guards the head, head bent away.
 * Neck / head side bend -28 / -20 (was -20 / -15 on 0.46 m shoulders): with the shoulder joints 0.38 m apart the head
 * met the ground at 2 m/s in a thrown-side fall (head impulse about 20 N·s, limit 8; thrown-side 0/10, 10/10 now).
 */
export const SIDE_LEFT: FallPoseSpec = {
  lumbar: [15, -10], thoracic: [10, -10], neck: [15, -28], head: [10, -20],
  clavicle_l: [0, 0], shoulder_l: [25, 70, 0], elbow_l: [25], wrist_l: [0],
  clavicle_r: [10, 15], shoulder_r: [100, -5, 40], elbow_r: [110], wrist_r: [0],
  hip_l: [45, 10], knee_l: [60], hip_r: [50], knee_r: [70],
};

/** Straight-down collapse: fold at hips and knees, trunk and head forward, arms loosely in front. */
export const COLLAPSE: FallPoseSpec = SYM({
  lumbar: [20], thoracic: [15], neck: [20], head: [10],
  shoulder_: [35, 10, 0], elbow_: [60],
  hip_: [75, 5], knee_: [110], ankle_: [20],
});

/** Spinning: arms tucked in front of the head, chin in, knees up. */
export const SPIN: FallPoseSpec = SYM({
  lumbar: [20], thoracic: [15], neck: [30], head: [15],
  shoulder_: [70, -10, 30], elbow_: [110],
  hip_: [50], knee_: [70],
});

/**
 * Voluntary descent (start=descend), stage 1: a deep crouch with the trunk leaning forward and the arms reaching forward and
 * down (counterweight, then toward the floor). The COM-over-feet feedback adds to the hip flexion and ankle dorsiflexion.
 */
export const DESCEND_CROUCH: FallPoseSpec = SYM({
  lumbar: [30], thoracic: [25], neck: [-35], head: [-10],
  clavicle_: [0, 10], shoulder_: [90, 10, 0], elbow_: [5], wrist_: [0],
  hip_: [100, 5], knee_: [35], ankle_: [8],
});

/** Voluntary descent, stage 2: hands and knees (the hands go to the floor ahead of the feet, the knees down behind them). */
/** Voluntary descent, stage 2a: deep squat, trunk forward, arms down to the floor ahead of the feet (heels down). */
export const DESCEND_REACH: FallPoseSpec = SYM({
  lumbar: [30], thoracic: [25], neck: [-35], head: [-10],
  clavicle_: [0, 10], shoulder_: [90, 10, 0], elbow_: [5], wrist_: [0],
  hip_: [120, 5], knee_: [125], ankle_: [25],
});
/** Voluntary descent, sit route stage 2: deep squat, trunk well forward, arms forward as counterweight (the arm IK takes the hands back to the floor near the let-go height). */
export const DESCEND_SIT: FallPoseSpec = SYM({
  lumbar: [40], thoracic: [30], neck: [-30], head: [-10],
  clavicle_: [0, 10], shoulder_: [70, 10, 0], elbow_: [10], wrist_: [0],
  hip_: [115, 8], knee_: [130], ankle_: [20],
});
/** Voluntary descent, sit route stage 3: lying back, head tucked, knees up, arms out low. */
export const DESCEND_LIE: FallPoseSpec = SYM({
  lumbar: [10], thoracic: [10], neck: [25], head: [10],
  clavicle_: [0, 10], shoulder_: [-10, 30, 0], elbow_: [30], wrist_: [0],
  hip_: [70, 8], knee_: [90], ankle_: [0],
});
/** Voluntary descent, side-sit onto the left hip: weight over the left foot, trunk bent left, left arm down to the floor. */
export const DESCEND_SIT_SIDE_LEFT: FallPoseSpec = {
  lumbar: [30, -20], thoracic: [20, -15], neck: [-20, 10], head: [-5],
  clavicle_l: [0, 0], shoulder_l: [30, 35, 0], elbow_l: [5], wrist_l: [0],
  clavicle_r: [0, 10], shoulder_r: [70, 10, 0], elbow_r: [10], wrist_r: [0],
  hip_l: [105, 0], knee_l: [130], ankle_l: [20],
  hip_r: [110, 15], knee_r: [125], ankle_r: [20],
};
/** Side-sit, last part of the lowering onto the left side: trunk bent down over the planted left arm (the arm itself comes
 * from the IK: the hand stays and the elbow bends), the neck bent the other way to hold the head off the floor. */
export const DESCEND_FOREARM_SIDE_LEFT: FallPoseSpec = {
  lumbar: [45, -20], thoracic: [45, -20], neck: [-30, 30], head: [-10, 15],
  clavicle_l: [0, 0], shoulder_l: [30, 35, 0], elbow_l: [60], wrist_l: [0],
  clavicle_r: [0, 20], shoulder_r: [100, -10, 0], elbow_r: [10], wrist_r: [0],
  hip_l: [105, 0], knee_l: [130], ankle_l: [20],
  hip_r: [110, 15], knee_r: [125], ankle_r: [20],
};
/** Side-sit forearm lowering, lying down onto the left side from seated: trunk bent left over the left forearm (arm from
 * the IK), right arm forward across, knees drawn up, the neck bent right to hold the head off the floor. */
export const DESCEND_FOREARM_LIE_LEFT: FallPoseSpec = {
  lumbar: [45, -20], thoracic: [45, -20], neck: [-25, 35], head: [-5, 20],
  clavicle_l: [0, 0], shoulder_l: [70, 20, 0], elbow_l: [90], wrist_l: [0],
  clavicle_r: [0, 20], shoulder_r: [90, -20, 0], elbow_r: [40], wrist_r: [0],
  hip_l: [60, 30, -30], knee_l: [90], ankle_l: [0],
  hip_r: [70, -20, 30], knee_r: [100], ankle_r: [0],
};
export const DESCEND_QUAD: FallPoseSpec = SYM({
  lumbar: [20], thoracic: [20], neck: [-30], head: [-10],
  clavicle_: [0, 10], shoulder_: [90, 10, 0], elbow_: [5], wrist_: [0],
  hip_: [95, 5], knee_: [100], ankle_: [-30],
});

/** Lying face down: arms bent beside the head, legs nearly straight, feet relaxed into plantarflexion. */
export const REST_PRONE: FallPoseSpec = SYM({
  neck: [-10], shoulder_: [30, 50, 0], elbow_: [70], hip_: [5, 5], knee_: [15], ankle_: [-20],
});

/** Lying on the back: arms a little out, knees slightly bent. */
export const REST_SUPINE: FallPoseSpec = SYM({
  neck: [5], shoulder_: [10, 30, 0], elbow_: [20], hip_: [10, 10], knee_: [15], ankle_: [-15],
});

/** Lying on the LEFT side: lower arm forward, upper arm across, top leg drawn up (a recovery-like position). */
export const REST_SIDE_LEFT: FallPoseSpec = {
  lumbar: [10], thoracic: [5],
  shoulder_l: [80, 10, 0], elbow_l: [40], shoulder_r: [40, 0, 0], elbow_r: [60],
  hip_l: [20], knee_l: [30], hip_r: [45], knee_r: [60],
};

/** Mirror a spec across the sagittal plane: swap _l/_r, negate the spine's lateral bend and rotation. */
export function mirrorSpec(spec: FallPoseSpec): FallPoseSpec {
  const out: Record<string, Dofs3> = {};
  for (const [k, v] of Object.entries(spec)) {
    if (k.endsWith('_l')) out[`${k.slice(0, -2)}_r`] = v;
    else if (k.endsWith('_r')) out[`${k.slice(0, -2)}_l`] = v;
    else out[k] = [v[0], -(v[1] ?? 0), -(v[2] ?? 0)];
  }
  return out;
}

export const SIDE_RIGHT = mirrorSpec(SIDE_LEFT);
export const REST_SIDE_RIGHT = mirrorSpec(REST_SIDE_LEFT);

/**
 * Relaxed rest (restPose 'relaxed'): per-limb variants of a comfortable lying pose, per rest class. Each limb (left / right
 * leg, left / right arm), the trunk and the neck pick one variant independently (nearest to how the limb lies when the settle
 * starts, plus a seeded draw), and the settle target goes only part of the way from the measured pose to it (fall.ts). Limb
 * keys end in `_` and are expanded to the limb's side; for the side classes the left limbs are the LOWER ones (side_l) and the
 * right side is the mirror image. Spine and neck keys are written as they are.
 */
export interface RestVariants {
  readonly legL: readonly FallPoseSpec[]; readonly legR: readonly FallPoseSpec[];
  readonly armL: readonly FallPoseSpec[]; readonly armR: readonly FallPoseSpec[];
  readonly spine: readonly FallPoseSpec[]; readonly neck: readonly FallPoseSpec[];
}

const side = (s: 'l' | 'r', spec: Record<string, Dofs3>): FallPoseSpec => {
  const out: Record<string, Dofs3> = {};
  for (const [k, v] of Object.entries(spec)) out[k.endsWith('_') ? `${k}${s}` : k] = v;
  return out;
};
const both = (specs: readonly Record<string, Dofs3>[]): [FallPoseSpec[], FallPoseSpec[]] => [specs.map((x) => side('l', x)), specs.map((x) => side('r', x))];

/** On the back. Legs: straight with the feet fallen out, bent and fallen out, bent with the thigh lying out to the side, bent
 *  and fallen in over the other leg, straight and wide (no knee standing up: it is held up by the muscles only and falls over
 *  when they let go, e.g. a knockout after the rest). Arms: out low, along the side, across the body (hand on the belly), up beside the head, out wide and bent. */
const SUPINE_LEGS = both([
  { hip_: [5, 8, -15], knee_: [8], ankle_: [-15] },
  { hip_: [25, 25, -30], knee_: [40], ankle_: [-10] },
  { hip_: [40, 40, -35], knee_: [75], ankle_: [0] },
  { hip_: [5, 25, -15], knee_: [12], ankle_: [-20] },
]);
const SUPINE_ARMS = both([
  { shoulder_: [5, 35, 0], elbow_: [20] },
  { shoulder_: [0, 8, 0], elbow_: [10] },
  { shoulder_: [30, 95, -30], elbow_: [75] },
  { shoulder_: [0, 70, -20], elbow_: [60] },
]);
/** Face down. Legs: straight, knee drawn up to the side, a little bent, straight and wide. Arms: bent beside the head, along the
 *  side, the forearm under the chest, out to the side. Head turned to either side. */
const PRONE_LEGS = both([
  { hip_: [3, 5, 0], knee_: [10], ankle_: [-25] },
  { hip_: [45, 35, -20], knee_: [80], ankle_: [-15] },
  { hip_: [10, 12, -10], knee_: [30], ankle_: [-25] },
  { hip_: [0, 22, 5], knee_: [5], ankle_: [-25] },
]);
const PRONE_ARMS = both([
  { shoulder_: [20, 85, -30], elbow_: [90] },
  { shoulder_: [-5, 10, 30], elbow_: [10] },
  { shoulder_: [10, 45, 0], elbow_: [25] },
]);
/** On the left side (the left limbs underneath). Lower leg: a little bent, bent, straight. Upper leg: drawn up forward onto
 *  the floor, forward and bent, on top of the lower leg, behind it. Lower arm: forward, under the head, bent along the floor in
 *  front. Upper arm: in front on the floor, along the side, across the chest to the floor (adduction -5: -15, authored on
 *  0.46 m shoulders where it cleared the chest by 16 mm, put the upper arm 8 mm into it with the joints 0.38 m apart; -5 is 5 mm off). */
const SIDE_L: RestVariants = {
  legL: [{ hip_l: [15, 0, 0], knee_l: [25] }, { hip_l: [40, 0, 0], knee_l: [70] }, { hip_l: [0, 0, 0], knee_l: [10] }],
  legR: [{ hip_r: [70, -10, 10], knee_r: [80] }, { hip_r: [45, -8, 5], knee_r: [60] }, { hip_r: [25, -5, 0], knee_r: [35] }, { hip_r: [-10, -5, 0], knee_r: [30] }],
  armL: [{ shoulder_l: [80, 10, 0], elbow_l: [40] }, { shoulder_l: [110, 20, -20], elbow_l: [100] }, { shoulder_l: [60, 0, 20], elbow_l: [90] }],
  armR: [{ shoulder_r: [50, -5, 10], elbow_r: [60] }, { shoulder_r: [5, 5, 0], elbow_r: [15] }, { shoulder_r: [80, -5, 20], elbow_r: [30] }],
  spine: [{ lumbar: [10], thoracic: [5] }, { lumbar: [20], thoracic: [15] }, { lumbar: [0], thoracic: [0, 0, -8] }],
  neck: [{ neck: [10, 10] }, { neck: [0, 0, 15] }, { neck: [20, 5, -10] }],
};
const mirrorVariants = (v: RestVariants): RestVariants => ({
  legL: v.legR.map(mirrorSpec), legR: v.legL.map(mirrorSpec), armL: v.armR.map(mirrorSpec), armR: v.armL.map(mirrorSpec),
  spine: v.spine.map(mirrorSpec), neck: v.neck.map(mirrorSpec),
});
/** Relaxed rest variants in REST class order: prone, supine, side_l, side_r. */
export const REST_VARIANTS: readonly RestVariants[] = [
  {
    legL: PRONE_LEGS[0], legR: PRONE_LEGS[1], armL: PRONE_ARMS[0], armR: PRONE_ARMS[1],
    spine: [{}, { lumbar: [0, 6, 5] }, { lumbar: [0, -6, -5] }],
    neck: [{ neck: [-10, 0, 45], head: [0, 0, 15] }, { neck: [-10, 0, -45], head: [0, 0, -15] }],
  },
  {
    legL: SUPINE_LEGS[0], legR: SUPINE_LEGS[1], armL: SUPINE_ARMS[0], armR: SUPINE_ARMS[1],
    spine: [{}, { lumbar: [0, 6, 6] }, { lumbar: [0, -6, -6] }],
    neck: [{ neck: [5] }, { neck: [5, 0, 30] }, { neck: [5, 0, -30] }, { neck: [15, 8, 15] }, { neck: [15, -8, -15] }],
  },
  SIDE_L,
  mirrorVariants(SIDE_L),
];
export const DESCEND_SIT_SIDE_RIGHT = mirrorSpec(DESCEND_SIT_SIDE_LEFT);
export const DESCEND_FOREARM_SIDE_RIGHT = mirrorSpec(DESCEND_FOREARM_SIDE_LEFT);
export const DESCEND_FOREARM_LIE_RIGHT = mirrorSpec(DESCEND_FOREARM_LIE_LEFT);

/** Airborne stage (airborne.ts), flight: legs down and a little bent, arms out to the sides (the flail is added on top). */
export const AIR_READY: FallPoseSpec = SYM({
  lumbar: [5], neck: [10], head: [5],
  shoulder_: [30, 40, 0], elbow_: [30], wrist_: [0],
  hip_: [20, 5], knee_: [30], ankle_: [-5],
});
/** Airborne, tuck (speeds a rotation up): knees to the chest, back rounded, arms in, chin tucked. */
export const AIR_TUCK: FallPoseSpec = SYM({
  lumbar: [30], thoracic: [20], neck: [30], head: [15],
  shoulder_: [60, 10, 0], elbow_: [100], wrist_: [0],
  hip_: [110, 5], knee_: [125], ankle_: [10],
});
/** Airborne, layout (slows a rotation down): body straight, arms up. */
export const AIR_LAYOUT: FallPoseSpec = SYM({
  lumbar: [0], neck: [5],
  shoulder_: [150, 25, 0], elbow_: [10], wrist_: [0],
  hip_: [0, 5], knee_: [5], ankle_: [0],
});
/** Airborne, last airBraceTime before a feet-first landing: legs reach down with bent knees, arms forward and out, chin in. */
export const AIR_BRACE: FallPoseSpec = SYM({
  lumbar: [10], neck: [25], head: [10],
  shoulder_: [45, 35, 0], elbow_: [35], wrist_: [0],
  hip_: [30, 8], knee_: [35], ankle_: [5],
});
/** Feet-first landing: absorb (knees and hips give, trunk forward over the feet, arms forward). */
export const AIR_ABSORB: FallPoseSpec = SYM({
  lumbar: [10], thoracic: [5], neck: [20], head: [5],
  shoulder_: [60, 25, 0], elbow_: [40], wrist_: [0],
  hip_: [45, 8], knee_: [80], ankle_: [25],
});
/** Small landing, rising: a slight crouch (the capture-point feedback is added on ankles and hips). */
export const AIR_STAND: FallPoseSpec = SYM({
  lumbar: [3], neck: [5],
  shoulder_: [15, 15, 0], elbow_: [20], wrist_: [0],
  hip_: [8, 5], knee_: [12], ankle_: [3],
});
/** High landing: crumple (legs fold fully, ankles plantarflexed so the body sits back off its feet, trunk forward, chin
 *  tucked); arms from AIR_GUARD_ARMS. */
export const AIR_CRUMPLE: FallPoseSpec = SYM({
  lumbar: [35], thoracic: [25], neck: [35], head: [20],
  hip_: [90, 10], knee_: [130], ankle_: [-15],
});
/** Long drop: forearms up beside the head (head guard), chin tucked (used for the arms and neck only). */
export const AIR_GUARD_ARMS: FallPoseSpec = SYM({
  neck: [30], head: [15],
  clavicle_: [10, 15], shoulder_: [100, -5, 40], elbow_: [120], wrist_: [0],
});
/** Small landing (to stand up from): knees and ankles give, the trunk stays near upright over the feet. */
export const AIR_SOFT: FallPoseSpec = SYM({
  lumbar: [5], neck: [10],
  shoulder_: [40, 25, 0], elbow_: [30], wrist_: [0],
  hip_: [40, 8], knee_: [65], ankle_: [22],
});
