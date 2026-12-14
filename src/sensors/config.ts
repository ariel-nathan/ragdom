/**
 * Every tunable threshold of the sensor system, in one place.
 *
 * Units: metres, seconds, radians, m/s, rad/s. Heights marked "× stature" are
 * fractions of `rig.def.stature` so that the classification scales with the
 * character. Reference numbers in the comments are for the 1.78 m / 75 kg
 * reference humanoid (src/spike/humanoid.ts): standing pelvis centre 0.985 m
 * (0.553 × stature), standing COM ≈ 0.98 m, knee joint 0.507 m, hip joint 0.943 m.
 */

const DEG = Math.PI / 180;

// ---- ground probing ---------------------------------------------------------

/**
 * Probes start this far above the point they measure (sole centre, COM, part
 * centre) and search downward. A small positive offset still finds the ground
 * when the point has sunk slightly into it (solver penetration is a few mm),
 * while staying low enough not to hit an overhang just above a foot.
 */
export const PROBE_START_ABOVE = 0.1;

// ---- whole body -----------------------------------------------------------------

/**
 * Time constant of the low-pass filter on the finite-difference COM
 * acceleration. 25 ms (≈ 1.5 frames at 60 Hz) removes single-step solver
 * spikes but keeps impacts visible within 2–3 frames.
 */
export const COM_ACC_SMOOTHING_TAU = 0.025;

/** Floor for comHeight in omega0 = sqrt(g / h), so a body lying on the ground gives a finite omega0 (≈ 14 1/s). */
export const MIN_COM_HEIGHT = 0.05;

// ---- feet / support ---------------------------------------------------------

/**
 * A contact can support a foot when its normal is within 50° of world up
 * (normal.y >= cos 50° ≈ 0.643): covers walkable slopes up to ~45° plus solver
 * noise in the normal, rejects walls and the sides of steps.
 */
export const SUPPORT_MIN_NORMAL_Y = Math.cos(50 * DEG);

/**
 * ... and when the sole faces that contact: angle between the foot's up axis
 * (sole normal, inverted) and the contact normal <= 60°. A foot touching the
 * ground with its heel while the leg points up (long sitting) or with its top
 * (kneeling) is in contact but does not support the body; a rolled ankle up
 * to 60° still counts.
 */
export const FOOT_CONTACT_MAX_TILT = 60 * DEG;

/**
 * Contact-free support (robust against contact flicker): sole centre within
 * 2 cm of the probed ground ...
 */
export const FOOT_PROXIMITY_CLEARANCE = 0.02;
/** ... and the sole within 20° of the ground plane. */
export const FOOT_PROXIMITY_MAX_TILT = 20 * DEG;

/**
 * Hysteresis: once supporting, a foot keeps supporting for 50 ms (3 frames at
 * 60 Hz) after the last evidence, unless it has clearly lifted (next constant).
 * Bridges 1–2 frame contact dropouts without delaying a real lift noticeably.
 */
export const FOOT_SUPPORT_HOLD_TIME = 0.05;
/** A foot whose sole is more than 5 cm above the ground stops supporting immediately (no hold). */
export const FOOT_RELEASE_CLEARANCE = 0.05;

/**
 * Support hull: a corner within 10 µm of the line through its neighbours is
 * dropped as collinear. Part states are float32 (≈ 0.1–4 µm resolution at
 * 1–50 m from the origin), so without this the inner corners of two aligned
 * soles survive as spurious near-collinear vertices. 10 µm is far below any
 * balance-relevant distance.
 */
export const HULL_COLLINEAR_TOLERANCE = 1e-5;

/** Below this total normal impulse (N·s) on the supporting feet the load split is "unknown" (0.5/0.5 or 1/0). */
export const LOAD_MIN_TOTAL_IMPULSE = 1e-4;

// ---- balance ------------------------------------------------------------------

/**
 * fallDirection is recomputed only when the capture point is at least 5 mm from
 * the support centre (or, with no support, the COM moves faster than
 * FALL_DIR_MIN_SPEED horizontally); otherwise the last direction is kept, so it
 * does not spin randomly while balanced.
 */
export const FALL_DIR_MIN_OFFSET = 0.005;
export const FALL_DIR_MIN_SPEED = 0.05;

// ---- orientation ------------------------------------------------------------

/**
 * The heading uses the twist of the pelvis orientation about world Y,
 * h = atan2(f.x − l.z, l.x + f.z) (f = forward, l = left). The magnitude of that
 * 2-vector is 2(qw² + qy²) of the rest-relative quaternion: 2 when upright, 0
 * when turned exactly upside down. Below 0.1 (body within ~25° of fully
 * inverted) the pelvis is considered degenerate and the chest is used; if both
 * are degenerate the previous heading is kept.
 */
export const HEADING_MIN_SIGNAL = 0.1;

/** tiltDirection is kept from the previous step when the pelvis→chest line is within 0.06° of vertical. */
export const TILT_DIR_MIN_HORIZONTAL = 1e-3;

// ---- prediction ---------------------------------------------------------------

/**
 * When the body is touching something (not airborne) a part counts as
 * "approaching" the ground only if it moves down faster than 0.3 m/s; a
 * standing or lying body (|vy| ≈ 0) then reports Infinity instead of a
 * meaningless free-fall time. Airborne bodies use the ballistic estimate only
 * while they are actually in free fall (see TTI_FREEFALL_MIN_DOWN_ACC).
 */
export const TTI_MIN_APPROACH_SPEED = 0.3;
/**
 * An airborne body (no contact) counts as falling only when its measured COM
 * acceleration points down by at least 0.3 g (free fall: ≈ 1 g), or when it
 * moves down faster than TTI_MIN_APPROACH_SPEED. A body held in the air by
 * something that is not a contact (pinned part, joint to a prop, a drag force)
 * then reports Infinity instead of a free-fall time it will never take.
 * On the very first update (no acceleration yet) airborne bodies are assumed
 * ballistic. Real Jolt data: pinned at 1.3 m |comAcc| < 0.1 m/s²; released,
 * the smoothed value reaches −4.8 m/s² on the first step (≈ −9.7 after 3).
 * Fraction of the gravity magnitude.
 */
export const TTI_FREEFALL_MIN_DOWN_ACC = 0.3;
/**
 * Prediction horizon: impacts further than 3 s ahead are reported as Infinity
 * ("not approaching"). Example: rising at 20 m/s from 1 m takes ≈ 4.1 s to come
 * back, so it reports Infinity.
 */
export const TTI_HORIZON = 3;
/**
 * Time to impact of a part whose body touches something (toppling, folding, falling down
 * stairs): the part is still supported and descends with less than g, so the free-fall time
 * comes too early (a folding limp body: up to 0.3 s early for the head, 0.87 s for the
 * pelvis). The prediction then uses the part's own measured downward acceleration, smoothed
 * (TTI_ACC_SMOOTHING per step), clamped to [TTI_SUPPORTED_ACC_MIN·g, g]. The floor keeps an
 * approaching part from reading "never" while it is momentarily braked. Airborne parts stay
 * ballistic (g).
 */
export const TTI_SUPPORTED_ACC_MIN = 0.7;
/** EMA weight of the newest raw downward-acceleration sample of a prediction part (per step). */
export const TTI_ACC_SMOOTHING = 0.15;

// ---- rest ---------------------------------------------------------------------

/**
 * "Near rest": every part slower than 0.1 m/s linearly and 0.5 rad/s angularly.
 * Above the jitter of a resting ragdoll / muscle tremor (~1–3 cm/s), below any
 * deliberate motion.
 */
export const REST_MAX_LINEAR_SPEED = 0.1;
export const REST_MAX_ANGULAR_SPEED = 0.5;

// ---- posture ------------------------------------------------------------------

/** A new posture must be the candidate continuously for 0.2 s (12 frames at 60 Hz) before it is adopted. */
export const POSTURE_DWELL_TIME = 0.2;

/** "Torso upright-ish": chestUp·worldUp > 0.5 (trunk within 60° of vertical). */
export const TORSO_UPRIGHTISH_MIN = 0.5;
/** "Lying": |chestUp·worldUp| < 0.5 (trunk within 30° of horizontal) ... */
export const LYING_MAX_UPRIGHTNESS = 0.5;
/**
 * ... with the pelvis centre below 0.2 × stature (0.36 m; lying ≈ 0.1–0.28 m,
 * on all fours ≈ 0.5 m) ...
 */
export const LYING_MAX_PELVIS_HEIGHT = 0.2;
/** ... and the COM below 0.25 × stature (0.45 m; lying ≈ 0.1–0.28 m). */
export const LYING_MAX_COM_HEIGHT = 0.25;
/**
 * Lying on an incline (stairs, a slope): while the head and a foot both touch the world, the trunk's
 * uprightness is measured against the incline the body spans (the line from the feet to the head)
 * instead of world up, when that incline is within this angle of horizontal (radians, 35°). A body
 * draped head-down along a staircase (head on the floor, feet three steps up, trunk 35° head-down)
 * is lying prone, not on all fours; standing, kneeling and all fours never have the head touching.
 */
export const LYING_MAX_INCLINE = (35 * Math.PI) / 180;
/**
 * While lying, switching between prone / supine / side requires the new
 * "down" axis to beat the current one by 0.15 in its vertical component
 * (≈ 9° past the 45° diagonal), on top of the dwell time.
 */
export const LYING_SWITCH_MARGIN = 0.15;
/** "Chest facing the ground" for allFours: chestForward·worldUp < −0.5 (chest front more than 30° below horizontal). */
export const ALLFOURS_MAX_CHEST_FORWARD_Y = -0.5;
/** Seated: pelvis centre below 0.2 × stature above the surface under it (seated on the floor ≈ 0.06 × stature). */
export const SEATED_MAX_PELVIS_HEIGHT = 0.2;
/**
 * Upright vs crouched on the feet: pelvis centre at or above 0.42 × stature
 * (0.75 m; ≈ 76 % of standing pelvis height, i.e. knees bent by roughly 60°+).
 */
export const CROUCH_MAX_PELVIS_HEIGHT = 0.42;
/**
 * ...or both knees flexed by at least 25° (angle of the shin relative to the thigh,
 * rest-relative; straight legs at rest ≈ 0°). Real data: the library 'crouch'
 * pose (knees 38°, hips 19°) only lowers the pelvis by ≈ 6 cm (0.53 × stature),
 * so the height rule alone called it upright. The minimum of the two knees is
 * used, so lifting one foot (one knee bent) stays upright. Radians.
 */
export const CROUCH_MIN_KNEE_FLEXION = 25 * (Math.PI / 180);
/**
 * A pelvis or hand whose lowest point is within 5 cm of the ground counts as
 * down even without a contact (contacts flicker; the thighs can hold a seated
 * pelvis a few cm up).
 */
export const PART_NEAR_GROUND = 0.05;
/**
 * A knee is down when the knee joint centre is less than 12 cm above the ground
 * (kneeling: shin radius ≈ 5 cm; deepest squat keeps it ≥ ~0.35 m). The knee
 * joint is used rather than shin contact, because the lower end of the shin
 * is always near the ground when standing.
 */
export const KNEE_DOWN_MAX_HEIGHT = 0.12;

/** Ground reaction (N) below which a centre of pressure is not defined (NaN). ~0.7 % of body weight. */
export const GRF_MIN_FORCE = 5;
