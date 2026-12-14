/**
 * Phase 4 (hit reactions, wounds, bleed-out) acceptance targets. Every number the phase 4 judge compares
 * against lives here, with the reason for it. Units: m, s, N·s, degrees, m/s.
 *
 * Conventions: the character faces +Z, heading 0, standing on flat ground with bodyBalanceB (defaults) and an
 * InjuryDirector. A hit "from" a direction means the projectile comes FROM that side of the character:
 * front = travels −Z, back = travels +Z, left = comes from the character's left (+X), travels −X; right travels +X.
 */

export const SEEDS: readonly number[] = [1, 2, 3, 4, 5, 6, 7, 8, 9, 10];

/** Simulation time of the (first) hit (s): balance has settled by then (phase 2 uses 1 s too). */
export const HIT_TIME = 1;

export const FROM = ['front', 'left', 'back', 'right'] as const;
export type From = (typeof FROM)[number];

/** Travel direction (world, character frame at heading 0) of a hit coming from `from`. */
export function travelOf(from: From): [number, number, number] {
  return from === 'front' ? [0, 0, -1] : from === 'back' ? [0, 0, 1] : from === 'left' ? [-1, 0, 0] : [1, 0, 0];
}

/** Reaction matrix: part (and kind) × from × impulse. Torso hits are 8 cm off the centre line (to the character's left of the line of fire) so they carry a moment. */
export const REACT_PARTS = [
  { part: 'spine_upper', kind: 'bullet', label: 'chest' },
  { part: 'spine_lower', kind: 'bullet', label: 'abdomen' },
  { part: 'thigh_l', kind: 'bullet', label: 'thigh' },
  { part: 'upperarm_l', kind: 'bullet', label: 'arm' },
  { part: 'head', kind: 'blunt', label: 'head' },
] as const;
/** Bullet-scale and heavy hits (N·s). 10 N·s ≈ a rifle round's momentum, generously; 25 N·s a game-scale hit. */
export const REACT_IMPULSES: readonly number[] = [10, 25];
/** Lateral offset (m) of torso hits from the line through the part's centre. */
export const TORSO_OFFSET = 0.08;

export const REACT = {
  /** Run length after the hit (s): reaction (≤ 1.2 s) + reach (≤ 1.8 s) + a 1 s hold. */
  after: 3.5,
  /** Window (s after the hit) over which the reaction excursions are measured: rise 0.15 + hold 0.2 + early release. */
  window: 0.6,
  /** Initial motion: the struck part's displacement along the travel over the first `initialWindow` s (m): positive (the reaction never pulls the part into the shot). */
  // 0.05 s: a 25 N·s thigh hit moves the thigh 3 cm back in 3 frames, then the buckling knee carries it forward (measured trace).
  initialWindow: 0.05,
  initialMin: 0.002,
  /** Chest / upper-back hits with a lever ≥ 3 cm about the vertical through the COM: trunk rotation (lumbar + thoracic) with that moment, at least (deg). Abdomen hits are judged on the fold: their lever about the lumbar joint is ~5 cm. */
  trunkTurnMin: 2,
  /** Trunk flexion sign: a frontal chest hit extends (leans back) at least this much (deg). */
  chestExtendMin: 2,
  /** Abdomen hit from the front: forward fold of lumbar + thoracic, at least (deg). */
  abdomenFoldMin: 4,
  /** Leg hit: struck knee flexes more than the other one by at least (deg). */
  kneeDiffMin: 3,
  /** Arm hit: struck shoulder excursion exceeds the other shoulder's by at least (deg). */
  shoulderDiffMin: 5,
  /** Head hit: neck excursion (sagittal or lateral) at least this many degrees per N·s (measured: 7.7° at 10 N·s blunt, 25–45° at 25 N·s with a knockout, 25–45° at 60 N·s, Phase 2). */
  neckPerNs: 0.5,
  /** Leg hit: the knee comparison window (s): before any recovery step bends both knees (steps start ≥ 0.25 s after a hit). */
  kneeWindow: 0.25,
  /** Hand reaches the wound within this time after the hit (s): reachDelay 0.35 + a ~1 s reach + margin. */
  reachWithin: 1.8,
  /** Hand to wound surface point (m) counted as "on the wound" (hand radius 3.5 cm + press slack). */
  holdDist: 0.07,
  /** Share of frames after reaching (while standing) with the hand on the wound. */
  holdShare: 0.8,
  /** Leg wound: mean load share of the struck foot from 1 s after the hit to the end (both feet down), at most. */
  legLoadMax: 0.45,
  /** Peak part speed (m/s) outside the 0.2 s after a hit (sanity). */
  maxPartSpeed: 12,
  maxJointSeparation: 0.05,
} as const;

/** Bleed-out runs: a femoral-type thigh wound with a fast, analytic timeline (constant rate: no clotting, pressure off). */
export const BLEED = {
  // damage 0.5 leaves the leg half capable (capability 0.5): at 0.8 (capability 0.2) the leg cannot hold and it topples in the
  // 'wounded' stage, before the bleed-out could bring it down (measured: balanceLost footRoll ~3 s after the hit)
  part: 'thigh_l', impulse: 12, damage: 0.5, timeScale: 16,
  /** Run length after the hit (s); the timeline below ends at about 26 s. */
  after: 30,
  /** Stage event time tolerance (s): one step plus the rounding of the integration. */
  stageTol: 0.1,
  /** Descent from 'sinking' on: peak pelvis and head speeds (m/s). A topple from standing hits ~2.5–3.5 m/s. */
  pelvisSpeedMax: 1.2,
  headSpeedMax: 1.8,
  /** Head speed (m/s) when it first comes within 0.15 m of the ground: no hard strike. */
  headImpactMax: 1.5,
  /** Final 1 s: passive: blended effective tone and body speed. */
  finalToneMax: 0.02,
  finalSpeedMax: 0.1,
  /** Still on its feet when 'sinking' begins (pelvis height, m; standing ≈ 0.98): the descent is the bleed-out's, not an earlier topple. */
  standingPelvisMin: 0.75,
  /** Dead after bleeding out: lying or slumped, pelvis no higher than this (m; standing ≈ 0.98, sitting ≈ 0.15–0.25). */
  finalPelvisMax: 0.35,
} as const;

/** Knockout: a 60 N·s blunt head hit (the phase 2 measurement: balance gives up within 0.3 s; head to 14 m/s). */
export const KNOCKOUT = { impulse: 60, after: 5, unconsciousWithin: 1 / 60 + 1e-6 } as const;
/** Instant kill: a bullet to the head at severity ≥ 0.75. */
export const INSTANT = { impulse: 30, after: 6 } as const;
/** Flesh wound: hand hit, never past 'wounded' in 30 s at timeScale 10 (clots: tau 40 s). */
export const FLESH = { part: 'hand_l', impulse: 8, after: 30, timeScale: 10 } as const;
