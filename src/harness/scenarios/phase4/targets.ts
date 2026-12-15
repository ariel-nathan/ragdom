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
  // 1 mm: along, never against. A 15 N·s side hit on the shin moves it only 1.9 mm in 0.05 s (the knee hinge and the
  // planted foot resist sideways; measured), a 25 N·s frontal thigh hit 31 mm; the impulse scaling is a cross-run check.
  initialMin: 0.001,
  /** Chest / upper-back hits with a lever ≥ 3 cm about the vertical through the COM: trunk rotation (lumbar + thoracic) with that moment, at least (deg). Abdomen hits are judged on the fold: their lever about the lumbar joint is ~5 cm. */
  trunkTurnMin: 2,
  /** Trunk flexion sign: a frontal chest hit extends (leans back) at least this much (deg). */
  chestExtendMin: 2,
  /** Abdomen hit from the front: forward fold of lumbar + thoracic, at least (deg). */
  abdomenFoldMin: 4,
  /** Leg hit: the struck knee's own flexion gain over `kneeWindow` (deg), and the struck foot's load share must drop to
   *  `unloadMax` within `unloadWindow` s. Not "more than the other knee": a frontal 10 N·s thigh hit pushes the struck knee
   *  straight for ~3 frames (7.99 -> 6.86 deg, measured) and balance answers the backward push by flexing BOTH knees (the
   *  other one +12.8 deg by 0.27 s), so the bilateral difference measures the balance response, not the wound. The
   *  wound's signature is the struck knee flexing (+11 deg by 0.35 s) and its foot unloading (share 0.60 -> 0.01). */
  kneeGainMin: 6,
  unloadMax: 0.25,
  unloadWindow: 0.6,
  /** Arm hit: struck shoulder excursion exceeds the other shoulder's by at least (deg). */
  shoulderDiffMin: 5,
  /** Head hit: neck excursion (sagittal or lateral) at least this many degrees per N·s (measured: 7.7° at 10 N·s blunt, 25–45° at 25 N·s with a knockout, 25–45° at 60 N·s, Phase 2). */
  neckPerNs: 0.5,
  /** Leg hit: window for the struck knee's flexion gain (s): legLatency 0.12 + rise 0.15 + margin. */
  kneeWindow: 0.45,
  /** Back hits: COM displacement along the hit at 0.6 s (m): the stagger (measured in p4-zone-*-back runs, see the report). */
  staggerMin: 0.03,
  /** Buttock hit: struck hip extension within the window (deg). */
  hipExtendMin: 3,
  /** Pelvis hit: trunk fold within 1.2 s and both knees flexing (deg). */
  pelvisFoldMin: 4,
  pelvisKneeMin: 4,
  /** Neck hit: neck flexion (chin tuck), at least (deg). */
  neckTuckMin: 6,
  /** Hand reaches the wound within this time after the hit (s): reachDelay 0.3 + a ~1 s reach + margin. */
  reachWithin: 1.8,
  /** ... below the knee (knee, shin, foot): the hand needs the trunk bent and the legs flexed (armReach leg assist):
   *  measured 2.5-2.75 s in the zone runs; bound 3 s. */
  reachWithinLowerLeg: 3.0,
  /** Hand to wound surface point (m) counted as "on the wound" (hand radius 3.5 cm + press slack). */
  holdDist: 0.07,
  /** Share of frames after reaching (while standing) with the hand on the wound. */
  holdShare: 0.8,
  /** Leg wound: mean load share of the struck foot in settled standing (both feet down, settleAfter s after the hit and
   *  after the last landing; the mean of its last settleMinTime s). Natural left share 0.455 (balance owner); with
   *  favourLeft 0.5 (a 10 N·s thigh bullet) the reference is about 0.5 − 0.125 = 0.375 (measured 0.36-0.38 settled). */
  legLoadMax: 0.42,
  settleAfter: 1,
  /** Thigh runs last this long after the hit (s): the balance's drift back off a spared foot a recovery step landed on
   *  takes seconds (balance owner: share 0.58-0.59 still at the end of short runs). */
  thighAfter: 8,
  settleMinTime: 1,
  /** Peak part speed (m/s) outside the 0.2 s after a hit (sanity). */
  maxPartSpeed: 12,
  maxJointSeparation: 0.05,
} as const;

/** Bleed-out runs: a femoral-type thigh wound with a fast, analytic timeline (constant rate: no clotting, pressure off). */
/** Zone matrix: the remaining locations, 25 N·s bullet, 10 seeds. `local`: the aim point in the part's rest axes (m from
 *  its centre; projected onto the surface) when the default (the surface point facing the hit) is not in the zone. */
export interface ZoneCase { readonly label: string; readonly part: string; readonly from: readonly From[]; readonly local?: readonly [number, number, number]; readonly offset?: number; readonly impulse?: number }
export const ZONE_CASES: readonly ZoneCase[] = [
  { label: 'shoulder', part: 'upperarm_l', from: ['front', 'back'], local: [0, 0.12, 0.04] },
  { label: 'upperBack', part: 'spine_upper', from: ['back'], offset: 0.08 },
  { label: 'lowerBack', part: 'spine_lower', from: ['back'], offset: 0.06 },
  { label: 'buttock', part: 'pelvis', from: ['back'], local: [0.07, -0.03, -0.12] },
  { label: 'pelvis', part: 'pelvis', from: ['front'], local: [0.06, 0, 0.12] },
  // lower leg: lighter impulses. The part takes the whole impulse (no pass-through in this model): 25 N·s on the ~1 kg foot
  // gave it 24 m/s, slammed the knee to 89 deg and felled the body (measured); 10 / 15 N·s are still heavy hits there.
  { label: 'knee', part: 'shin_l', from: ['front', 'left'], local: [0, 0.18, 0.05], impulse: 15 },
  { label: 'shin', part: 'shin_l', from: ['front', 'left'], impulse: 15 },
  { label: 'foot', part: 'foot_l', from: ['front', 'left'], impulse: 10 },
  { label: 'neck', part: 'neck', from: ['front', 'left'] },
];
export const ZONE_IMPULSE = 25;

/** Hold while stepping: abdomen wound, then a pelvis shove (no wound) that makes the body step; the hand stays on. */
/** A long hold: a conscious, standing, wounded body keeps the hand on the wound (or puts it back) until it goes down.
 *  Share of frames pressing between the first contact and going down (downed stage, the fall layer's start, or the end). */
export const HOLD_LONG = { impulse: 10, after: 29, pressureShareMin: 0.85, twoImpulse: 15, twoGap: 1.42, reachedPerWoundMax: 3, armImpulse: 15, armAfter: 16, armPressureShareMin: 0.9 } as const;
/** A blunt blow below the bleed threshold: clutched from pain, then let go. The judge checks the letGo time against
 *  the director's rule (clutch time from contact, ± tol) and that the hand does not come back without a new hit. */
export const CLUTCH = { after: 24, tol: 0.25, clutchGain: 16, clutchMin: 3, clutchMax: 20 } as const;
/** Arterial hits by hit point. `cases`: part, aim point (part rest axes), whether the point opens an artery. Neck runs
 *  at timeScale 5 so the carotid's collapse lands inside the run; the urgent clamp must start within clampStartMax. */
export const ARTERIAL = {
  impulse: 20, after: 22, timeScale: 5, clampStartMax: 0.15, neckDownedMax: 20,
  cases: [
    { label: 'thigh-inner', part: 'thigh_l', local: [-0.06, 0.06, 0.02], from: 'front', arterial: true },
    { label: 'thigh-outer', part: 'thigh_l', local: [0.07, 0.06, 0.0], from: 'front', arterial: false },
    { label: 'neck-side', part: 'neck', local: [0.035, 0.0, 0.01], from: 'left', arterial: true },
    { label: 'neck-back', part: 'neck', local: [0.0, 0.0, -0.045], from: 'back', arterial: false },
  ],
} as const;
/** Two-hand holds. heavy 25 N·s chest = 10 ml/s (heavy); light 15 N·s = 5–6 ml/s (steady / heavy); gut 40 N·s blunt
 *  = severity 0.5 (a bruise). pressShareMin over first contact → end; bothShareMin: share of that time with 2 hands. */
export const TWO_HAND = {
  heavy: 25, light: 15, gut: 40, after: 9, busyAt: 6, shove: 120, shoveAt: 5,
  pressShareMin: 0.85, bothWithin: 3, splitWithin: 4, gutFlexMin: 10,
} as const;
/** A leg that cannot bear weight (shin bullet, damage 1 → leg capability 0): stagger on the good leg for the seeded
 *  0.5–1 s, then a controlled descent. */
export const LEG_GONE = {
  impulse: 15, damage: 1, after: 6,
  delayMin: 0.5, delayMax: 1, tol: 0.02,
  /** Good leg's share of the foot load over the second half of the stagger. */
  goodLoadMin: 0.7,
  /** Pelvis height at the end: down (m). */
  downPelvisMax: 0.45,
  /** The light-hit variant (label 'lift'): the director lifts the dead foot (legGoneLift, up to 5 N·s). Its foot carries no
   *  load (share under liftLoadMax) for at least liftUpMin s while lifted. */
  liftImpulse: 4, liftLoadMax: 0.02, liftUpMin: 0.3,
} as const;
/** Femoral bleed while walking (the director drives the CharacterController): slows, stops, sinks, descends. */
export const WALK_BLEED = {
  speed: 0.4, hitAt: 3, after: 22, timeScale: 3, damage: 0.6, impulse: 4,
  /** Walking at the hit: mean COM speed over the second before it, at least (m/s). */
  walkingMin: 0.3,
  /** Stopped: speed below this when the balance takes over (the controller hands over below 0.35 m/s, m/s). */
  stoppedMax: 0.4,
  downPelvisMax: 0.45,
} as const;
export const HOLD_STEP = { woundImpulse: 10, pushAt: 2.6, push: 45, after: 4.5, pressureShareMin: 0.7 } as const;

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
export const KNOCKOUT = { impulse: 60, after: 7, unconsciousWithin: 1 / 60 + 1e-6 } as const;
/** Instant kill: a bullet to the head at severity ≥ 0.75. */
export const INSTANT = { impulse: 30, after: 7 } as const;
/** Flesh wound: hand hit, never past 'wounded' in 30 s at timeScale 10 (clots: tau 40 s). */
export const FLESH = { part: 'hand_l', impulse: 8, after: 30, timeScale: 10 } as const;
