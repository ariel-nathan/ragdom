/**
 * Tunable parameters of the tracked gait (`gaitTrack` layer, tracker.ts): the physical body following a kinematic
 * gait reference (procedural or host animation) with stiff muscles. Defaults are for the 75 kg / 1.78 m humanoid.
 * Only used when a host turns the tracked gait on (CharacterControllerOptions.tracked); nothing here runs otherwise.
 */
export const TRACK_PARAMS = {
  maxAccel: { default: 1.2, min: 0.2, max: 6, unit: 'm/s²', doc: 'Largest speed-up of the commanded velocity.' },
  maxDecel: { default: 1.6, min: 0.2, max: 8, unit: 'm/s²', doc: 'Largest slow-down of the commanded velocity.' },
  turnRate: { default: 2.6, min: 0.3, max: 8, unit: 'rad/s', doc: 'Largest rate of change of the commanded heading.' },
  leadSpeed: { default: 0.25, min: 0, max: 1, unit: 'm/s', doc: 'The clip runs at the commanded speed but at most this much faster than the body (filtered over a step): its stride stays one the body can take, and the lead accelerates the body.' },
  legStrength: { default: 1.6, min: 0.5, max: 2, unit: 'x', doc: 'Peak-torque multiplier of the hip, knee and ankle drives while tracking (torqueScale; 1 = the rig\'s own strength). Reported, never hidden: it is a stronger muscle, not an outside force.' },
  swingClearance: { default: 0.04, min: 0, max: 0.2, unit: 'm', doc: 'Extra swing-foot lift over the clip\'s own clearance (sin profile over the swing): the tracked foot lags the clip and would scuff.' },
  legStiffness: { default: 3, min: 0.3, max: 4, unit: 'tone', doc: 'Tone of the supporting legs ("soft keyframe" stiffness).' },
  swingStiffness: { default: 3, min: 0.3, max: 4, unit: 'tone', doc: 'Tone of the swinging leg.' },
  trunkStiffness: { default: 1.8, min: 0.3, max: 4, unit: 'tone', doc: 'Tone of the lumbar and thoracic joints.' },
  armTone: { default: 0.5, min: 0, max: 2, unit: 'tone', doc: 'Tone of the arms; neck and head take at least 0.8.' },
  stanceAnkleTone: { default: 0.3, min: 0.05, max: 1.5, doc: 'Stance ankle tone in single support, fraction of the leg tone (the feed-forward ankle torque sets the centre of pressure).' },
  feedForward: { default: 1, min: 0, max: 1.5, unit: 'x', doc: 'Scale of the internal feed-forward joint torques (stance support force, trunk attitude, gravity of trunk / head / swing leg).' },
  placement: { default: 0, min: 0, max: 1, doc: 'Swing foothold: 1 = capture-point (DCM) plan over the stance foot with the clip\'s step time, speed and width (as the physical walker); 0 = the clip\'s own foothold offset + placeGain·(ξ − ξ_clip).' },
  placeGain: { default: 1.2, min: 0, max: 3, doc: 'Foothold correction per metre of capture-point error against the reference (1 = move the foot by the error).' },
  placeLimit: { default: 0.35, min: 0, max: 0.8, unit: 'm', doc: 'Largest foothold correction away from the reference foothold.' },
  copGain: { default: 3, min: 0, max: 10, unit: '1/s', doc: 'Ankle strategy: stance centre of pressure p = p0 + (1 + k/ω)·(ξ − ξ_ref), clamped to the sole.' },
  minWidth: { default: 0.1, min: 0.04, max: 0.3, unit: 'm', doc: 'Smallest lateral distance between the foot centres at landing.' },
  swingLead: { default: 0.035, min: 0, max: 0.1, unit: 's', doc: 'Time lead of the swing-leg target (compensates the lag of the damped drives).' },
  // ---- root assist: an EXTERNAL bounded force / torque on the pelvis toward the reference. 0 = pure physics. ----
  rootAssistMax: { default: 0, min: 0, max: 0.5, doc: 'Root assist cap: |force| ≤ this·m·g and |torque| ≤ this·m·g·1 m. 0 = off (pure physics). Every step it acts is logged (debug.assistF / assistT, CharacterController.state.assist).' },
  rootAssistKv: { default: 3, min: 0, max: 20, unit: '1/s', doc: 'Root assist horizontal gain: F = m·k·(v_ref − v_COM) (capped by rootAssistMax).' },
  rootAssistUpright: { default: 1, min: 0, max: 5, doc: 'Root assist attitude gain: torque = k·m·g·1 m per rad of trunk tilt error (roll / pitch only; capped by rootAssistMax).' },
  // ---- hand-over to the balancer (a push / hit while walking) ----
  handOver: { default: 1, min: 0, max: 1, step: 1, doc: '1: emit recover (CharacterController hands the moving body to bodyBalanceB, warm) on a disturbance; 0: never.' },
  handOverVelErr: { default: 0.7, min: 0.1, max: 3, unit: 'm/s', doc: 'Hand over when the COM velocity differs from the reference by more than this for 0.1 s.' },
  handOverImpulse: { default: 20, min: 1, max: 200, unit: 'N·s', doc: 'Hand over at once when the horizontal COM momentum jumps by more than this in one step (a hit).' },
  handOverCapture: { default: 0.4, min: 0.1, max: 2, unit: 'm', doc: 'Hand over when the capture point is this far from the reference one (beyond what foot placement can catch).' },
  giveUpTilt: { default: 50, min: 15, max: 89, unit: 'deg', doc: 'Report balanceLost when the trunk leans further than this.' },
  giveUpHeight: { default: 0.7, min: 0.5, max: 0.95, unit: 'x', doc: 'Report balanceLost when the pelvis is below this fraction of its standing height.' },
} as const;
