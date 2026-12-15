/**
 * Tunable parameters of bodyBalanceB. Every value has a unit, a range and a doc
 * line; defaults are tuned for the 75 kg / 1.78 m humanoid on the reference Jolt
 * world.
 */
export const BALANCE_B_PARAMS = {
  strength: {
    default: 1, min: 0, max: 1,
    doc: 'Overall vigour (injured / exhausted below 1): scales leg tone, feed-forward torque, step reach and the give-up limits; weaker characters step earlier, take more steps and fall sooner. Multiplied by the leg toneScale/torqueScale of the layers below.',
  },
  legStiffness: {
    default: 1.3, min: 0.3, max: 4, unit: 'tone',
    doc: 'Muscle tone of the supporting legs (PD stiffness multiple). Gravity and balance torques are fed forward, so this mostly sets how firmly posture errors are corrected.',
  },
  swingStiffness: {
    default: 2.2, min: 0.3, max: 4, unit: 'tone',
    doc: 'Muscle tone of the swinging leg.',
  },
  legStrength: {
    default: 1, min: 0.1, max: 1, unit: 'x',
    doc: 'Peak leg torque multiple (torqueScale on hip, knee and ankle; also bounds the feed-forward torques).',
  },
  trunkStiffness: {
    default: 1.3, min: 0.3, max: 4, unit: 'tone',
    doc: 'Muscle tone of the lumbar and thoracic joints.',
  },
  armTone: {
    default: 0.45, min: 0, max: 2, unit: 'tone',
    doc: 'Tone of the relaxed arm hang, neck and head (upper-body layers usually override these regions).',
  },
  feedForward: {
    default: 1, min: 0, max: 1.5, unit: 'x',
    doc: 'Scale of the internal feed-forward joint torques (gravity compensation, centre-of-pressure control, swing inertia). 0 = plain pose tracking.',
  },
  kneeBend: {
    default: 8, min: 0, max: 35, unit: 'deg',
    doc: 'Knee flexion of the relaxed stance (sets the standing pelvis height).',
  },
  favourLeft: {
    default: 0, min: 0, max: 1,
    doc: 'How much to spare the left leg (wound, pain; 0 = normal): standing, the weight shifts toward the right foot (left load share about 0.5 − 0.25·(favourLeft − favourRight), gliding at 0.5 per second); stepping, the left leg is preferred as the swing leg and its single-support time is shortened (a limp) where the capture point allows.',
  },
  favourRight: {
    default: 0, min: 0, max: 1,
    doc: 'How much to spare the right leg (see favourLeft).',
  },
  sink: {
    default: 0, min: 0, max: 1,
    doc: 'Sink into a squat (0 = stand, 1 = as low as the legs allow with the heels down and the hips over the ankles, pelvis about 0.8 m on the reference humanoid, standing 0.98 m): the stance knees bend and the trunk pitches forward with standing balance still active; follows changes at most 0.5 per second (ramp it over 2-10 s). While above 0 the pelvis-low give-up is lowered with it and stepping is reluctant.',
  },
  stanceWidth: {
    default: 0.2, min: 0.12, max: 0.4, unit: 'm',
    doc: 'Preferred distance between the sole centres when standing (closing steps restore it).',
  },
  comForward: {
    default: 0.03, min: -0.05, max: 0.1, unit: 'm',
    doc: 'Standing centre of mass ahead of the ankles (centres it over the soles, which reach further forward than back).',
  },
  balanceGain: {
    default: 1.2, min: 0, max: 4, unit: 'x',
    doc: 'Capture-point feedback gain of the centre of pressure while standing (cop = ξ + k·(ξ − ξref)).',
  },
  stepTrigger: {
    default: 0.085, min: 0.03, max: 0.25, unit: 'm',
    doc: 'Step when the capture point moves further than this from its standing position (while the body moves), or comes within edgeMargin of the edge of the feet.',
  },
  edgeMargin: {
    default: 0.015, min: -0.05, max: 0.08, unit: 'm',
    doc: 'Step when the predicted capture point comes closer than this to the edge of the support polygon.',
  },
  predictionTime: {
    default: 0.1, min: 0, max: 0.4, unit: 's',
    doc: 'How far ahead the capture point is extrapolated (centre of pressure at the edge of the feet) for the edge test.',
  },
  stepHeight: {
    default: 0.08, min: 0.03, max: 0.2, unit: 'm',
    doc: 'Peak sole clearance of a step (above the higher of start and landing ground).',
  },
  stepDuration: {
    default: 0.36, min: 0.22, max: 0.7, unit: 's',
    doc: 'Nominal swing time of a recovery step.',
  },
  minStepDuration: {
    default: 0.27, min: 0.18, max: 0.5, unit: 's',
    doc: 'Shortest swing time (urgent and desperate steps).',
  },
  stepOvershoot: {
    default: 0.02, min: 0, max: 0.2, unit: 'm',
    doc: 'Land the sole this far beyond the predicted capture point, so the new foot can stop the motion.',
  },
  maxStepLength: {
    default: 0.75, min: 0.3, max: 1.1, unit: 'm',
    doc: 'Longest step: distance of the landing point from the supporting foot.',
  },
  swingLead: {
    default: 0.035, min: 0, max: 0.1, unit: 's',
    doc: 'Time lead of the swing-leg pose targets (compensates the lag of the damped drives).',
  },
  maxSteps: {
    default: 8, min: 1, max: 40,
    doc: 'Give up after this many recovery steps without recovering (stagger limit).',
  },
  maxRecoverySteps: {
    default: 0, min: 0, max: 40,
    doc: 'Step budget (0 = unlimited): give up (balanceLost reason stepBudget) when a stagger needs more recovery steps than this. A host knob: high = sturdy, low = quick to drop.',
  },
  maxRecoveryTime: {
    default: 0, min: 0, max: 30, unit: 's',
    doc: 'Time budget (0 = unlimited): give up (balanceLost reason stepBudget) when a stagger has lasted longer than this without recovering.',
  },
  hipsLow: {
    default: 0, min: 0, max: 0.95, unit: 'x',
    doc: 'Hips-too-low give-up (0 = off): when the stance knees have buckled and the pelvis is below this fraction of its standing height above the feet while dropping, stop stepping (balanceLost reason hipsLow) instead of stepping on from a squat. A commanded sink lowers the threshold by the depth it asks for.',
  },
  maxStaggerTime: {
    default: 5, min: 0.5, max: 30, unit: 's',
    doc: 'Give up after staggering this long without recovering.',
  },
  staggerDecay: {
    default: 0.08, min: 0, max: 0.5, unit: '1/step',
    doc: 'Fraction of leg strength lost per desperate step while staggering.',
  },
  staggerFatigue: {
    default: 0, min: 0, max: 1, unit: '1/step',
    doc: 'Stagger fatigue: leg strength lost per recovery step of a stagger (0 = none). The stance legs grow weaker on every recovery step, so a long stagger ends: the character steadies early or its legs give and it goes down. Recovers once standing still. Composes with strength, favourLeft/Right and sink.',
  },
  staggerLean: {
    default: 0.18, min: 0, max: 0.5, unit: 'rad',
    doc: 'Trunk pitch toward the direction of travel at full stagger desperation.',
  },
  giveUpHeight: {
    default: 0.72, min: 0.6, max: 0.95, unit: 'x',
    doc: 'Give up when the pelvis is below this fraction of its standing height above the feet.',
  },
  giveUpTilt: {
    default: 45, min: 15, max: 89, unit: 'deg',
    doc: 'Give up when the trunk leans further than this from vertical.',
  },
  giveUpDistance: {
    default: 1.1, min: 0.4, max: 3, unit: 'm',
    doc: 'Give up when the capture point is further than this from the nearest foot.',
  },
  failRampTime: {
    default: 0.5, min: 0.05, max: 2, unit: 's',
    doc: 'After giving up: time over which leg and trunk tone ramp down before the layer reports failed.',
  },
  failTone: {
    default: 0.2, min: 0, max: 1, unit: 'tone',
    doc: 'Leg and trunk tone at the end of the give-up ramp.',
  },
  swayAmplitude: {
    default: 0.003, min: 0, max: 0.03, unit: 'm',
    doc: 'Amplitude of the seeded postural sway of the capture-point reference while standing.',
  },
  warmStart: {
    default: false,
    doc: 'Start on a body that is already moving (handed over by a walking layer mid-stride or when disturbed): no settling window after the start, and a foot that is in the air at the start is stepped down at once (a recovery step planned on the first frame). Read at the start.',
  },
  movingStart: {
    default: false,
    doc: 'Run-out from a moving start (read at the start; implies warmStart): a body handed over at speed (walking or running, any direction, mid-stride) is brought to a stop by a sequence of long, quick steps in the direction of travel, alternating feet, the first by the leg that is in the air, with the trunk leaning back against the motion and the arms out. While the run-out lasts the give-up tests that assume a planted flat foot (foot roll, capture point out of reach, not capturable, step count) are replaced by the run-out budgets below; once the body is slower than about 0.9 m/s with a foot down they are re-armed from the measured state, the ordinary recovery takes over and a runOutEnd event reports the run-out (steps, distance, time, assistImpulse). Only acts when the body moves faster than about 1.6 m/s at the start.',
  },
  runOutSteps: {
    default: 7, min: 1, max: 20,
    doc: 'movingStart: give up (balanceLost reason runOutBudget) when the run-out takes more steps than this.',
  },
  runOutDistance: {
    default: 4, min: 0.5, max: 10, unit: 'm',
    doc: 'movingStart: give up (balanceLost reason runOutBudget) when the centre of mass has travelled further than this since the start without the run-out ending.',
  },
  runOutTilt: {
    default: 40, min: 15, max: 80, unit: 'deg',
    doc: 'movingStart: lean abort: during the run-out give up (balanceLost reason tooMuchLean) when the trunk leans further than this from vertical (giveUpTilt applies again after it).',
  },
  runOutAssist: {
    default: 100, min: 0, max: 400, unit: 'N',
    doc: 'movingStart: cap of an explicit EXTERNAL braking force on the pelvis during the first runOutAssistTime seconds of a run-out (default 100; 0 = none: the run-out is then made by the legs alone). Horizontal, against the centre-of-mass velocity, at most this magnitude, never more than would stop the body; it goes through the assist buffer (recorded like every assist), its impulse (N s) is reported once by a runOutAssist event (when its window closes, the run-out ends or balance is lost; it stops when balance is lost) and in the runOutEnd event. Not a muscle force: an aid for hosts that accept it.',
  },
  runOutAssistTime: {
    default: 0.5, min: 0, max: 2, unit: 's',
    doc: 'movingStart: how long runOutAssist may act after the start of a run-out.',
  },
  headingLive: {
    default: false,
    doc: 'Take the facing from the heading param instead of the feet (rate-limited to 90 deg/s): standing, closing and recovery steps use that facing. Off: the facing set at the start, then following the feet while undisturbed.',
  },
  heading: {
    default: 0, min: -180, max: 180, unit: 'deg',
    doc: 'Facing used while headingLive is on (same convention as the sensor heading: 0 = +z, positive toward +x).',
  },
  splitFoot: {
    default: 0, min: 0, max: 2,
    doc: 'Commanded step into a split stance (0 = none, 1 = left foot, 2 = right foot): when set (or when any split value changes while set) and the body is standing, that foot steps by splitForward / splitLateral from where it is, in the heading frame, lands on its toes (splitToes) and the split is held: no closing step, the balance holds the body between the feet. Set 0 to release (the heel comes down and the stance is recentred). A recovery step forced by a disturbance drops the split until the host sets it again.',
  },
  splitForward: {
    default: 0, min: -0.8, max: 0.8, unit: 'm',
    doc: 'splitFoot: forward (+) / backward (-) offset of the commanded step from where the foot is, along the heading.',
  },
  splitLateral: {
    default: 0, min: -0.3, max: 0.3, unit: 'm',
    doc: 'splitFoot: sideways offset of the commanded step, outward (+, away from the other foot) or inward (-).',
  },
  splitToes: {
    default: 0.5, min: 0, max: 0.9, unit: 'rad',
    doc: 'splitFoot: heel-up pitch of the stepping foot about its toe edge at touchdown and while the split is held (0 = flat). The foot then stands on its toe strip.',
  },
  splitDuration: {
    default: 0.5, min: 0.25, max: 1.5, unit: 's',
    doc: 'splitFoot: duration of the commanded step.',
  },
  liftLeg: {
    default: 0, min: 0, max: 2, unit: '',
    doc: 'Single-support stance: 0 none, 1 lift the left foot, 2 the right. The weight moves over the other foot, the named foot comes up about 5 cm and stays in the air (it is never stepped on); when the stance foot cannot hold the body, balanceLost {reason: \'singleSupport\'}. Back to 0 sets the foot down where it was.',
  },
  shuffle: {
    default: 0, min: 0, max: 1, unit: '',
    doc: 'Liveliness: now and then a small weight-shift step while standing still and undisturbed (0 = never). At 1 about one every 13 s on average with the weight even, more often while the weight is held on one foot (a favoured wound, a lean); the lighter foot moves a few centimetres toward its normal place under the body. Each one is a voluntary step (step and footDown events, no balanceLost / balanceRecovered); seeded, so a run repeats exactly.',
  },
  recentre: {
    default: true,
    doc: 'After a recovery, take a small closing step to restore a normal stance.',
  },
} as const;
