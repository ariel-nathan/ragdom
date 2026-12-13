/**
 * Tunable parameters of bodyBalance (cf. NaturalMotion's configureBalance /
 * staggerFall). Every value has a unit, a range and a doc line; defaults are
 * tuned for the 75 kg / 1.78 m humanoid on the reference Jolt world.
 */
export const BALANCE_PARAMS = {
  strength: {
    default: 1, min: 0, max: 1,
    doc: 'Overall vigour (injured / exhausted below 1): scales leg and trunk tone, steps earlier, decays faster while staggering and gives up sooner. Multiplied by the leg toneScale/torqueScale coming from the layers below.',
  },
  legStiffness: {
    default: 1.7, min: 0.3, max: 4, unit: 'tone',
    doc: 'Muscle tone of the supporting legs (stiffness multiple of the rig nominal). Higher = firmer stance, less knee droop.',
  },
  swingStiffness: {
    default: 1.4, min: 0.3, max: 4, unit: 'tone',
    doc: 'Muscle tone of the swinging leg.',
  },
  legStrength: {
    default: 1, min: 0.1, max: 1, unit: 'x',
    doc: 'Peak leg torque multiple (torqueScale on hip, knee and ankle).',
  },
  trunkStiffness: {
    default: 1.3, min: 0.3, max: 4, unit: 'tone',
    doc: 'Muscle tone of the lumbar and thoracic joints.',
  },
  armTone: {
    default: 0.55, min: 0, max: 2, unit: 'tone',
    doc: 'Tone of the relaxed arms, neck and head (upper-body layers usually override these regions).',
  },
  kneeBend: {
    default: 9, min: 0, max: 35, unit: 'deg',
    doc: 'Knee flexion of the relaxed stance (sets the standing pelvis height).',
  },
  stanceWidth: {
    default: 0.2, min: 0.12, max: 0.4, unit: 'm',
    doc: 'Preferred distance between the sole centres when standing (re-centring steps restore it).',
  },
  ankleGain: {
    default: 1, min: 0, max: 3, unit: 'x',
    doc: 'Gain of the ankle strategy (centre-of-mass feedback through the stance legs).',
  },
  hipStrategy: {
    default: 2.5, min: 0, max: 8, unit: 'rad/m',
    doc: 'Hip strategy: trunk pitch/roll toward the fall per metre of capture point beyond the comfortable foot area.',
  },
  predictionTime: {
    default: 0.15, min: 0, max: 0.5, unit: 's',
    doc: 'How far ahead the capture point is extrapolated (with the centre of pressure at the edge of the feet) when deciding to step.',
  },
  stepThreshold: {
    default: 0.015, min: -0.05, max: 0.08, unit: 'm',
    doc: 'Step when the predicted capture point comes closer than this to the edge of the support polygon (negative: only once outside).',
  },
  stepHeight: {
    default: 0.08, min: 0.02, max: 0.25, unit: 'm',
    doc: 'Peak foot clearance of a recovery step (above the higher of start and landing ground).',
  },
  stepDuration: {
    default: 0.38, min: 0.2, max: 0.8, unit: 's',
    doc: 'Nominal swing time of a recovery step.',
  },
  minStepDuration: {
    default: 0.26, min: 0.15, max: 0.6, unit: 's',
    doc: 'Shortest swing time, used for urgent / desperate steps.',
  },
  stepOvershoot: {
    default: 0.05, min: 0, max: 0.2, unit: 'm',
    doc: 'Place the foot this far beyond the predicted capture point (plus a speed-dependent part), so the step stops the motion.',
  },
  maxStepLength: {
    default: 0.8, min: 0.3, max: 1.2, unit: 'm',
    doc: 'Longest step: distance of the landing point from the supporting foot.',
  },
  maxSteps: {
    default: 10, min: 1, max: 40,
    doc: 'Give up after this many steps without recovering (staggerFall-like).',
  },
  maxStaggerTime: {
    default: 6, min: 0.5, max: 30, unit: 's',
    doc: 'Give up after staggering this long without recovering.',
  },
  staggerDecay: {
    default: 0.1, min: 0, max: 0.5, unit: '1/step',
    doc: 'Fraction of leg stiffness lost per step while staggering desperately (legs progressively less able to keep up).',
  },
  staggerLean: {
    default: 0.22, min: 0, max: 0.6, unit: 'rad',
    doc: 'Trunk lean toward the direction of travel at full stagger desperation.',
  },
  giveUpHeight: {
    default: 0.7, min: 0.4, max: 0.95, unit: 'x',
    doc: 'Give up when the pelvis is below this fraction of its standing height above the feet.',
  },
  giveUpTilt: {
    default: 50, min: 15, max: 89, unit: 'deg',
    doc: 'Give up when the trunk leans further than this from vertical.',
  },
  giveUpDistance: {
    default: 1.25, min: 0.5, max: 3, unit: 'm',
    doc: 'Give up when the capture point is further than this from the nearest foot (it cannot be caught by a step).',
  },
  failRampTime: {
    default: 0.45, min: 0.05, max: 2, unit: 's',
    doc: 'After giving up: time to ramp leg and trunk tone down before the layer reports failed.',
  },
  failTone: {
    default: 0.25, min: 0, max: 1, unit: 'tone',
    doc: 'Leg and trunk tone at the end of the give-up ramp.',
  },
  swayAmplitude: {
    default: 0.004, min: 0, max: 0.03, unit: 'm',
    doc: 'Amplitude of the seeded postural sway of the centre of mass while standing.',
  },
  assistScale: {
    default: 1, min: 0, max: 1, unit: 'x',
    doc: 'Scales the (bounded, reported) assist forces; 0 = pure muscles.',
  },
  recentre: {
    default: true,
    doc: 'After recovering, take a small step to restore a normal stance (feet side by side, stanceWidth apart).',
  },
} as const;
