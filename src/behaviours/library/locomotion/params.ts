/**
 * Tunable parameters of the `locomotion` layer. Every value has a unit, a range and a doc line; defaults are for the
 * 75 kg / 1.78 m humanoid on the reference Jolt world. The per-frame command (desired velocity, facing, gait) is NOT a
 * param: it is written through the controller's `command` (see CharacterController), so a host steering every frame
 * does not go through param validation.
 */
export const LOCOMOTION_PARAMS = {
  maxAccel: {
    default: 1.2, min: 0.2, max: 6, unit: 'm/s²',
    doc: 'Largest speed-up of the commanded velocity (people reach walking speed in about two steps).',
  },
  maxDecel: {
    default: 1.6, min: 0.2, max: 8, unit: 'm/s²',
    doc: 'Largest slow-down of the commanded velocity.',
  },
  turnRate: {
    default: 2.6, min: 0.3, max: 8, unit: 'rad/s',
    doc: 'Largest rate of change of the commanded heading.',
  },
  legStiffness: {
    default: 1.4, min: 0.3, max: 4, unit: 'tone',
    doc: 'Muscle tone of the supporting legs.',
  },
  swingStiffness: {
    default: 2.2, min: 0.3, max: 4, unit: 'tone',
    doc: 'Muscle tone of the swinging leg.',
  },
  trunkStiffness: {
    default: 1.4, min: 0.3, max: 4, unit: 'tone',
    doc: 'Muscle tone of the lumbar and thoracic joints.',
  },
  armTone: {
    default: 0.45, min: 0, max: 2, unit: 'tone',
    doc: 'Tone of the arms (relaxed swing), neck and head.',
  },
  armSwing: {
    default: 1, min: 0, max: 2, unit: 'x',
    doc: 'Scale of the arm swing (0 = arms hang; upper-body layers above override it anyway).',
  },
  feedForward: {
    default: 1, min: 0, max: 1.5, unit: 'x',
    doc: 'Scale of the internal feed-forward joint torques (stance support force, gravity compensation, swing inertia).',
  },
  swingLead: {
    default: 0.035, min: 0, max: 0.1, unit: 's',
    doc: 'Time lead of the swing-leg pose targets (compensates the lag of the damped drives).',
  },
  stepWidthScale: {
    default: 0.75, min: 0.3, max: 2, unit: 'x',
    doc: 'Scale of the lateral distance between the feet (gait model width). 0.75 (about 0.11–0.13 m on this rig) keeps the lateral COM sway near ±0.1 m/s; 1 gives ±0.17 m/s.',
  },
  minWidth: {
    default: 0.1, min: 0.04, max: 0.3, unit: 'm',
    doc: 'Smallest lateral distance between the foot centres at landing (the swing foot never crosses the stance foot).',
  },
  maxStepLength: {
    default: 0.95, min: 0.3, max: 2, unit: 'm',
    doc: 'Longest step while walking: distance of the landing point from the stance foot.',
  },
  strength: {
    default: 1, min: 0, max: 1,
    doc: 'Overall vigour: scales leg tone and the feed-forward torque limits (the layers below multiply in).',
  },
  favourLeft: {
    default: 0, min: 0, max: 1,
    doc: 'Favour (spare) the left leg: shorter, quicker stance on it, a little less support force; a limp. 0 = off.',
  },
  favourRight: {
    default: 0, min: 0, max: 1,
    doc: 'Favour (spare) the right leg (see favourLeft).',
  },
  giveUpTilt: {
    default: 50, min: 15, max: 89, unit: 'deg',
    doc: 'Report balanceLost when the trunk leans further than this from vertical.',
  },
  giveUpHeight: {
    default: 0.7, min: 0.5, max: 0.95, unit: 'x',
    doc: 'Report balanceLost when the pelvis is below this fraction of its standing height above the stance ground.',
  },
  recoverDistance: {
    default: 0.55, min: 0.2, max: 2, unit: 'm',
    doc: 'Ask for a hand-over to the balance controller when the capture point runs further than this beyond where the gait can place the next foot.',
  },
  stanceAnkleTone: {
    default: 0.15, min: 0.05, max: 1.5,
    doc: 'Stance ankle tone in single support, as a fraction of the leg tone (lower: the commanded centre of pressure is realised by the feed-forward ankle torque rather than resisted by the pose drive).',
  },
  stepInPlace: {
    default: 0, min: 0, max: 1, step: 1,
    doc: '1: keep stepping (at the slowest walk cadence) with no velocity commanded instead of settling to stand (gait judging).',
  },
  firstFoot: {
    default: -1, min: -1, max: 1, step: 1,
    doc: 'First swing foot at gait initiation: -1 auto (the trailing foot along the travel direction, else the left), 0 left, 1 right.',
  },
  warmStart: {
    default: 0, min: 0, max: 1, step: 1,
    doc: '1: start on an already walking body (the hand-over down from the tracked gait): no gait initiation, the double support of the current speed, the foot given by firstFoot (else the trailing one) swings first. 0: start from standing.',
  },
  recoverHandOver: {
    default: 1, min: 0, max: 1, step: 1,
    doc: '1: emit recover (the director hands over to bodyBalanceB) when the capture point is out of reach; 0: never (pure walking, for judging the gait alone).',
  },
  ffHeightGain: {
    default: 1, min: 0, max: 2,
    doc: 'Scale of the pelvis-height PD inside the stance support force (1 = 12000 N/m, 1500 N·s/m on top of m·g).',
  },
  ffHeightMode: {
    default: 0, min: 0, max: 1, step: 1,
    doc: 'Target of the pelvis-height PD in the support force. 0: the constant gait pelvis height. 1: the inverted-pendulum arc over the supporting foot (single support: the stance foot; double support while walking: the leading foot), height and vertical velocity, so the support force does not fight the vault.',
  },
  ffDsAxial: {
    default: 0, min: 0, max: 1, step: 1,
    doc: 'Walking faster than ffFastSpeed, double support: the trailing leg gets only a push along the leg (ball of the foot to hip, vertical part its share of m·g, no pelvis-height share); the leading leg takes the whole pelvis-height correction.',
  },
  ffPendulumCap: {
    default: 0, min: 0, max: 3,
    doc: 'Walking faster than ffFastSpeed: cap the pelvis-height correction in the support force at this multiple of m·v²/L (the vertical force swing of an inverted pendulum of leg length L at speed v). 0 = no cap. The capped-off part is reported as debug.ffResidual (N).',
  },
  ffFastSpeed: {
    default: 0.7, min: 0, max: 3, unit: 'm/s',
    doc: 'Commanded speed above which ffDsAxial and ffPendulumCap act.',
  },
  trunkNoContact: {
    default: 0, min: 0, max: 1, step: 1,
    doc: 'Keep the trunk-attitude torque on the stance hip while that foot is off contact (weights from the gait phase, not the contact flags). 0: the torque drops out whenever no foot reports contact.',
  },
  swingHipRate: {
    default: 0, min: 0, max: 2000, unit: 'deg/s',
    doc: 'Slew limit on the swing hip pose target (no jumps at lift-off or from a replanned foothold). 0 = off.',
  },
  dsHoldMax: {
    default: 0.25, min: 0, max: 1, unit: 's',
    doc: 'Double support ends when the trailing foot carries under 35 % of the load, or this long after the planned double-support time at the latest.',
  },
  ffTrunkGain: {
    default: 1, min: 0, max: 2,
    doc: 'Scale of the trunk-attitude torque reacted through the stance hips.',
  },
  heelRise: {
    default: 0, min: 0, max: 40, unit: 'deg',
    doc: 'Push-off: the trailing foot rolls onto its toe in double support (pitch ramping to this over the nominal double-support time) and its pressure point moves to the ball of the foot. 0 = the trailing foot stays flat.',
  },
  swingPlan: {
    default: 0, min: 0, max: 1, step: 1,
    doc: 'Swing foot horizontal path. 0: min-jerk from lift-off to the (moving) foothold. 1: replanned every frame as a quintic from the current reference state (position, velocity, acceleration) to the foothold with the terminal velocity swingEndVel: retargeting bends the path instead of jumping it, and the foot arrives at ground speed by construction.',
  },
  swingEndVel: {
    default: 0, min: -1, max: 1, unit: 'm/s',
    doc: 'swingPlan 1: horizontal foot velocity along the heading at the end of the horizontal swing (0 = at ground speed; negative = swing-leg retraction).',
  },
  // ---- assists: bounded external help on the pelvis (off by default: 0 = pure physics). Fractions of body weight. ----
  assistForward: {
    default: 0, min: 0, max: 0.3,
    doc: 'Assist: horizontal force on the pelvis along the heading that drives the capture point to its reference (fraction of m·g at 0.1 m error, saturating).',
  },
  assistLateral: {
    default: 0, min: 0, max: 0.3,
    doc: 'Assist: as assistForward, sideways.',
  },
  assistUpright: {
    default: 0, min: 0, max: 0.3,
    doc: 'Assist: torque on the pelvis against trunk tilt beyond the gait lean (fraction of m·g·h at 0.2 rad error, saturating).',
  },
  assistLift: {
    default: 0, min: 0, max: 0.3,
    doc: 'Assist: upward force on the pelvis in single support (fraction of m·g).',
  },
  assistMax: {
    default: 0.1, min: 0, max: 0.3,
    doc: 'Assist: bound on the total force (fraction of m·g; the torque is bounded by assistMax·m·g·h).',
  },
  assistCutoff: {
    default: 0.25, min: 0.05, max: 1, unit: 'm',
    doc: 'Assist fades out (0.2 s) while the capture point is this far from its reference or the trunk tilts 25° beyond the lean: a disturbance stays real.',
  },
} as const;
