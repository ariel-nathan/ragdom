export { HUMANOID, STATURE, BODY_MASS } from './humanoid.js';
export { createRigInfo, validateRigDefinition } from './rigInfo.js';
export { buildRig, restPose, jointPriorities, headingQuat, type BuildOptions, type BuiltRig } from './build.js';
export { shapeInertiaDiag, stabilisedInertia, chainInertiaAbout } from './inertia.js';
export { createLimitFrames, limitViolation, limitViolationDelta, jointDelta, swingTwistFrames, type JointLimitFrame } from './limits.js';
export { auditMirror, mirrorPartName, mirrorPoint, mirrorRotation, type MirrorIssue, type MirrorAuditOptions } from './mirrorAudit.js';
export { createHumanoid, defaultHumanoid, spineSplitOf, trunkPartNames, legacyBodiesOf, legacyPartName, applyTrunkImpulse, type HumanoidOptions, type SpinePair, type SpineSplit } from './variants.js';
