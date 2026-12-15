/** Hands: finger pose layer, grip budget, grab / brace / catch. See docs/HANDS-NOTES.md. */
export { FingerPose, createHandPoses, gripCurlForRadius, FINGER_STATES, FINGER_NAMES, FINGER_COUNT, HAND_STATES, type HandState, type HandPoses, type FingerPoseOptions, type FingerStateSpec } from './fingers.js';
export { GripBudget, GRIP_DEFAULTS, predictReleaseTime, type GripParams } from './grip.js';
export { EdgeRegistry, closestOnEdge, type Edge, type EdgeDesc, type EdgeKind } from './edges.js';
export { armBrace } from './arms.js';
export { Hands, handsOf, tryCatch, type HandsOptions, type HandsEvent, type GrabTarget, type HandSide, type HandPhase } from './hands.js';
