/**
 * Probe of Jolt's built-in Ragdoll route (route 2) in jolt-physics 1.1.2, used only by the
 * report to answer the design question with evidence:
 *  - Does RagdollSettings.Stabilize() change body masses? (yes upstream: mass ratios clamped to 0.8..1.2)
 *  - Does Ragdoll.DriveToPoseUsingMotors drive HINGE constraints in this build?
 *  - Can we still reach each constraint's motor settings / lambdas through GetConstraint()?
 */
import { loadJolt } from './sim.js';

export interface RagdollProbeResult {
  massesBefore: number[];
  massesAfterStabilize: number[];
  hingeTargetDeg: number;
  hingeAngleAfterDriveDeg: number;
  swingTwistErrorAfterDriveDeg: number;
  hingeLambdaPositionN: number;
  perConstraintMotorAccess: boolean;
}

export async function probeRagdollApi(mode: 'pose' | 'direct' = 'pose'): Promise<RagdollProbeResult> {
  const J = await loadJolt();
  const objectFilter = new J.ObjectLayerPairFilterTable(2);
  objectFilter.EnableCollision(0, 1);
  objectFilter.EnableCollision(1, 1);
  const bp0 = new J.BroadPhaseLayer(0);
  const bp1 = new J.BroadPhaseLayer(1);
  const bpi = new J.BroadPhaseLayerInterfaceTable(2, 2);
  bpi.MapObjectToBroadPhaseLayer(0, bp0);
  bpi.MapObjectToBroadPhaseLayer(1, bp1);
  J.destroy(bp0);
  J.destroy(bp1);
  const settings = new J.JoltSettings();
  settings.mObjectLayerPairFilter = objectFilter;
  settings.mBroadPhaseLayerInterface = bpi;
  settings.mObjectVsBroadPhaseLayerFilter = new J.ObjectVsBroadPhaseLayerFilterTable(bpi, 2, objectFilter, 2);
  const jolt = new J.JoltInterface(settings);
  J.destroy(settings);
  const ps = jolt.GetPhysicsSystem();

  // 3-part chain: kinematic root box -> upper arm (swing twist) -> forearm (hinge about X).
  const skeleton = new J.Skeleton();
  const S = (s: string): InstanceType<typeof J.JPHString> => new J.JPHString(s, s.length);
  const names = ['root', 'upper', 'lower'].map(S);
  skeleton.AddJoint(names[0]!, -1);
  skeleton.AddJoint(names[1]!, 0);
  skeleton.AddJoint(names[2]!, 1);
  const rs = new J.RagdollSettings();
  rs.mSkeleton = skeleton; // RagdollSettings now holds the skeleton reference
  rs.mParts.resize(3);
  const masses = [8, 2, 0.5];
  const ys = [1.5, 1.25, 0.95];
  const v = new J.Vec3(0, 0, 0);
  const r = new J.RVec3(0, 0, 0);
  const q = new J.Quat(0, 0, 0, 1);
  for (let i = 0; i < 3; i++) {
    const p = rs.mParts.at(i);
    if (i === 0) {
      v.Set(0.15, 0.1, 0.1);
      p.SetShape(new J.BoxShape(v, 0.01));
    } else p.SetShape(new J.CapsuleShape(0.1, 0.04));
    r.Set(0, ys[i]!, 0);
    p.mPosition = r;
    p.mRotation = q;
    p.mMotionType = i === 0 ? J.EMotionType_Kinematic : J.EMotionType_Dynamic;
    p.mObjectLayer = 1;
    p.mOverrideMassProperties = J.EOverrideMassProperties_CalculateInertia;
    p.mMassPropertiesOverride.mMass = masses[i]!;
    if (i === 1) {
      const c = new J.SwingTwistConstraintSettings();
      r.Set(0, 1.4, 0);
      c.mPosition1 = r;
      c.mPosition2 = r;
      v.Set(0, -1, 0);
      c.mTwistAxis1 = v;
      c.mTwistAxis2 = v;
      v.Set(1, 0, 0);
      c.mPlaneAxis1 = v;
      c.mPlaneAxis2 = v;
      c.mNormalHalfConeAngle = 1;
      c.mPlaneHalfConeAngle = 1;
      c.mTwistMinAngle = -0.5;
      c.mTwistMaxAngle = 0.5;
      p.mToParent = c;
    } else if (i === 2) {
      const c = new J.HingeConstraintSettings();
      r.Set(0, 1.1, 0);
      c.mPoint1 = r;
      c.mPoint2 = r;
      v.Set(1, 0, 0);
      c.mHingeAxis1 = v;
      c.mHingeAxis2 = v;
      v.Set(0, 0, 1);
      c.mNormalAxis1 = v;
      c.mNormalAxis2 = v;
      c.mLimitsMin = 0;
      c.mLimitsMax = 2.5;
      p.mToParent = c;
    }
  }
  const massesBefore = [0, 1, 2].map((i) => rs.mParts.at(i).GetMassProperties().mMass);
  rs.Stabilize();
  const massesAfterStabilize = [0, 1, 2].map((i) => rs.mParts.at(i).mMassPropertiesOverride.mMass);
  rs.CalculateConstraintPriorities();
  rs.DisableParentChildCollisions();
  const ragdoll = rs.CreateRagdoll(0, 0, ps);
  ragdoll.AddToPhysicsSystem(J.EActivation_Activate);

  // Motor gains are reachable per constraint (needed for per-frame gain changes).
  let motorAccess = true;
  try {
    const st = J.castObject(ragdoll.GetConstraint(0), J.SwingTwistConstraint);
    const h = J.castObject(ragdoll.GetConstraint(1), J.HingeConstraint);
    for (const m of [st.GetSwingMotorSettings(), st.GetTwistMotorSettings(), h.GetMotorSettings()]) {
      m.mSpringSettings.mMode = J.ESpringMode_StiffnessAndDamping;
      m.mSpringSettings.mStiffness = 200;
      m.mSpringSettings.mDamping = 5;
      m.mMaxTorqueLimit = 100;
      m.mMinTorqueLimit = -100;
    }
  } catch {
    motorAccess = false;
  }

  const pose = new J.SkeletonPose();
  pose.SetSkeleton(rs.GetSkeleton());
  const target = 60;
  const half = (target * Math.PI) / 360;
  pose.GetJoint(0).mRotation = q; // identity
  pose.GetJoint(1).mRotation = q;
  const qh = new J.Quat(Math.sin(half), 0, 0, Math.cos(half));
  pose.GetJoint(2).mRotation = qh;
  pose.CalculateJointMatrices();
  const hinge = J.castObject(ragdoll.GetConstraint(1), J.HingeConstraint);
  const st = J.castObject(ragdoll.GetConstraint(0), J.SwingTwistConstraint);
  for (let i = 0; i < 120; i++) {
    if (mode === 'pose') ragdoll.DriveToPoseUsingMotors(pose);
    else {
      st.SetSwingMotorState(J.EMotorState_Position);
      st.SetTwistMotorState(J.EMotorState_Position);
      st.SetTargetOrientationBS(q);
      hinge.SetMotorState(J.EMotorState_Position);
      hinge.SetTargetAngle((target * Math.PI) / 180);
    }
    jolt.Step(1 / 60, 2);
  }
  const angle = (hinge.GetCurrentAngle() * 180) / Math.PI;
  const rc = st.GetRotationInConstraintSpace();
  const stErr = (2 * Math.acos(Math.min(1, Math.abs(rc.GetW()))) * 180) / Math.PI;
  const lam = hinge.GetTotalLambdaPosition();
  const lambda = Math.hypot(lam.GetX(), lam.GetY(), lam.GetZ()) * 60 * 2; // impulse per substep -> N (approx)

  ragdoll.RemoveFromPhysicsSystem();
  // The Ragdoll holds the only reference to `rs` (RagdollSettings is ref counted in C++ but the
  // binding exposes no AddRef), so destroying the ragdoll also frees rs, its skeleton and parts.
  J.destroy(ragdoll);
  J.destroy(pose);
  J.destroy(qh);
  J.destroy(v);
  J.destroy(r);
  J.destroy(q);
  for (const n of names) J.destroy(n);
  J.destroy(jolt);
  return {
    massesBefore,
    massesAfterStabilize,
    hingeTargetDeg: target,
    hingeAngleAfterDriveDeg: angle,
    swingTwistErrorAfterDriveDeg: stErr,
    hingeLambdaPositionN: lambda,
    perConstraintMotorAccess: motorAccess,
  };
}
