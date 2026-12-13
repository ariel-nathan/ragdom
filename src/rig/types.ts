/**
 * Rig (body + joint) description and its runtime view. FROZEN CONTRACT — owned
 * by the coordinator. Do not edit; propose changes in your report instead.
 *
 * A rig is a tree of rigid "parts". Every part except the root is attached to
 * its parent by exactly one joint, so joints are indexed by their child part:
 * joint j connects part `jointChild[j]` to `partParent[jointChild[j]]`.
 */
import type { Quat, ShapeDesc, Vec3 } from '../core/types.js';

export type Region = 'pelvis' | 'spine' | 'neck' | 'head' | 'arm_l' | 'arm_r' | 'leg_l' | 'leg_r';
export const REGIONS: readonly Region[] = ['pelvis', 'spine', 'neck', 'head', 'arm_l', 'arm_r', 'leg_l', 'leg_r'];

export interface SwingSpec {
  /** Rotation axis in anatomical axes at rest (unit, perpendicular to the twist axis). */
  readonly axis: Vec3;
  /** Allowed rotation about `axis`, degrees [min, max]. */
  readonly range: readonly [number, number];
}

/** Anatomical class of a joint (drives the anatomical DOF vocabulary of src/behaviours). */
export type JointAnatomy = 'hip' | 'knee' | 'ankle' | 'shoulder' | 'elbow' | 'wrist' | 'clavicle' | 'spine';

interface JointDefBase {
  readonly name: string;
  /** Anatomical class (optional; the humanoid sets it on every joint). */
  readonly anatomy?: JointAnatomy;
  /** Joint centre at rest (character at the origin, heading 0). */
  readonly anchor: Vec3;
  /** Peak muscle torque, N·m. */
  readonly maxTorque: number;
  /** Drive stiffness at tone 1, N·m/rad. */
  readonly stiffness: number;
}

export interface SwingTwistJointDef extends JointDefBase {
  readonly type: 'swingTwist';
  /** At rest, pointing from the joint into the child segment. */
  readonly twistAxis: Vec3;
  readonly swing1: SwingSpec;
  /** Axis must be ±(swing1.axis × twistAxis). */
  readonly swing2: SwingSpec;
  /** Degrees [min, max] about the twist axis. */
  readonly twist: readonly [number, number];
  readonly swingType: 'cone' | 'pyramid';
}

export interface HingeJointDef extends JointDefBase {
  readonly type: 'hinge';
  /** Hinge axis at rest, oriented so that flexion is a positive angle. */
  readonly axis: Vec3;
  /** Degrees [min, max]; 0 = rest pose. */
  readonly range: readonly [number, number];
}

export type JointDef = SwingTwistJointDef | HingeJointDef;

export interface PartDef {
  readonly name: string;
  /** null for the root (pelvis). Parents always precede children in `RigDefinition.parts`. */
  readonly parent: string | null;
  readonly region: Region;
  readonly shape: ShapeDesc;
  /** Rest position of the body origin (= centre of mass), character at the origin. */
  readonly position: Vec3;
  readonly rotation: Quat;
  readonly mass: number;
  readonly friction: number;
  /**
   * Optional floor (kg·m²) on every principal moment used for simulation, applied after the
   * automatic stabilisation (rig/inertia.ts stabilisedInertia). For light links between heavy
   * neighbours (neck, clavicles), whose tiny inertia makes their joint limits converge badly
   * in the iterative solver when a heavy body loads them through a contact. Mass is unchanged.
   */
  readonly minInertia?: number;
  /** Joint to the parent; null only for the root. */
  readonly joint: JointDef | null;
}

/** Names of the parts that play special roles for sensing and control. */
export interface RigRoles {
  readonly pelvis: string;
  readonly chest: string;
  readonly head: string;
  readonly handL: string;
  readonly handR: string;
  readonly footL: string;
  readonly footR: string;
}

export interface RigDefinition {
  readonly name: string;
  /** Standing height (m) and total mass (kg) of the rest pose. */
  readonly stature: number;
  readonly mass: number;
  readonly parts: readonly PartDef[];
  readonly roles: RigRoles;
}

/**
 * Immutable, index-based view of a rig definition, shared by sensors, muscles
 * and behaviours. P = number of parts, J = P - 1 joints.
 */
export interface RigInfo {
  readonly def: RigDefinition;
  readonly partCount: number;
  readonly jointCount: number;
  readonly partNames: readonly string[];
  readonly jointNames: readonly string[];
  /** Parent part index per part; -1 for the root. */
  readonly partParent: Int32Array;
  readonly partRegion: readonly Region[];
  readonly partMass: Float32Array;
  readonly totalMass: number;
  /** Child part index per joint (joint j attaches this part to its parent). */
  readonly jointChild: Int32Array;
  /** Joint index per part (the joint to its parent); -1 for the root. */
  readonly partJoint: Int32Array;
  readonly jointRegion: readonly Region[];
  readonly jointType: readonly ('swingTwist' | 'hinge')[];
  /** Nominal drive stiffness (N·m/rad) and peak torque (N·m) per joint. */
  readonly jointStiffness: Float32Array;
  readonly jointMaxTorque: Float32Array;
  /**
   * Moment of inertia (kg·m²) of everything distal to each joint about the joint,
   * at rest (worst axis). Used to derive damping: c = 2·ζ·sqrt(k·I).
   */
  readonly jointChainInertia: Float32Array;
  /** Rest world orientation per part, 4 floats each (character at heading 0). */
  readonly partRestRotation: Float32Array;
  /** Rest world position per part, 3 floats each. */
  readonly partRestPosition: Float32Array;
  /** Role indices. */
  readonly pelvis: number;
  readonly chest: number;
  readonly head: number;
  readonly handL: number;
  readonly handR: number;
  readonly footL: number;
  readonly footR: number;
  /** -1 when absent. */
  partIndex(name: string): number;
  jointIndex(name: string): number;
  /** Joint indices whose region is in `regions`. */
  jointsIn(regions: readonly Region[]): Int32Array;
  // ---- Phase 2 additions (optional only so hand-built RigInfo fixtures keep compiling;
  //      createRigInfo always fills them) ----
  /** Anatomical class per joint (JointDefBase.anatomy), null when not given. */
  readonly jointAnatomy?: readonly (JointAnatomy | null)[];
  /**
   * Principal moments of inertia (kg·m²) per part in the part's local frame, 3 per part,
   * AFTER stabilisation (what the physics bodies use; see rig/inertia.ts stabilisedInertia).
   */
  readonly partInertiaDiag?: Float32Array | Float64Array;
  /** Standing height (m) = def.stature. */
  readonly stature?: number;
  /** Hip joint centre to sole at rest (m), left leg (from roles.footL up to the root). */
  readonly legLength?: number;
}

/**
 * POSE CONVENTION (used by behaviours, muscles and tools).
 * A pose is J quaternions D_j ("joint deltas"), identity = rest pose. D_j is the
 * rotation of the child relative to its parent on top of the rest pose,
 * expressed in anatomical axes: with rest world orientations Rp0 (parent) and
 * Rc0 (child), the desired child orientation is
 *     R_child = R_parent · Rp0⁻¹ · D_j · Rc0.
 * So when the parent is in its rest orientation, D_j is simply a world-space
 * rotation applied to the child: e.g. hip flexion of 30° is a rotation of -30°
 * about +X for either leg. Hinges use only the component about their axis.
 */
export type PoseArray = Float32Array;
