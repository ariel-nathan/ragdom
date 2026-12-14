/**
 * Visual skeleton mapping: types. A visual mesh skeleton (Mixamo, VRM, Unreal/MPFB "game engine", or our own
 * one-bone-per-part mannequin) is driven by the physics rig's part transforms. See ./README section in fit.ts.
 */

/** How one bone of the visual skeleton is driven. */
export type BoneDrive =
  /** Rigid with a physics part (its joint anchor is the bone's head). */
  | { readonly kind: 'part'; readonly part: string }
  /**
   * Rotation is a blend of two parts' rotations from rest (t = 0: part a, 1: part b); position rides on the parent
   * bone. For bones the rig does not simulate between two simulated ones: a middle spine bone, a twist bone.
   */
  | { readonly kind: 'blend'; readonly a: string; readonly b: string; readonly t: number }
  /** Rigid with its parent bone, holding its (relaxed) rest pose: fingers, toes, end bones, eyes, jaw. */
  | { readonly kind: 'follow' };

/** A skeleton in its bind pose, in world space (the space the mesh's bind-pose vertices are in). */
export interface BindSkeleton {
  readonly names: readonly string[];
  /** Parent bone index, -1 for roots. Any order; the fitter sorts parents first. */
  readonly parents: ArrayLike<number>;
  /** Bind-pose world matrix per bone, column-major 4x4 (16 per bone). May carry a uniform scale (e.g. cm rigs). */
  readonly bindWorld: ArrayLike<number>;
}

export interface FitOptions {
  /** Drive per bone name; bones not listed follow their parent. Default: autoDrives(names, rig). */
  readonly drives?: ReadonlyMap<string, BoneDrive>;
  /**
   * Proportions. 'stretch' (default): every driven bone is stretched along its length to the rig's segment, and
   * the mesh is re-bound in that shape, so joints coincide with the physics joints. 'none': only aligned and
   * uniformly scaled (by hip height); the mesh keeps its own proportions and its joints drift off the physics.
   */
  readonly proportions?: 'stretch' | 'none';
}

/** Result of fitting: per bone its fit (rig-rest) pose, and the bake transform for bind-pose vertices. */
export interface SkeletonFitInfo {
  readonly boneCount: number;
  /** Rig part driving each bone (or -1), and the drive kind. */
  readonly bonePart: Int32Array;
  readonly boneDriveKind: readonly BoneDrive['kind'][];
  /** Stretch factor applied to each bone (1 = none). */
  readonly boneStretch: Float64Array;
  /** Global uniform scale applied to the bind pose (hip height match) and whether it was turned 180 deg. */
  readonly globalScale: number;
  readonly turned: boolean;
  /** Bones the rig parts are mapped to (part index -> first bone, or -1). */
  readonly partBone: Int32Array;
}
