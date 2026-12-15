# Baked clips: source and licence

`ual1.ts` is generated data, derived from:

- **Universal Animation Library, Standard tier**, by **Quaternius** (quaternius.com), file
  `Universal Animation Library[Standard]/Unreal-Godot/UAL1_Standard_RM.glb` (root motion baked in; the in-place
  `UAL1_Standard.glb` is read only for a root-speed cross-check).
- Licence: **CC0 1.0 Universal (public domain dedication)**, https://creativecommons.org/publicdomain/zero/1.0/ (from
  the package's `License.txt`). No attribution is required; this notice is kept as a courtesy and as provenance.

The raw GLB files are not in the repository (they live in the git-ignored `reports/models/` folder of a checkout).

Clips baked: `Idle_Loop`, `Walk_Loop`, `Jog_Fwd_Loop`, `Sprint_Loop`, `Crouch_Idle_Loop`, `Crouch_Fwd_Loop`.

## Re-baking

```sh
npx tsx scripts/anim-bake.ts "<path>/Universal Animation Library[Standard]/Unreal-Godot/UAL1_Standard_RM.glb"
# --check compares with the committed ual1.ts instead of writing it
```

Steps (details and numbers in `docs/CLIPS-NOTES.md`): read the GLB with the minimal reader `scripts/anim-glb.ts`;
sample each clip at 60 Hz; retarget to the 19-part rig's joints (rest-pose offsets for the arms, legs by IK to the
source soles scaled by the leg-length ratio, spine split across the ragdom spine joints, the upper arm twisted about its own
axis so the elbow hinge lines up with the source's elbow bend, any remaining hinge off-axis rotation moved to the wrist,
clamp to the joint limits); derive foot contacts, rotate loops to start at a left touchdown; foot lock; pack
as Int16 frames (base64) in a TypeScript module.
