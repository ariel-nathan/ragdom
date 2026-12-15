/**
 * The stock humanoid: 21 parts, 20 joints, 75 kg, 1.78 m. A four-segment spine (pelvis, spine_lumbar, spine_lower,
 * spine_thoracic, spine_upper; the Euphoria / GTA V layout with spine 0-3), the neck and head, clavicles, arms and legs.
 *
 * It is built from the two-segment table in humanoidBase.ts (dimensions, masses, ranges, gains, the conventions and
 * the anatomical reach of every joint are documented there) by splitting each trunk body in two (variants.ts
 * splitSpine: halves of equal mass, each joint pair sharing the table's range equally at twice its stiffness, so a
 * pair bends like the table's single joint). See variants.ts for the pair model.
 *
 * Conventions: Y up, metres, kg; the character faces +Z and its LEFT side is +X; soles on y = 0 at rest.
 */
import type { RigDefinition } from './types.js';
import { HUMANOID_BASE } from './humanoidBase.js';
import { splitSpine } from './variants.js';

export { STATURE, BODY_MASS } from './humanoidBase.js';

/** The stock humanoid (21 parts, four-segment spine). */
export const HUMANOID: RigDefinition = splitSpine(HUMANOID_BASE, 'humanoid');
