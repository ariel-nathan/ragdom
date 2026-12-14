/**
 * Plain-language names for what the playground shows: body parts, grounds, push strengths, tools
 * and the character's state. Internal names stay in the developer drawer.
 */
import type { Posture } from '../../src/sensors/types';
import type { HitKind, InjuryStage } from '../../src/behaviours/library/injury/index';

const PART_WORDS: Record<string, string> = {
  pelvis: 'hips',
  spine_lumbar: 'waist',
  spine_lower: 'belly',
  spine_thoracic: 'ribs',
  spine_upper: 'chest',
  neck: 'neck',
  head: 'head',
  clavicle: 'shoulder',
  upperarm: 'upper arm',
  forearm: 'forearm',
  hand: 'hand',
  thigh: 'thigh',
  shin: 'shin',
  foot: 'foot',
};

/** "c0.thigh_l" / "thigh_l" -> "left thigh". Unknown names are returned with underscores as spaces. */
export function partWord(name: string): string {
  const base = name.slice(name.lastIndexOf('.') + 1);
  const m = /^(.*)_([lr])$/.exec(base);
  const stem = m ? m[1]! : base;
  const word = PART_WORDS[stem] ?? stem.replace(/_/g, ' ');
  return m ? `${m[2] === 'l' ? 'left' : 'right'} ${word}` : word;
}

/** Ground presets in the order shown; ids are the `?terrain=` values (src/harness/scenarios/terrain.ts). */
export const GROUND_WORDS: Record<string, string> = {
  flat: 'Flat',
  slope10: 'Gentle slope',
  slope20: 'Steep slope',
  box: 'Box under a foot',
  ledge: 'Ledge ahead',
  steps: 'Stairs',
  rough: 'Bumpy',
};

export function groundWord(id: string): string {
  return GROUND_WORDS[id] ?? id;
}

export function strengthWord(impulse: number): string {
  if (impulse < 25) return 'light';
  if (impulse < 70) return 'medium';
  if (impulse < 160) return 'strong';
  return 'huge';
}

/**
 * What the pointer does to the character. Both tools use the same gesture: click a body part for a
 * typical push / hit straight in from the camera, or drag to aim (direction) and set the strength
 * (length). main.ts dispatches on `id`; the toolbar shows a picker when there is more than one.
 */
export interface ToolDef {
  readonly id: 'push' | 'hit';
  readonly label: string;
  /** Keyboard shortcut (lower case). */
  readonly key: string;
  readonly hint: string;
}

export const TOOLS: readonly ToolDef[] = [
  { id: 'push', label: 'Push', key: 'p', hint: 'Drag a body part to push it — the longer the drag, the harder the push' },
  { id: 'hit', label: 'Hit', key: 'h', hint: 'Click a body part to hit it right there — drag to aim and hit harder' },
];

/** Weapon kinds of the Hit tool, in the order shown (ids are the injury module's HitKind). */
export const KIND_WORDS: Record<HitKind, string> = { bullet: 'Bullet', blunt: 'Blunt', blade: 'Blade', blast: 'Blast' };

/** How bad a hit is, from its severity 0..1. */
export function severityWord(sev: number): string {
  if (sev < 0.2) return 'graze';
  if (sev < 0.45) return 'light';
  if (sev < 0.75) return 'serious';
  return 'severe';
}

/**
 * Condition chips for the status line: the injury stage in plain words, then what is happening to the
 * wounds. Unconscious and dead are shown in the state pill instead (they are what the body is doing).
 */
/** Bleed classes, mildest first (the injury model's BleedClass). */
export const BLEED_ORDER = ['none', 'trickle', 'steady', 'heavy', 'arterial'] as const;
/** The worst of some bleed classes ('none' for none). */
export function worstBleed(classes: Iterable<string>): string {
  let best = 0;
  for (const c of classes) best = Math.max(best, (BLEED_ORDER as readonly string[]).indexOf(c));
  return BLEED_ORDER[best]!;
}

export function conditionWords(c: { stage: InjuryStage; bleeding: boolean; handOnWound: boolean; bandaged: boolean; worst?: string }): string[] {
  const out: string[] = [];
  switch (c.stage) {
    case 'wounded': out.push('Wounded'); break;
    case 'weakening': out.push('Weakening'); break;
    case 'sinking': case 'downed': out.push('Going down'); break;
    default: break;
  }
  if (c.stage === 'healthy' || c.stage === 'dead') return out;
  if (c.bandaged) out.push('Bandaged');
  else if (c.bleeding) out.push(c.worst === 'arterial' ? 'Arterial bleed' : c.worst === 'heavy' ? 'Bleeding heavily' : 'Bleeding');
  if (c.handOnWound) out.push('Hand on wound');
  return out;
}

/** The character's state in plain words, with a tone for its colour. */
export type StateTone = 'ok' | 'busy' | 'bad' | 'down' | 'idle';
export interface CharacterState {
  readonly label: string;
  readonly tone: StateTone;
}

const LYING: readonly Posture[] = ['prone', 'supine', 'side_l', 'side_r'];
const LOW: readonly Posture[] = ['seated', 'kneeling', 'allFours'];

export interface StateInputs {
  readonly posture: Posture;
  readonly postureTime: number;
  readonly airborne: boolean;
  readonly footContactL: boolean;
  readonly footContactR: boolean;
  readonly balanceOn: boolean;
  /** The balance behaviour said it gave up (balanceLost) and has not recovered since. */
  readonly balanceLost: boolean;
  /** Seconds since the last step was planned or a foot landed (Infinity if none). */
  readonly sinceStep: number;
  readonly injuryStage?: InjuryStage;
  /** The protective fall layer: falling until it settles, then down. */
  readonly fall?: 'falling' | 'down';
  /** Walking (experimental locomotion): measured speed m/s. */
  readonly walking?: number;
}

export function characterState(s: StateInputs): CharacterState {
  if (s.injuryStage === 'dead') return { label: 'Dead', tone: 'down' };
  if (s.injuryStage === 'unconscious') return { label: 'Unconscious', tone: 'down' };
  if (s.fall === 'falling') return { label: 'Falling', tone: 'bad' };
  if (s.fall === 'down') return { label: 'Down', tone: 'down' };
  if (s.walking !== undefined) return { label: `Walking ${s.walking.toFixed(1)} m/s`, tone: 'busy' };
  if (LYING.includes(s.posture)) return { label: 'Down', tone: 'down' };
  if (LOW.includes(s.posture)) return { label: s.posture === 'kneeling' ? 'On its knees' : 'On the ground', tone: 'down' };
  if (s.balanceLost) return { label: 'Falling', tone: 'bad' };
  if (!s.balanceOn) return { label: s.airborne ? 'Falling' : 'No balance', tone: 'idle' };
  if (s.airborne && !s.footContactL && !s.footContactR) return { label: 'In the air', tone: 'busy' };
  if (s.sinceStep < 0.6 || !s.footContactL || !s.footContactR) return { label: 'Stepping', tone: 'busy' };
  if (s.posture === 'crouched') return { label: 'Crouching', tone: 'ok' };
  return { label: 'Balanced', tone: 'ok' };
}
