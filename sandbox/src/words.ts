/**
 * Plain-language names for what the playground shows: body parts, grounds, push strengths, tools
 * and the character's state. Internal names stay in the developer drawer.
 */
import type { Posture } from '../../src/sensors/types';

const PART_WORDS: Record<string, string> = {
  pelvis: 'hips',
  spine_lower: 'belly',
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
 * What the pointer does to the character. Only `push` exists today. Hits and shots from the injury
 * work (src/behaviours/library/injury/) slot in here: add an entry, and the toolbar shows a tool
 * picker as soon as there is more than one (keys 'Q', 'W', ...). main.ts dispatches on `id`.
 */
export interface ToolDef {
  readonly id: string;
  readonly label: string;
  readonly hint: string;
}

export const TOOLS: readonly ToolDef[] = [
  { id: 'push', label: 'Push', hint: 'Drag a body part to push it — the longer the drag, the harder the push' },
];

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
}

export function characterState(s: StateInputs): CharacterState {
  if (LYING.includes(s.posture)) return { label: 'Down', tone: 'down' };
  if (LOW.includes(s.posture)) return { label: s.posture === 'kneeling' ? 'On its knees' : 'On the ground', tone: 'down' };
  if (s.balanceLost) return { label: 'Falling', tone: 'bad' };
  if (!s.balanceOn) return { label: s.airborne ? 'Falling' : 'No balance', tone: 'idle' };
  if (s.airborne && !s.footContactL && !s.footContactR) return { label: 'In the air', tone: 'busy' };
  if (s.sinceStep < 0.6 || !s.footContactL || !s.footContactR) return { label: 'Stepping', tone: 'busy' };
  if (s.posture === 'crouched') return { label: 'Crouching', tone: 'ok' };
  return { label: 'Balanced', tone: 'ok' };
}
