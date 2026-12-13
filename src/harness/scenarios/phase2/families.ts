/**
 * Scenario families for quick iteration: `familyIdOf(name)` ("push-30", "hit-60", "shove", "slope-push", ...) and the
 * subset filters behind the CLI `--family`, `--dirs` and `--impulses`.
 */

/** Family id of a phase 2 scenario name, e.g. `push-045-30` -> `push-30`, `hit-head-090-60` -> `hit-60`. */
export function familyIdOf(name: string): string {
  let m = /^push-\d+-(\d+)$/.exec(name);
  if (m) return `push-${m[1]}`;
  m = /^hit-[a-z_]+-\d+-(\d+)$/.exec(name);
  if (m) return `hit-${m[1]}`;
  if (name.startsWith('stand-quiet')) return 'stand-quiet';
  if (name.startsWith('shove-')) return 'shove';
  if (name.startsWith('double-push-')) return 'double-push';
  if (name.startsWith('slope-quiet-')) return 'slope-quiet';
  if (name.startsWith('slope-push-')) return 'slope-push';
  if (name.startsWith('rough-quiet')) return 'rough-quiet';
  if (name.startsWith('rough-push-')) return 'rough-push';
  if (name.startsWith('box-quiet')) return 'box-quiet';
  if (name === 'ledge') return 'ledge';
  if (name.startsWith('drop-')) return 'drop';
  if (name.startsWith('strength')) return 'strength';
  if (name.startsWith('random-')) return 'random';
  return name;
}

/** `--family v` matches the id itself, ids that start with `v-` (`push` = all pushes), and `terrain` = slope/box/rough/ledge. */
export function familyMatches(id: string, wanted: string): boolean {
  return id === wanted || id.startsWith(`${wanted}-`) || (wanted === 'terrain' && /^(slope|box|rough|ledge)/.test(id));
}

/** Push direction (deg) encoded in a scenario name, undefined when it has none. */
export function dirOfName(name: string): number | undefined {
  if (name.startsWith('random-') || name.startsWith('stand-')) return undefined;
  const m = /-(\d{3})(?:-|$)/.exec(name);
  return m ? Number(m[1]) : undefined;
}

/** Impulse (N·s) encoded in a push / hit / strength scenario name, undefined for the others. */
export function impulseOfName(name: string): number | undefined {
  if (!/^(push|hit|strength)/.test(name)) return undefined;
  const m = /-(\d+)$/.exec(name);
  return m ? Number(m[1]) : undefined;
}

export interface SubsetFilter {
  readonly families?: readonly string[];
  readonly dirs?: readonly number[];
  readonly impulses?: readonly number[];
}

/** Keep the scenarios in any wanted family; dir / impulse filters only apply to scenarios that have one. */
export function filterSubset<T extends { readonly name: string }>(scenarios: readonly T[], f: SubsetFilter): T[] {
  return scenarios.filter((s) => {
    if (f.families && f.families.length > 0) {
      const id = familyIdOf(s.name);
      if (!f.families.some((w) => familyMatches(id, w))) return false;
    }
    const d = dirOfName(s.name);
    if (f.dirs && f.dirs.length > 0 && d !== undefined && !f.dirs.includes(d)) return false;
    const j = impulseOfName(s.name);
    if (f.impulses && f.impulses.length > 0 && j !== undefined && !f.impulses.includes(j)) return false;
    return true;
  });
}
