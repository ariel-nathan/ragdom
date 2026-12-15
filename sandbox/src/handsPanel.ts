/**
 * Hands in the playground (src/hands), kept minimal:
 *   - "Hands" select: off | brace (armBrace behaviour + the stagger hook: a hand goes flat on a wall within reach when the
 *     body staggers or falls toward it) | grab (both hands take the bar when there is one; a falling character catches it)
 *   - "Prop" select: none | wall (0.55 m in front of each character) | bar (overhead, 2.0 m, within reach)
 *   - finger segments drawn on each hand from the Hands finger state (relaxed, splayed, fist, grip, pressing, limp): five
 *     two-segment fingers in the 'shapes' style. The skinned bodies have no finger bones, so the segments are drawn over
 *     every body style. With Hands off nothing is drawn and nothing in the simulation changes.
 * Changing either select rebuilds the props and the Hands objects (live, no reset). Remembered in localStorage.
 */
import * as THREE from 'three';
import { FINGER_COUNT, Hands, type HandSide } from '../../src/hands';
import { fingerPadOffset } from '../../src/behaviours/ik/arm';
import { STATE_STRIDE } from '../../src/core/types';
import type { LiveSession } from './liveWorld';

export type HandsMode = 'off' | 'brace' | 'grab';
export type PropMode = 'none' | 'wall' | 'bar';
const KEY = 'ragdom.sandbox.hands';
const WALL_DIST = 0.55, BAR_Y = 2.0, BAR_Z = 0.05;

interface Stored { mode?: HandsMode; prop?: PropMode }
const load = (): Stored => { try { return JSON.parse(localStorage.getItem(KEY) ?? '{}') as Stored; } catch { return {}; } };
const save = (s: Stored): void => { try { localStorage.setItem(KEY, JSON.stringify({ ...load(), ...s })); } catch { /* private mode */ } };

/** Finger segment lengths (m, proximal and distal) and the across-hand spacing of the finger bases. */
const SEG = [[0.032, 0.026], [0.04, 0.034], [0.044, 0.036], [0.041, 0.034], [0.032, 0.026]];
const ACROSS = [0.022, 0.018, 0.006, -0.006, -0.018];

export class HandsPlay {
  mode: HandsMode;
  prop: PropMode;
  private hands: Hands[] = [];
  private props: number[] = [];
  private readonly lines: THREE.LineSegments;
  private readonly pos: Float32Array;
  private readonly maxChars = 8;
  private readonly tmp = { v: new THREE.Vector3(), q: new THREE.Quaternion(), r0: new THREE.Quaternion(), base: new THREE.Vector3(), dir: new THREE.Vector3(), palm: new THREE.Vector3(), a: new THREE.Vector3(), x0: new THREE.Vector3(), x1: new THREE.Vector3() };

  constructor(private readonly session: () => LiveSession, scene: THREE.Scene, mount: HTMLElement | null) {
    const st = load();
    this.mode = st.mode ?? 'off';
    this.prop = st.prop ?? 'none';
    // 2 hands x 5 fingers x 2 segments x 2 points x 3 floats, per character
    this.pos = new Float32Array(this.maxChars * 2 * FINGER_COUNT * 2 * 2 * 3);
    const g = new THREE.BufferGeometry();
    g.setAttribute('position', new THREE.BufferAttribute(this.pos, 3));
    this.lines = new THREE.LineSegments(g, new THREE.LineBasicMaterial({ color: 0xf0e0c8 }));
    this.lines.frustumCulled = false;
    this.lines.visible = false;
    scene.add(this.lines);
    if (mount) this.buildUi(mount);
    this.rebuild();
  }

  private buildUi(mount: HTMLElement): void {
    const row = document.createElement('div');
    row.className = 'row';
    const sel = (id: string, label: string, title: string, opts: [string, string][], value: string, on: (v: string) => void): void => {
      const l = document.createElement('label');
      l.htmlFor = id; l.textContent = label; l.title = title;
      const s = document.createElement('select');
      s.id = id; s.title = title;
      for (const [v, t] of opts) { const o = document.createElement('option'); o.value = v; o.textContent = t; s.appendChild(o); }
      s.value = value;
      s.addEventListener('change', () => { on(s.value); s.blur(); });
      row.append(l, s);
    };
    sel('sel-hands', 'Hands', 'Hands (src/hands): brace = a hand goes flat on a wall within reach when the body staggers or falls toward it; grab = both hands take the bar, a falling character catches it. Live, remembered.',
      [['off', 'off'], ['brace', 'brace on walls'], ['grab', 'grab / catch']], this.mode, (v) => { this.mode = v as HandsMode; save({ mode: this.mode }); this.rebuild(); });
    sel('sel-prop', 'Prop', 'A wall 0.55 m in front of each character, or an overhead bar at 2 m. Live, remembered.',
      [['none', 'none'], ['wall', 'wall'], ['bar', 'bar']], this.prop, (v) => { this.prop = v as PropMode; save({ prop: this.prop }); this.rebuild(); });
    mount.appendChild(row);
  }

  /** Let go and remove the Hands layers and constraints (call BEFORE a world reset moves the bodies). */
  release(): void {
    for (const h of this.hands) h.dispose();
    this.hands = [];
  }

  /** Recreate props and Hands (after a select change or a world reset: a reset clears every layer). */
  rebuild(): void {
    const s = this.session();
    const w = s.world;
    this.release();
    for (const b of this.props) w.removeBody(b);
    this.props = [];
    const barSpans: [number, number, number][] = [];
    for (const c of s.characters) {
      // in front of where the character stands now (+Z at heading 0)
      const st = c.sensors.states, x = st[0]!, z = st[2]!;
      const y0 = s.terrain.heightAt(x, z);
      if (this.prop === 'wall') {
        this.props.push(w.addStatic({ name: 'hands_wall', shape: { kind: 'box', halfExtents: [1.2, 1.4, 0.08] }, position: [x, y0 + 1.4, z + WALL_DIST + 0.08] }));
      } else if (this.prop === 'bar') {
        this.props.push(w.addStatic({ name: 'hands_bar', shape: { kind: 'capsule', radius: 0.02, halfHeight: 0.7 }, position: [x, y0 + BAR_Y, z + BAR_Z], rotation: [0, 0, Math.SQRT1_2, Math.SQRT1_2] }));
        barSpans.push([x, y0 + BAR_Y, z + BAR_Z]);
      }
    }
    if (this.mode === 'off') { this.lines.visible = false; return; }
    s.characters.forEach((c, i) => {
      const h = new Hands(w, c, { seed: s.seed + i, brace: this.mode === 'brace', braceOnStagger: this.mode === 'brace', autoCatch: this.mode === 'grab' });
      const b = barSpans[i];
      if (b) {
        const e = h.edges.add({ name: 'bar', a: [b[0] - 0.7, b[1], b[2]], b: [b[0] + 0.7, b[1], b[2]], kind: 'bar', radius: 0.02 });
        if (this.mode === 'grab') { h.grab('left', { edge: e }); h.grab('right', { edge: e }); }
      }
      this.hands.push(h);
    });
    this.lines.visible = true;
  }

  /** After every world.step(). */
  afterStep(): void {
    for (const h of this.hands) h.update();
  }

  /** Text for the event log / status (last events of character 0). */
  status(): string {
    const h = this.hands[0];
    if (!h) return '';
    const l = h.state('left'), r = h.state('right');
    return `hands L ${l.phase}/${l.fingers} R ${r.phase}/${r.fingers}`;
  }

  /** Per frame: finger segments from the hand bodies and each hand's finger pose. */
  updateFingers(): void {
    if (!this.lines.visible) return;
    const s = this.session();
    let k = 0;
    const p = this.pos;
    const { v, q, r0, base, dir, palm, a, x0, x1 } = this.tmp;
    s.characters.forEach((c, ci) => {
      const h = this.hands[ci];
      if (!h || ci >= this.maxChars) return;
      const rig = c.rig, st = c.sensors.states;
      for (const side of ['left', 'right'] as HandSide[]) {
        const part = side === 'left' ? rig.handL : rig.handR;
        const o = STATE_STRIDE * part, ro = 4 * part;
        // current rotation relative to rest: rest axes (fingers -Y, palm medial, thumb +Z) -> world
        q.set(st[o + 3]!, st[o + 4]!, st[o + 5]!, st[o + 6]!);
        r0.set(rig.partRestRotation[ro]!, rig.partRestRotation[ro + 1]!, rig.partRestRotation[ro + 2]!, rig.partRestRotation[ro + 3]!);
        q.multiply(r0.invert());
        const pad = fingerPadOffset(rig, side);
        const fp = h.fingers[side];
        const sx = side === 'left' ? -1 : 1; // palm normal x at rest
        for (let f = 0; f < FINGER_COUNT; f++) {
          const curl = fp.curl[f]!, spread = fp.spread;
          // base: distal end of the hand (thumb: beside the palm, higher up)
          if (f === 0) base.set(sx * 0.012, -pad * 0.35, ACROSS[0]! + 0.006);
          else base.set(0, -pad, ACROSS[f]! * (1 + 0.6 * spread));
          // direction in rest axes: down, fanned by the spread, bent toward the palm by the curl (two joints)
          const fan = f === 0 ? 0.9 - 0.5 * fp.thumb : (2 - f) * 0.12 * spread;
          dir.set(0, -Math.cos(fan), Math.sin(fan));
          palm.set(sx, 0, 0);
          if (f === 0) { palm.set(sx * 0.6, 0, -0.8).normalize(); }
          v.copy(base);
          for (let sgm = 0; sgm < 2; sgm++) {
            const bend = curl * (sgm === 0 ? 1.0 : 1.4) * (Math.PI / 2) * (f === 0 ? 0.7 : 1);
            a.copy(dir).multiplyScalar(Math.cos(bend)).addScaledVector(palm, Math.sin(bend));
            const len = SEG[f]![sgm]!;
            x0.copy(v).applyQuaternion(q);
            v.addScaledVector(a, len);
            x1.copy(v).applyQuaternion(q);
            p[k++] = st[o]! + x0.x; p[k++] = st[o + 1]! + x0.y; p[k++] = st[o + 2]! + x0.z;
            p[k++] = st[o]! + x1.x; p[k++] = st[o + 1]! + x1.y; p[k++] = st[o + 2]! + x1.z;
            // the next segment bends further from this one: rotate the (dir, palm) frame by the same bend
            palm.multiplyScalar(Math.cos(bend)).addScaledVector(dir, -Math.sin(bend));
            dir.copy(a);
          }
        }
      }
    });
    this.lines.geometry.setDrawRange(0, k / 3);
    (this.lines.geometry.attributes.position as THREE.BufferAttribute).needsUpdate = true;
  }

  dispose(): void {
    for (const h of this.hands) h.dispose();
    this.hands = [];
    this.lines.removeFromParent();
    this.lines.geometry.dispose();
  }
}
