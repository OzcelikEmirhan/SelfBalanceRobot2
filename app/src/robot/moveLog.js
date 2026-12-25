// What became of a move, from the robot's log (adim6_denge.cpp):
//   ">> hareket basladi | x +12 mm, ref +12 mm | psi +0.3, ref +0.0 deg | enk L 5 R 6"
//   ">> hareket BITTI | x +151 mm, ..."          also BIRAKILDI: <why>, RED: <why>, durduruluyor, DURDU
//   "?? TELEFON: hareket reddedildi, <why>"      the robot refused a move the app asked for
const PHASES = { basladi: 'started', BITTI: 'finished', DURDU: 'stopped', BIRAKILDI: 'aborted', RED: 'refused' };

/**
 * Returns read(line) → { phase, distanceCm?, turnedDeg?, reason? } or null. Distances are the robot's own
 * measurement (wheels and gyro) since the move started. The firmware repeats the result of the
 * previous move when a new one is requested; an ending without a start is therefore ignored.
 */
export function createMoveReader() {
  let start = null;
  return (line) => {
    if (/^\?\? TELEFON: hareket reddedildi/.test(line)) return /sinir disi/.test(line) ? { phase: 'refused', reason: 'too-far' } : { phase: 'refused' };
    const m = /^>> hareket (\w+)[^|]*\| x ([+-]?\d+) mm[^|]*\| psi ([+-]?[\d.]+)/.exec(line);
    const phase = m && PHASES[m[1]];
    if (!phase) return null;
    const x = Number(m[2]), psi = Number(m[3]);
    if (phase === 'started') { start = { x, psi }; return { phase }; }
    if (phase === 'refused') return { phase };
    if (!start) return null;
    const event = { phase, distanceCm: (x - start.x) / 10, turnedDeg: psi - start.psi };
    start = null;
    return event;
  };
}
