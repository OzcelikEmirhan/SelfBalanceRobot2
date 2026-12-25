import test from 'node:test';
import assert from 'node:assert/strict';
import { createMoveReader } from '../src/robot/moveLog.js';

test('a move is read from the firmware log, measured from where it started', () => {
  const read = createMoveReader();
  // The firmware repeats the previous result when a new move is requested: ignored.
  assert.equal(read('>> hareket BITTI | x +151 mm, ref +150 mm | psi +0.3, ref +0.0 deg | enk L 5 R 6'), null);
  assert.equal(read('>> hareket istegi +0.15 m'), null);
  assert.equal(read('>> TELEFON: ILERI 15 cm'), null);
  assert.deepEqual(read('>> hareket basladi | x +20 mm, ref +12 mm | psi -1.5, ref +0.0 deg | enk L 5 R 6'), { phase: 'started' });
  assert.equal(read('>> hareket durduruluyor | x +60 mm, ref +70 mm | psi -1.0, ref +0.0 deg | enk L 5 R 6'), null);
  assert.deepEqual(read('>> hareket DURDU | x +100 mm, ref +112 mm | psi +0.5, ref +0.0 deg | enk L 5 R 6'), { phase: 'stopped', distanceCm: 8, turnedDeg: 2 });
  read('>> hareket basladi | x +0 mm, ref +0 mm | psi +0.0, ref +0.0 deg | enk L 5 R 6');
  assert.equal(read('>> hareket BIRAKILDI: teker saymiyor ya da konum hatasi buyuk | x -30 mm, ref -90 mm | psi +0.0, ref +0.0 deg | enk L 5 R 6').phase, 'aborted');
  assert.deepEqual(read('>> hareket RED: once denge (B) | x +0 mm, ref +0 mm | psi +0.0, ref +0.0 deg | enk L 5 R 6'), { phase: 'refused' });
  assert.deepEqual(read('?? TELEFON: hareket reddedildi, GERI 100 sinir disi'), { phase: 'refused', reason: 'too-far' });
  assert.deepEqual(read("?? TELEFON: hareket reddedildi, acil stop acik ('birak')"), { phase: 'refused' });
});
