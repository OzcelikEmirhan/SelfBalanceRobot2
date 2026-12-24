import test from 'node:test';
import assert from 'node:assert/strict';
import { createGloveDisplay, gloveFromLog } from '../src/robot/gloveLog.js';

const status = (glove) => `# iletisim: WebSocket istemci 1 | eldiven ${glove} | bos yigin 197520 B`;

test('every glove command the firmware logs is recognised', () => {
  for (const [name, command] of [['DUR', 'stop'], ['ILERI', 'forward'], ['GERI', 'backward'], ['SOL', 'left'], ['SAG', 'right']]) {
    assert.deepEqual(gloveFromLog([`>> ELDIVEN: ${name}`]), { command, locked: false });
    assert.deepEqual(gloveFromLog([status(`bagli, 12 paket, ham komut ${name}`)]), { command, locked: false });
  }
});

test('the newest mention wins, and a locked glove is reported as locked', () => {
  assert.equal(gloveFromLog(['>> ELDIVEN: ILERI', '>> ELDIVEN: DUR', '>> hazir']).command, 'stop');
  assert.deepEqual(gloveFromLog(['>> ELDIVEN: DUR', status('bagli, 9 paket, ham komut SOL (kilitli: once DUR)')]), { command: 'left', locked: true });
});

test('other lines, a missing glove and unknown commands give nothing', () => {
  assert.equal(gloveFromLog([]), null);
  assert.equal(gloveFromLog(['>> Eldiven baglandi', '>> ELDIVEN: ?', status('yok, 0 paket, ham komut DUR'), '10050 B +26.12 -0.0']), null);
});

test('the display changes at most once a second and always ends on the newest command', (t) => {
  t.mock.timers.enable({ apis: ['setTimeout'] });
  const shown = [], display = createGloveDisplay((g) => shown.push(g.command));
  const push = (command) => display.push({ command, locked: false });
  push('forward'); // at once
  push('left'); push('right'); push('stop');
  assert.deepEqual(shown, ['forward']);
  t.mock.timers.tick(1000);
  assert.deepEqual(shown, ['forward', 'stop']);
  t.mock.timers.tick(5000);
  push('stop');
  push('left');
  assert.deepEqual(shown, ['forward', 'stop', 'left']);
});
