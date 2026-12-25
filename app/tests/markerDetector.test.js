import test from 'node:test';
import assert from 'node:assert/strict';
import { createMarkerDetector, markerBits } from '../src/vision/markerDetector.js';
import { realSetup, setupError } from '../src/vision/setup.js';

let seed = 5;
const random = () => (seed = (seed * 16807) % 2147483647) / 2147483647;

/** Markers printed on white paper lying on a cluttered mid-grey floor, 4×4 supersampled, with sensor noise. */
function scene(markers, { family = 'legacy', width = 640, height = 480, clutter = 60, noise = 3 } = {}) {
  const grey = new Float32Array(width * height).fill(130);
  for (let k = 0; k < clutter; k++) {
    const x0 = Math.floor(random() * width), y0 = Math.floor(random() * height), w = 4 + random() * 60, h = 4 + random() * 60, v = random() * 255;
    for (let y = y0; y < Math.min(height, y0 + h); y++) for (let x = x0; x < Math.min(width, x0 + w); x++) grey[y * width + x] = v;
  }
  for (const { id, x, y, side, turn = 0, squash = 1 } of markers) {
    const bits = markerBits(family, id), cells = bits.length + 2, reach = side * 1.2;
    for (let py = Math.floor(y - reach); py < y + reach; py++) for (let px = Math.floor(x - reach); px < x + reach; px++) {
      let sum = 0;
      for (let s = 0; s < 16; s++) {
        const dx = px + ((s % 4) + 0.5) / 4 - x, dy = (py + (Math.floor(s / 4) + 0.5) / 4 - y) / squash;
        const col = Math.floor(((dx * Math.cos(turn) + dy * Math.sin(turn)) / side + 0.5) * cells), row = Math.floor(((-dx * Math.sin(turn) + dy * Math.cos(turn)) / side + 0.5) * cells);
        if (row < -1.5 || col < -1.5 || row > cells + 0.5 || col > cells + 0.5) sum += grey[py * width + px];
        else sum += bits[row - 1]?.[col - 1] || row < 0 || col < 0 || row >= cells || col >= cells ? 225 : 35;
      }
      grey[py * width + px] = sum / 16;
    }
  }
  const data = new Uint8ClampedArray(width * height * 4);
  grey.forEach((v, i) => { const n = v + (random() + random() + random() - 1.5) * 2 * noise; data[i * 4] = data[i * 4 + 1] = data[i * 4 + 2] = n; data[i * 4 + 3] = 255; });
  return { width, height, data };
}
const near = (m, { x, y }) => Math.hypot(m.corners.reduce((s, p) => s + p.x, 0) / 4 - x, m.corners.reduce((s, p) => s + p.y, 0) / 4 - y) < 1.5;

for (const [family, side] of [['legacy', 14], ['5x5_100', 14], ['6x6_250', 17]]) test(`distant ${family} markers, ${side} px across, are read in any orientation`, () => {
  const detector = createMarkerDetector(family);
  let read = 0, shown = 0;
  for (let turn = 0.05; turn < 6.2; turn += 0.3) {
    const a = { id: 1, x: 200.3, y: 150.6, side, turn }, b = { id: 2, x: 420.7, y: 300.2, side, turn: turn + 1 };
    const found = detector.detect(scene([a, b], { family }));
    for (const m of [a, b]) { shown++; if (found.some((f) => f.id === m.id && near(f, m))) read++; }
  }
  assert.ok(read >= 0.9 * shown, `${read} of ${shown} read`);
});

test('markers seen at a slant are read', () => {
  const m = { id: 1, x: 300, y: 200, side: 30, turn: 0.4, squash: 0.55 };
  assert.ok(createMarkerDetector('legacy').detect(scene([m])).some((f) => f.id === 1 && near(f, m)));
});

test('corners start at the marker’s own top left', () => {
  const [m] = createMarkerDetector('legacy').detect(scene([{ id: 1, x: 300, y: 200, side: 60, turn: Math.PI / 2 }], { clutter: 0 }));
  [[330, 170], [330, 230], [270, 230], [270, 170]].forEach(([x, y], i) => assert.ok(Math.hypot(m.corners[i].x - x, m.corners[i].y - y) < 0.5, JSON.stringify(m.corners)));
});

test('clutter without markers gives no reading of the markers in use', () => {
  const detector = createMarkerDetector('legacy', { wanted: [1, 2] });
  for (let i = 0; i < 25; i++) assert.deepEqual(detector.detect(scene([], { clutter: 400 })).filter((m) => [1, 2].includes(m.id)), []);
});

test('tracking follows a moving marker, survives a jump and notices when one is gone', () => {
  const detector = createMarkerDetector('legacy', { wanted: [1, 2] }), fixed = { id: 1, x: 100, y: 100, side: 24 };
  const see = (x, y) => detector.detect(scene([fixed, { id: 2, x, y, side: 24, turn: 0.3 }]));
  for (let i = 0; i < 15; i++) { const at = { x: 200 + i * 12, y: 300 }; assert.ok(see(at.x, at.y).some((m) => m.id === 2 && near(m, at)), `step ${i}`); }
  assert.ok(see(560, 80).some((m) => m.id === 2 && near(m, { x: 560, y: 80 })));
  assert.deepEqual(detector.detect(scene([fixed])).map((m) => m.id), [1]);
});

test('the printed markers of the real robot and station are the defaults and are read in any orientation', () => {
  const setup = realSetup();
  assert.equal(setupError(setup), '');
  assert.deepEqual([setup.family, setup.ids, setup.stationSize], ['legacy', { station: 1, robot: 0 }, 0.033]);
  const detector = createMarkerDetector(setup.family, { wanted: Object.values(setup.ids) });
  for (let turn = 0.05; turn < 6.2; turn += 0.5) {
    const a = { id: 1, x: 200, y: 150, side: 24, turn }, b = { id: 0, x: 420, y: 300, side: 24, turn: turn + 1 };
    const found = detector.detect(scene([a, b]));
    for (const m of [a, b]) assert.ok(found.some((f) => f.id === m.id && near(f, m)), `marker ${m.id} at turn ${turn.toFixed(2)}`);
  }
});
