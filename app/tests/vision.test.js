import test from 'node:test';
import assert from 'node:assert/strict';
import { completeSetup, defaultSetup, realSetup, setupError, setupGeometry, intrinsics } from '../src/vision/setup.js';
import { upFromOrientation } from '../src/vision/gravity.js';
import { createStationCalibrator } from '../src/vision/stationCalibrator.js';
import { markerCornerModel } from '../src/vision/cameraCalibration.js';
import { metricScene } from '../src/vision/metricScene.js';
import { createPresetCamera, presetIntrinsics, projectWorldPoint, upInCamera } from './helpers/camera.js';
import { INITIAL_POSES, MARKERS } from '../src/sim/simConfig.js';
import { toStationFrame, inApproachRegion } from '../src/sim/world.js';
import { createRunRecorder } from '../src/eval/runRecorder.js';
import { evaluateRun } from '../src/eval/evaluateRun.js';
import { markerBits } from '../src/vision/markerDetector.js';

const camera = createPresetCamera('tripod'), station = INITIAL_POSES.station;
function detections(setup, robotX = -0.9, shift = 0) {
  return Object.entries(setup.ids).map(([role, id]) => {
    const { height, forward } = setup.mounts[role];
    const x = role === 'station' ? station.x : robotX, y = role === 'station' ? station.y : -0.3;
    const heading = role === 'station' ? station.heading : 0;
    const size = role === 'station' ? setup.stationSize : MARKERS[role].size;
    return { id, corners: markerCornerModel(size).map((p) => {
      const q = projectWorldPoint(camera, x + (p.x + forward) * Math.cos(heading) - p.y * Math.sin(heading),
        y + (p.x + forward) * Math.sin(heading) + p.y * Math.cos(heading), height);
      return { x: q.x + shift, y: q.y };
    }) };
  });
}

for (const width of [1920, 720]) test(`phone calibration and reassigned roles recover a 1 m move at ${width}px width`, () => {
  const setup = defaultSetup();
  setup.ids = { station: 42, robot: 17 };
  const scale = width / 1920, height = 1080 * scale;
  const transform = (markers) => markers.map((m) => ({ ...m, corners: m.corners.map((p) => ({ x: p.x * scale, y: p.y * scale })) }));
  const calibration = createStationCalibrator({ id: setup.ids.station, size: setup.stationSize, height: setup.mounts.station.height });
  const K = intrinsics(width, height, presetIntrinsics('tripod').fx * scale);
  for (let i = 0; i < 10; i++) calibration.push(transform(detections(setup)), { getIntrinsics: () => K, getUp: () => null, estimateFocal: true });
  assert.equal(calibration.status.state, 'ready', calibration.status.reason);
  const a = metricScene(calibration.status.cal, transform(detections(setup)), setupGeometry(setup));
  const b = metricScene(calibration.status.cal, transform(detections(setup, 0.1)), setupGeometry(setup));
  const moved = Math.hypot(a.robot.u - b.robot.u, a.robot.w - b.robot.w);
  assert.ok(Math.abs(moved - 1) < 0.02, `measured ${moved.toFixed(3)} m`);
  const expected = toStationFrame(station, -0.9, -0.3);
  assert.ok(Math.hypot(a.robot.u - expected.u, a.robot.w - expected.w) < 0.03);
  assert.equal(metricScene(calibration.status.cal, [], setupGeometry(setup)).robot, null);
});

test('the robot marker may be mounted turned; the real one points to the robot’s left', () => {
  const setup = defaultSetup(), c = createStationCalibrator({ id: 0, size: setup.stationSize, height: setup.mounts.station.height });
  for (let i = 0; i < 10; i++) c.push(detections(setup), settings());
  const heading = (turn) => metricScene(c.status.cal, detections(setup), setupGeometry({ ...setup, mounts: { ...setup.mounts, robot: { ...setup.mounts.robot, turn } } })).robot.heading;
  const quarter = heading(-90) - heading(0);
  assert.ok(Math.abs(Math.atan2(Math.sin(quarter), Math.cos(quarter)) + Math.PI / 2) < 1e-6, `${quarter}`);
  assert.equal(realSetup().mounts.robot.turn, -90);
  const old = realSetup(); delete old.mounts.robot.turn; old.mounts.robot.height = 0.2;
  assert.deepEqual([setupError(old), completeSetup(old).mounts.robot], ['', { height: 0.2, forward: 0, turn: -90 }]);
});

const settings = (over = {}) => ({ getIntrinsics: () => presetIntrinsics('tripod'), getUp: () => null, estimateFocal: false, ...over });
const calibrated = () => {
  const setup = defaultSetup(), c = createStationCalibrator({ id: 0, size: setup.stationSize, height: setup.mounts.station.height });
  for (let i = 0; i < 10; i++) c.push(detections(setup), settings());
  assert.equal(c.status.state, 'ready');
  assert.equal(c.status.steady, true);
  return { c, at: (shift) => detections(setup, -0.9, shift) };
};

test('role changes clear all prior samples', () => {
  const { c, at } = calibrated(), setup = defaultSetup();
  c.configure({ id: 42, size: setup.stationSize, height: setup.mounts.station.height });
  assert.equal(c.push(at(0), settings()).state, 'waiting');
  setup.ids.station = 42;
  assert.equal(c.push(detections(setup), settings()).state, 'collecting');
});

test('during a test a bump is ignored, but a phone that really moved is reported', () => {
  const { c, at } = calibrated(), locked = settings({ locked: true }), frozen = c.status.cal;
  for (const shift of [40, 40, 0, 0, 40, 0]) assert.equal(c.push(at(shift), locked).state, 'ready');
  for (let i = 0; i < 4; i++) assert.equal(c.push(at(40), locked).state, 'ready');
  assert.equal(c.push(at(40), locked).state, 'moved');
  assert.equal(c.status.cal, frozen);
  assert.equal(c.push(at(40), settings()).state, 'ready'); // measured again by itself once the test is over
  assert.notEqual(c.status.cal, frozen);
});

test('outside a test the phone can move: it is followed, and is steady again once it rests', () => {
  const { c, at } = calibrated(), first = c.status.cal;
  for (let i = 1; i <= 30; i++) assert.equal(c.push(at(i * 8), settings()).state, 'ready');
  assert.equal(c.status.steady, false);
  for (let i = 0; i < 10; i++) c.push(at(240), settings());
  assert.equal(c.status.steady, true);
  assert.notEqual(c.status.cal, first);
});

test('a phone in a shaking hand is measured, and a failure keeps its reason on screen', () => {
  const setup = defaultSetup(), c = createStationCalibrator({ id: 0, size: setup.stationSize, height: setup.mounts.station.height });
  for (let i = 0; i < 10; i++) c.push(detections(setup, -0.9, 25 * Math.sin(i)), settings());
  assert.equal(c.status.state, 'ready');
  assert.equal(c.status.steady, false);
  c.reset();
  const line = [{ id: 0, corners: [0, 10, 20, 30].map((x) => ({ x, y: 0 })) }];
  for (let i = 0; i < 15; i++) c.push(line, settings());
  assert.equal(c.status.state, 'failed');
  assert.ok(c.status.reason);
});

test('phone setup rejects duplicate IDs, wrong dictionary ranges and invalid physical dimensions', () => {
  const setup = defaultSetup();
  assert.equal(setupError(setup), '');
  assert.match(setupError({ ...setup, ids: { station: 1, robot: 1 } }), /different/);
  assert.match(setupError({ ...setup, ids: { station: 100, robot: 1 } }), /0 to 99/);
  assert.match(setupError({ ...setup, stationSize: 0 }), /positive/);
  assert.match(setupError({ ...setup, focalPx: NaN }), /positive/);
  setup.mounts.robot.height = -1;
  assert.match(setupError(setup), /nonnegative/);
});

test('phone geometry uses the same approach rule as the simulator for matching body depths', () => {
  const geometry = setupGeometry(defaultSetup());
  for (const u of [0, 0.18, 0.3, 0.45, 0.6]) for (const w of [0, 0.2, 0.4]) assert.equal(geometry.inApproachRegion(u, w), inApproachRegion(u, w));
});

function physicalBalance(endReason = 'completed', packets = true) {
  const r = createRunRecorder({ task: { id: 'static-balance' }, startT: 500, commandsAvailable: false, meta: { robot: 'real' } });
  for (let i = 0; i <= 300; i++) {
    const t = 500 + i / 10;
    r.addFrame(t, { u: 1, w: 0, heading: 0, frontGap: 0.5, headingError: 0, inApproach: false });
    if (packets && i % 10 === 0) r.addPacket(t, { tilt: 0.2, battery: 12, charging: false });
  }
  return { ...r.finish(530, endReason), boxOnRobot: true };
}

test('physical runs pass with actual evidence; absent telemetry and camera changes cannot pass', () => {
  assert.equal(evaluateRun(physicalBalance()).status, 'passed');
  assert.notEqual(evaluateRun(physicalBalance('completed', false)).status, 'passed');
  for (const reason of ['camera-source-changed', 'camera-resolution-changed', 'configuration-changed', 'camera-moved']) {
    const result = evaluateRun(physicalBalance(reason));
    assert.equal(result.status, 'inconclusive');
    assert.equal(result.checks.find((c) => c.name === 'Continuous camera setup').status, 'unavailable');
  }
});

test('real detector worker switches dictionaries and detects source pixels with custom IDs', async () => {
  const messages = [];
  globalThis.self = { postMessage: (m) => messages.push(m) };
  try {
    await import('../src/vision/detector.worker.js');
    for (const [family, id] of [['5x5_100', 42], ['6x6_250', 98], ['5x5_100', 17]]) {
      const width = 400, height = 600, cell = 16, bits = markerBits(family, id), n = bits.length + 2;
      const data = new Uint8ClampedArray(width * height * 4).fill(255);
      for (let y = 0; y < n; y++) for (let x = 0; x < n; x++) {
        if (y > 0 && x > 0 && y < n - 1 && x < n - 1 && bits[y - 1][x - 1]) continue;
        for (let dy = 0; dy < cell; dy++) for (let dx = 0; dx < cell; dx++) {
          const i = ((100 + y * cell + dy) * width + 100 + x * cell + dx) * 4;
          data[i] = data[i + 1] = data[i + 2] = 0;
        }
      }
      self.onmessage({ data: { image: { width, height, data }, family, minPerimeterFraction: 0.03, t: 123, seq: messages.length + 1 } });
      assert.deepEqual(messages.at(-1).markers.map((m) => m.id), [id]);
      assert.equal(messages.at(-1).t, 123);
    }
  } finally { delete globalThis.self; }
});

test('missing glove data is reported as not checked and does not block a pass', () => {
  const make = (id) => createRunRecorder({ task: { id }, startT: 0, commandsAvailable: false });
  for (const operator of [undefined, false, true]) {
    const docking = make('charging');
    for (let i = 0; i <= 100; i++) {
      const t = i / 10;
      docking.addFrame(t, { u: 0.3, w: 0, heading: Math.PI, frontGap: t < 3 ? 0.1 : 0, headingError: 0, inApproach: true }, operator);
      if (i % 10 === 0) docking.addPacket(t, { tilt: 0.2, battery: 12, charging: t >= 4 });
    }
    const result = evaluateRun({ ...docking.finish(10, 'completed'), boxOnRobot: true });
    assert.equal(result.checks.find((c) => c.name === 'Autonomous docking').status, { undefined: 'skipped', false: 'passed', true: 'failed' }[operator]);
    assert.equal(result.status, operator ? 'failed' : 'passed');
  }
});

test('the phone orientation sensor gives the up direction in the camera image', () => {
  const near = (a, b) => a.forEach((v, i) => assert.ok(Math.abs(v - b[i]) < 1e-9, `${a} vs ${b}`));
  near(upFromOrientation(0, 0, 0), [0, 0, -1]); // flat on its back, camera facing the floor
  near(upFromOrientation(90, 0, 0), [0, -1, 0]); // upright portrait: up is image-up
  near(upFromOrientation(0, -90, 90), [0, -1, 0]); // upright, turned left into landscape
  near(upFromOrientation(0, 90, 270), [0, -1, 0]); // upright, turned right into landscape
  const s = Math.SQRT1_2;
  near(upFromOrientation(45, 0, 0), [0, -s, -s]); // portrait, tilted 45° down
});

test('the tilt sensor improves the calibration, and one that contradicts the image is ignored', () => {
  const calibrate = (up) => {
    const setup = defaultSetup(), c = createStationCalibrator({ id: setup.ids.station, size: setup.stationSize, height: setup.mounts.station.height });
    for (let i = 0; i < 10; i++) c.push(detections(setup), { getIntrinsics: () => presetIntrinsics('tripod'), getUp: () => up, estimateFocal: false });
    return c.status;
  };
  const good = calibrate(upInCamera(camera)), wrong = calibrate([1, 0, 0]);
  assert.equal(good.usedGravity, true);
  assert.ok(Math.abs(good.cal.cameraHeight - 1.75) < 0.01);
  assert.equal(wrong.usedGravity, false);
  assert.ok(Math.abs(wrong.cal.cameraHeight - 1.75) < 0.01);
});
