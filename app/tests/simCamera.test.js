import test from 'node:test';
import assert from 'node:assert/strict';
import { drawSimCamera, SIM_CAMERA, SIM_CAMERA_UP } from '../src/sim/drawCamera.js';
import { INITIAL_POSES, ROBOT } from '../src/sim/simConfig.js';
import { toStationFrame, wrapAngle } from '../src/sim/world.js';
import { createMarkerDetector } from '../src/vision/markerDetector.js';
import { createStationCalibrator } from '../src/vision/stationCalibrator.js';
import { metricScene } from '../src/vision/metricScene.js';
import { defaultSetup, intrinsics, setupGeometry } from '../src/vision/setup.js';

/** Just enough of a 2D canvas to rasterise filled rectangles, 4×4 supersampled. */
function createRaster(width, height) {
  const data = new Uint8ClampedArray(width * height * 4).fill(255), stack = [];
  let m = [1, 0, 0, 1, 0, 0];
  const mul = (a, b, c, d, e, f) => { const [A, B, C, D, E, F] = m; m = [A * a + C * b, B * a + D * b, A * c + C * d, B * c + D * d, A * e + C * f + E, B * e + D * f + F]; };
  return {
    data, width, height, fillStyle: '#000',
    save() { stack.push([...m]); }, restore() { m = stack.pop(); },
    translate(x, y) { mul(1, 0, 0, 1, x, y); }, scale(x, y) { mul(x, 0, 0, y, 0, 0); },
    rotate(a) { mul(Math.cos(a), Math.sin(a), -Math.sin(a), Math.cos(a), 0, 0); },
    beginPath() {}, moveTo() {}, arc() {}, fill() {},
    fillRect(x, y, w, h) {
      const [a, b, c, d, e, f] = m, det = a * d - b * c;
      const px = [[x, y], [x + w, y], [x, y + h], [x + w, y + h]].map(([u, v]) => [a * u + c * v + e, b * u + d * v + f]);
      const range = (k, max) => [Math.max(0, Math.floor(Math.min(...px.map((p) => p[k])))), Math.min(max, Math.ceil(Math.max(...px.map((p) => p[k]))))];
      const [x0, x1] = range(0, width), [y0, y1] = range(1, height);
      const hex = this.fillStyle.length === 4 ? this.fillStyle.replace(/[^#]/g, '$&$&') : this.fillStyle, rgb = [1, 3, 5].map((i) => parseInt(hex.slice(i, i + 2), 16));
      for (let j = y0; j < y1; j++) for (let i = x0; i < x1; i++) {
        let cover = 0;
        for (let s = 0; s < 16; s++) {
          const dx = i + ((s % 4) + 0.5) / 4 - e, dy = j + (Math.floor(s / 4) + 0.5) / 4 - f, u = (d * dx - c * dy) / det, v = (a * dy - b * dx) / det;
          if (u >= x && u < x + w && v >= y && v < y + h) cover += 1 / 16;
        }
        if (cover) for (let k = 0; k < 3; k++) data[(j * width + i) * 4 + k] = Math.round(data[(j * width + i) * 4 + k] * (1 - cover) + rgb[k] * cover);
      }
    },
  };
}

test('drawn camera image → detection → calibration → metres agrees with the simulated robot', () => {
  const setup = { ...defaultSetup(), estimateFocal: false, focalPx: SIM_CAMERA.focalPx }, station = INITIAL_POSES.station;
  const detector = createMarkerDetector(setup.family, { wanted: Object.values(setup.ids) });
  const calibrator = createStationCalibrator({ id: setup.ids.station, size: setup.stationSize, height: setup.mounts.station.height });
  const reach = ROBOT.body.depth / 2 + ROBOT.medicine.gap + ROBOT.medicine.depth / 2;
  for (const [x, y, heading] of [[-0.9, -0.3, 0], [0.1, -0.3, 0], [0.4, 0.55, 0.3], [-1.2, 0.9, 2.2], [1.2, -0.9, -1.8], [0.9, 0.55, 0]]) {
    const image = createRaster(SIM_CAMERA.width, SIM_CAMERA.height);
    drawSimCamera(image, { station, charging: false, robot: { x, y, heading }, box: { x: x + reach * Math.cos(heading), y: y + reach * Math.sin(heading), heading } });
    const markers = detector.detect(image);
    assert.deepEqual(markers.map((m) => m.id).sort(), [0, 1], `markers at ${x}, ${y}`);
    while (calibrator.status.state !== 'ready') {
      calibrator.push(markers, { getIntrinsics: () => intrinsics(image.width, image.height, setup.focalPx), getUp: () => SIM_CAMERA_UP, estimateFocal: false });
      assert.notEqual(calibrator.status.state, 'failed', calibrator.status.reason);
    }
    assert.ok(Math.abs(calibrator.status.cal.cameraHeight - SIM_CAMERA.heightM) < 0.05);
    const { robot } = metricScene(calibrator.status.cal, markers, setupGeometry(setup)), truth = toStationFrame(station, x, y);
    assert.ok(Math.hypot(robot.u - truth.u, robot.w - truth.w) < 0.03, `position error ${Math.hypot(robot.u - truth.u, robot.w - truth.w)} m at ${x}, ${y}`);
    assert.ok(Math.abs(wrapAngle(robot.heading - (heading - station.heading))) < 0.04);
  }
});

test('a hand-held phone looking straight down at the markers is measured from its pixels', () => {
  const setup = defaultSetup(), station = INITIAL_POSES.station; // focal length unknown, as on a real phone
  const detector = createMarkerDetector(setup.family, { wanted: Object.values(setup.ids) });
  const calibrator = createStationCalibrator({ id: setup.ids.station, size: setup.stationSize, height: setup.mounts.station.height });
  const settings = { getIntrinsics: () => intrinsics(SIM_CAMERA.width, SIM_CAMERA.height, setup.focalPx), getUp: () => null, estimateFocal: true };
  const see = (x, i) => {
    const image = createRaster(SIM_CAMERA.width, SIM_CAMERA.height);
    image.translate(9 * Math.sin(i * 1.3), 7 * Math.cos(i * 0.9)); // shaking hand
    drawSimCamera(image, { station, charging: false, robot: { x, y: -0.3, heading: 0 }, box: { x: x + 0.2, y: -0.3, heading: 0 } });
    return detector.detect(image);
  };
  for (let i = 0; i < 10; i++) calibrator.push(see(-0.9, i), settings);
  assert.equal(calibrator.status.state, 'ready', calibrator.status.reason);
  const at = (x) => metricScene(calibrator.status.cal, see(x, 0), setupGeometry(setup)).robot, a = at(-0.9), b = at(0.1);
  const moved = Math.hypot(a.u - b.u, a.w - b.w);
  assert.ok(Math.abs(moved - 1) < 0.05, `measured ${moved.toFixed(3)} m`);
});
