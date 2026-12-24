// A pinhole camera at typical phone positions, for checking the calibration against known geometry.
// World: x east, y north, h up (metres). Camera: x right, y down, z forward.
export const IMAGE = { width: 1920, height: 1080 };
export const CAMERA_PRESETS = {
  tripod: { position: [0, -1.75, 1.75], target: [0, 0.05, 0], fov: 50 },
  corner: { position: [-1.75, -1.45, 1.7], target: [0.1, 0.05, 0], fov: 50 },
  overhead: { position: [0, 0, 2.6], target: [0, 0, 0], fov: 60, up: [0, 1, 0] },
};

const cross = (a, b) => [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]];
const dot = (a, b) => a.reduce((s, v, i) => s + v * b[i], 0);
const unit = (a) => a.map((v) => v / Math.hypot(...a));

export function createPresetCamera(name) {
  const { position, target, up = [0, 0, 1] } = CAMERA_PRESETS[name];
  const forward = unit(target.map((v, i) => v - position[i])), right = unit(cross(forward, up)), down = cross(forward, right);
  return { position, axes: [right, down, forward], K: presetIntrinsics(name) };
}
export function presetIntrinsics(name) {
  const f = IMAGE.height / 2 / Math.tan((CAMERA_PRESETS[name].fov * Math.PI) / 360);
  return { fx: f, fy: f, cx: IMAGE.width / 2, cy: IMAGE.height / 2 };
}
export function projectWorldPoint({ position, axes, K }, x, y, h) {
  const d = [x, y, h].map((v, i) => v - position[i]), [cx, cy, cz] = axes.map((axis) => dot(axis, d));
  return { x: K.cx + (K.fx * cx) / cz, y: K.cy + (K.fy * cy) / cz };
}
export const upInCamera = ({ axes }) => axes.map((axis) => axis[2]);
