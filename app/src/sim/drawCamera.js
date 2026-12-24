// The simulated phone camera: a plain 2D drawing of the arena seen from straight above. Seen from
// there, anything level only changes size with its height, so this is an exact camera image. The
// app detects the drawn markers from the pixels, as it does with real video.
import { ARENA, MARKERS, MARKER_FAMILY, MARKER_MOUNTS, ROBOT, STATION } from './simConfig.js';
import { APPROACH_RADIUS } from './world.js';
import { markerBits } from '../vision/markerDetector.js';

export const SIM_CAMERA = { width: 1280, height: 720, focalPx: 700, heightM: 2.6 };
export const SIM_CAMERA_UP = [0, 0, -1]; // looking straight down

/** World point (metres) at height h → image pixels. */
export function simProject(x, y, h) {
  const k = SIM_CAMERA.focalPx / (SIM_CAMERA.heightM - h);
  return { x: SIM_CAMERA.width / 2 + k * x, y: SIM_CAMERA.height / 2 - k * y, k };
}

/** Draw in an object's own metres: x forward, y to its RIGHT (canvas y points down). */
function at(ctx, pose, h, draw) {
  const p = simProject(pose.x, pose.y, h);
  ctx.save();
  ctx.translate(p.x, p.y);
  ctx.rotate(-pose.heading);
  ctx.scale(p.k, p.k);
  draw();
  ctx.restore();
}

function box(ctx, colour, x, y, length, width) {
  ctx.fillStyle = colour;
  ctx.fillRect(x - length / 2, y - width / 2, length, width);
}

function marker(ctx, role, x) {
  const { id, size } = MARKERS[role], bits = markerBits(MARKER_FAMILY, id), cell = size / (bits.length + 2);
  box(ctx, '#fff', x, 0, size + 2 * cell, size + 2 * cell);
  box(ctx, '#000', x, 0, size, size);
  ctx.fillStyle = '#fff';
  bits.forEach((row, r) => row.forEach((bit, c) => {
    // Slight overlap hides antialiasing seams between neighbouring white cells.
    if (bit) ctx.fillRect(x - size / 2 + (c + 1) * cell, -size / 2 + (r + 1) * cell, cell * 1.02, cell * 1.02);
  }));
}

export function drawSimCamera(ctx, world) {
  ctx.fillStyle = '#94a3b8';
  ctx.fillRect(0, 0, SIM_CAMERA.width, SIM_CAMERA.height);
  at(ctx, { x: 0, y: 0, heading: 0 }, 0, () => {
    box(ctx, '#e2e8f0', 0, 0, ARENA.width, ARENA.depth);
    ctx.fillStyle = '#d5dde8';
    for (let x = -ARENA.width / 2 + 0.5; x < ARENA.width / 2; x += 0.5) ctx.fillRect(x, -ARENA.depth / 2, 0.006, ARENA.depth);
    for (let y = -ARENA.depth / 2 + 0.5; y < ARENA.depth / 2; y += 0.5) ctx.fillRect(-ARENA.width / 2, y, ARENA.width, 0.006);
  });

  const { station, robot } = world;
  at(ctx, station, 0, () => { // 90° approach region (§4.3)
    ctx.fillStyle = '#fde68a';
    ctx.beginPath();
    ctx.moveTo(0, 0);
    ctx.arc(0, 0, APPROACH_RADIUS, -Math.PI / 4, Math.PI / 4);
    ctx.fill();
  });
  at(ctx, station, STATION.height, () => box(ctx, world.charging ? '#22c55e' : '#64748b', 0, 0, STATION.depth, STATION.width));
  at(ctx, station, MARKER_MOUNTS.station.height, () => {
    box(ctx, '#334155', MARKER_MOUNTS.station.forward, 0, STATION.tower.depth, STATION.width);
    marker(ctx, 'station', MARKER_MOUNTS.station.forward);
  });
  at(ctx, robot, ROBOT.wheelRadius, () => { for (const side of [-1, 1]) box(ctx, '#ca8a04', 0, (side * ROBOT.track) / 2, 2 * ROBOT.wheelRadius, ROBOT.wheelWidth); });
  const { depth, width, height, liftFromFloor } = ROBOT.medicine;
  at(ctx, world.box, world.boxDropped ? height : liftFromFloor + height, () => {
    box(ctx, '#ffffff', 0, 0, depth, width);
    box(ctx, '#dc2626', 0, 0, depth * 0.6, width * 0.18); // red cross
    box(ctx, '#dc2626', 0, 0, depth * 0.18, width * 0.6);
  });
  at(ctx, robot, MARKER_MOUNTS.robot.height, () => {
    box(ctx, '#10b981', 0, 0, ROBOT.body.depth, ROBOT.body.width);
    marker(ctx, 'robot', 0);
  });
}
