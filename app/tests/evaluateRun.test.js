import test from 'node:test';
import assert from 'node:assert/strict';
import { createWorld, stepWorld, requestTurn, telemetryPacket, dockGeometry, toStationFrame, inApproachRegion, wrapAngle } from '../src/sim/world.js';
import { INITIAL_POSES } from '../src/sim/simConfig.js';
import { createRunRecorder } from '../src/eval/runRecorder.js';
import { evaluateRun } from '../src/eval/evaluateRun.js';

const station = INITIAL_POSES.station;
let seed = 1;
const noise = (amp) => { seed = (seed * 16807) % 2147483647; return ((seed / 2147483647) * 2 - 1) * amp; };

/** What the calibrated camera would report for the current world (±1 cm, ±0.4° noise). */
function observe(world) {
  const r = world.robot, s = toStationFrame(world.station, r.x, r.y), g = dockGeometry(world);
  const u = s.u + noise(0.01), w = s.w + noise(0.01);
  return { u, w, heading: wrapAngle(r.heading - world.station.heading + noise(0.007)), frontGap: g.frontGap + noise(0.01), headingError: g.headingError, inApproach: inApproachRegion(u, w) };
}

/**
 * Run a script against the physics and record it like the app does.
 * steps: [{ drive, s }] holds a drive value for s seconds; { turn: 'left' } turns 90° and waits for it;
 * { cmd } only logs an operator command. Every drive/turn step logs its command too.
 */
function run(taskId, steps, { pose = INITIAL_POSES.robot, direction, dropLinkAt = null, boxOnRobot = true, untilAutoEnd = true } = {}) {
  const world = createWorld({ robot: pose, station });
  const rec = createRunRecorder({ task: { id: taskId, direction }, startT: 0 });
  const dt = 1 / 120;
  let nextFrame = 0, nextPacket = 0, ended = null;
  const tick = (drive) => {
    stepWorld(world, drive, dt);
    const operator = drive !== 0 || world.robot.turnTarget !== null;
    const t = world.time;
    if (t >= nextFrame) {
      nextFrame += 0.1;
      rec.addFrame(t, observe(world), operator);
    }
    if (t >= nextPacket) { nextPacket += 1; if (dropLinkAt === null || t < dropLinkAt || t > dropLinkAt + 3) rec.addPacket(t, telemetryPacket(world)); }
    if (untilAutoEnd && !ended) ended = rec.autoEnd(t);
  };
  for (const step of steps) {
    if (ended) break;
    if (step.cmd) { rec.addCommand(world.time, step.cmd); continue; }
    if (step.turn) {
      rec.addCommand(world.time, step.turn);
      requestTurn(world, step.turn);
      while (world.robot.turnTarget !== null && !ended) tick(0);
      continue;
    }
    if (step.drive) rec.addCommand(world.time, step.drive > 0 ? 'forward' : 'backward');
    const until = world.time + step.s;
    while (world.time < until && !ended) tick(step.drive ?? 0);
  }
  return { record: { ...rec.finish(world.time, ended ?? 'user', 'test'), boxOnRobot }, ended };
}

const byName = (result, name) => result.checks.find((c) => c.name === name);

test('static balance: 30 s in place passes and ends itself at 30 s', () => {
  const { record, ended } = run('static-balance', [{ s: 40 }]);
  const r = evaluateRun(record);
  assert.equal(ended, 'completed');
  assert.ok(Math.abs(record.durationS - 30) < 0.05);
  assert.equal(r.status, 'passed', JSON.stringify(r.checks));
});

test('a camera frame captured just before Start test is not part of the run', () => {
  const rec = createRunRecorder({ task: { id: 'integrated' }, startT: 100 });
  const still = observe(createWorld({ robot: { x: station.x - 1.45, y: station.y - 0.3, heading: 0 }, station }));
  for (let t = 99.989; t < 107; t += 0.1) rec.addFrame(t, still);
  const record = { ...rec.finish(107, 'user', 'test'), boxOnRobot: true };
  assert.ok(record.frames[0].t >= 0);
  assert.equal(byName(evaluateRun(record), 'Initial 5 s balance').status, 'passed');
});

test('a fall or an emergency stop the robot reports fails Balance even when the tilt looks fine', () => {
  for (const [state, wording] of [['fallen', /reported that it fell at 12\.\d s/], ['emergency-stop', /emergency stop at 12\.\d s/]]) {
    const { record } = run('static-balance', [{ s: 40 }]);
    record.packets = record.packets.map((p, i) => ({ ...p, state: i === 12 ? state : 'balancing' })); // one packet, about 12 s in
    const balance = byName(evaluateRun(record), 'Balance');
    assert.equal(balance.status, 'failed');
    assert.match(balance.detail, wording);
  }
  const { record } = run('static-balance', [{ s: 40 }]);
  record.packets = record.packets.map((p) => ({ ...p, state: 'balancing' }));
  assert.equal(byName(evaluateRun(record), 'Balance').status, 'passed');
});

test('static balance: ending at 20 s fails the duration check; driving away fails "stayed in place"', () => {
  assert.equal(byName(evaluateRun(run('static-balance', [{ s: 20 }], { untilAutoEnd: false }).record), 'Duration').status, 'failed');
  const moved = evaluateRun(run('static-balance', [{ s: 5 }, { drive: 1, s: 1 }, { s: 30 }]).record);
  assert.equal(byName(moved, 'Stayed in place').status, 'failed');
});

test('missing packets do not decide a test; a long silence is only mentioned', () => {
  const r = evaluateRun(run('static-balance', [{ s: 40 }], { dropLinkAt: 10 }).record);
  assert.equal(r.status, 'passed', JSON.stringify(r.checks));
  assert.ok(!r.checks.some((c) => /telemetry|packet/i.test(c.name + c.detail)));
  assert.match(byName(r, 'Balance').detail, /No robot data for \d/);
});

// Start inside the approach region, facing the station's contact face.
const approachPose = { x: station.x - 0.43, y: station.y, heading: 0 };

test('charging: docking with no operator input, charging within 5 s passes', () => {
  // Stand-in for the robot's own docking controller: driving here is NOT logged as a command.
  const world = createWorld({ robot: approachPose, station });
  const rec = createRunRecorder({ task: { id: 'charging' }, startT: 0 });
  let nextFrame = 0, nextPacket = 0, ended = null;
  while (!ended && world.time < 15) {
    stepWorld(world, world.time < 2 && !world.robot.blocked ? 1 : 0, 1 / 120);
    if (world.time >= nextFrame) { nextFrame += 0.1; rec.addFrame(world.time, observe(world), false); }
    if (world.time >= nextPacket) { nextPacket += 1; rec.addPacket(world.time, telemetryPacket(world)); }
    ended = rec.autoEnd(world.time);
  }
  const r = evaluateRun({ ...rec.finish(world.time, ended ?? 'user', 'test'), boxOnRobot: true });
  assert.equal(ended, 'completed');
  assert.equal(r.status, 'passed', JSON.stringify(r.checks));
  assert.ok(r.metrics.chargingDelayS <= 5);
});

test('charging: driving the robot in by hand fails the autonomy check', () => {
  const { record } = run('charging', [{ drive: 1, s: 1.5 }, { s: 6 }], { pose: approachPose });
  const r = evaluateRun(record);
  assert.equal(byName(r, 'Docking').status, 'passed');
  assert.equal(byName(r, 'Autonomous docking').status, 'failed');
  assert.equal(r.status, 'failed');
});

test('a dropped medicine box fails the run', () => {
  const r = evaluateRun(run('static-balance', [{ s: 40 }], { boxOnRobot: false }).record);
  assert.equal(byName(r, 'Medicine box retained').status, 'failed');
  assert.equal(r.status, 'failed');
  const unanswered = { ...run('static-balance', [{ s: 40 }]).record, boxOnRobot: undefined };
  assert.equal(evaluateRun(unanswered).status, 'inconclusive');
});

test('integrated: wait 5 s, ~1 m with a turn, wait 5 s, then approach and dock (here by hand)', () => {
  // From (0.12, 0.25): forward ~0.55 m east, turn left, forward ~0.25 m north, wait 5 s, then drive into the dock.
  const pose = { x: station.x - 1.45, y: station.y - 0.3, heading: 0 };
  const { record } = run('integrated', [
    { s: 5.5 }, { drive: 1, s: 1.9 }, { s: 1 }, { turn: 'left' }, { drive: 1, s: 0.95 }, { s: 1 }, { turn: 'right' }, { s: 6 },
    { drive: 1, s: 4 }, { s: 6 },
  ], { pose });
  const r = evaluateRun(record);
  for (const name of ['Initial 5 s balance', 'Delivery leg', 'Changed direction', '5 s wait at delivery point', 'Reached approach region', 'Docking', 'Charging start'])
    assert.equal(byName(r, name)?.status, 'passed', `${name}: ${JSON.stringify(byName(r, name))} ${JSON.stringify(r.metrics)}`);
  // The forward command was issued before the approach region, but its latched drive carried the
  // robot into the dock: still human guidance.
  assert.equal(byName(r, 'Autonomous docking').status, 'failed');
});

// --- End to end through the simulator controller (autonomous docking, operator lockout) -------
import { createSimController } from '../src/sim/simController.js';

/** Record a run through the controller. Script steps: { press }, { release }, { wait }, { act }. */
function runController(taskId, script, { setup = () => {}, rngSeed = 7, limit = 120 } = {}) {
  let s = rngSeed;
  const c = createSimController({ rng: () => { s = (s * 16807) % 2147483647; return s / 2147483647; } });
  setup(c);
  const rec = createRunRecorder({ task: { id: taskId }, startT: c.world.time });
  c.subscribe((name, meta) => rec.addCommand(c.world.time, name, meta.ignored));
  let nextFrame = c.world.time, nextPacket = c.world.time, ended = null;
  const tick = () => {
    c.step(1 / 120);
    const t = c.world.time;
    if (t >= nextFrame) { nextFrame += 0.1; rec.addFrame(t, observe(c.world), c.operatorActive()); }
    if (t >= nextPacket) { nextPacket += 1; rec.addPacket(t, telemetryPacket(c.world)); }
    ended ??= rec.autoEnd(t);
  };
  for (const step of script) {
    if (ended) break;
    if (step.press) c.command(step.press, true);
    if (step.release) c.command(step.release, false);
    if (step.act) c[step.act]();
    const until = c.world.time + (step.wait ?? 0);
    while (c.world.time < until && !ended) tick();
  }
  while (!ended && c.world.time < limit) tick(); // let the robot finish on its own
  return { record: { ...rec.finish(c.world.time, ended ?? 'user', 'test'), boxOnRobot: true }, ended, controller: c };
}

test('charging: placed in the approach region, the robot docks itself and the run passes', () => {
  const { record, ended } = runController('charging', [], { setup: (c) => { c.placeInApproachRegion(); c.step(1 / 120); } });
  const r = evaluateRun(record);
  assert.equal(ended, 'completed');
  assert.equal(r.status, 'passed', JSON.stringify(r.checks.filter((x) => x.status !== 'passed')));
});

test('charging: pressing keys while it docks is logged as ignored and still passes', () => {
  const { record } = runController('charging', [{ wait: 1 }, { press: 'backward', wait: 0.5 }, { release: 'backward' }, { press: 'left' }],
    { setup: (c) => { c.placeInApproachRegion(); c.step(1 / 120); } });
  assert.ok(record.commands.length === 2 && record.commands.every((cmd) => cmd.ignored));
  assert.equal(evaluateRun(record).status, 'passed');
});

test('charging indicator (C3.4): pull away → off within 2 s, put back → on within 5 s', () => {
  const { record, ended } = runController('charging-indicator', [{ wait: 2 }, { act: 'pullAway', wait: 4 }, { act: 'putBack' }], {
    setup: (c) => { c.placeInApproachRegion(); while (!c.world.charging) c.step(1 / 120); },
  });
  const r = evaluateRun(record);
  assert.equal(ended, 'completed');
  assert.equal(r.status, 'passed', JSON.stringify(r.checks.filter((x) => x.status !== 'passed')));
});

test('integrated: glove delivery with a turn, 5 s wait, then the robot docks itself — every check passes', () => {
  const s0 = INITIAL_POSES.station;
  const { record, ended } = runController('integrated', [
    { wait: 5.5 }, { press: 'forward', wait: 1.9 }, { release: 'forward', wait: 1 }, { press: 'left', wait: 1.2 },
    { press: 'forward', wait: 0.95 }, { release: 'forward', wait: 1 }, { press: 'right', wait: 1.2 }, { wait: 6 },
    { press: 'forward', wait: 3 }, { release: 'forward' }, // head for the dock; the robot takes over in the region
  ], { setup: (c) => c.reset({ robot: { x: s0.x - 1.45, y: s0.y - 0.3, heading: 0 }, station: s0 }) });
  const r = evaluateRun(record);
  assert.equal(ended, 'completed');
  assert.equal(r.status, 'passed', JSON.stringify(r.checks.filter((x) => x.status !== 'passed')));
});

/** Plays a motion test like the app does. actual: what the robot really does; delay: s before it reacts. */
function motion(move, amount, { id = 'motion', actual = amount, delay = 0.2, says = 'finished', state = 'balancing', direction = move, refuses = false } = {}) {
  const rec = createRunRecorder({ task: { id, move, amount }, startT: 50 });
  const turn = move === 'left' || move === 'right', sign = move === 'forward' || move === 'left' ? 1 : -1, takes = 1.5;
  let sentAt = null, ended = null, told = false;
  for (let i = 0; i < 700 && !ended; i++) {
    const t = 50 + i * 0.05;
    if (rec.commandDue(t)) { rec.markCommand(t); sentAt = t; if (refuses) rec.addRobotMove(t, { phase: 'refused', reason: 'too-far' }); }
    const share = sentAt === null ? 0 : Math.max(0, Math.min(1, (t - sentAt - delay) / takes)), busy = share > 0 && share < 1;
    const done = share * actual * sign, along = turn ? 0 : done / 100, heading = 0.5 + (turn ? (done * Math.PI) / 180 : 0);
    if (i % 2 === 0) rec.addFrame(t, { u: 1 + along * Math.cos(0.5) + noise(0.005), w: along * Math.sin(0.5) + noise(0.005), heading: wrapAngle(heading + noise(0.007)), frontGap: 1, headingError: 1, inApproach: false });
    rec.addPacket(t, { tilt: 1, battery: 12, charging: false, state: busy ? (turn ? 'turning' : 'moving') : state, direction: busy ? direction : null });
    if (share === 1 && !told) { told = true; rec.addRobotMove(t, { phase: says, distanceCm: turn ? 0 : done, turnedDeg: turn ? done : 0 }); }
    ended = rec.autoEnd(t);
    if (ended) return { ended, result: evaluateRun({ ...JSON.parse(JSON.stringify(rec.finish(t, ended, 'test'))), boxOnRobot: true }) };
  }
  throw new Error('never ended');
}

test('motion test: each commanded move passes without a medicine box, ends itself and gives no points', () => {
  for (const [move, amount] of [['forward', 15], ['backward', 30], ['left', 90], ['right', 90]]) {
    const { ended, result } = motion(move, amount);
    assert.equal(ended, 'completed');
    assert.equal(result.status, 'passed', JSON.stringify(result.checks));
    assert.equal(result.points, 0);
  }
  assert.equal(motion('forward', 15, { actual: 12.5 }).result.status, 'passed'); // what the real robot does
});

test('motion test: wrong distance, angle or direction, a slow or missing reaction and a given-up move fail', () => {
  const fails = (name, ...args) => { const { result } = motion(...args); assert.equal(byName(result, name).status, 'failed', JSON.stringify(result.checks)); assert.equal(result.status, 'failed'); };
  fails('Distance', 'forward', 15, { actual: 8 });
  fails('Direction', 'forward', 15, { actual: -15 });
  fails('Turn', 'left', 90, { actual: 60 });
  fails('Turn', 'left', 90, { actual: -90 });
  fails('Response', 'forward', 15, { delay: 2.2 });
  fails('Response', 'forward', 15, { direction: 'backward' });
  fails('Robot finished the move', 'forward', 15, { says: 'aborted' });
  const silent = motion('forward', 15, { delay: 99 });
  assert.equal(silent.ended, 'no-response');
  assert.equal(silent.result.status, 'failed');
  assert.equal(motion('forward', 15, { state: 'fallen' }).ended, 'robot-stopped');
});

test('robot guidance: the app drives 1 m and the camera decides; 0.8–1.2 m passes and gives points', () => {
  const guide = (options) => motion('forward', 100, { id: 'robot-guidance', ...options });
  const { ended, result } = guide();
  assert.equal(ended, 'completed');
  assert.equal(result.status, 'passed', JSON.stringify(result.checks));
  assert.equal(result.points, 5);
  assert.equal(byName(result, 'Medicine box retained').status, 'passed');
  assert.equal(guide({ actual: 85 }).result.status, 'passed');
  for (const actual of [70, 130]) assert.equal(byName(guide({ actual }).result, 'Distance').status, 'failed'); // even if the robot says it finished
  const refused = guide({ delay: 99, refuses: true });
  assert.equal(refused.ended, 'no-response');
  assert.match(byName(refused.result, 'Response').detail, /forward 100 cm.*Load the latest firmware/);
});
