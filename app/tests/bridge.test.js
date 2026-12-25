import test from 'node:test';
import assert from 'node:assert/strict';
import { createServer } from 'node:http';
import { WebSocket, WebSocketServer } from 'ws';
import { attachBridge } from '../server/bridge.js';
import { createCommandTracker, decodePacket, driveText, encodePacket, FLAGS, HELLO } from '../src/robot/packet.js';

const FULL = {
  seq: 65535, robotMs: 123456, tilt: -12.34, tiltRate: -3.5, accForward: 0.123, accUp: 0.987, speed: -0.25, heading: 90.5,
  state: 'moving', motion: 'moving', direction: 'backward', battery: 11.87, charging: true,
  flags: Object.fromEntries(FLAGS.map((f, i) => [f, i % 2 === 0])),
};

test('packets survive encoding and decoding, including a view into a larger buffer', () => {
  const expected = { ...FULL, operatorActive: true };
  assert.deepEqual(decodePacket(encodePacket(FULL)).packet, expected);
  const padded = new Uint8Array(40);
  padded.set(encodePacket(FULL), 5);
  assert.deepEqual(decodePacket(padded.subarray(5, 32)).packet, expected);
});

test('the layout is the firmware MsgStatus (comm.cpp), byte for byte', () => {
  // Built by hand from docs/04: type 1, ver 1, seq 0x0102, t 0x0A0B0C0D, θ 1.50°, θ̇ -2.0°/s, aF 100 mg, aU 1000 mg,
  // v 300 mm/s, ψ -45.0°, state 6 SARJ, motion 1, dir 0, 12 345 mV, charging 1, flags b1 acil + b6 eldiven.
  const hex = '0101' + '0201' + '0d0c0b0a' + '9600' + 'ecff' + '6400' + 'e803' + '2c01' + '3efe' + '06' + '01' + '00' + '3930' + '01' + '42';
  const { packet } = decodePacket(Buffer.from(hex, 'hex'));
  assert.equal(packet.seq, 0x0102);
  assert.equal(packet.robotMs, 0x0a0b0c0d);
  assert.equal(packet.tilt, 1.5);
  assert.equal(packet.tiltRate, -2);
  assert.equal(packet.accForward, 0.1);
  assert.equal(packet.accUp, 1);
  assert.equal(packet.speed, 0.3);
  assert.equal(packet.heading, -45);
  assert.equal(packet.state, 'charging');
  assert.equal(packet.motion, 'balancing');
  assert.equal(packet.direction, null);
  assert.equal(packet.battery, 12.345);
  assert.equal(packet.charging, true);
  assert.deepEqual(FLAGS.filter((f) => packet.flags[f]), ['emergencyStop', 'gloveLinked']);
  assert.equal(packet.operatorActive, false);
});

test('a new manoeuvre counts as a glove command once; stopping and docking do not', () => {
  const commandOf = createCommandTracker();
  const at = (state, direction = null) => commandOf(decodePacket(encodePacket({ tilt: 0, battery: 12, state, direction })).packet);
  assert.equal(at('balancing'), null);
  assert.equal(at('moving', 'forward'), 'forward');
  assert.equal(at('moving', 'forward'), null); // same manoeuvre, next packet
  assert.equal(at('turning', 'left'), 'left');
  assert.equal(at('balancing'), null); // stop is not reported
  assert.equal(at('moving', 'forward'), 'forward'); // a second forward after a stop
  assert.equal(at('docking', 'forward'), null); // the robot drives itself
});

test('malformed packets are rejected with a reason instead of being filled in', () => {
  const good = encodePacket({ tilt: 0, battery: 12, charging: false });
  assert.match(decodePacket(good.slice(0, 26)).error, /26 bytes/);
  const type = good.slice(); type[0] = 2;
  assert.match(decodePacket(type).error, /type 2/);
  assert.match(decodePacket(encodePacket({ tilt: 200, battery: 12, charging: false })).error, /tilt/);
  for (const [byte, what] of [[20, 'state'], [21, 'motion'], [22, 'direction']]) {
    const bad = good.slice(); bad[byte] = 10;
    assert.match(decodePacket(bad).error, new RegExp(`unknown ${what} 10`));
  }
});

const listen = (server) => new Promise((resolve) => server.listen(0, '127.0.0.1', () => resolve(server.address().port)));

/** A bridge plus a helper that waits for the next message that satisfies `match`. */
async function withBridge(robotUrl, source, fn) {
  const http = createServer(), port = await listen(http);
  const closeBridge = attachBridge(http, { robotUrl });
  const app = new WebSocket(`ws://127.0.0.1:${port}/robot?source=${source}`, { origin: `http://127.0.0.1:${port}` });
  const seen = [], waiting = new Set();
  app.on('message', (raw) => { const m = JSON.parse(raw); seen.push(m); for (const w of [...waiting]) if (w.match(m)) { waiting.delete(w); w.resolve(m); } });
  const next = (match, ms = 6000) => new Promise((resolve, reject) => {
    const timer = setTimeout(() => reject(new Error('timed out')), ms);
    waiting.add({ match, resolve: (m) => { clearTimeout(timer); resolve(m); } });
  });
  try { await fn({ app, next, seen, port }); } finally { app.terminate(); closeBridge(); http.close(); }
}

test('real robot: binary packets arrive decoded, bad ones are reported, and the link recovers', async () => {
  let robot = new WebSocketServer({ port: 0, host: '127.0.0.1' });
  await new Promise((resolve) => robot.once('listening', resolve));
  const { port } = robot.address();
  const connected = new Promise((resolve) => robot.once('connection', resolve));
  await withBridge(`ws://127.0.0.1:${port}/ws`, 'real', async ({ app, next }) => {
    const esp = await connected;
    let waiting = next((m) => m.type === 'packet');
    esp.send(encodePacket({ tilt: 1.5, battery: 12.1, charging: true, state: 'moving', direction: 'forward' }));
    const { packet } = await waiting;
    assert.equal(packet.tilt, 1.5);
    assert.equal(packet.command, 'forward');
    waiting = next((m) => m.type === 'packet');
    esp.send(encodePacket({ tilt: 1.5, battery: 12.1, charging: true, state: 'moving', direction: 'forward' }));
    assert.equal((await waiting).packet.command, null);
    // The firmware copies its serial output as text frames: that is a log, not a bad packet.
    waiting = next((m) => m.type === 'log');
    esp.send('>> Wi-Fi acik\n>> ELDIVEN: ILERI\n');
    assert.deepEqual((await waiting).lines, ['>> Wi-Fi acik', '>> ELDIVEN: ILERI']);
    // Emergency stop, release, stop and single limited moves are the only things the app may send, as the firmware's text commands.
    const received = [];
    esp.on('message', (data) => { if (data.toString() !== HELLO) received.push(data.toString()); });
    waiting = next((m) => m.type === 'sent');
    app.send(JSON.stringify({ robot: 'emergencyStop' }));
    assert.equal((await waiting).ok, true);
    app.send(JSON.stringify({ robot: 'release' }));
    app.send(JSON.stringify({ robot: 'forward' })); // not a robot command: dropped
    app.send(JSON.stringify({ act: 'forward' })); // the real robot has no simulator actions
    app.send(JSON.stringify({ robot: { move: 'forward', amount: 15 } }));
    for (const amount of [101, 0, -15, 15.5, '15', null]) app.send(JSON.stringify({ robot: { move: 'forward', amount } })); // not allowed: dropped
    app.send(JSON.stringify({ robot: { move: 'toString', amount: 15 } }));
    app.send(JSON.stringify({ robot: 'stop' }));
    await next((m) => m.type === 'sent' && m.command === 'stop');
    await new Promise((resolve) => setTimeout(resolve, 100));
    assert.deepEqual(received, ['acil', 'birak', 'ileri 15', 'dur']);
    waiting = next((m) => m.type === 'rejected');
    esp.send(Buffer.alloc(5));
    assert.match((await waiting).reason, /5 bytes/);
    waiting = next((m) => m.type === 'link' && !m.up);
    esp.terminate();
    robot.close();
    await waiting;
    waiting = next((m) => m.type === 'link' && m.up);
    robot = new WebSocketServer({ port, host: '127.0.0.1' });
    await waiting;
  });
  for (const client of robot.clients) client.terminate();
  robot.close();
});

test('a robot that only sends to clients that have spoken first still delivers packets', async () => {
  const robot = new WebSocketServer({ port: 0, host: '127.0.0.1' });
  await new Promise((resolve) => robot.once('listening', resolve));
  robot.on('connection', (esp) => esp.once('message', () => esp.send(encodePacket({ tilt: 2, battery: 12, state: 'idle' }))));
  await withBridge(`ws://127.0.0.1:${robot.address().port}/ws`, 'real', async ({ next }) => {
    assert.equal((await next((m) => m.type === 'packet', 2000)).packet.tilt, 2);
  });
  for (const client of robot.clients) client.terminate();
  robot.close();
});

test('simulated robot: sends packets through the same path and obeys commands and faults', async () => {
  await withBridge('ws://127.0.0.1:9/none', 'sim', async ({ app, next, seen }) => {
    const act = (name) => app.send(JSON.stringify({ act: name }));
    const first = await next((m) => m.type === 'packet');
    assert.equal(first.hex.length, 54);
    assert.ok(Math.abs(first.packet.tilt) < 1);
    assert.equal(first.packet.state, 'balancing');
    const start = (await next((m) => m.type === 'world')).world.robot;
    act('forward');
    const driving = await next((m) => m.type === 'packet' && m.packet.state === 'moving');
    assert.equal(driving.packet.direction, 'forward');
    assert.equal(driving.packet.operatorActive, true);
    assert.ok(seen.some((m) => m.type === 'packet' && m.packet.command === 'forward'));
    assert.ok(seen.some((m) => m.type === 'log' && m.lines.includes('>> ELDIVEN: ILERI')));
    await next((m) => m.type === 'world' && Math.hypot(m.world.robot.x - start.x, m.world.robot.y - start.y) > 0.2);
    act('stop');
    // Emergency stop through the bridge: the simulated robot refuses to drive until released.
    app.send(JSON.stringify({ robot: 'emergencyStop' }));
    await next((m) => m.type === 'packet' && m.packet.state === 'emergency-stop' && m.packet.flags.emergencyStop);
    act('forward');
    await new Promise((resolve) => setTimeout(resolve, 300));
    assert.equal((await next((m) => m.type === 'packet')).packet.state, 'emergency-stop');
    app.send(JSON.stringify({ robot: 'release' }));
    await next((m) => m.type === 'packet' && m.packet.state === 'idle');
    await next((m) => m.type === 'packet' && m.packet.state === 'balancing');
    act('corrupt');
    assert.match((await next((m) => m.type === 'rejected')).reason, /19 bytes/);
    act('fall');
    const fell = await next((m) => m.type === 'packet' && m.packet.tilt === 80);
    assert.equal(fell.packet.state, 'fallen');
    assert.equal(fell.packet.flags.fallen, true);
    act('reset');
    act('putBack');
    await next((m) => m.type === 'packet' && m.packet.charging);
    act('toggleLink');
    await next((m) => m.type === 'world' && m.world.silent);
    const count = seen.filter((m) => m.type === 'packet').length;
    await new Promise((resolve) => setTimeout(resolve, 2200));
    assert.equal(seen.filter((m) => m.type === 'packet').length, count);
  });
});

test('pages from other origins cannot use the bridge', async () => {
  await withBridge('ws://127.0.0.1:9/none', 'sim', async ({ port }) => {
    const foreign = new WebSocket(`ws://127.0.0.1:${port}/robot?source=sim`, { origin: 'https://example.com' });
    const status = await new Promise((resolve) => { foreign.on('unexpected-response', (_req, res) => resolve(res.statusCode)); foreign.on('error', () => {}); });
    assert.equal(status, 403);
  });
});

test('moves sent from the app: text commands within the firmware limits', () => {
  assert.deepEqual([driveText('forward', 15), driveText('backward', 30), driveText('left', 90), driveText('right', 45)], ['ileri 15', 'geri 30', 'sol 90', 'sag 45']);
  for (const [move, amount] of [['forward', 101], ['forward', 1], ['left', 181], ['left', 4], ['up', 15], [undefined, 15]]) assert.equal(driveText(move, amount), null);
});

test('simulated robot: a move from the app covers its distance, a turn its angle, and stop cuts it short', async () => {
  await withBridge('ws://127.0.0.1:9/none', 'sim', async ({ app, next }) => {
    const pose = async () => (await next((m) => m.type === 'world')).world.robot;
    const ended = (what) => next((m) => m.type === 'log' && m.lines.some((l) => l.startsWith(`>> hareket ${what}`)));
    const drive = (move, amount) => app.send(JSON.stringify({ robot: { move, amount } }));
    await next((m) => m.type === 'packet');
    const a = await pose();
    let end = ended('BITTI');
    drive('forward', 20);
    await end;
    const b = await pose();
    assert.ok(Math.abs(Math.hypot(b.x - a.x, b.y - a.y) - 0.2) < 0.02, `moved ${Math.hypot(b.x - a.x, b.y - a.y)}`);
    end = ended('BITTI');
    drive('left', 90);
    await end;
    const c = await pose(), turned = c.heading - b.heading;
    assert.ok(Math.abs(Math.atan2(Math.sin(turned), Math.cos(turned)) - Math.PI / 2) < 0.03);
    end = ended('DURDU');
    drive('backward', 30);
    await next((m) => m.type === 'packet' && m.packet.direction === 'backward');
    app.send(JSON.stringify({ robot: 'stop' }));
    await end;
    await new Promise((resolve) => setTimeout(resolve, 400));
    const d = await pose();
    assert.ok(Math.hypot(d.x - c.x, d.y - c.y) < 0.2);
    end = ended('RED');
    app.send(JSON.stringify({ robot: 'emergencyStop' }));
    drive('forward', 20);
    await end;
  });
});
