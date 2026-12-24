// A stand-in for the robot: a WebSocket server that behaves like the real ESP32's (firmware
// src/iletisim/comm.cpp): 27-byte status packets at 20 Hz, its log as text frames, and the phone's
// text commands "acil" (emergency stop), "birak" (release), "ileri 15", "sol 90", "dur"... The bridge connects to it exactly as
// it connects to the robot. The simple physics in src/sim moves it around so the camera view and the
// telemetry agree.
import { WebSocketServer } from 'ws';
import { createSimController } from '../src/sim/simController.js';
import { telemetryPacket, wrapAngle } from '../src/sim/world.js';
import { PHYSICS_HZ, ROBOT } from '../src/sim/simConfig.js';
import { driveText, encodePacket, ROBOT_TEXT } from '../src/robot/packet.js';

const COMMANDS = ['forward', 'backward', 'left', 'right', 'stop'];
const TELEMETRY_HZ = 20, LOW_BATTERY_V = 9.9, RELEASE_IDLE_MS = 1000;
const DEG = 180 / Math.PI;
const PHONE_MOVES = { ileri: 'forward', geri: 'backward', sol: 'left', sag: 'right' };
const GLOVE_NAMES = { forward: 'ILERI', backward: 'GERI', left: 'SOL', right: 'SAG', stop: 'DUR' };

export async function startSimRobot() {
  const controller = createSimController();
  controller.setMode('latched'); // like the glove: drive until Stop
  const wss = new WebSocketServer({ host: '127.0.0.1', port: 0 });
  await new Promise((resolve, reject) => { wss.once('listening', resolve); wss.once('error', reject); });

  let silent = false, corruptNext = false, fallen = false, pushedUntil = 0, droppedBox = null;
  let estop = false, idleUntil = 0, seq = 0;
  let phoneMove = null; // the move the app asked for: { linear, goal, from, x, psi }
  const bootAt = performance.now();
  const log = (line) => { if (!silent) for (const client of wss.clients) client.send(line); }; // text frame, like the firmware

  const logMove = (what, x, psi) => log(`>> hareket ${what} | x ${x >= 0 ? '+' : ''}${x.toFixed(0)} mm, ref +0 mm | psi ${psi >= 0 ? '+' : ''}${psi.toFixed(1)}, ref +0.0 deg | enk L 0 R 0`);
  const endMove = (what) => {
    if (!phoneMove) return;
    const r = controller.world.robot, m = phoneMove;
    phoneMove = null;
    logMove(what, m.linear ? Math.sign(m.goal) * (r.odometer - m.from) * 1000 : 0, m.linear ? 0 : wrapAngle(r.heading - m.from) * DEG);
  };
  const startMove = (name, amount) => {
    if (fallen || estop || controller.dock.engaged || controller.world.charging) { log('>> hareket RED: once denge (B) | x +0 mm, ref +0 mm | psi +0.0, ref +0.0 deg | enk L 0 R 0'); return; }
    endMove('DURDU');
    controller.command('stop', true);
    controller.command(name, true);
    const r = controller.world.robot, linear = name === 'forward' || name === 'backward';
    const goal = (name === 'forward' || name === 'left' ? 1 : -1) * (linear ? amount / 100 : amount / DEG);
    if (!linear) r.turnTarget = wrapAngle(r.heading + goal);
    phoneMove = { linear, goal, from: linear ? r.odometer : r.heading };
    logMove('basladi', 0, 0);
  };
  /** Brakes in time to stop at the goal, and reports the end. */
  const followMove = () => {
    if (!phoneMove) return;
    const r = controller.world.robot;
    if (!phoneMove.linear) { if (r.turnTarget === null) endMove('BITTI'); return; }
    if (r.blocked) { controller.command('stop', true); endMove('BIRAKILDI: teker saymiyor ya da konum hatasi buyuk'); return; }
    const left = Math.abs(phoneMove.goal) - (r.odometer - phoneMove.from);
    if (controller.drive() !== 0) { if (left <= (r.v * r.v) / (2 * ROBOT.brake) + Math.abs(r.v) * 0.01) controller.command('stop', true); } else if (Math.abs(r.v) < 0.005) endMove('BITTI');
  };

  wss.on('connection', (socket) => {
    socket.on('message', (data, isBinary) => {
      if (isBinary) return;
      const text = data.toString().trim().toLowerCase();
      if (text === ROBOT_TEXT.emergencyStop || text === 'estop') {
        estop = true;
        phoneMove = null;
        controller.command('stop', true);
        controller.world.robot.turnTarget = null;
        log(">> TELEFON: ACIL STOP (motorlar kapali, 'birak' ile coz)");
      } else if (text === ROBOT_TEXT.release && estop) {
        estop = false;
        idleUntil = performance.now() + RELEASE_IDLE_MS; // waits upright before balancing again
        log('>> TELEFON: acil stop birakildi');
      } else if (text === ROBOT_TEXT.stop) {
        log('>> TELEFON: DUR');
        controller.command('stop', true);
        controller.world.robot.turnTarget = null;
        endMove('DURDU');
      } else {
        const [word, amount] = text.split(' ');
        if (Object.hasOwn(PHONE_MOVES, word) && driveText(PHONE_MOVES[word], Number(amount))) startMove(PHONE_MOVES[word], Number(amount));
      }
    });
  });

  /** What the firmware would report: its state machine, motion and direction (docs/04). */
  const status = () => {
    const now = performance.now(), r = controller.world.robot, world = controller.world;
    const turning = r.turnTarget !== null, drive = controller.drive();
    let state, motion = null, direction = null;
    if (fallen) state = 'fallen';
    else if (estop) state = 'emergency-stop';
    else if (now < idleUntil) state = 'idle';
    else if (world.charging) state = 'charging';
    else if (controller.dock.engaged) {
      state = 'docking';
      if (Math.abs(r.omega) > 0.05) { motion = 'turning'; direction = r.omega > 0 ? 'left' : 'right'; } else if (Math.abs(r.v) > 0.01) { motion = 'moving'; direction = r.v > 0 ? 'forward' : 'backward'; } else motion = 'balancing';
    } else if (turning) { state = 'turning'; motion = 'turning'; direction = wrapAngle(r.turnTarget - r.heading) > 0 ? 'left' : 'right'; }
    else if (drive !== 0) { state = 'moving'; motion = 'moving'; direction = drive > 0 ? 'forward' : 'backward'; }
    else { state = 'balancing'; motion = now < pushedUntil ? 'recovering' : 'balancing'; }
    return { state, motion, direction };
  };

  const boxOnRobot = () => {
    const r = controller.world.robot, d = ROBOT.body.depth / 2 + ROBOT.medicine.gap + ROBOT.medicine.depth / 2;
    return { x: r.x + d * Math.cos(r.heading), y: r.y + d * Math.sin(r.heading), heading: r.heading };
  };

  let last = performance.now(), carry = 0;
  const physics = setInterval(() => {
    const now = performance.now(), elapsed = Math.min(0.25, (now - last) / 1000);
    last = now;
    if (!fallen && !estop) carry = controller.advance(elapsed + carry, 1 / PHYSICS_HZ); // motors off: nothing moves
    followMove();
  }, 20);

  const telemetry = setInterval(() => {
    if (silent) return;
    const r = controller.world.robot, packet = telemetryPacket(controller.world, (Math.random() - 0.5) * 0.2);
    if (fallen) packet.tilt = 80;
    else if (performance.now() < pushedUntil) packet.tilt = 12;
    const { state, motion, direction } = status();
    const balanceOn = ['balancing', 'moving', 'turning', 'docking'].includes(state);
    Object.assign(packet, {
      seq: seq++, robotMs: Math.round(performance.now() - bootAt),
      tiltRate: r.pitchRate * DEG, accForward: r.accel / 9.81, accUp: 1, speed: r.v, heading: wrapAngle(r.heading) * DEG,
      state, motion, direction,
      flags: { fallen, emergencyStop: estop, lowBattery: packet.battery < LOW_BATTERY_V, balanceOn, gloveLinked: true },
    });
    let bytes = encodePacket(packet);
    if (corruptNext) { bytes = bytes.slice(0, 19); corruptNext = false; }
    for (const client of wss.clients) client.send(bytes);
  }, 1000 / TELEMETRY_HZ);

  const actions = {
    reset() { phoneMove = null; controller.reset(); silent = false; fallen = false; pushedUntil = 0; droppedBox = null; estop = false; idleUntil = 0; },
    placeNearDock() { controller.placeInApproachRegion(); },
    pullAway() { controller.pullAway(); },
    putBack() { controller.putBack(); },
    push() { pushedUntil = performance.now() + 2500; },
    fall() { phoneMove = null; fallen = true; log('>> Dustu: |egim| > 45 derece, motorlar kapali'); },
    dropBox() { droppedBox ??= boxOnRobot(); },
    toggleLink() { silent = !silent; },
    corrupt() { corruptNext = true; },
  };

  return {
    url: `ws://127.0.0.1:${wss.address().port}/ws`,
    /** A drive command or one of the actions above; anything else is ignored. */
    act(name) {
      if (COMMANDS.includes(name)) {
        if (fallen || (estop && name !== 'stop')) return; // the firmware refuses drive commands in emergency stop
        endMove('DURDU');
        controller.command(name, true);
        log(`>> ELDIVEN: ${GLOVE_NAMES[name]}`);
      } else if (Object.hasOwn(actions, name)) actions[name]();
    },
    /** What the simulated camera draws. This never reaches the evaluator directly. */
    world() {
      const { robot: r, station, charging } = controller.world;
      return { robot: { x: r.x, y: r.y, heading: r.heading }, box: droppedBox ?? boxOnRobot(), boxDropped: droppedBox !== null, station, charging, dock: controller.dock.state, drive: controller.drive(), fallen, silent, estop };
    },
    close() {
      clearInterval(physics);
      clearInterval(telemetry);
      for (const client of wss.clients) client.terminate();
      wss.close();
    },
  };
}
