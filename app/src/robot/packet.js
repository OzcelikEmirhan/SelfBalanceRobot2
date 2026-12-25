// The status packet the robot's ESP32 sends over WebSocket (firmware in this repository:
// src/iletisim/comm.cpp, struct MsgStatus; table in docs/04_yazilim_mimarisi.md). This file is the
// only place that knows its layout: the bridge decodes with it and the simulated robot encodes with it.
// 27 bytes, little-endian, sent at TELEM_HZ (20 Hz in the firmware; the spec asks for at least 1 Hz).
//
//   byte  0      type, always 1 (status)
//   byte  1      protocol version, always 1
//   bytes 2–3    sequence number, uint16, wraps
//   bytes 4–7    robot clock, uint32, ms since boot
//   bytes 8–9    tilt θ, int16, 0.01°
//   bytes 10–11  tilt rate, int16, 0.1 °/s
//   bytes 12–13  raw acceleration forward, int16, mg
//   bytes 14–15  raw acceleration up, int16, mg
//   bytes 16–17  speed, int16, mm/s
//   bytes 18–19  heading ψ, int16, 0.1°
//   byte  20     state (STATES below)
//   byte  21     motion (MOTIONS below)
//   byte  22     direction (DIRECTIONS below)
//   bytes 23–24  battery, uint16, mV
//   byte  25     charging, 0 = no
//   byte  26     flags (FLAGS below, bit 0 first)
export const PACKET_BYTES = 27;
export const KNOWN_BYTES = Array.from({ length: PACKET_BYTES }, (_, i) => i);

// Firmware RobotState (comm.h RS_*). Index = code.
export const STATES = ['calibrating', 'idle', 'balancing', 'moving', 'turning', 'docking', 'charging', 'fallen', 'emergency-stop', 'test'];
export const STATE_LABELS = {
  calibrating: 'Calibrating', idle: 'Waiting to balance', balancing: 'Holding balance', moving: 'Driving', turning: 'Turning',
  docking: 'Docking', charging: 'Charging', fallen: 'Fallen', 'emergency-stop': 'Emergency stop', test: 'Test mode',
};
// TelemFrame.motion: 0 none, 1 static balance, 2 moving, 3 turning, 4 recovering.
export const MOTIONS = [null, 'balancing', 'moving', 'turning', 'recovering'];
// TelemFrame.dir: 0 none, 1 forward, 2 backward, 3 left, 4 right.
export const DIRECTIONS = [null, 'forward', 'backward', 'left', 'right'];
// comm.cpp F_*: bit i of byte 26.
export const FLAGS = ['fallen', 'emergencyStop', 'lowBattery', 'imuFault', 'batteryNotMeasured', 'balanceOn', 'gloveLinked', 'watchdog'];

// Phone → robot text commands the firmware accepts (comm.cpp handleText).
// HELLO does nothing on the robot except put the sender on its list of telemetry receivers: the
// firmware may not list a client until its first message. Its own web page sends the same every second.
export const HELLO = 'p';
export const ROBOT_TEXT = { emergencyStop: 'acil', release: 'birak', stop: 'dur' };
// Single moves: "ileri 15" (cm), "sol 90" (degrees). The firmware refuses anything outside these limits.
export const DRIVE = { distancesCm: [10, 15, 20, 30], cm: [2, 100], deg: [5, 180] };
const DRIVE_TEXT = { forward: 'ileri', backward: 'geri', left: 'sol', right: 'sag' };

/** The text command for one move, or null if the move or its amount (cm or degrees) is not allowed. */
export function driveText(move, amount) {
  if (!Object.hasOwn(DRIVE_TEXT, move) || !Number.isInteger(amount)) return null;
  const [min, max] = move === 'left' || move === 'right' ? DRIVE.deg : DRIVE.cm;
  return amount >= min && amount <= max ? `${DRIVE_TEXT[move]} ${amount}` : null;
}

const code = (list, value, what) => {
  const i = value === undefined ? 0 : list.indexOf(value);
  if (i < 0) throw new Error(`unknown ${what} ${value}`);
  return i;
};

/** Uint8Array → { packet } or { error }. Bad data is reported, never replaced by defaults. */
export function decodePacket(bytes) {
  if (bytes.byteLength !== PACKET_BYTES) return { error: `${bytes.byteLength} bytes instead of ${PACKET_BYTES}` };
  const view = new DataView(bytes.buffer, bytes.byteOffset, bytes.byteLength);
  if (view.getUint8(0) !== 1 || view.getUint8(1) !== 1) return { error: `type ${view.getUint8(0)} version ${view.getUint8(1)} instead of type 1 version 1` };
  const tilt = view.getInt16(8, true) / 100;
  if (Math.abs(tilt) > 180) return { error: `impossible tilt ${tilt}°` };
  const stateCode = view.getUint8(20), motionCode = view.getUint8(21), dirCode = view.getUint8(22);
  if (stateCode >= STATES.length) return { error: `unknown state ${stateCode}` };
  if (motionCode >= MOTIONS.length) return { error: `unknown motion ${motionCode}` };
  if (dirCode >= DIRECTIONS.length) return { error: `unknown direction ${dirCode}` };
  const flagByte = view.getUint8(26), flags = {};
  FLAGS.forEach((name, i) => { flags[name] = (flagByte & (1 << i)) !== 0; });
  const state = STATES[stateCode];
  return {
    packet: {
      seq: view.getUint16(2, true),
      robotMs: view.getUint32(4, true),
      tilt,
      tiltRate: view.getInt16(10, true) / 10,
      accForward: view.getInt16(12, true) / 1000,
      accUp: view.getInt16(14, true) / 1000,
      speed: view.getInt16(16, true) / 1000,
      heading: view.getInt16(18, true) / 10,
      state,
      motion: MOTIONS[motionCode],
      direction: DIRECTIONS[dirCode],
      battery: view.getUint16(23, true) / 1000,
      charging: view.getUint8(25) !== 0,
      flags,
      // The glove (or the app) drives the robot only in these states; docking and everything else is the robot's own.
      operatorActive: state === 'moving' || state === 'turning',
    },
  };
}

/** The inverse of decodePacket. Fields left out are sent as 0 / none / false, as the firmware's `TelemFrame f = {}` does. */
export function encodePacket(p) {
  const bytes = new Uint8Array(PACKET_BYTES), view = new DataView(bytes.buffer);
  const i16 = (v) => Math.max(-32768, Math.min(32767, Math.round(v)));
  view.setUint8(0, 1);
  view.setUint8(1, 1);
  view.setUint16(2, (p.seq ?? 0) & 0xffff, true);
  view.setUint32(4, (p.robotMs ?? 0) >>> 0, true);
  view.setInt16(8, i16(p.tilt * 100), true);
  view.setInt16(10, i16((p.tiltRate ?? 0) * 10), true);
  view.setInt16(12, i16((p.accForward ?? 0) * 1000), true);
  view.setInt16(14, i16((p.accUp ?? 0) * 1000), true);
  view.setInt16(16, i16((p.speed ?? 0) * 1000), true);
  view.setInt16(18, i16((p.heading ?? 0) * 10), true);
  view.setUint8(20, code(STATES, p.state, 'state'));
  view.setUint8(21, code(MOTIONS, p.motion ?? null, 'motion'));
  view.setUint8(22, code(DIRECTIONS, p.direction ?? null, 'direction'));
  view.setUint16(23, Math.round(p.battery * 1000), true);
  view.setUint8(25, p.charging ? 1 : 0);
  view.setUint8(26, FLAGS.reduce((byte, name, i) => (p.flags?.[name] ? byte | (1 << i) : byte), 0));
  return bytes;
}

/**
 * The packet carries no glove command, only what the robot is doing. A glove command shows up as
 * the robot starting to drive or turn (state moving/turning with a direction). This turns that into
 * command events: returns 'forward' | 'backward' | 'left' | 'right' when a new manoeuvre starts,
 * else null. "Stop" is not reported: a manoeuvre that ends by itself looks the same as one stopped
 * by the glove, and counting it as a glove command would wrongly mark docking as guided.
 * Moves sent from the app look the same, so the app locks its own drive buttons during a test.
 * A sequence-number gap does not matter: only changes in what the robot does are reported.
 */
export function createCommandTracker() {
  let last = null;
  return (packet) => {
    const now = packet.operatorActive && packet.direction ? `${packet.state}:${packet.direction}` : null;
    const started = now !== null && now !== last;
    last = now;
    return started ? packet.direction : null;
  };
}
