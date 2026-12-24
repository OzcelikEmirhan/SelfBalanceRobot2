// Robot bridge: robot (real or simulated) ⇄ laptop ⇄ phone app.
// The phone loads the app over HTTPS (needed for its camera), and an HTTPS page may not open the
// robot's plain ws:// address itself, so the laptop connects to the robot and passes packets on.
//
// App connects to /robot?source=real|sim and receives JSON:
//   { type: 'link', up, detail }           connection to the robot
//   { type: 'packet', packet, hex }        a valid status packet, with `command` added: the glove
//                                          command that started a manoeuvre, or null
//   { type: 'log', lines }                 text the robot sent (a copy of its serial output)
//   { type: 'rejected', reason, hex }      something else arrived; shown for debugging
//   { type: 'sent', command, ok, detail }  result of a command to the robot
//   { type: 'world', world }               simulated robot only: what its camera view draws
// and may send { act } to control the simulation, { robot: 'emergencyStop' | 'release' | 'stop' }, or
// { robot: { move: 'forward' | 'backward' | 'left' | 'right', amount } } (cm or degrees) for one limited move.
// Nothing else is ever sent to the robot.
// The bridge itself also sends HELLO every second, without which the robot may send no packets.
import { WebSocketServer, WebSocket } from 'ws';
import { createCommandTracker, decodePacket, driveText, HELLO, ROBOT_TEXT } from '../src/robot/packet.js';
import { startSimRobot } from './simRobot.js';

const RETRY_MS = 1000, SILENT_MS = 5000, HELLO_MS = 1000, WORLD_MS = 50;

/** Keeps one connection to a robot open and reports what happens on it. Returns { send, close }. */
export function connectRobot(url, emit) {
  let socket, retry, watchdog, hello, closed = false;
  const open = () => {
    const current = new WebSocket(url, { handshakeTimeout: 4000 });
    const commandOf = createCommandTracker();
    socket = current;
    // A robot that loses power never closes its socket, so reconnect after a long silence.
    const alive = () => { clearTimeout(watchdog); watchdog = setTimeout(() => current.terminate(), SILENT_MS); };
    current.on('open', () => {
      alive();
      current.send(HELLO);
      hello = setInterval(() => { if (current.readyState === WebSocket.OPEN) current.send(HELLO); }, HELLO_MS);
      emit({ type: 'link', up: true, detail: `Connected to ${url}` });
    });
    current.on('message', (data, isBinary) => {
      alive();
      const hex = data.subarray(0, 64).toString('hex');
      if (!isBinary) { // the firmware copies its serial output here, a few lines per frame
        const lines = data.toString('utf8').split('\n').map((l) => l.trimEnd()).filter(Boolean);
        if (lines.length) emit({ type: 'log', lines });
        return;
      }
      const { packet, error } = decodePacket(data);
      emit(packet ? { type: 'packet', packet: { ...packet, command: commandOf(packet) }, hex } : { type: 'rejected', reason: error, hex });
    });
    current.on('error', (err) => emit({ type: 'link', up: false, detail: `${url}: ${err.message}` }));
    current.on('close', () => {
      clearTimeout(watchdog);
      clearInterval(hello);
      if (closed) return;
      emit({ type: 'link', up: false });
      retry = setTimeout(open, RETRY_MS);
    });
  };
  open();
  return {
    /** Sends a text command; false if the robot is not connected right now. */
    send(text) { if (socket.readyState !== WebSocket.OPEN) return false; socket.send(text); return true; },
    close() { closed = true; clearTimeout(retry); clearTimeout(watchdog); clearInterval(hello); socket.terminate(); },
  };
}

/** A command from the app → the firmware's text command. */
function forward(robot, message, emit) {
  const text = typeof message === 'string' ? (Object.hasOwn(ROBOT_TEXT, message) ? ROBOT_TEXT[message] : null) : driveText(message?.move, message?.amount);
  if (!text) return;
  const sent = robot.send(text);
  emit({ type: 'sent', command: typeof message === 'string' ? message : message.move, ok: sent, detail: sent ? `Sent "${text}" to the robot.` : 'Not sent: the robot is not connected.' });
}

/** One robot shared by every app that uses it; it runs only while someone is connected. */
function createSource(start) {
  const clients = new Set();
  let running = null, link = { type: 'link', up: false };
  const broadcast = (message) => {
    if (message.type === 'link') { link = { ...message, detail: message.detail ?? link.detail }; message = link; } // keep the last error visible while retrying
    const text = JSON.stringify(message);
    for (const client of clients) if (client.readyState === WebSocket.OPEN) client.send(text);
  };
  return {
    add(client) {
      clients.add(client);
      client.send(JSON.stringify(link));
      running ??= start(broadcast);
      client.on('message', async (raw) => {
        let message;
        try { message = JSON.parse(raw.toString()); } catch { return; /* not a command */ }
        const r = await running;
        if (message.act !== undefined) r?.act?.(message.act);
        if (message.robot !== undefined) r?.robot?.(message.robot);
      });
      client.on('close', () => {
        clients.delete(client);
        if (clients.size) return;
        const stopping = running;
        running = null;
        link = { type: 'link', up: false };
        stopping?.then((r) => r.close());
      });
    },
  };
}

export function attachBridge(httpServer, { robotUrl }) {
  const wss = new WebSocketServer({ noServer: true, maxPayload: 1024 });
  const sources = {
    real: createSource(async (emit) => {
      const link = connectRobot(robotUrl, emit);
      return { robot: (m) => forward(link, m, emit), close: link.close };
    }),
    sim: createSource(async (emit) => {
      const robot = await startSimRobot();
      const link = connectRobot(robot.url, emit);
      const drawing = setInterval(() => emit({ type: 'world', world: robot.world() }), WORLD_MS);
      return { act: robot.act, robot: (m) => forward(link, m, emit), close() { clearInterval(drawing); link.close(); robot.close(); } };
    }),
  };
  const upgrade = (request, socket, head) => {
    const url = new URL(request.url, 'http://localhost');
    if (url.pathname !== '/robot') return; // Vite's own sockets
    const source = Object.hasOwn(sources, url.searchParams.get('source')) ? sources[url.searchParams.get('source')] : null;
    if (!source || !sameOrigin(request)) { socket.end('HTTP/1.1 403 Forbidden\r\n\r\n'); return; }
    wss.handleUpgrade(request, socket, head, (client) => { client.on('error', () => {}); source.add(client); });
  };
  httpServer.on('upgrade', upgrade);
  const close = () => { httpServer.off('upgrade', upgrade); for (const client of wss.clients) client.terminate(); wss.close(); };
  httpServer.once('close', close);
  return close;
}

/** Only pages served by this laptop may use the bridge or save runs. */
export function sameOrigin(request) {
  // HTTP/2, which browsers use over HTTPS, sends :authority instead of Host.
  try { return new URL(request.headers.origin).host === (request.headers[':authority'] ?? request.headers.host); } catch { return false; }
}
