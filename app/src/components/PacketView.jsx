import { useEffect, useRef } from 'react';
import { FLAGS } from '../robot/packet.js';
import { fmt } from './format.js';
import { Fold } from './ui.jsx';

// Byte ranges of the status packet (src/robot/packet.js), for colouring the raw bytes.
const FIELDS = [
  [0, 1, 'type, version'], [2, 3, 'sequence'], [4, 7, 'robot clock'], [8, 9, 'tilt'], [10, 11, 'tilt rate'],
  [12, 15, 'acceleration'], [16, 17, 'speed'], [18, 19, 'heading'], [20, 22, 'state, motion, direction'],
  [23, 24, 'battery'], [25, 25, 'charging'], [26, 26, 'flags'],
];
const SHADES = ['bg-blue-100 text-blue-900', 'bg-sky-100 text-sky-900'];
const fieldOf = (i) => FIELDS.findIndex(([a, b]) => i >= a && i <= b);

function decodedRows(p) {
  return [
    ['Sequence', p.seq], ['Robot clock', `${fmt(p.robotMs / 1000, 2)} s`],
    ['Tilt', `${fmt(p.tilt, 2)}°`], ['Tilt rate', `${fmt(p.tiltRate)} °/s`],
    ['Acceleration fwd / up', `${fmt(p.accForward, 3)} / ${fmt(p.accUp, 3)} g`],
    ['Speed', `${fmt(p.speed, 3)} m/s`], ['Heading', `${fmt(p.heading)}°`],
    ['State', p.state], ['Motion', p.motion ?? 'none'], ['Direction', p.direction ?? 'none'],
    ['Battery', `${fmt(p.battery, 3)} V${p.flags.batteryNotMeasured ? ' (fixed value, not measured)' : ''}`],
    ['Charging', p.charging ? 'yes' : 'no'],
    ['Flags', FLAGS.filter((f) => p.flags[f]).join(', ') || 'none'],
  ];
}

/** The latest raw packet, its decoded values and the robot's own log, for debugging the firmware side. */
export default function PacketView({ robot }) {
  const bytes = robot.lastHex?.match(/../g) ?? [];
  const logRef = useRef(null);
  useEffect(() => { const el = logRef.current; if (el) el.scrollTop = el.scrollHeight; }, [robot.log]);
  return (
    <Fold title="Robot packets">
      <p className="mb-2 text-sm text-slate-600">{robot.received} received, {robot.rejected} rejected. {robot.link.detail}</p>
      {bytes.length > 0 && <ol className="grid grid-cols-9 gap-1 text-center font-mono text-sm">
        {bytes.map((byte, i) => (
          <li key={i} title={FIELDS[fieldOf(i)]?.[2]} className={`rounded py-0.5 ${fieldOf(i) >= 0 ? SHADES[fieldOf(i) % 2] : 'bg-slate-100 text-slate-600'}`}><span className="block text-[10px] leading-none">{i}</span>{byte}</li>
        ))}
      </ol>}
      {robot.packet && <dl className="mt-3 grid grid-cols-[auto_1fr] gap-x-4 gap-y-0.5 text-sm">
        {decodedRows(robot.packet).map(([label, value]) => (
          <div key={label} className="contents"><dt className="text-slate-500">{label}</dt><dd className="font-mono">{value}</dd></div>
        ))}
      </dl>}
      {robot.lastReject && <p className="mt-2 break-all text-sm text-red-700">Last rejected: {robot.lastReject.reason}. <span className="font-mono">{robot.lastReject.hex}</span></p>}
      <h3 className="mb-1 mt-4 text-sm font-semibold text-slate-600">Robot log</h3>
      {robot.log.length
        ? <pre ref={logRef} className="max-h-64 overflow-auto rounded bg-slate-900 p-2 text-[11px] leading-snug text-slate-100">{robot.log.join('\n')}</pre>
        : <p className="text-sm text-slate-500">Nothing yet. The robot sends a copy of its serial output here.</p>}
    </Fold>
  );
}
