import { MOTION_LABELS } from '../eval/motionState.js';
import { fmt } from './format.js';

const GLOVE_LABELS = { forward: '↑ Forward', backward: '↓ Backward', left: '← Left', right: '→ Right', stop: '■ Stop' };

/** The command the glove is sending, whether or not the robot acts on it. */
function gloveText(packet, glove) {
  if (!packet) return '–';
  if (!packet.flags?.gloveLinked) return 'Not linked';
  if (!glove) return '–'; // linked, but the robot has not logged a command yet
  return `${GLOVE_LABELS[glove.command]}${glove.locked ? ' (send Stop first)' : ''}`;
}

/**
 * What §5.2 asks to show live, next to the link and timer in RobotStatus: tilt, charging and motion
 * with direction (as the camera sees it). Beside a portrait picture as a list, else as a row below it.
 */
export default function LiveValues({ robot, motion, portrait }) {
  const shown = robot.live ? robot.packet : null; // never show old values as current
  const values = [
    ['Tilt', shown ? `${fmt(shown.tilt)}°` : '–'],
    ['Charging', shown ? (shown.charging ? 'Yes' : 'No') : '–', shown?.charging ? 'text-emerald-700' : ''],
    ['Motion', `${MOTION_LABELS[motion.state]}${motion.direction ? ` ${motion.direction}` : ''}`],
    ['Glove', gloveText(shown, robot.glove), shown?.flags?.gloveLinked && robot.glove?.locked ? 'text-amber-700' : ''],
  ];
  return (
    <dl className={portrait ? 'flex min-w-0 flex-1 flex-col justify-evenly' : 'grid grid-cols-[1fr_1fr_2fr_1.5fr] gap-2'}>
      {values.map(([label, value, tone = '']) => (
        <div key={label} className="min-w-0">
          <dt className="text-xs text-slate-600">{label}</dt>
          <dd className={`font-semibold leading-tight tabular-nums ${portrait ? 'text-base' : 'text-sm'} ${tone}`}>{value}</dd>
        </div>
      ))}
    </dl>
  );
}
