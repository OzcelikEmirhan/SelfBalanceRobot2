import { STATE_LABELS } from '../robot/packet.js';
import { fmt } from './format.js';
import { Button } from './ui.jsx';

// Flags the firmware raises (byte 26), shown only while set.
const WARNINGS = [['fallen', 'Fallen'], ['lowBattery', 'Low battery'], ['imuFault', 'IMU fault'], ['watchdog', 'Control watchdog tripped']];

/**
 * One line that is always on screen: link, the robot's own state, the emergency stop and,
 * when the Test tab with its big timer is hidden, the timer. "acil" turns the motors off and refuses moves until "birak" (release); the robot then waits
 * to be held upright before it balances again.
 */
export default function RobotStatus({ robot, simulated, progress }) {
  const { live, silenceS, sent } = robot;
  const packet = live ? robot.packet : null;
  const stopped = packet?.state === 'emergency-stop' || packet?.flags?.emergencyStop;
  const warnings = packet ? WARNINGS.filter(([key]) => packet.flags?.[key] && key !== packet.state) : [];
  const link = live ? 'Connected' : silenceS === null ? 'Waiting for the robot' : `Lost for ${fmt(silenceS, 0)} s`;
  return (
    <section aria-label="Robot">
      <div className="flex items-center gap-3">
        <div className="mr-auto min-w-0">
          <div className="flex items-center gap-1.5 text-xs text-slate-600">
            <span className={`size-2 shrink-0 rounded-full ${live ? 'bg-emerald-600' : 'bg-red-600'}`} />{link}{simulated && ' (simulation)'}
          </div>
          <div className={`truncate text-lg font-bold leading-tight ${stopped || packet?.state === 'fallen' ? 'text-red-700' : ''}`}>{packet ? STATE_LABELS[packet.state] : 'No data'}</div>
        </div>
        {progress && <div className="text-lg font-bold tabular-nums" aria-label="Timer">{fmt(progress.elapsedS)} s</div>}
        {stopped
          ? <Button className="shrink-0 text-sm" onClick={() => robot.command('release')}>Release stop</Button>
          : <Button tone="danger" className="shrink-0 text-sm" disabled={!robot.link.up} onClick={() => robot.command('emergencyStop')}>Emergency stop</Button>}
      </div>
      {warnings.length > 0 && <p role="alert" className="mt-1 text-sm font-semibold text-red-700">{warnings.map(([, label]) => label).join(', ')}</p>}
      {sent && !sent.ok && <p role="alert" className="mt-1 text-sm text-red-700">{sent.detail}</p>}
    </section>
  );
}
