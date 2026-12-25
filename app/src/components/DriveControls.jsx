import { useState } from 'react';
import { DRIVE } from '../robot/packet.js';
import { fmt } from './format.js';
import { Button, Card, Choice } from './ui.jsx';

const RESULT = {
  started: () => 'Moving…', refused: (m) => (m.reason === 'too-far' ? 'The robot’s firmware does not allow this distance. Load the latest firmware.' : 'The robot refused the move.'),
  finished: (m) => `Move finished. ${measured(m)}`, stopped: (m) => `Move stopped. ${measured(m)}`,
  aborted: (m) => `The robot gave up the move: a wheel sensor did not count or it was too far off. ${measured(m)}`,
};
const measured = (m) => `The robot measured ${fmt(m.distanceCm)} cm and ${fmt(m.turnedDeg, 0)}° of turn.`;

/** Single, limited moves sent from the app. Official glove tasks still have to be driven with the glove. */
export default function DriveControls({ robot, locked }) {
  const [cm, setCm] = useState('15');
  const packet = robot.live ? robot.packet : null;
  const ready = packet && ['balancing', 'moving', 'turning'].includes(packet.state);
  const move = (name, arrow, label, amount) => (
    <Button className="whitespace-nowrap py-1.5 text-sm" disabled={!ready || locked} onClick={() => robot.drive(name, amount)}><span aria-hidden="true" className="block text-xl leading-6">{arrow}</span>{label}</Button>
  );
  return (
    <Card>
      <Choice label="Distance" disabled={locked} options={DRIVE.distancesCm.map((d) => [String(d), `${d} cm`])} value={cm} onChange={setCm} />
      <div className="mt-3 grid grid-cols-3 gap-2">
        <span />{move('forward', '↑', 'Forward', Number(cm))}<span />
        {move('left', '←', 'Left 90°', 90)}<Button tone="dark" className="px-1" disabled={!robot.link.up} onClick={() => robot.command('stop')}>Stop</Button>{move('right', '→', 'Right 90°', 90)}
        <span />{move('backward', '↓', 'Backward', Number(cm))}<span />
      </div>
      <p className="mt-3 text-sm text-slate-600" role="status">
        {locked ? 'Moves are locked during a test. Stop still works.' : !ready ? 'The robot moves only while it is balancing.' : robot.move ? RESULT[robot.move.phase](robot.move) : 'Each press is one move.'}
      </p>
    </Card>
  );
}
