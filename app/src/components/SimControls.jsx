import { useEffect } from 'react';
import { Button, Card, Choice } from './ui.jsx';

const KEYS = { ArrowUp: 'forward', ArrowDown: 'backward', ArrowLeft: 'left', ArrowRight: 'right', ' ': 'stop' };

/** Drives the simulated robot and makes it misbehave. */
export default function SimControls({ act, silent, cameraKind, onCameraKind, locked }) {
  useEffect(() => {
    const down = (e) => {
      if (!KEYS[e.key] || e.repeat || e.target.closest?.('input, select, button, summary')) return;
      e.preventDefault();
      act(KEYS[e.key]);
    };
    window.addEventListener('keydown', down);
    return () => window.removeEventListener('keydown', down);
  }, [act]);
  const button = (name, label, tone) => <Button key={name} tone={tone} className="px-2 text-sm" onClick={(e) => { act(name); e.currentTarget.blur(); }}>{label}</Button>;
  return (
    <Card title="Simulated robot">
      <h3 className="mb-2 text-sm font-semibold text-slate-600">Glove</h3>
      <div className="mb-4 grid grid-cols-3 gap-2">
        <span />{button('forward', 'Forward')}<span />
        {button('left', 'Left 90°')}{button('stop', 'Stop', 'dark')}{button('right', 'Right 90°')}
        <span />{button('backward', 'Backward')}<span />
      </div>
      <h3 className="mb-2 text-sm font-semibold text-slate-600">Move by hand</h3>
      <div className="mb-4 grid grid-cols-2 gap-2">
        {button('placeNearDock', 'Put near station')}{button('pullAway', 'Pull off station')}{button('putBack', 'Put on station')}{button('reset', 'Reset robot')}
      </div>
      <h3 className="mb-2 text-sm font-semibold text-slate-600">Cause a problem</h3>
      <div className="mb-4 grid grid-cols-2 gap-2">
        {button('toggleLink', silent ? 'Resume packets' : 'Stop packets')}{button('corrupt', 'Bad packet')}{button('push', 'Push (12° tilt)')}{button('fall', 'Fall over')}{button('dropBox', 'Drop the box')}
      </div>
      <Choice label="Camera" disabled={locked} options={[['drawn', 'Simulated camera'], ['device', 'This device’s camera']]} value={cameraKind} onChange={onCameraKind} />
    </Card>
  );
}
