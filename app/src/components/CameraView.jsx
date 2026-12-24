import { ROLES } from '../vision/setup.js';
import { SIM_CAMERA } from '../sim/drawCamera.js';
import { Button } from './ui.jsx';

/** The camera picture with every detected marker outlined; the robot also gets a heading arrow. */
export default function CameraView({ videoRef, canvasRef, drawn, started, error, onStart, vision, ids }) {
  const { width, height } = vision.size ?? SIM_CAMERA;
  const roleOf = (id) => Object.keys(ids).find((role) => ids[role] === id);
  const items = vision.markers.map(({ id, corners }, i) => {
    const role = roleOf(id), x = corners.reduce((s, p) => s + p.x, 0) / 4, y = corners.reduce((s, p) => s + p.y, 0) / 4;
    return { key: `${id}-${i}`, id, role, corners, x, y, top: Math.min(...corners.map((p) => p.y)), bottom: Math.max(...corners.map((p) => p.y)),
      // Labels sit above the marker, or below it when the robot (and its box) points up.
      below: role === 'robot' && corners[1].y - corners[0].y < -Math.abs(corners[1].x - corners[0].x) / 2, colour: ROLES[role]?.colour ?? '#ca8a04' };
  });
  return (
    <div className="relative mx-auto w-full shrink-0 overflow-hidden rounded-xl bg-slate-900 [--camera-height:32dvh] lg:[--camera-height:75dvh]" style={{ aspectRatio: `${width} / ${height}`, maxWidth: `calc(var(--camera-height) * ${width / height})` }}>
      <video ref={videoRef} muted playsInline className={`absolute inset-0 h-full w-full ${drawn ? 'hidden' : ''}`} aria-label="Camera" />
      <canvas ref={canvasRef} width={SIM_CAMERA.width} height={SIM_CAMERA.height} className={`absolute inset-0 h-full w-full ${drawn ? '' : 'hidden'}`} aria-label="Simulated camera" />
      <svg viewBox={`0 0 ${width} ${height}`} className="absolute inset-0 h-full w-full" aria-hidden="true">
        {items.map((m) => (
          <g key={m.key} stroke={m.colour} strokeWidth="3" fill="none" strokeLinecap="round">
            <polygon points={m.corners.map((p) => `${p.x},${p.y}`).join(' ')} vectorEffect="non-scaling-stroke" />
            {m.role === 'robot' && <line x1={m.x} y1={m.y} x2={m.x + (m.corners[1].x - m.corners[0].x) * 1.5} y2={m.y + (m.corners[1].y - m.corners[0].y) * 1.5} vectorEffect="non-scaling-stroke" />}
          </g>
        ))}
      </svg>
      {items.map((m) => (
        <span key={m.key} className={`${m.below ? '' : '-translate-y-full'} ${m.x < width * 0.25 ? '-translate-x-1/4' : m.x > width * 0.75 ? '-translate-x-3/4' : '-translate-x-1/2'} absolute whitespace-nowrap rounded px-1 text-xs font-semibold text-white`}
          style={{ left: `${(m.x / width) * 100}%`, top: `calc(${((m.below ? m.bottom : m.top) / height) * 100}% ${m.below ? '+' : '-'} 4px)`, background: m.colour }}>{ROLES[m.role]?.label ?? 'Unassigned'} {m.id}</span>
      ))}
      {!drawn && !started && (
        <div className="absolute inset-0 grid place-content-center justify-items-center gap-3 p-4 text-center text-white">
          <Button onClick={onStart}>Start camera</Button>
          {error && <p role="alert" className="text-sm">{error}</p>}
        </div>
      )}
    </div>
  );
}
