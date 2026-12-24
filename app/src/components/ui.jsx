const TONES = {
  primary: 'bg-blue-900 text-white hover:bg-blue-800',
  danger: 'bg-red-700 text-white hover:bg-red-600',
  dark: 'bg-slate-800 text-white hover:bg-slate-700',
  plain: 'border border-slate-300 bg-white text-slate-800 hover:bg-slate-100',
};

export function Button({ tone = 'plain', className = '', ...props }) {
  return <button type="button" className={`min-h-11 touch-manipulation rounded-lg px-4 font-semibold disabled:cursor-not-allowed disabled:opacity-40 ${TONES[tone]} ${className}`} {...props} />;
}

/** tabs: [[key, label]]. The panels are elements with id `panel-<key>`. */
export function Tabs({ tabs, value, onChange }) {
  return (
    <div role="tablist" className="flex border-b border-slate-300">
      {tabs.map(([key, label]) => (
        <button key={key} type="button" role="tab" id={`tab-${key}`} aria-selected={value === key} aria-controls={`panel-${key}`} onClick={() => onChange(key)}
          className={`-mb-px min-h-11 flex-1 touch-manipulation border-b-3 text-sm font-semibold ${value === key ? 'border-blue-900 text-blue-900' : 'border-transparent text-slate-600'}`}>{label}</button>
      ))}
    </div>
  );
}

export function Card({ title, children }) {
  return <section className="rounded-xl border border-slate-200 bg-white p-4">{title && <h2 className="mb-3 font-bold">{title}</h2>}{children}</section>;
}

export function Fold({ title, children, onOpen }) {
  return (
    <details className="rounded-xl border border-slate-200 bg-white" onToggle={(e) => { if (e.currentTarget.open) onOpen?.(); }}>
      <summary className="min-h-11 cursor-pointer px-4 py-3 font-bold">{title}</summary>
      <div className="px-4 pb-4">{children}</div>
    </details>
  );
}

export function Choice({ options, value, onChange, disabled, label }) {
  return (
    <div role="radiogroup" aria-label={label} className="flex rounded-lg border border-slate-300 bg-white p-0.5">
      {options.map(([key, text]) => (
        <button key={key} type="button" role="radio" aria-checked={value === key} disabled={disabled} onClick={() => onChange(key)}
          className={`min-h-10 flex-1 whitespace-nowrap rounded-md px-3 text-sm font-semibold disabled:cursor-not-allowed ${value === key ? 'bg-blue-900 text-white' : 'text-slate-600 disabled:opacity-40'}`}>{text}</button>
      ))}
    </div>
  );
}
