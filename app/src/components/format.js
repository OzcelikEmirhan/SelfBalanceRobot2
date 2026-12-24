export const fmt = (value, digits = 1) => (Number.isFinite(value) ? value.toFixed(digits) : '–');

/** Text and colours for each result. */
export const VERDICT = {
  passed: ['Passed', 'bg-emerald-100 text-emerald-900'], failed: ['Failed', 'bg-red-100 text-red-900'], inconclusive: ['Not enough evidence', 'bg-amber-100 text-amber-900'],
};
