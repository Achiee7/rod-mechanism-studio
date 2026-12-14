// Labels and live readings share the same small set of precisions.
const formats = new Map();

export function formatNumber(value, digits = 1) {
  if (!Number.isFinite(value)) return '—';
  if (!formats.has(digits)) {
    formats.set(digits, new Intl.NumberFormat('nl-NL', { maximumFractionDigits: digits }));
  }
  return formats.get(digits).format(value);
}
