// The status packet has no field for the glove's command, but the firmware logs it (adim6_denge.cpp):
//   ">> ELDIVEN: ILERI"                                        a new command, as soon as it is accepted
//   "# iletisim: ... | eldiven bagli, 12 paket, ham komut SOL (kilitli: once DUR) | ..."   every few seconds
// "Locked" means the glove (re)connected and has not sent Stop yet, so the robot ignores it.
const NAMES = { DUR: 'stop', ILERI: 'forward', GERI: 'backward', SOL: 'left', SAG: 'right' };

/** Log lines, oldest first → the newest { command, locked } in them, or null if they mention none. */
export function gloveFromLog(lines) {
  for (let i = lines.length - 1; i >= 0; i--) {
    const accepted = /^>> ELDIVEN: (\w+)/.exec(lines[i]);
    if (accepted && NAMES[accepted[1]]) return { command: NAMES[accepted[1]], locked: false };
    const status = /^# iletisim: .*eldiven bagli, .*ham komut (\w+)( \(kilitli)?/.exec(lines[i]);
    if (status && NAMES[status[1]]) return { command: NAMES[status[1]], locked: Boolean(status[2]) };
  }
  return null;
}

/**
 * Calls show(glove) at most once per interval, always ending on the newest value: a hand passing
 * through several gestures would otherwise flicker too fast to read. Returns { push, clear }.
 */
export function createGloveDisplay(show, intervalMs = 1000) {
  let newest = null, shown = null, timer = null;
  const present = () => {
    timer = null;
    if (shown && newest.command === shown.command && newest.locked === shown.locked) return;
    shown = newest;
    show(shown);
    timer = setTimeout(present, intervalMs);
  };
  return {
    push(glove) { newest = glove; if (timer === null) present(); },
    clear() { clearTimeout(timer); timer = null; shown = null; },
  };
}
