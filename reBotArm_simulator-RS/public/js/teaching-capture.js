(function (root, factory) {
  if (typeof module === 'object' && module.exports) module.exports = factory();
  else root.RebotTeachingCapture = factory();
}(typeof globalThis !== 'undefined' ? globalThis : this, function () {
  function stableGate(goal, options = {}) {
    const names = Object.keys(goal);
    const settleMs = options.settleMs ?? 2000;
    const gapMs = options.gapMs ?? 500;
    const span = options.positionSpan ?? 0.01;
    const tolerance = options.goalTolerance ?? 0.035;
    let anchor = null, since = 0, last = null, count = 0;
    function reset() { anchor = null; since = 0; last = null; count = 0; }
    return {
      add(positions, at) {
        const values = names.map(name => positions[name]);
        if (!Number.isFinite(at) || names.length !== 6 || values.some((v, i) =>
          !Number.isFinite(v) || Math.abs(v - goal[names[i]]) > tolerance)) { reset(); return false; }
        if (last !== null && (at <= last || at - last > gapMs)) reset();
        if (!anchor || values.some((v, i) => Math.abs(v - anchor[i]) > span)) {
          anchor = values; since = at; count = 0;
        }
        last = at; count++;
        return count >= 10 && at - since >= settleMs;
      },
      isFresh(at) { return last !== null && at >= last && at - last <= gapMs; }
    };
  }
  function trajectorySucceeded(result) {
    return !!result && result.completed === true && result.error_code === 0 && result.status === 4;
  }
  return { stableGate, trajectorySucceeded };
}));
