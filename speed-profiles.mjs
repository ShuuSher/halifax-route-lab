// Experimental travel-time calibration (not an official posted-speed dataset).
// Fitted to 69 provisional calibration observations, leaving 17 held-out
// directions untouched during fitting. Route paths and travel-time provenance
// are not independently GPS-verified. Do not present these parameters as law.
export const EMPIRICAL_PROFILE = Object.freeze({
  roadTimeFactor: 0.90719196,
  signalDelayS: 14.63408534,
  calibrationDirections: 69,
  pairOutMAES: 51.262,
  signalOnlyPairOutMAES: 55.041,
  originalPairOutMAES: 115.361,
});

export function profileOptions(mode, manualDelays = null) {
  if (mode === 'calibrated') {
    return {
      roadTimeFactor: EMPIRICAL_PROFILE.roadTimeFactor,
      intersectionDelays: { ordinary: 0, stop: 0, signal: EMPIRICAL_PROFILE.signalDelayS },
    };
  }
  if (mode === 'delays') {
    return { roadTimeFactor: 1, intersectionDelays: manualDelays };
  }
  if (mode === 'basic') {
    return { roadTimeFactor: 1, intersectionDelays: null };
  }
  throw new Error('Unknown travel-time model');
}

// The model's road-time multiplier is distinct from any posted speed limit.
export function weightedRoadTime(baseTimeS, roadTimeFactor = 1, reductionPercent = 0) {
  if (!Number.isFinite(baseTimeS) || baseTimeS < 0
    || !Number.isFinite(roadTimeFactor) || roadTimeFactor <= 0
    || !Number.isFinite(reductionPercent) || reductionPercent < 0 || reductionPercent >= 100) {
    throw new Error('Invalid road travel-time inputs');
  }
  return baseTimeS * roadTimeFactor / (1 - reductionPercent / 100);
}
