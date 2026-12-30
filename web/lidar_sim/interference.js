// The scan window and the spoofer of the page's sliders, as the simulated LiDAR takes them
// (LidarSim.setScanWindow and setSpoofers). Both are off by default, and can change while a run
// goes on: they hold from the next frame. No DOM: shared by the page, the worker and the test.
(function (root, factory) {
  if (typeof module === 'object' && module.exports) module.exports = factory();
  else root.LidarSimInterference = factory();
})(typeof self !== 'undefined' ? self : this, function () {
  'use strict';

  const rad = (deg) => deg * Math.PI / 180;

  /** The settings with everything off. Degrees and metres; to the left is positive. */
  const OFF = Object.freeze({
    fov: 360,         // width of the azimuth span
    fovAt: 0,         // its middle, from straight ahead
    elevation: Object.freeze([-7, 52]),  // the Mid-360's own
    maxRange: 70,     // the Mid-360's own
    spoof: '',        // '', 'phantom', 'remove' or 'shift'
    spoofRange: 5,    // the phantom's distance from the LiDAR, or the shift
    spoofAt: 0,       // the spoofer's direction from straight ahead
  });

  /** The scan window of `s`, or null where the LiDAR reports everything. */
  function windowOf(s) {
    const out = {};
    if (s.fov < OFF.fov) Object.assign(out, { azimuth_rad: rad(s.fovAt), azimuth_width_rad: rad(s.fov) });
    const [low, high] = [Math.min(...s.elevation), Math.max(...s.elevation)];
    if (low > OFF.elevation[0]) out.min_elevation_rad = rad(low);
    if (high < OFF.elevation[1]) out.max_elevation_rad = rad(high);
    if (s.maxRange < OFF.maxRange) out.max_range_m = s.maxRange;
    return Object.keys(out).length ? out : null;
  }

  /** The spoofers of `s`: none or one, which keeps pace with the platform. */
  function spoofersOf(s) {
    return s.spoof ? [{ mode: s.spoof, value_m: s.spoofRange, bearing_rad: rad(s.spoofAt) }] : [];
  }

  /** Sets the LidarSim `sim` to `s`, from its next frame on. */
  function applyTo(sim, s) {
    sim.setScanWindow(JSON.stringify(windowOf(s)));
    sim.setSpoofers(JSON.stringify(spoofersOf(s)));
  }

  return { OFF, windowOf, spoofersOf, applyTo };
});
