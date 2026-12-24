<!-- SPDX-License-Identifier: MIT -->
# Separate observation from inference

- No exit can mean starvation, a short observation window, a missed disk
  or an obstruction. Inspect retained IDs, extend the hold and check a
  deliberately open control before investigating a bridge.
- A crossing sampled exactly at stop belongs to drive. If release was at
  or before stop but arrival was later, that bean was already in flight.
  Use `bean_simulation.flow.in_flight` across release and delivery arrays
  to separate in-flight arrivals from true post-stop leaks and flag missed
  upstream crossings.
- For large pours, check `bean_simulation.flow.settling_anomalies` in addition
  to `settling_gain_mm`; a single exploding grain can be diluted in the
  population mean.
- Generic pours use rigid clumps and prescribed motion. Use an instrumented
  adapter with `bean_simulation.contacts.opposed`, multi-bean `bridges` and
  `pinch_events` (with optional `max_gap_s` for brief contact chatter) to
  investigate opposing loads on grains alongside measured travel. Verify with
  a compressed positive control and a loose negative control. A held
  obstruction does not establish a loose jam.
- For shape studies, build DEME mesh grains in the adapter from
  `bean_simulation.mesh.pour_mesh`. Compare grooved and ellipsoid before
  clumps; keep spans, mass, initial poses and resolution matched. Check
  grain-to-grain loads. XPBD is for screening: neither its torque estimates
  nor a projected overlap prove a pinch; pours run inelastic
  (`enable_restitution=False`, so `wall_restitution` and bounce-sensitive
  effects require DEME); and beans at rest can creep slowly in XPBD (not
  caught by `settling_suspect`), allowing blocked arches to break loose
  seconds after stop so `post_stop_exits` and `retained` need DEME
  confirmation (`xpbd.samples()` / `xpbd.pour()` expose Newton's experimental
  `contact_matching="sticky"` for resting-contact studies).
- Measure mass, sliding and rolling separately. Prescribed motion cannot
  predict motor response, vibration transmission or coast-down. Nominal
  delivered grams cannot establish weighing accuracy or fracture.
