---
name: bean-simulation
description: Investigate coffee bean flow through CAD hoppers, grinder inlets, rotary feeders and vibrating chutes. Use for bean retention, pinches, bridging, late discharge, matched variant studies or replay. Use the cad skill to change physical parts.
license: MIT
metadata:
  repository: salekseev/bean-simulation
---

# Coffee flow from CAD

Start with the engineering question. Find the project's device adapter and
its acceptance tests first. Prefer `uv run --no-sync bean-simulation doctor`
in a synced project, or `bean-simulation doctor` after
`uv tool install --python 3.12 'bean-simulation[deme,cpu]'` from PyPI.
Use `bean_simulation` for Python imports.

| Question | Route |
|---|---|
| What surfaces will the beans see? | [Export the collision scene](references/cad.md), inspect bounds, pivots and missing surfaces. |
| Can a hopper empty? | [Run matched pours](references/studies.md). Screen with DEME, or PyBullet on a static scene without CUDA. |
| Did a bean leave after the stop? | Compare first crossing times for the same ID at release and delivery. Replay that ID. |
| Is a jam, pinch or shape effect credible? | [Check contacts and controls](references/evidence.md). Use a device adapter, not just the generic centroid trace. |

Regenerate after any CAD change. Run `uv run --no-sync bean-simulation inspect scene.npz`
and `uv run --no-sync bean-simulation check scene.npz --strict --json`.
Resolve errors at their source.
Do not substitute CPU dynamics for a failed GPU run, or use static walls for
a moving mechanism. If CUDA is unavailable, run the applicable checks and
name the skipped solver. A healthy export is not a successful pour.

Report the question, scene hash, actual solver/version, assumed and measured
inputs separately, seed, timestep, phase windows, first crossings, retained
beans, anomalies, checks and skips. Link result folders and replays. End
with the next discriminating bench test, not a claim of physical acceptance.
