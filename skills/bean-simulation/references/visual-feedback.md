<!-- SPDX-FileCopyrightText: 2026 Stas Alekseev -->
<!-- SPDX-License-Identifier: MIT -->
# Visual feedback loop

Numbers in `result.json` tell you *that* a bean was retained, escaped late or
stalled; visual inspection shows *where* and *why* so you can fix the owning
CAD geometry or study setup. Keep two loops distinct: **self-checking before
trusting a result**, and **showing artifacts to the person**.

## 1. Pre-run geometry feedback (before spending GPU time)

Most broken simulations are geometry mistakes (misplaced pivot, capped outlet,
feed rectangle overlapping a wall, inverted rotation direction, m-vs-mm scale).
Verify geometry before launching a pour:

```sh
bean-simulation inspect scene.npz
bean-simulation check scene.npz --strict --json
bean-simulation usd scene.npz                 # writes scene.usda (mm, +Z up)
```

- When the scene comes from a `text-to-cad` model, also take a section or X-ray
  still of the source CAD (`cad model snapshot "$ID" section.png --display xray`
  or `--display '{"clip": {"axis": "x", "at": 0.0}}'`) at the mechanism's start
  and drive poses so you can verify rotation sign and pocket clearance.
- Opening `scene.usda` in Omniverse Realtime Viewer (`ovrtx`), `usdview` or
  Blender shows `/World/Walls/*` translucent (`displayOpacity = 0.4`) and
  `/World/Sensors/*` as translucent green horizontal disks with exact
  `beansim:radius_mm` attributes—immediately exposing misplaced disks or hidden
  baffles.

## 2. Fast 2D replay loop (`replay.html`)

Generate a self-contained HTML replay from any hash-verified run folder:

```sh
bean-simulation replay runs/cand/8
```

`replay.html` validates `scene.npz` and `trace.npz` against `result.json`
SHA-256 hashes, pre-renders static walls to an offscreen canvas for smooth
playback, and lets you:

- scrub millisecond-by-millisecond (`Space` play/pause, `Left`/`Right` step,
  `0.25×`–`2×` speed);
- highlight any specific **Bean ID** (for example an ID from
  `flow.in_flight(...)["post_stop_leak_ids"]` or
  `flow.settling_anomalies(...)["worst_bean_id"]`) to trace its full centroid
  path and exact crossing times across every sensor.

**Limit of 2D replay:** `replay.html` projects all depths onto `X/Z` and `Y/Z`.
Apparent overlap between a bean dot and a wall edge is **not** evidence of
contact, and a bean tipping sideways can hide behind a single side view. Use
3D OpenUSD or contact diagnostics before calling a pinch real.

## 3. True 3D & Omniverse Realtime Viewer loop (`.usda`)

Export any completed run folder to an OpenUSD ASCII stage (zero extra runtime
dependencies; `upAxis = "Z"`, `metersPerUnit = 0.001`):

```sh
bean-simulation usd runs/cand/8 --stride 5 --shape grooved
```

What the stage contains for Omniverse (`ovrtx` / `ovstage`), `usdview` or
Blender:

| Prim path | Type & visual feedback |
|---|---|
| `/World/Walls/<name>` | `UsdGeomMesh` (`subdivisionScheme = "none"`), translucent walls, time-sampled `xformOp:rotateX` or `xformOp:translate` for prescribed motion, `beansim:name` preserved |
| `/World/Sensors/<name>` | Translucent green disk mesh with `beansim:radius_mm`, `beansim:exited`, `beansim:retained`, `beansim:delivered_g` |
| `/World/Prototypes/Bean` | Grooved or ellipsoid mesh prototype (`pour_mesh`) |
| `/World/Beans` | `UsdGeomPointInstancer` with `positions.timeSamples`, `orientations` (WXYZ), per-bean `scales` from `--lot`, `primvars:displayColor` (green = exited, amber = retained), `beansim:mass_g` and `beansim:exited` |
| `/World/Contacts/ForceChains` | Optional `UsdGeomBasisCurves` overlay showing pinches and multi-bean arches colored amber → crimson by load in N (`beansim:load_N.timeSamples`) |

In an **Omniverse Realtime Viewer (`ovrtx` / `ovstage`)**, this unlocks three
capabilities 2D canvas cannot provide:

1. **Live section planes (`section-views`):** slice right through the hopper
   throat, wheel pocket or chute splitter to see true 3D clearance.
2. **X-ray / wireframe housing (`stylized-visualization/mesh-xray`):** keep
   opaque CAD walls semi-transparent while beans and force chains stay crisp.
3. **Object picking & metadata inspection (`object-selection`, `prim-info-display`):**
   click any wall, sensor or bean instance to read its `beansim:*` attributes.

### Adding 3D pinch & multi-bean arch overlays from an adapter

When a device adapter collects per-ms contact pairs (e.g., DEME
`GetContactDetailedInfo`), convert `contacts.opposed()` or `contacts.bridges()`
results into 3D curves inside the exported `.usda`:

```python
import numpy as np
from bean_simulation.usd import contact_segments, export_run

with np.load("runs/cand/8/trace.npz", allow_pickle=False) as tr:
    positions = tr["positions"]

# frame_hits[t] is the dict returned by contacts.opposed() or contacts.bridges() at ms t.
segments = contact_segments(positions, frame_hits, obstacle_points={"walls": (0.0, 0.0, 120.0)})
export_run("runs/cand/8", "runs/cand/8/pinches.usda", stride=5, contact_frames=segments)
```

### Live GPU streaming with Newton (`ViewerRTX` / `ViewerUSD`)

When `[newton]` is installed, `newton.viewer.ViewerUSD` and
`newton.viewer.ViewerRTX` can consume transforms directly from `xpbd.samples()`
or `newton.Hinge.samples()` on the GPU without writing intermediate files. Keep
the viewer loop decoupled from physics stepping and validate finite poses before
publishing every frame.

## 4. Show artifacts to the person

After a run or CAD iteration, give the person concrete visual artifacts—not
just numbers:

1. **HTML replay or comparison charts:** if the host exposes an embedded preview
   tool (such as `html_preview` or an app browser pane), show `replay.html` or
   a comparison chart there; otherwise provide the absolute path to
   `runs/.../replay.html`.
2. **3D USD stage:** provide the absolute path to `scene.usda` / `replay.usda`
   (or `pinches.usda`) for opening in Omniverse Realtime Viewer, `usdview` or
   Blender.
3. **CAD updates:** if a visual finding leads to a geometry edit, switch to the
   `cad` skill, show the updated model (`cad_show` / `cad model snapshot`),
   re-export `scene.npz`, and re-run the same seeds to confirm the visual fix
   actually improved crossings and clearance.

Visual review is diagnostic, not proof: always pair what you see in replay or
3D X-ray with quantitative checks (`compare`, `in_flight`, `settling_anomalies`,
and positive/negative contact controls).
