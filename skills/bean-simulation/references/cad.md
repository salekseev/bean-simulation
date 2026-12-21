<!-- SPDX-License-Identifier: MIT -->
# Export collision geometry

Use the CAD skill for shapes. Write a separate export script beside the model.
Run it with `cad run --with bean-simulation export.py`, or pass
`--with /absolute/path/to/bean-simulation` to use a source checkout.

```python
from bean_simulation.cad import mesh
from bean_simulation.scene import Scene

# All datums and assembly-pose build123d shapes come from the device model.
scene = Scene(feed=(xmin, xmax, ymin, ymax), rim=rim_z)
scene.wall("hopper", *mesh(fixed_solids))
scene.wall("wheel", *mesh([wheel], axle), pivot=axle)
scene.sensor("release", release_center, release_radius)
scene.sensor("delivery", nozzle_center, nozzle_radius)
scene.save("scene.npz")
```

Use mm and +Z up. `mesh` welds each solid independently and subtracts the
pivot once. Do not pass a print orientation or subtract the pivot again.
The feed rectangle must fit inside the open rim. Sensors are horizontal
disks, not walls. Inspect world bounds and ensure the outlet is uncapped;
`bean-simulation check --strict` also warns on coplanar capped sensors, feeds
disjoint from wall XY bounds and meter-scale walls. Export a static scene with
`bean-simulation usd scene.npz` (and take a section `cad model snapshot` of
the source CAD) to visually verify pivots, feed opening and clearance before
pouring.

## Planted-fault device checks

The generic checker cannot infer intended assembly datums. Pair every device
export with a CPU unit test that verifies:

- world bounds, pivot positions and open outlet on the real export;
- a planted broken scene (e.g. a cap across the outlet disk, a shifted pivot or
  a missing wall) is actively rejected by your device check.

Record any omitted CAD features (fasteners, buried cuts, lids) in the export
script and study report.
