<!-- SPDX-License-Identifier: MIT -->
# Export collision geometry

Use the CAD skill for shapes. Write a separate export script beside the model.
Run it with `cad run --with bean-simulation export.py` after release or pass
`--with /absolute/path/to/bean-simulation` from a source checkout.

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
disks, not walls. Inspect world bounds and ensure the outlet is uncapped.
Plant an offset pivot or capped outlet in a device test; the generic checker
cannot infer the intended assembly. Record omitted parts and simplifications.
