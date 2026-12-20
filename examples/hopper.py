# SPDX-FileCopyrightText: 2026 Stas Alekseev
# SPDX-License-Identifier: MPL-2.0
"""Open square funnel, in mm. An illustrative mesh, not a production device."""
from bean_simulation.scene import Scene


def hopper():
    scene = Scene((-20, 20, -20, 20), 45)
    rings = [[(x*r, y*r, z) for x, y in ((-1,-1), (1,-1), (1,1), (-1,1))]
             for r, z in ((12, 0), (25, 40))]
    faces = []
    for i in range(4):
        j = (i+1) % 4
        faces.extend([(i, i+4, j+4), (i, j+4, j)])
    scene.wall("funnel", rings[0] + rings[1], faces)
    scene.sensor("release", (0, 0, 0), 18)
    scene.sensor("delivery", (0, 0, -30), 32)
    return scene


if __name__ == "__main__":
    hopper().save("hopper.npz")
