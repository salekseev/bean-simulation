# SPDX-FileCopyrightText: 2026 Stas Alekseev
# SPDX-License-Identifier: MPL-2.0
"""U-channel falling towards -Y. Use with vibration.json."""
from bean_simulation.scene import Scene

scene = Scene((-15, 15, 12, 42), 40)
corners = [(-20, 20), (-20, 0), (20, 0), (20, 20)]
vertices = [(x, y, z+offset) for y, offset in ((-45, 0), (45, 15)) for x, z in corners]
faces = []
for i in range(3):
    faces.extend([(i, i+1, i+5), (i, i+5, i+4)])
scene.wall("tray", vertices, faces)
scene.sensor("exit", (0, -50, -5), 35)
scene.save("chute.npz")
