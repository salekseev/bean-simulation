# SPDX-FileCopyrightText: 2026 Stas Alekseev
# SPDX-License-Identifier: MPL-2.0
# /// script
# dependencies = ["cad[build123d]", "numpy"]
# ///
"""Build a paddle in assembly pose. Use with rotary.json."""
from build123d import Box, Pos
from bean_simulation.cad import mesh
from hopper import hopper

scene = hopper()
axis = (0, 0, 19)
paddle = Pos(*axis) * Box(24, 24, 2)
scene.wall("paddle", *mesh([paddle], axis), pivot=axis)
scene.save("rotary.npz")
