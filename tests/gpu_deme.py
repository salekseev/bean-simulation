# SPDX-FileCopyrightText: 2026 Stas Alekseev
# SPDX-License-Identifier: MPL-2.0
"""CUDA GPU regression tests for DEME mesh-wall material assignment (#18).

Kept outside test_*.py discovery so NumPy-only CI runs `unittest discover -s tests`
with zero skipped tests. Run on a CUDA host with `[deme]`:

    uv run --no-sync python -m unittest tests/gpu_deme.py -v
"""
import subprocess
import sys
import tempfile
import unittest
from pathlib import Path

import numpy as np

from bean_simulation.engine import MM, _template, materials
from bean_simulation.scene import Scene
from bean_simulation.study import available

BOX_FACES = np.array([
    [0, 1, 3], [0, 3, 2], [4, 6, 7], [4, 7, 5], [0, 4, 5], [0, 5, 1],
    [2, 3, 7], [2, 7, 6], [0, 2, 6], [0, 6, 4], [1, 5, 7], [1, 7, 3],
])
REPO = Path(__file__).resolve().parent.parent


def _read_vtk_materials(solver, tmp, n_tris):
    vtk = tmp / "walls.vtk"
    solver.WriteMeshFile(str(vtk))
    solver.WriteMeshFile(str(tmp / "sync.vtk"))
    text = vtk.read_text().split("SCALARS material")[1].split("\n")[2:]
    vals = [int(float(tok)) for line in text for tok in line.split() if tok]
    return vals[:n_tris]


@unittest.skipUnless(available()["cuda"] and available()["deme"], "requires CUDA and [deme]")
class DEMEMeshMaterialTests(unittest.TestCase):
    def test_issue18_box_plate_friction_and_wall_materials(self):
        import deme as de

        vertices = np.array([[x, y, z] for x in (-60, 60) for y in (-30, 30) for z in (-8, 0)], float)
        offsets = [[0, 0, 0], [.005, 0, 0], [-.005, 0, 0], [0, .005, 0], [0, -.005, 0]]
        for mu in (0.20, 0.70):
            with self.subTest(mu=mu), tempfile.TemporaryDirectory() as td:
                tmp = Path(td)
                solver = de.DEMSolver(1)
                solver.SetVerbosity("ERROR")
                solver.SetMeshOutputFormat("VTK")
                solver.SetMeshOutputContent(["XYZ", "MAT"])
                bean, wall = materials(solver, mu=mu)
                clump = solver.LoadClumpType(1.5e-4, [2e-9, 2e-9, 4e-9], [.001] * 5, offsets, bean)
                template = _template(solver, wall, tmp / "plate.obj", vertices, BOX_FACES)
                plate = solver.AddMeshFromTemplate(template, [0, 0, 0])
                plate.SetFamily(2)
                plate.SetContactRadius(0.)
                plate.SetMass(1.)
                plate.SetMOI([1.] * 3)
                batch = solver.AddClumps(clump, [[-.04, 0, .00101]])
                batch.SetFamily(1)
                tracked = solver.Track(batch)
                solver.SetFamilyFixed(2)
                solver.InstructBoxDomainDimension([-.2, .2], [-.2, .2], [-.1, .1])
                solver.SetGravitationalAcceleration([9.81, 0, -9.81])
                solver.SetTimeStepSize(25e-6)
                solver.SetMaxVelocity(5.)
                solver.SetInitBinSize(.02)
                solver.Initialize()

                mats = _read_vtk_materials(solver, tmp, len(BOX_FACES))
                self.assertEqual(mats, [1] * len(BOX_FACES))

                solver.DoDynamicsThenSync(.02)
                v0 = tracked.Vel()[0]
                solver.DoDynamicsThenSync(.03)
                v1 = tracked.Vel()[0]
                measured = 1.0 - (v1 - v0) / .03 / 9.81
                self.assertAlmostEqual(measured, mu, delta=0.02)

    def test_issue18_example_scenes_assign_wall_material_to_every_triangle(self):
        import deme as de

        for script, npz_name in (("examples/hopper.py", "hopper.npz"),
                                 ("examples/vibrating_chute.py", "chute.npz")):
            with self.subTest(scene=npz_name), tempfile.TemporaryDirectory() as td:
                tmp = Path(td)
                subprocess.run([sys.executable, str(REPO / script)], cwd=tmp, check=True)
                scene = Scene.load(tmp / npz_name)
                solver = de.DEMSolver(1)
                solver.SetVerbosity("ERROR")
                solver.SetMeshOutputFormat("VTK")
                solver.SetMeshOutputContent(["XYZ", "MAT"])
                _bean, wall = materials(solver, mu=0.25)
                total_tris = 0
                for idx, (_, (v, f, pivot)) in enumerate(scene.walls.items()):
                    template = _template(solver, wall, tmp / f"wall_{idx}.obj", v, f)
                    obj = solver.AddMeshFromTemplate(template, (pivot * MM).tolist())
                    obj.SetFamily(2)
                    obj.SetContactRadius(0.)
                    obj.SetMass(1.)
                    obj.SetMOI([1.] * 3)
                    total_tris += len(f)
                solver.SetFamilyFixed(2)
                solver.InstructBoxDomainDimension([-.5, .5], [-.5, .5], [-.5, .5])
                solver.SetGravitationalAcceleration([0, 0, -9.81])
                solver.SetTimeStepSize(25e-6)
                solver.SetMaxVelocity(5.)
                solver.SetInitBinSize(.04)
                solver.Initialize()

                mats = _read_vtk_materials(solver, tmp, total_tris)
                self.assertEqual(mats, [1] * total_tris)


if __name__ == "__main__":
    unittest.main()
