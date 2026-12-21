# SPDX-FileCopyrightText: 2026 Stas Alekseev
# SPDX-License-Identifier: MPL-2.0
import tempfile
import unittest
from pathlib import Path

import numpy as np
from test_scene import fixture
from test_study import mock_deme_solver

from bean_simulation.flow import discharge, settling_gain_mm
from bean_simulation.measurements import calibrate, sample_lot
from bean_simulation.study import Study, compare, run


class Measurements(unittest.TestCase):
    def setUp(self):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.root = Path(tmp.name)
        self.lot = self.root / "lot.csv"
        self.lot.write_text("length_mm,width_mm,thickness_mm,mass_g\n9,6,4,0.1\n12,8,6,0.2\n")
        self.bench = self.root / "bench.csv"
        self.bench.write_text("slide_deg,drop_mm,rebound_mm\n30,,\n,100,25\n,64,16\n")

    def test_paired_rows_and_flow_frame(self):
        beans, digest = sample_lot(self.lot, 20, 7)
        self.assertEqual((beans, digest), sample_lot(self.lot, 20, 7))
        self.assertEqual({(b.length_mm, b.width_mm, b.thickness_mm, b.mass_g) for b in beans},
                         {(9, 6, 4, .1), (12, 8, 6, .2)})
        for bean in beans:
            offsets, r = bean.geometry()
            np.testing.assert_allclose(np.ptp(offsets, axis=0)+2*r,
                                       [bean.length_mm, bean.width_mm, bean.thickness_mm])

    def test_bad_lots_are_not_silently_resampled(self):
        for row in ("0,6,4,.1", "9,4,6,.1", "9,6,4,nan", "9,6,4,-1", "9,6,4,", "20,6,4,.1"):
            self.lot.write_text("length_mm,width_mm,thickness_mm,mass_g\n" + row + "\n")
            with self.subTest(row=row), self.assertRaises(ValueError):
                sample_lot(self.lot, 1, 8)

    def test_large_bean_must_fit_before_running_a_solver(self):
        path = self.root / "scene.npz"
        fixture().save(path)
        self.lot.write_text("length_mm,width_mm,thickness_mm,mass_g\n31,20,15,1\n")
        with self.assertRaisesRegex(ValueError, "too large"):
            run(path, Study(), self.root / "trial", lot=self.lot)

    def test_calibration_and_impossible_rebounds(self):
        params = calibrate(self.bench)
        self.assertAlmostEqual(params["mu"], 1/np.sqrt(3))
        self.assertEqual(params["wall_restitution"], .5)
        self.assertEqual(params["bounce_trials"], 2)
        for row in ("", ",100,101", ",0,0", "90,100,25", ",10,nan", ",100,"):
            self.bench.write_text("slide_deg,drop_mm,rebound_mm\n30,,\n" + row + "\n")
            with self.subTest(row=row), self.assertRaises(ValueError):
                calibrate(self.bench)

    def test_per_id_mass_ties_retention_and_energy(self):
        result = discharge([.5, .2, np.nan, .2], .1, .2, [.07, .16, .19, .13])
        self.assertAlmostEqual(result["delivered_g"], .36)
        self.assertAlmostEqual(result["post_stop_g"], .07)
        with self.assertRaises(ValueError):
            discharge([.1, .2], 0, .2, [.2])
        p = np.array([[0, 0, 0], [0, 0, 10]], float)
        self.assertAlmostEqual(settling_gain_mm(7.5, p, p, .001, [.1, .3]), 0)

    def test_study_records_samples_and_rejects_unmatched_calibration(self):
        path = self.root / "scene.npz"
        fixture().save(path)
        args = Study(count=2, backend="deme", drive_ms=120, hold_ms=10)
        with mock_deme_solver():
            result = run(path, args, self.root / "a", lot=self.lot, calibration=self.bench)
            self.assertEqual(result["parameters"]["wall_restitution"], .5)
            self.assertEqual(result["sensors"]["release"]["exited"], 2)
            self.assertAlmostEqual(result["sensors"]["release"]["delivered_g"],
                                   sum(b["mass_g"] for b in result["lot"]["beans"]))
            with self.assertRaisesRegex(ValueError, "calibration"):
                compare(result, {**result, "calibration": None})
            with self.assertRaisesRegex(ValueError, "lot"):
                compare(result, {**result, "lot": None})
            with self.assertRaisesRegex(ValueError, "override"):
                run(path, Study(mu=.4), self.root / "b", calibration=self.bench)
