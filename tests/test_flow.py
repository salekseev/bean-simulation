# SPDX-FileCopyrightText: 2026 Stas Alekseev
# SPDX-License-Identifier: MPL-2.0
import unittest

import numpy as np

from bean_simulation.flow import (check_containment, discharge, in_flight,
                                  settling_anomalies, settling_gain_mm)


class Flow(unittest.TestCase):
    def test_settling_energy(self):
        # Two equal beans fall 10 mm. A sudden 1 m/s sideways impulse on one
        # exceeds the entire population's available gravitational energy.
        old = np.zeros((2, 3))
        self.assertLess(settling_gain_mm(10., old, old, .001), 0)
        new = old.copy()
        new[0, 0] = 1.
        self.assertAlmostEqual(settling_gain_mm(10., old, new, .001), 1000 / (4 * 9.81) - 10)

    def test_tied_late_arrivals_and_stop_boundary(self):
        result = discharge([.41, np.nan, .1, .3, .41], .1, .1 + .2, .15)
        self.assertEqual(result["arrival_ids"], [2, 3, 0, 4])
        self.assertEqual(result["arrival_s"], [.1, .3, .41, .41])
        self.assertEqual(result["pre_run_exits"], 1)
        self.assertEqual(result["drive_exits"], 1)
        self.assertEqual(result["post_stop_exits"], 2)
        self.assertEqual(result["min_interval_s"], 0.)
        self.assertAlmostEqual(result["last_late_s"], .11)
        self.assertAlmostEqual(result["post_stop_g"], .30)
        self.assertEqual(result["retained"], 1)

    def test_no_flow(self):
        result = discharge([np.nan], 0., 1., .15)
        self.assertIsNone(result["min_interval_s"])
        self.assertIsNone(result["last_late_s"])
        self.assertEqual(result["delivered_g"], 0.)

    def test_bad_sample_is_not_retention(self):
        with self.assertRaises(ValueError):
            discharge([np.inf], 0., 1., .15)

    def test_settling_anomalies_catches_single_rogue_bean_diluted_in_mean(self):
        # 100 beans fall physically under gravity from z=100 mm onto a z=70 mm floor, then bean 7 gets a 4 m/s kick.
        t_ms = np.arange(102) * 0.001
        z_curve = np.maximum(70.0, 100.0 - 0.5 * 9810.0 * t_ms ** 2)
        frames = np.zeros((len(t_ms), 100, 3))
        frames[:, :, 2] = z_curve[:, None]
        frames[-1, 7, 0] = 4.0  # 4 mm in 1 ms -> 4 m/s (~815 mm equivalent height!)
        # Population mean vs initial height is still negative (diluted across 100 beans).
        self.assertLess(settling_gain_mm(100.0, frames[-2], frames[-1], 0.001), 0.0)
        diag = settling_anomalies(frames, 0.001)
        self.assertLess(diag["mean_gain_mm"], 0.01)
        self.assertGreater(diag["max_step_gain_mm"], 5.0)
        self.assertGreater(diag["max_bean_gain_mm"], 700.0)
        self.assertAlmostEqual(diag["max_speed_m_s"], 4.0)
        self.assertEqual(diag["worst_bean_id"], 7)
        self.assertEqual(diag["worst_step"], len(t_ms) - 1)

    def test_containment_rejects_spilled_bean(self):
        pts = np.array([[0.0, 0.0, -5.0], [50.0, 0.0, -5.0]])
        check_containment(pts, np.array([0.1, 0.2]), 0.0)
        with self.assertRaisesRegex(ValueError, "1"):
            check_containment(pts, np.array([0.1, np.nan]), 0.0)

    def test_in_flight_separates_leak_flight_and_skipped_sensor(self):
        # ID 0: drive delivered; ID 1: in flight at stop; ID 2: post-stop leak & delivered;
        # ID 3: stranded between sensors; ID 4: skipped upstream sensor (unexplained).
        res = in_flight([0.2, 0.3, 0.35, 0.1, np.nan], [0.25, 0.42, 0.48, np.nan, 0.22], 0.3)
        self.assertEqual(res["drive_delivered_ids"], [0])
        self.assertEqual(res["in_flight_delivered_ids"], [1])
        self.assertEqual(res["post_stop_leak_ids"], [2])
        self.assertEqual(res["post_stop_delivered_ids"], [2])
        self.assertEqual(res["stranded_between_ids"], [3])
        self.assertEqual(res["unexplained_delivery_ids"], [4])
