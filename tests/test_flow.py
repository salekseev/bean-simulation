# SPDX-FileCopyrightText: 2026 Stas Alekseev
# SPDX-License-Identifier: MPL-2.0
import unittest

import numpy as np

from bean_simulation.flow import discharge, settling_gain_mm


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
