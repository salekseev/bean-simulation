# SPDX-FileCopyrightText: 2026 Stas Alekseev
# SPDX-License-Identifier: MPL-2.0
import unittest

import numpy as np

from bean_simulation.contacts import opposed, pinch_events


class Pinches(unittest.TestCase):
    def test_same_bean_opposing_load_required(self):
        drive = (2, 9, (1, 0, 0))
        wall = (2, 8, (-1, 0, 0))
        self.assertEqual(opposed([drive, wall], 9, {8}), {(2, 8): 1.})
        self.assertEqual(opposed([drive, (8, 2, (1, 0, 0))], 9, {8}), {(2, 8): 1.})
        for extra in [(3, 8, (-1, 0, 0)), (2, 8, (0, 0, 0)), (2, 8, (1, 0, 0)), (2, 4, (-1, 0, 0))]:
            self.assertFalse(opposed([drive, extra], 9, {8}))

    def test_separate_release_stall_and_wedge(self):
        t = np.arange(201) / 1000
        loaded = [{(1, 8): .1}] * len(t)
        demand = t * 60
        def events(contacts, travel, torque=1, command=demand):
            return pinch_events(t, travel, command, np.full(len(t), torque), contacts)

        zero = np.zeros_like(t)
        self.assertFalse(events([{}] * len(t), zero))
        self.assertFalse(events(loaded, zero, command=zero))
        brief = events([{}] * 99 + loaded[:1] + [{}] * 101, demand)
        self.assertEqual(len(brief), 1)
        self.assertTrue(brief[0]["unloaded_during_drive"])
        self.assertFalse(brief[0]["wedge"])
        self.assertFalse(events(loaded, zero, torque=0)[0]["wedge"])
        self.assertFalse(events(loaded, demand)[0]["wedge"])
        self.assertTrue(events(loaded, zero)[0]["wedge"])
        separate = events(loaded[:90] + [{}] * 21 + loaded[:90], zero)
        self.assertEqual(len(separate), 2)
        self.assertFalse(any(row["wedge"] for row in separate))
        self.assertTrue(events(loaded, np.maximum(demand - 7, 0))[0]["wedge"])
