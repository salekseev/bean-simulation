# SPDX-FileCopyrightText: 2026 Stas Alekseev
# SPDX-License-Identifier: MPL-2.0
import unittest

import numpy as np

from bean_simulation.contacts import bridges, opposed, pinch_events


class Pinches(unittest.TestCase):
    def test_same_bean_opposing_load_required(self):
        drive = (2, 9, (1, 0, 0))
        wall = (2, 8, (-1, 0, 0))
        self.assertEqual(opposed([drive, wall], 9, {8}), {(2, 8): 1.})
        self.assertEqual(opposed([drive, (8, 2, (1, 0, 0))], 9, {8}), {(2, 8): 1.})
        for extra in [(3, 8, (-1, 0, 0)), (2, 8, (0, 0, 0)), (2, 8, (1, 0, 0)), (2, 4, (-1, 0, 0))]:
            self.assertFalse(opposed([drive, extra], 9, {8}))
        # Planted hardware-to-hardware pairs must never treat an obstacle as a pinched grain.
        self.assertEqual(opposed([(9, 8, (1, 0, 0)), (8, 7, (-1, 0, 0))], 9, {8, 7}), {})

    def test_multi_bean_bridge_and_gravity_pile_rejection(self):
        # Planted 2-bean arch: driver 9 pushes bean 1 (+5, 0, 0); bean 2 pushes bean 1 (-4.8, 0, 0);
        # wall 8 pushes bean 2 (-4.9, 0, 0). Neither bean alone touches both driver and wall.
        arch2 = [(1, 9, (5.0, 0.0, 0.0)), (1, 2, (-4.8, 0.0, 0.0)), (2, 8, (-4.9, 0.0, 0.0))]
        self.assertEqual(opposed(arch2, 9, {8}), {})
        self.assertEqual(bridges(arch2, 9, {8}), {((1, 2), 8): 4.8})
        self.assertEqual(bridges(arch2, 9, {8}, max_hops=1), {})

        # Planted 3-bean angled arch.
        arch3 = [
            (1, 9, (4.0, 0.0, 0.0)),
            (1, 2, (-3.0, -1.0, 0.0)),
            (2, 3, (-2.0, -2.0, 0.0)),
            (3, 8, (-1.5, -1.5, 0.0)),
        ]
        hits3 = bridges(arch3, 9, {8}, max_hops=3)
        self.assertIn(((1, 2, 3), 8), hits3)
        self.assertAlmostEqual(hits3[(1, 2, 3), 8], np.hypot(1.5, 1.5))

        # Negative control: gravity pile where lateral wheel graze is orthogonal to vertical weight.
        pile = [(1, 9, (0.0, 0.1, 0.0)), (1, 2, (0.0, 0.0, 0.002)), (2, 8, (0.0, 0.0, 0.004))]
        self.assertEqual(bridges(pile, 9, {8}), {})

        # Consistency with opposed() at max_hops=1.
        single = [(2, 9, (1.0, 0.0, 0.0)), (2, 8, (-0.7, 0.0, 0.0))]
        self.assertEqual(bridges(single, 9, {8}, max_hops=1), {((2,), 8): 0.7})
        with self.assertRaises(ValueError):
            bridges(single, 9, {8}, max_hops=0)

    def test_separate_release_stall_and_wedge(self):
        t = np.arange(201) / 1000
        loaded = [{(1, 8): .1}] * len(t)
        demand = t * 60
        def events(contacts, travel, torque=1, command=demand, **kw):
            return pinch_events(t, travel, command, np.full(len(t), torque), contacts, **kw)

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

        # Planted 2 ms contact chatter dropout inside a 180 ms stall:
        # split when max_gap_s=0 (default), bridged into a wedge when max_gap_s=0.005.
        chatter = loaded[:90] + [{}] * 2 + loaded[:90] + [{}] * 19
        split = events(chatter, zero)
        self.assertEqual(len(split), 2)
        self.assertFalse(any(row["wedge"] for row in split))
        merged = events(chatter, zero, max_gap_s=0.005)
        self.assertEqual(len(merged), 1)
        self.assertTrue(merged[0]["wedge"])
        # 21 ms gap remains separate even with max_gap_s=0.005.
        still_split = events(loaded[:90] + [{}] * 21 + loaded[:90], zero, max_gap_s=0.005)
        self.assertEqual(len(still_split), 2)
        self.assertFalse(any(row["wedge"] for row in still_split))
