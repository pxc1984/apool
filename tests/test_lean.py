"""Числа Lean-бейзлайна — константы, и связь между ними обязана держаться.

Тест падает, если кто-то поправит константу в `apool/lean.py` так, что она
разойдётся с теоремой: b = 6R/5, предел скорости из `feasible_iff_speed`,
порядок границ допуска, достижимость только дальних углов.
"""

import math
import unittest

from apool import lean, params as P


class LeanConstantsTest(unittest.TestCase):
    def test_b_required_is_six_fifths_of_radius(self):
        """Apool.far_offset_generic: b = 6R/5, инвариант для дальнего угла."""
        self.assertAlmostEqual(lean.b_req_mm(lean.POOL_R_MM), lean.POOL_B_REQ_MM,
                               places=2)
        self.assertAlmostEqual(lean.b_req_mm(lean.PYR_R_MM), lean.PYR_B_REQ_MM,
                               places=2)

    def test_speed_limit_constants_are_derived(self):
        """2.441 и 2.199 — результат формулы, а не набранное число.

        Находка 3 ревью it5: три описания возможностей разошлись, потому что
        предел печатался из трёх мест. Здесь константа обязана сойтись с
        формулой ровно в том виде, в каком её даёт теорема.
        """
        for a, s, b, v in (
            (lean.POOL_A_MPS2, lean.POOL_S_M, lean.POOL_B_REQ_MM,
             lean.POOL_SPEED_LIMIT_MPS),
            (lean.PYR_A_MPS2, lean.PYR_S_M, lean.PYR_B_REQ_MM,
             lean.PYR_SPEED_LIMIT_MPS),
        ):
            self.assertAlmostEqual(lean.speed_limit_mps(a, s, b), v, places=3)

    def test_lean_limit_is_not_the_article_limit(self):
        """Предел бейзлайна (a = 0.2899) — не предел Ø68: их нельзя путать."""
        from apool import mass
        art = mass.speed_limit_mps(P.PYR68)
        self.assertNotAlmostEqual(art, lean.PYR_SPEED_LIMIT_MPS, places=2)
        self.assertGreater(art, 2.9)

    def test_bmax_is_diameter(self):
        """Apool.offset_le_twoR: b ≤ 2R; pool_bmax/pyr_bmax."""
        self.assertAlmostEqual(2 * lean.POOL_R_MM, lean.POOL_BMAX_MM, places=6)
        self.assertAlmostEqual(2 * lean.PYR_R_MM, lean.PYR_BMAX_MM, places=6)
        self.assertLess(lean.POOL_B_REQ_MM, lean.POOL_BMAX_MM)
        self.assertLess(lean.PYR_B_REQ_MM, lean.PYR_BMAX_MM)

    def test_tolerance_contains_required_and_window_is_tighter(self):
        """допуск ⊃ b_треб ⊃ строгое окно; границы упорядочены."""
        for lo, hi, b in ((*lean.POOL_TOL_MM, lean.POOL_B_REQ_MM),
                          (*lean.PYR_TOL_MM, lean.PYR_B_REQ_MM)):
            self.assertLess(lo, b)
            self.assertLess(b, hi)
        for wlo, whi, lo, hi in ((*lean.POOL_WINDOW_MM, *lean.POOL_TOL_MM),
                                 (*lean.PYR_WINDOW_MM, *lean.PYR_TOL_MM)):
            self.assertLessEqual(lo, wlo)
            self.assertLessEqual(whi, hi)

    def test_speed_limit_follows_feasible_criterion(self):
        """Apool.feasible_iff_speed: v ≤ sqrt(500·a·s²/b)."""
        self.assertTrue(lean.speed_limit_ok(lean.POOL_A_MPS2, lean.POOL_S_M,
                                            lean.POOL_B_REQ_MM,
                                            lean.POOL_SPEED_LIMIT_MPS))
        self.assertTrue(lean.speed_limit_ok(lean.PYR_A_MPS2, lean.PYR_S_M,
                                            lean.PYR_B_REQ_MM,
                                            lean.PYR_SPEED_LIMIT_MPS))
        # и предел реально держится на границе: при v чуть выше — критерий нарушен
        v = lean.POOL_SPEED_LIMIT_MPS
        cap = 500.0 * lean.POOL_A_MPS2 * lean.POOL_S_M ** 2 / v ** 2
        self.assertAlmostEqual(cap, lean.POOL_B_REQ_MM, delta=0.1)

    def test_only_two_far_corners(self):
        """Apool.verdict_two_far_corners: средние и ближние недостижимы."""
        self.assertEqual(len(lean.FAR_CORNERS), 2)
        self.assertFalse(lean.MID_NEAR_REACHABLE)


if __name__ == "__main__":
    unittest.main(verbosity=2)
