"""Чертёж как артефакт: собирается, детерминирован, содержит ключевые размеры.

Смысл: fig/apool-layout.svg коммитится в git. Если генератор начнёт выдавать
другой файл на тех же параметрах, `make verify` это покажет — и никто не будет
править SVG руками.
"""

import unittest

from apool import draw
from apool import params as P


class SheetTest(unittest.TestCase):
    def setUp(self):
        self.svg = draw.sheet()

    def test_valid_root(self):
        self.assertTrue(self.svg.startswith("<svg"))
        self.assertTrue(self.svg.rstrip().endswith("</svg>"))

    def test_a4_landscape(self):
        self.assertIn('width="297.0mm"', self.svg)
        self.assertIn('height="210.0mm"', self.svg)
        self.assertIn('viewBox="0 0 297.0 210.0"', self.svg)

    def test_key_dimensions_present(self):
        self.assertIn("57.15", self.svg)
        self.assertIn("%.2f" % (2 * (P.BALL_D / 2 - P.WALL)), self.svg)
        self.assertIn("&#216;34", self.svg)

    def test_all_positions_numbered(self):
        for n, _, _ in __import__("apool.ball", fromlist=["x"]).mass_budget()[:12]:
            with self.subTest(position=n):
                self.assertIn(f">{n}</text>", self.svg)

    def test_no_css_variables(self):
        # cairosvg не понимает var(--x): в PDF всё должно быть уже подставлено
        self.assertNotIn("var(--", self.svg)

    def test_deterministic(self):
        self.assertEqual(draw.sheet(), draw.sheet())


if __name__ == "__main__":
    unittest.main(verbosity=2)
