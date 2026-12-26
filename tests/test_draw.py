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


class ChartsTest(unittest.TestCase):
    """Лист характеристик: кривые вместо таблиц с пропорциональными строками."""

    def setUp(self):
        from apool import sheet2
        self.svg = sheet2.sheet()

    def test_a4_landscape(self):
        self.assertIn('width="297.0mm"', self.svg)
        self.assertIn('viewBox="0 0 297.0 210.0"', self.svg)

    def test_four_plots(self):
        for n in ("1. ШАР ДОЕХАЛ И УДАРИЛ", "2. ПЯТНО КОНТАКТА", "3. РЕЖИМ УДЕРЖАНИЯ",
                  "4. ДВА РАЗНЫХ ПОРОГА"):
            self.assertIn(n, self.svg)

    def test_curves_are_dense(self):
        # каждая кривая — десятки точек, а не три строки таблицы
        import re
        for d in re.findall(r'<path d="(M [^"]+)"', self.svg):
            self.assertGreater(d.count("L"), 50)

    def test_table_charts_removed_from_layout(self):
        # на компоновочном листе не осталось таблиц, где строки тянутся пропорционально
        self.assertNotIn("БОКОВАЯ ПОПРАВКА", draw.sheet())
        self.assertNotIn("КОНТАКТ НА УДАРЕ", draw.sheet())

    def test_no_css_variables(self):
        self.assertNotIn("var(--", self.svg)


class MassChartsTest(unittest.TestCase):
    """Лист варианта 4: те же требования к плотности кривых и детерминизму."""

    @classmethod
    def setUpClass(cls):
        from apool import sheet4
        cls.svg = sheet4.sheet()

    def test_a4_landscape(self):
        self.assertIn('width="297.0mm"', self.svg)
        self.assertIn('viewBox="0 0 297.0 210.0"', self.svg)

    def test_four_plots(self):
        for n in ("1. РАЗГОН ОТ ВЫНОСА", "2. ПОПРАВКА ПОЛНЫМ ХОДОМ",
                  "3. ВРЕМЯ ХОДА", "4. ФАЗА ОСИ"):
            self.assertIn(n, self.svg)

    def test_curves_are_dense(self):
        import re
        for d in re.findall(r'<path d="(M [^"]+)"', self.svg):
            self.assertGreater(d.count("L"), 50)

    def test_geometry_claim_is_visible(self):
        from apool import mass
        self.assertIn(f"{mass.max_offset_mm():.1f} мм", self.svg)
        self.assertIn("25 мм НЕ ВЛЕЗАЮТ", self.svg)

    def test_deterministic(self):
        from apool import sheet4
        self.assertEqual(sheet4.sheet(), sheet4.sheet())

    def test_no_css_variables(self):
        self.assertNotIn("var(--", self.svg)


if __name__ == "__main__":
    unittest.main(verbosity=2)
