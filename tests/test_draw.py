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
        for n in ("1. НАПРАВЛЕНИЯ ТЯГИ", "2. ПЕРЕВОРОТ 180°",
                  "3. ДЕРЖАТЬ ВЫНОС", "4. v_min ПРИ ДОСТИЖИМОМ ФИКСИРОВАННОМ ПЛЕЧЕ"):
            self.assertIn(n, self.svg)

    def test_curves_are_dense(self):
        import re
        for d in re.findall(r'<path d="(M [^"]+)"', self.svg):
            self.assertGreater(d.count("L"), 50)

    def test_geometry_claim_is_visible(self):
        from apool import mass
        self.assertIn(f"{mass.max_offset_mm():.1f} мм", self.svg)
        self.assertIn(f"{mass.load_envelope_mm(P.ACTIVE):.2f}", self.svg)

    def test_nothing_is_drawn_off_the_sheet(self):
        """Линия за пределами A4 — та же ошибка, что перевёрнутая ось.

        Ловится на `y = -24` от потолка μ·g, который не влезал в диапазон
        панели: cairosvg такой SVG обрежет молча, и на листе не будет ни
        потолка, ни ошибки.
        """
        import re
        for d in re.findall(r'<path d="M ([^"]+)"', self.svg):
            for pair in d.split("L"):
                x, y = (float(v) for v in pair.split()[:2])
                self.assertTrue(0.0 <= x <= 297.0, f"x={x} за листом")
                self.assertTrue(0.0 <= y <= 210.0, f"y={y} за листом")
        for line in re.findall(r"<line [^>]+>", self.svg):
            for attr, limit in (("x1", 297.0), ("x2", 297.0),
                                ("y1", 210.0), ("y2", 210.0)):
                m = re.search(rf'{attr}="([-\d.]+)"', line)
                self.assertIsNotNone(m, f"нет {attr} в {line}")
                v = float(m.group(1))
                self.assertTrue(0.0 <= v <= limit, f"{attr}={v} за листом: {line}")

    def test_numbers_on_sheet_match_model(self):
        from apool import mass
        from apool import params as P
        s = P.ACTIVE
        self.assertIn(f"{mass.torque_nm(s)*1000:.2f} мН·м", self.svg)
        self.assertIn(f"{mass.accel_axis_mps2(s):.2f} м/с²", self.svg)
        self.assertIn(f"{mass.flip_kinematics(s, P.MS_BATT_V, 180.0)[0]*1000:.0f} мс", self.svg)
        self.assertIn(f"{mass.hold_current_a(s, 1.0)*1000:.0f} мА", self.svg)
        self.assertIn(f"{mass.v_min_for_e_mm(mass.com_offset_states(s)[0][1], s):.3f}", self.svg)
        self.assertIn(f"e = {mass.com_offset_states(s)[0][1]:.2f} мм", self.svg)
        # stall на шине, а не на паспортных 6 В
        self.assertIn(f"{mass.motor_stall_current_a(P.MS_BATT_V)*1000:.0f} мА", self.svg)

    def test_deterministic(self):
        from apool import sheet4
        self.assertEqual(sheet4.sheet(), sheet4.sheet())

    def test_no_css_variables(self):
        self.assertNotIn("var(--", self.svg)


if __name__ == "__main__":
    unittest.main(verbosity=2)
