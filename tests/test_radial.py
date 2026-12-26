"""Радиальный ход груза (итерация 12): масса, геометрия, кинематика, привод.

Тесты намеренно повторяют расчёт НЕЗАВИСИМО там, где это возможно:
мёртвая зона пересчитывается своим перебором, а не подстановкой в функцию;
инъекции (ход 6 мм, axes=2) показывают, что проверки чувствительны к подмене.
"""

import dataclasses
import math
import os
import re
import unittest

from apool import mass, radial
from apool import params as P

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))


def read(name):
    with open(os.path.join(ROOT, name), encoding="utf-8") as f:
        return f.read()


class RadialArticleTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.s = P.PYR68_RADIAL

    def test_article_is_registered_and_is_one_axis(self):
        self.assertIn("pyr68_radial", P.ARTICLES)
        self.assertIn(self.s, P.ARTICLE_LIST)
        self.assertEqual(self.s.axes, 1)
        self.assertEqual(self.s.load_motion, "radial")
        self.assertGreater(self.s.stroke_mm, 0.0)
        # старый шарнирный артикул остаётся на месте
        self.assertIn(P.PYR68, P.ARTICLE_LIST)

    def test_mass_budget_closes(self):
        self.assertLess(abs(mass.closure_error(self.s)), 0.5)
        self.assertEqual(len(mass.mass_budget(self.s)), 2 + len(self.s.parts) + 2)

    def test_budget_is_shell_seam_parts_load_ring(self):
        rows = {name: g for _, name, g in mass.mass_budget(self.s)}
        self.assertAlmostEqual(rows["шов по экватору"], mass.seam_g(self.s), places=6)
        self.assertIn("груз-сектор #1 62.8 г", rows)
        self.assertIn("кольцо Pb на экваторе", rows)

    def test_load_is_a_slug_not_a_sector(self):
        self.assertEqual(mass.load_r1_mm(self.s), 0.0)
        self.assertAlmostEqual(mass.load_r2_mm(self.s),
                               math.hypot(self.s.stroke_mm + self.s.load_len_mm / 2.0,
                                          self.s.load_d_mm / 2.0), places=6)
        self.assertAlmostEqual(mass.load_t_mm(self.s), self.s.load_len_mm)
        self.assertAlmostEqual(mass.load_area_mm2(self.s),
                               math.pi * (self.s.load_d_mm / 2.0) ** 2, places=6)

    def test_ring_fits_and_is_not_a_guess(self):
        self.assertLess(mass.ring_g(self.s), mass.ring_capacity_g(self.s))
        self.assertGreater(mass.ring_half_height_mm(self.s), 0.5)
        self.assertAlmostEqual(mass.ring_clearance_mm(self.s), 0.25)


class RadialLayoutTest(unittest.TestCase):
    def test_zero_intersections_at_zero_and_model_clearance(self):
        for clearance in (0.0, 0.25):
            with self.subTest(clearance=clearance):
                rep = mass.layout(P.PYR68_RADIAL, clearance)
                self.assertEqual(rep.body_cross, ())
                self.assertEqual(rep.body_inside, ())
                self.assertEqual(rep.outside_cavity, ())
                self.assertEqual(rep.thin_shapes, ())
                self.assertTrue(rep.assembles)

    def test_every_part_has_a_shape(self):
        names = {sh.src for sh in mass.shapes(P.PYR68_RADIAL) if sh.src}
        for p in P.PYR68_RADIAL.parts:
            with self.subTest(part=p.name):
                self.assertIn(p.name, names)

    def test_carriage_does_not_reach_shell(self):
        s = P.PYR68_RADIAL
        half = mass.radial_sweep_half_mm(s)
        r = mass.radial_load_r_mm(s)
        corner = math.hypot(half, r)
        self.assertLess(corner, mass.inner_r_mm(s) - 0.25)
        # зазор до внутренней поверхности оболочки по кратчайшему пути
        self.assertGreater(mass.inner_r_mm(s) - corner, 4.0)


class RadialStaticsTest(unittest.TestCase):
    def test_parking_offset_is_small(self):
        e = mass.com_offset_states(P.PYR68_RADIAL)[0][1]
        self.assertLessEqual(e, 0.1)
        self.assertAlmostEqual(e, 0.034, delta=0.008)

    def test_full_extension_offset_is_large(self):
        e = mass.com_offset_states(P.PYR68_RADIAL)[2][1]
        self.assertGreaterEqual(e, 2.5)
        self.assertAlmostEqual(e, 2.695, delta=0.05)

    def test_four_states_including_stuck(self):
        st = mass.com_offset_states(P.PYR68_RADIAL)
        self.assertEqual(len(st), 4)
        labels = [row[0] for row in st]
        self.assertIn("груз втянут к центру", labels)
        self.assertIn("застрял на полном ходе", labels)
        self.assertAlmostEqual(st[2][1], st[3][1])
        self.assertEqual([round(r[1], 9) for r in st],
                         sorted(round(r[1], 9) for r in st))

    def test_parking_v_min_is_below_rolling_threshold(self):
        self.assertLess(mass.v_min_mps(P.PYR68_RADIAL), 0.04)
        self.assertGreater(mass.v_min_states(P.PYR68_RADIAL)[2], 0.25)  # 0.272 м/с

    def test_accel_is_lower_than_hinge_but_same_order(self):
        a = mass.accel_axis_mps2(P.PYR68_RADIAL)
        self.assertAlmostEqual(a, 0.526, delta=0.01)
        self.assertLess(a, mass.accel_axis_mps2(P.PYR68))
        self.assertGreater(a, 0.85 * mass.accel_axis_mps2(P.PYR68))


class RadialKinematicsTest(unittest.TestCase):
    def test_stroke_fits_dose_window_with_margin(self):
        t = radial.stroke_time_s(P.PYR68_RADIAL)
        self.assertLessEqual(t * 1000.0, 96.0)
        self.assertLessEqual(t * 1000.0, 70.0, "нужен запас, а не в притык")
        self.assertLessEqual(radial.stroke_time_s(P.PYR68_RADIAL, 2 * P.MS_BATT_V) * 1000.0, 30.0)

    def test_return_is_spring_only_and_fits(self):
        self.assertLessEqual(radial.return_time_s(P.PYR68_RADIAL) * 1000.0, 96.0)
        self.assertGreater(radial.return_time_s(P.PYR68_RADIAL), 0.0)

    def test_dead_zone_by_independent_enumeration(self):
        s = P.PYR68_RADIAL
        need = mass.thrust_gain_required(s)
        # свой перебор: шаг 0.01°, ищем первую точку ниже порога
        first = None
        for k in range(0, 9001):
            phi = k * 0.01
            if abs(math.cos(math.radians(phi))) < need:
                first = phi
                break
        if first is None:
            self.fail("порог 0.201 не достигается ни в одном направлении")
        expected = 90.0 - first
        self.assertAlmostEqual(mass.dead_zone_deg(s), expected, delta=0.05)
        self.assertAlmostEqual(expected, 11.6, delta=0.1)

    def test_coverage_is_87_percent(self):
        cov = mass.pose_coverage(P.PYR68_RADIAL)
        self.assertAlmostEqual(cov, 1.0 - 2.0 * 11.6 / 180.0, delta=0.002)
        self.assertAlmostEqual(cov * 100.0, 87.1, delta=0.3)

    def test_thrust_gain_curve(self):
        s = P.PYR68_RADIAL
        self.assertAlmostEqual(mass.thrust_gain_by_angle(s, 0.0), 1.0)
        self.assertAlmostEqual(mass.thrust_gain_by_angle(s, 60.0), 0.5)
        self.assertAlmostEqual(mass.thrust_gain_by_angle(s, 90.0), 0.0)
        self.assertAlmostEqual(mass.thrust_gain_by_angle(s, 120.0), 0.5)

    def test_speed_ceiling_and_estimate(self):
        self.assertAlmostEqual(mass.speed_ceiling_mps(P.PYR68_RADIAL), 2.963, delta=0.01)
        self.assertAlmostEqual(mass.speed_estimate_mps(P.PYR68_RADIAL), 2.46, delta=0.05)


class RadialDriveTest(unittest.TestCase):
    def test_rack_pinion_is_chosen_and_fits(self):
        rows = {r["name"]: r for r in radial.candidates(P.PYR68_RADIAL)}
        chosen = rows["рейка m0.5 z18"]
        self.assertIn("ВЫБРАН", chosen["verdict"])
        self.assertLessEqual(chosen["time_ms"], 96.0)
        self.assertGreater(chosen["force_n"], 3.0)

    def test_screws_and_worm_fall_out_by_numbers(self):
        rows = {r["name"]: r for r in radial.candidates(P.PYR68_RADIAL)}
        self.assertGreater(rows["винт M3×0.5"]["time_ms"], 96.0)
        self.assertGreater(rows["винт M5×4 (многоstart)"]["time_ms"], 96.0)
        self.assertGreater(rows["червяк 1:20 + рейка"]["time_ms"], 96.0)
        self.assertGreaterEqual(rows["соленоид 5 В (2 шт)"]["mass_g"], 40.0)

    def test_energy_and_hold_current(self):
        e = radial.energy_per_cycle_j(P.PYR68_RADIAL)
        self.assertAlmostEqual(e * 1000.0, 46.0, delta=3.0)
        i = radial.hold_current_a(P.PYR68_RADIAL)
        self.assertAlmostEqual(i * 1000.0, 234.0, delta=10.0)
        # 200 мА·ч / 234 мА ≈ 0.86 ч — около 51 мин, а не 33 мин шарнира
        self.assertGreater(mass.battery_ah(P.PYR68_RADIAL) / i, 0.8)
        self.assertLess(mass.battery_ah(P.PYR68_RADIAL) / i, 0.95)

    def test_peak_current_within_lipo_burst(self):
        self.assertAlmostEqual(radial.peak_current_a(P.PYR68_RADIAL), 0.4835, delta=0.005)
        self.assertLess(radial.peak_current_a(P.PYR68_RADIAL), 2.0)

    def test_battery_rows_are_not_empty(self):
        rows = radial.battery_rows(P.PYR68_RADIAL)
        self.assertGreaterEqual(len(rows), 6)
        self.assertTrue(any("62" in v for _, v in rows))


class RadialInjectionTest(unittest.TestCase):
    """Инъекции: если поменять ход или число осей, проверки обязаны падать."""

    def test_half_stroke_breaks_full_extension_check(self):
        s = dataclasses.replace(P.PYR68_RADIAL, stroke_mm=6.0)
        e = mass.com_offset_states(s)[2][1]
        self.assertLess(e, 2.5, "с ходом 6 мм проверка e ≥ 2.5 обязана падать")
        self.assertLess(mass.layout(s, 0.25).total_cross_mm3(), 1.0)

    def test_two_axes_break_the_mass_contract(self):
        s = dataclasses.replace(P.PYR68_RADIAL, axes=2)
        # Бюджет перестаёт сходиться: бюджетоописание считает ДВА груза по 65 г,
        # а кольцо подобрано под один; невязка уходит в +65 г, то есть за окно 0.5 г.
        self.assertGreater(abs(mass.closure_error(s)), 60.0)
        self.assertEqual(sum(1 for _, n, _ in mass.mass_budget(s) if "груз-сектор" in n), 2)
        e = mass.com_offset_with_load_mm(s, P.PYR68_RADIAL.stroke_mm)
        self.assertGreater(e, 5.0, "с axes=2 вынос обязан выйти за проектный")

    def test_parking_check_is_sensitive_to_a_part_shift(self):
        parts = list(P.PYR68_RADIAL.parts)
        parts[0] = dataclasses.replace(parts[0], y_mm=parts[0].y_mm + 5.0)
        s = dataclasses.replace(P.PYR68_RADIAL, parts=tuple(parts))
        self.assertGreater(mass.com_offset_mm(s), 0.1)


class RadialHonestMassTest(unittest.TestCase):
    """Итерация 15: канал Ø4 в ползуне снят, бюджет закрыт кольцом.

    Все числа пересчитываются независимо от `mass.py`, чтобы подмена
    `load_g`/`ring_g` или «сплошной» ползун роняли тест.
    """

    def test_load_mass_is_channel_true(self):
        s = P.PYR68_RADIAL
        r = s.load_d_mm / 2.0
        rb = s.load_bore_mm / 2.0
        indep = P.MS_MASS_RHO * math.pi * (r * r - rb * rb) * s.load_len_mm * 1e-6
        self.assertAlmostEqual(mass.load_mass_g(s), indep, places=9)
        self.assertAlmostEqual(s.load_g, indep, delta=0.01)
        self.assertGreater(s.load_bore_mm, 0.0)
        removed = P.MS_MASS_RHO * math.pi * rb * rb * s.load_len_mm * 1e-6
        self.assertAlmostEqual(mass.radial_load_bore_mass_g(s), removed, places=9)
        self.assertAlmostEqual(removed, 2.1485, delta=1e-3)

    def test_solid_load_would_overrun_budget(self):
        s = P.PYR68_RADIAL
        solid = P.MS_MASS_RHO * math.pi * (s.load_d_mm / 2.0) ** 2 * s.load_len_mm * 1e-6
        self.assertAlmostEqual(solid, 64.99, delta=0.01)
        self.assertGreater(solid - s.load_g, 2.0)

    def test_zero_channel_breaks_budget(self):
        s = dataclasses.replace(P.PYR68_RADIAL, load_bore_mm=0.0)
        self.assertAlmostEqual(mass.load_mass_g(s), 64.992, delta=0.01)
        self.assertGreater(abs(mass.closure_error(s)), 2.0)

    def test_budget_after_channel_closes_to_281(self):
        self.assertAlmostEqual(mass.closure_error(P.PYR68_RADIAL), 0.0, delta=0.5)
        self.assertAlmostEqual(sum(r[2] for r in mass.mass_budget(P.PYR68_RADIAL)),
                               281.0, delta=0.5)

    def test_ring_carries_the_removed_steel(self):
        s = P.PYR68_RADIAL
        self.assertAlmostEqual(mass.ring_g(s), 63.923 + 2.1485 + 0.049, delta=0.01)
        self.assertLess(mass.ring_g(s), mass.ring_capacity_g(s))

    def test_bore_shift_leaves_parking(self):
        s = dataclasses.replace(P.PYR68_RADIAL, load_bore_offset_mm=1.0)
        self.assertGreater(mass.com_offset_states(s)[0][1],
                           mass.com_offset_states(P.PYR68_RADIAL)[0][1])

    def test_band_is_derived_not_a_table(self):
        lo, hi = mass.radial_d_band_mm(P.PYR68_RADIAL)
        self.assertAlmostEqual(lo, P.RADIAL_D_BAND_MM[0], delta=0.05)
        self.assertAlmostEqual(hi, P.RADIAL_D_BAND_MM[1], delta=0.05)
        self.assertGreaterEqual(P.PYR68_RADIAL.stroke_mm, P.RADIAL_D_BAND_MM[0])
        self.assertLessEqual(P.PYR68_RADIAL.stroke_mm, P.RADIAL_D_BAND_MM[1])
        self.assertGreater(mass.accel_axis_mps2(
            dataclasses.replace(P.PYR68_RADIAL, stroke_mm=lo)), 0.49)
        self.assertLess(mass.v_min_states(
            dataclasses.replace(P.PYR68_RADIAL, stroke_mm=hi))[2], 0.301)


class RadialWorkingPointTest(unittest.TestCase):
    """Рабочая точка — ПОЛОСА выноса, а не максимум: за верхней границей шар
    на медленном кату сам валится тяжёлой стороной вниз."""

    def test_stroke_is_inside_working_band(self):
        lo, hi = P.RADIAL_D_BAND_MM
        d = P.PYR68_RADIAL.stroke_mm
        self.assertGreaterEqual(d, lo)
        self.assertLessEqual(d, hi)
        # 24 мм — не запас, а дефект: v_min уходит за 0.3 м/с
        s24 = dataclasses.replace(P.PYR68_RADIAL, stroke_mm=24.0)
        e24 = mass.com_offset_with_load_mm(s24, 24.0)
        self.assertGreater(mass.v_min_for_e_mm(e24, s24), 0.3)

    def test_both_band_edges_hold_for_the_article(self):
        s = P.PYR68_RADIAL
        self.assertGreaterEqual(mass.accel_axis_mps2(s), 0.5)       # a ≥ 0.5 → низ
        self.assertLessEqual(mass.v_min_states(s)[2], 0.3)          # v_min ≤ 0.3 → верх
        self.assertGreaterEqual(mass.com_offset_states(s)[2][1], 2.5)


class RadialCycleTest(unittest.TestCase):
    def test_full_cycle_is_reported_honestly(self):
        """62 мс хода влезают в окно, 62 + 45 = 107 мс полного цикла — нет.
        Это записывается числом, а не подгоняется под 96 мс."""
        t = radial.cycle_time_ms(P.PYR68_RADIAL)
        self.assertAlmostEqual(t, 106.4, delta=1.5)
        self.assertGreater(t, P.RADIAL_CYCLE_LIMIT_MS)
        self.assertLessEqual(radial.stroke_time_ms(P.PYR68_RADIAL), P.RADIAL_CYCLE_LIMIT_MS)

    def test_alternative_drives_fit_the_cycle_and_hold_no_current(self):
        rows = {r["key"]: r for r in radial.drive_options(P.PYR68_RADIAL)}
        self.assertFalse(rows["rack"]["fits_cycle"])
        for key in ("toggle", "cam"):
            with self.subTest(drive=key):
                self.assertLessEqual(rows[key]["cycle_ms"], P.RADIAL_CYCLE_LIMIT_MS)
                self.assertLessEqual(rows[key]["stroke_ms"], 30.0)
                self.assertEqual(rows[key]["hold_ma"], 0)

    def test_drive_swap_costs_a_ring_retrim_not_a_new_budget(self):
        rows = {r["key"]: r for r in radial.drive_options(P.PYR68_RADIAL)}
        base = mass.ring_g(P.PYR68_RADIAL)
        self.assertAlmostEqual(rows["rack"]["ring_needed_g"], base)
        self.assertAlmostEqual(rows["toggle"]["mass_delta_g"], 3.0)
        self.assertAlmostEqual(rows["toggle"]["ring_needed_g"], base - 3.0)

    def test_drive_key_switches_the_time_source(self):
        s = dataclasses.replace(P.PYR68_RADIAL, drive_key="toggle")
        self.assertAlmostEqual(radial.stroke_time_ms(s), 28.0)
        self.assertAlmostEqual(radial.stroke_time_ms(P.PYR68_RADIAL), 61.7, delta=1.0)

    def test_open_loop_is_not_repeatable_to_one_ms(self):
        """±10 мс окна = ±50 мм у лузы: нужна повторяемость ~1 мс.
        Открытый контур по напряжению её не даёт — разброс 35 мс от 4.2 до 3.0 В."""
        rows = radial.repeatability(P.PYR68_RADIAL)
        spread = max(t for _, t, _ in rows) - min(t for _, t, _ in rows)
        self.assertGreater(spread, 30.0)
        self.assertGreater(max(t for _, t, _ in rows), P.RADIAL_CYCLE_LIMIT_MS * 0.8)

    def test_parking_check_fails_if_load_does_not_return(self):
        """Парковка держится ТОЛЬКО пока груз реально в центре: сдвиг на 3 мм
        даёт e > 0.1 мм, то есть проверка парковки чувствительна."""
        s = P.PYR68_RADIAL
        self.assertLessEqual(mass.com_offset_states(s)[0][1], 0.1)
        self.assertGreater(mass.com_offset_with_load_mm(s, 3.0), 0.1)

    def test_short_stroke_breaks_band_and_extension(self):
        s = dataclasses.replace(P.PYR68_RADIAL, stroke_mm=6.0)
        self.assertLess(s.stroke_mm, P.RADIAL_D_BAND_MM[0])
        self.assertLess(mass.accel_axis_mps2(s), 0.5)
        self.assertLess(mass.com_offset_states(s)[2][1], 2.5)


class RadialDocsTest(unittest.TestCase):
    def test_readme_has_the_new_article_and_numbers(self):
        doc = read("README.md")
        self.assertIn("pyr68_radial", doc)
        self.assertIn("радиальн", doc.lower())
        self.assertIn("0.034", doc)
        self.assertIn("2.695", doc)
        self.assertIn("11.6", doc)

    def test_design_has_a_radial_section_with_numbers(self):
        doc = read("docs/design.md")
        self.assertIn("радиальн", doc.lower())
        for num in ("0.034", "2.695", "62", "45", "234", "11.6"):
            with self.subTest(num=num):
                self.assertIn(num, doc)

    def test_decision_compares_radial_and_hinge(self):
        doc = read("docs/decision.md")
        self.assertIn("радиальн", doc.lower())
        self.assertIn("pyr68_radial", doc)
        self.assertIn("2.695", doc)
        self.assertIn("2.937", doc)
        self.assertIn("33", doc)

    def test_cost_bom_for_radial_sums(self):
        doc = read("docs/cost.md")
        head = "## BOM Ø68 радиальный (итерация 12)"
        self.assertIn(head, doc)
        block = doc.split(head)[1].split("\n## ")[0]
        amounts = [int(x) for x in re.findall(r"\$(\d+)(?![\d–-])", block)]
        m = re.search(r"\*\*итого материалов Ø68 радиальный\*\* \| \| \*\*\$(\d+)\*\*", block)
        if m is None:
            self.fail("в блоке BOM нет строки итога")
        total = int(m.group(1))
        # в блоке итог тоже с $, поэтому сумма всех чисел = 2 × итог
        self.assertEqual(sum(amounts) - total, total, amounts)
        self.assertIn(f"**${total}**", block)


if __name__ == "__main__":
    unittest.main()
