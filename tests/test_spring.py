"""Перекидная пружина `pyr68_spring` (итерация 17): физика, бюджет, инъекции.

Проверяется то, что можно проверить без OCP и без симуляции: замыкание массы,
четыре состояния `e`, времена спуска и возврата, джиттер спуска → доза →
промах у лузы, вывод балансировочных шайб.  Каждый тест обязан уметь падать —
поэтому половина из них инъекции: сдвинул тело, ослабил пружину, замедлил
защёлку — число обязано измениться в предсказанную сторону.
"""

import dataclasses
import math
import unittest

from apool import mass, params as P, radial, spring

S = P.PYR68_SPRING
RATIO = spring.RATIO_MM_PER_MM


def with_part(spec, name, **kw):
    """Копия артикула с подменённой деталью (для инъекций)."""
    parts = tuple(dataclasses.replace(p, **kw) if p.name == name else p
                  for p in spec.parts)
    return dataclasses.replace(spec, parts=parts)


class MassClosureTest(unittest.TestCase):
    """Масса: сумма деталей + кольцо + груз + шов = 281 г, и это не тавтология."""

    def test_closure_is_zero(self):
        self.assertAlmostEqual(mass.closure_error(S), 0.0, delta=1e-3)

    def test_parts_sum_is_the_budget_of_the_drawing(self):
        # сумма перечислена руками, чтобы «подкрутить кольцо» не прошло молча
        want = (10.0 + 0.4396 + 0.3454 + 0.18 + 0.18 + 2.295 + 0.3721 + 0.2205
                + 0.4894 + 2.7941 + 1.5 + 1.6 + 0.1 + 6.0 + 4.4 + 1.5)
        self.assertAlmostEqual(sum(p.m_g for p in S.parts), want, delta=1e-3)

    def test_ring_carries_what_the_mechanism_takes(self):
        need = (S.M_g - mass.shell_mass_g(S) - mass.seam_g(S)
                - mass.load_mass_g(S) - sum(p.m_g for p in S.parts))
        self.assertAlmostEqual(S.ring_g, need, delta=1e-3)

    def test_ring_fits_the_free_band(self):
        self.assertLessEqual(S.ring_g, mass.ring_capacity_g(S))
        self.assertGreater(mass.ring_half_height_mm(S), 0.0)

    def test_parking_center_of_mass_is_better_than_red_line(self):
        """e парковки — то, ради чего артикул: шар до выстрела обычный биток."""
        self.assertLess(mass.com_offset_mm(S), 0.02)
        self.assertLess(mass.com_offset_mm(S), 0.2)      # красная линия [дано]

    def test_washer_masses_come_from_unbalance(self):
        self.assertEqual(spring.check_balance(S), [])

    def test_washer_injection_moves_the_required_mass(self):
        """Соленоид на 1 мм выше — нижняя шайба обязана потяжелеть на ~0.11 г."""
        base = spring.balance_washer_mass_g(S, "bottom")
        z_sol = next(p.z_mm for p in S.parts if p.name == "соленоид Ø8×11")
        moved = with_part(S, "соленоид Ø8×11", z_mm=z_sol + 1.0)
        self.assertAlmostEqual(spring.balance_washer_mass_g(moved, "bottom") - base,
                               2.2950 / 21.5, delta=0.005)
        self.assertNotEqual(spring.check_balance(moved), [])


class KinematicsTest(unittest.TestCase):
    """Времена выведены интегрированием силы пружины, а не взяты из паспорта."""

    def test_push_time(self):
        self.assertAlmostEqual(spring.push_time_s(S) * 1000.0, 29.1, delta=0.6)

    def test_return_time(self):
        self.assertAlmostEqual(spring.return_time_s(S) * 1000.0, 25.3, delta=0.6)

    def test_cycle_fits_the_window(self):
        self.assertLess(spring.cycle_time_ms(S), P.RADIAL_CYCLE_LIMIT_MS)
        # и вдвое короче рейки — это и есть смысл перекидки
        self.assertLess(spring.cycle_time_ms(S),
                        0.6 * radial.cycle_time_ms(P.PYR68_RADIAL))

    def test_impact_speed(self):
        v = spring.impact_speed_mps(S)
        self.assertAlmostEqual(v, 0.747, delta=0.02)
        # энергия, которую уносит удар, равна работе пружины минус трение
        e_kin = 0.5 * spring.moving_mass_kg(S) * v ** 2
        work = (spring.spring_energy_j(S) - spring.friction_work_j(S)) \
            * (S.stroke_mm - S.stop_elastomer_mm) / S.stroke_mm
        self.assertAlmostEqual(e_kin / work, 1.0, delta=0.15)

    def test_weaker_spring_does_not_reach_the_stop(self):
        weak = dataclasses.replace(S, toggle_preload_n=0.05, toggle_k_n_per_mm=0.001)
        t, v, curve = spring._run(weak, lambda x: spring.push_force_n(weak, x),
                                  0.0, weak.stroke_mm - weak.stop_elastomer_mm, 0.25)
        self.assertLess(curve[-1][1], weak.stroke_mm - weak.stop_elastomer_mm)
        self.assertGreaterEqual(t, 0.25)          # не доехал за отведённое время

    def test_friction_above_preload_stops_the_carriage(self):
        stuck = dataclasses.replace(S, guide_fric_n=S.toggle_preload_n + 1.0)
        t, v, curve = spring._run(stuck, lambda x: spring.push_force_n(stuck, x),
                                  0.0, stuck.stroke_mm - stuck.stop_elastomer_mm, 0.2)
        self.assertAlmostEqual(curve[-1][1], 0.0, delta=1e-6)

    def test_stronger_spring_is_faster(self):
        firm = dataclasses.replace(S, toggle_preload_n=2.0, toggle_k_n_per_mm=0.09)
        self.assertLess(spring.push_time_s(firm), spring.push_time_s(S))

    def test_energy_is_the_integral_of_force(self):
        # ∫F dx = F_min·S + k·S²/2 — независимая арифметика, не вызов модели
        want = (S.toggle_preload_n * S.stroke_mm
                + 0.5 * S.toggle_k_n_per_mm * S.stroke_mm ** 2) / 1000.0
        self.assertAlmostEqual(spring.spring_energy_j(S), want, delta=1e-9)


class StaticCoincidesWithRadialTest(unittest.TestCase):
    """Заявка артикула: статика та же, что у радиального, отличаются время и ток."""

    def test_full_stroke_e_matches_radial(self):
        """Тот же груз и тот же ход — тот же вынос ЦМ на полном ходу."""
        a = mass.com_offset_states(S)[2][1]
        b = mass.com_offset_states(P.PYR68_RADIAL)[2][1]
        self.assertAlmostEqual(a, b, delta=1e-3)

    def test_parking_is_even_better_than_radial(self):
        """Шайбы выставлены по U, поэтому парковка точнее, чем у рейки."""
        self.assertLess(mass.com_offset_mm(S), mass.com_offset_mm(P.PYR68_RADIAL))

    def test_accel_dead_zone_coverage_match_radial(self):
        r = P.PYR68_RADIAL
        self.assertAlmostEqual(mass.accel_axis_mps2(S), mass.accel_axis_mps2(r),
                               delta=0.01)
        self.assertAlmostEqual(mass.dead_zone_deg(S), mass.dead_zone_deg(r), delta=0.05)
        self.assertAlmostEqual(mass.pose_coverage(S), mass.pose_coverage(r), delta=0.01)

    def test_stroke_is_inside_the_working_band(self):
        lo, hi = P.RADIAL_D_BAND_MM
        self.assertLessEqual(lo, S.stroke_mm)
        self.assertLessEqual(S.stroke_mm, hi)


class HoldCurrentTest(unittest.TestCase):
    def test_hold_current_is_zero_at_both_ends(self):
        self.assertTrue(S.hold_by_latch)
        self.assertEqual(spring.hold_current_a(S), 0.0)
        self.assertEqual(radial.hold_current_a(S), 0.0)
        self.assertEqual(radial.hold_power_w(S), 0.0)

    def test_radial_still_needs_current(self):
        """Контроль: у рейки ток не обнулился — иначе тест выше был бы пустым."""
        self.assertGreater(radial.hold_current_a(P.PYR68_RADIAL), 0.2)


class DoseBudgetTest(unittest.TestCase):
    """Главный вывод итерации: джиттер спуска переводится в промах у лузы."""

    def test_formula_is_the_product(self):
        v = spring.impact_speed_mps(S)
        for dt in (0.2, 1.0, 2.0):
            self.assertAlmostEqual(spring.dose_jitter_mm(S, dt), v * dt, delta=1e-9)
            self.assertAlmostEqual(spring.pocket_error_mm(S, dt), RATIO * v * dt,
                                   delta=1e-9)

    def test_table_numbers(self):
        got = [(sig, round(dx, 3), round(dp, 1))
               for sig, dx, dp in spring.jitter_table(S)]
        self.assertEqual(got, [(0.2, 0.149, 5.1), (1.0, 0.747, 25.4),
                               (2.0, 1.495, 50.8), (3.0, 2.242, 76.2)])

    def test_ratio_is_34_mm_per_mm(self):
        self.assertEqual(RATIO, 34.0)

    def test_allowable_jitter_is_far_below_the_solenoid(self):
        ok = spring.repeatable_jitter_ms(S, tol_mm=1.1)
        self.assertLess(ok, 0.05)
        self.assertGreater(S.sol_jitter_ms / ok, 20.0)   # промах в 20+ раз

    def test_slower_latch_breaks_the_budget(self):
        """Инъекция: защёлка на 2 мс вместо 1.5 — промах растёт пропорционально."""
        slow = dataclasses.replace(S, sol_jitter_ms=2.0)
        self.assertGreater(spring.pocket_error_mm(slow),
                           1.3 * spring.pocket_error_mm(S))

    def test_faster_spring_makes_jitter_worse(self):
        """Пружина сильнее — удар быстрее — тот же джиттер даёт больший промах."""
        firm = dataclasses.replace(S, toggle_preload_n=2.45, toggle_k_n_per_mm=0.15)
        self.assertGreater(spring.pocket_error_mm(firm),
                           spring.pocket_error_mm(S))


class RecockTest(unittest.TestCase):
    def test_direct_lever_stalls_on_1s(self):
        rows = {lab: (t, m, verdict) for lab, t, m, verdict in spring.recock_options(S)}
        self.assertEqual(rows["рычаг 3 мм, прямой"][2], "не годен на 1S")
        self.assertLess(rows["рычаг 3 мм, прямой"][1], 1.05)

    def test_reduction_is_feasible_and_matches_the_estimate(self):
        rows = {lab: (t, m, verdict) for lab, t, m, verdict in spring.recock_options(S)}
        t, margin, verdict = rows["рычаг 3 мм + редукция 1:2"]
        self.assertEqual(verdict, "годен")
        self.assertGreaterEqual(margin, 1.2)
        # [оценка] бэклога 0.35 с против выведенных 277 мс: расхождение 1.26×
        self.assertLess(t, S.cock_time_s * 1000.0)
        self.assertGreater(t, 0.6 * S.cock_time_s * 1000.0)

    def test_shot_energy_and_charge(self):
        e = spring.shot_energy_j(S)
        self.assertAlmostEqual(e * 1000.0, 89.9, delta=1.0)
        self.assertGreater(mass.battery_j(S) / e, 20000)


class ReportTest(unittest.TestCase):
    def test_summary_has_the_spring_rows(self):
        keys = [k for k, _v in mass.summary(S)]
        for want in ("спуск до гасителя", "возврат в центр", "ток удержания",
                     "допустимый джиттер"):
            self.assertIn(want, keys)

    def test_summary_of_radial_has_no_spring_rows(self):
        keys = [k for k, _v in mass.summary(P.PYR68_RADIAL)]
        self.assertNotIn("спуск до гасителя", keys)

    def test_radial_drive_times_delegate_to_spring(self):
        self.assertAlmostEqual(radial.stroke_time_ms(S), spring.push_time_s(S) * 1000.0)
        self.assertAlmostEqual(radial.return_time_ms(S),
                               spring.return_time_s(S) * 1000.0)

    def test_repeatability_measures_the_latch_not_the_spring(self):
        """У перекидки ход от шины не зависит — гуляет только соленоид."""
        rows = radial.repeatability(S)
        self.assertEqual(len(rows), 6)
        spread = max(r[1] for r in rows) - min(r[1] for r in rows)
        self.assertAlmostEqual(spread, 9.0, delta=0.5)
        self.assertAlmostEqual(rows[3][1], S.sol_pull_ms, delta=1e-6)  # 3.7 В


if __name__ == "__main__":
    unittest.main()
