"""Тесты модели варианта 4: перемещаемая масса.

Проверяются инварианты и ловушки, а не «функция равна своей формуле»:

* масса сборки замыкается в 170 г;
* оболочка сверена численным интегрированием с нуля, без вызова shell_c();
* максимальный ход груза сверен перебором по радиусу цилиндра — и он меньше
  заявленных 25 мм, потому что 25 мм не влезают в сферу;
* при d=0 I/(m·r²)=0.40, а вынос добавляет ровно m_s·d² — это ловит забытое
  слагаемое, из-за которого заявленный разгон 1.45 м/с² выглядит достижимым;
* ни при одной массе из 10..60 г разгон не превышает μ·g, но и 25 мм не
  достигается: потолок сцепления не является ограничением этой схемы;
* механизм укладывается в 90 мс на 16.1 мм, актуатор — нет;
* одна ось даёт половину поперечной правки в среднем и ноль в худшем
  положении; две оси дают π/4 и не имеют нулевого положения;
* остаточный вынос 0.34 мм даёт биение 0.16 мм/об, застрявший на 16.1 мм груз
  даёт 7.6 мм/об и радиус поворота 10 см на 0.3 м/с.
"""

import math
import unittest

from apool import mass, params as P


class MassClosureTest(unittest.TestCase):
    def test_budget_closes_to_170_g(self):
        self.assertAlmostEqual(mass.closure_error(), 0.0, places=9)
        self.assertAlmostEqual(sum(r[2] for r in mass.mass_budget()), P.BALL_M, places=9)

    def test_shell_mass_and_inertia_by_independent_integration(self):
        """Оболочка: сумма тонких сфер 4πr²ρdr, без формул mass.py."""
        rho, ro = P.AL_RHO, mass.outer_r()
        ri = ro - P.MS_WALL_MM / 1000.0
        n = 20000
        dr = (ro - ri) / n
        m = 0.0
        inertia = 0.0
        for i in range(n):
            r = ri + (i + 0.5) * dr
            dm = 4.0 * math.pi * r * r * rho * dr
            m += dm
            inertia += dm * (2.0 / 3.0) * r * r
        self.assertAlmostEqual(mass.shell_mass(), m, delta=m * 2e-4)
        self.assertAlmostEqual(mass.shell_c(), inertia / (m * ro * ro), delta=2e-3)


class GeometryTest(unittest.TestCase):
    def test_max_offset_matches_bruteforce_and_is_below_25(self):
        """Перебор r: d(r)=sqrt(Rin²−r²)−V/(2πr²). 25 мм не влезает даже для 10 г."""
        rin = mass.inner_r() * 1000.0
        for ms_g in (10.0, 20.0, 40.0, 60.0):
            with self.subTest(m=ms_g):
                v = ms_g / 1000.0 / P.MS_MASS_RHO * 1e9
                best = -1.0
                for i in range(1, int(rin * 100) + 1):
                    r = i / 100.0
                    h = v / (math.pi * r * r)
                    if h <= 0.0:
                        continue
                    best = max(best, math.sqrt(max(0.0, rin * rin - r * r)) - h / 2.0)
                self.assertAlmostEqual(mass.max_offset_mm(ms_g), best, delta=0.02)
        self.assertLess(mass.max_offset_mm(40.0), P.MS_D_CLAIM_MM)
        self.assertLess(mass.max_offset_mm(10.0), P.MS_D_CLAIM_MM)

    def test_mass_cylinder_touches_sphere_not_pokes_through(self):
        for ms_g in (10.0, 20.0, 40.0, 60.0):
            with self.subTest(m=ms_g):
                r, h, d = mass.moving_geometry(ms_g)
                rin = mass.inner_r() * 1000.0
                # дальний торец цилиндра: r² + (d+h/2)² = Rin²
                self.assertAlmostEqual(r * r + (d + h / 2.0) ** 2, rin * rin, delta=1e-6)
                self.assertGreater(d, 0.0)
                self.assertGreater(h, 0.0)


class InertiaAndAccelTest(unittest.TestCase):
    def test_rest_inertia_is_billiard_040(self):
        self.assertAlmostEqual(mass.inertia_ratio(axis="iso"), 0.400, delta=0.002)
        self.assertAlmostEqual(mass.inertia_ratio(d_mm=0.0, axis="perp"), 0.396, delta=0.003)

    def test_offset_adds_exactly_m_d2(self):
        """Вынос добавляет m_s·d², а не «примерно»; ловит забытое слагаемое."""
        m = P.MS_M_G / 1000.0
        r = mass.outer_r()
        base = mass.inertia_ratio(d_mm=0.0, axis="perp")
        for d_mm in (5.0, 12.0, 16.085):
            with self.subTest(d=d_mm):
                delta = mass.inertia_ratio(d_mm=d_mm, axis="perp") - base
                self.assertAlmostEqual(delta, (m / (P.BALL_M / 1000.0)) * (d_mm / 1000.0 / r) ** 2,
                                       places=12)

    def test_claimed_torque_and_accel(self):
        # 9.81 мН·м для 40 г × 25 мм — арифметика, сходится.
        self.assertAlmostEqual(mass.torque_nm(40.0, 25.0) * 1000.0, 9.81, places=6)
        # 1.45 м/с² получается только с I=0.40·m·r²; честный I ниже.
        a_claim = mass.accel_mps2(40.0, 25.0, "perp")
        a_screw = mass.accel_mps2(40.0, 25.0, "screw")
        self.assertLess(a_claim, 1.45)
        self.assertGreater(a_claim, 1.20)
        self.assertLess(a_screw, 1.45)
        # реальный ход 16.1 мм даёт 0.88 м/с², а не 1.45.
        self.assertAlmostEqual(mass.accel_mps2(), 0.883, delta=0.005)

    def test_no_geometry_reaches_slip_ceiling(self):
        self.assertAlmostEqual(mass.slip_ceiling(), 1.962, places=3)
        for row in mass.geometry_table():
            with self.subTest(m=row["m_g"]):
                self.assertLess(row["a_real"], mass.slip_ceiling())
                self.assertLess(row["a_real_screw"], mass.slip_ceiling())
                self.assertGreater(row["a_real"], 0.0)
                self.assertLess(row["slip_frac"], 1.0)
        # 60 г на 25 мм дало бы 1.85 м/с² (не 2.17: учтён I самого груза), но
        # 25 мм для 60 г не влезают; на реальном ходе — 1.17 м/с².
        row60 = [r for r in mass.geometry_table() if r["m_g"] == 60.0][0]
        self.assertLess(row60["a_claim"], 2.0)
        self.assertAlmostEqual(row60["a_real"], 1.17, delta=0.02)


class MechanismTest(unittest.TestCase):
    def test_rack_fits_motor_with_margin(self):
        kin = mass.stroke_kinematics()
        self.assertAlmostEqual(kin["t_s"], 0.09, places=9)
        self.assertLess(kin["rpm"], P.MS_MOTOR_RPM)
        self.assertGreater(kin["rpm"], 700.0)          # не на пределе 1000
        self.assertLess(kin["torque_nm"] * 1000.0, 2.0)
        self.assertAlmostEqual(kin["power_w"] * 1000.0, 101.0, delta=1.0)

    def test_mechanism_table_trades_time_mass_price(self):
        rows = {r["name"]: r for r in mass.mechanism_rows()}
        rack = rows["рейка m0.5, z12"]
        belt = rows["ремень GT2 6 мм, 10 зубьев"]
        screw = rows["винт T8, шаг 8 мм"]
        act = rows["актуатор L12-50-100-6"]
        self.assertLess(rack["time_s"], 0.1)
        self.assertLess(belt["time_s"], 0.1)
        self.assertLess(screw["time_s"], 0.1)
        self.assertGreater(act["time_s"], 1.0)          # 1.34 с — не успевает
        self.assertLess(rack["price"], act["price"] / 4.0)
        self.assertLess(rack["mass_g"], act["mass_g"] / 2.0)
        # критическая частота винта на два порядка выше требуемых оборотов
        self.assertGreater(screw["critical_rpm"], 1e5)
        self.assertGreater(screw["critical_rpm"], 50.0 * screw["rpm"])

    def test_screw_critical_speed_formula_from_first_principles(self):
        """n_cr = (60/2π)·(π²/L²)·sqrt(E/16ρ)·d; независимая сверка константы."""
        E, rho, d, L = 200e9, 7850.0, 0.008, 0.060
        omega = math.pi ** 2 / L ** 2 * math.sqrt(E / (16.0 * rho)) * d
        self.assertAlmostEqual(mass.critical_rpm_screw(8.0, 60.0), omega * 60.0 / (2.0 * math.pi),
                               delta=2.0)


class OrientationTest(unittest.TestCase):
    def test_phase_factor_falls_with_speed(self):
        self.assertGreater(mass.phase_factor(0.1), 0.99)
        self.assertGreater(mass.phase_factor(0.3), 0.95)
        self.assertLess(mass.phase_factor(1.0), 0.70)
        self.assertGreater(mass.phase_factor(1.0), 0.60)

    def test_single_axis_has_half_average_and_zero_in_worst_pose(self):
        self.assertAlmostEqual(mass.axis_factor_single(), 0.5)
        self.assertAlmostEqual(mass.axis_factor_two(), math.pi / 4.0)
        # В худшем положении ось смотрит вдоль пути: поперечной компоненты нет.
        self.assertEqual(mass.correction_mm_per_m(1.0, axis_factor=0.0), 0.0)

    def test_correction_scales_inverse_with_speed(self):
        slow = mass.correction_mm_per_m(0.1)
        fast = mass.correction_mm_per_m(1.0)
        self.assertAlmostEqual(slow / fast, 10.0, places=9)
        self.assertAlmostEqual(fast, 82.0, delta=2.0)          # мм/м, ось поперёк
        self.assertAlmostEqual(mass.correction_mm_per_m(1.0, axis_factor=0.5), 41.0, delta=1.0)
        self.assertAlmostEqual(mass.correction_mm_per_m(1.0, axis_factor=math.pi / 4.0),
                               64.0, delta=1.0)

    def test_gyro_phase_error_is_small_and_does_not_kill(self):
        self.assertLess(math.degrees(mass.gyro_phase_error(1.0)), 2.0)
        self.assertGreater(math.degrees(mass.gyro_phase_error(0.1)), 0.5)
        # цена ошибки фазы на правке 5 мм/м — меньше 0.2 мм/м
        self.assertLess(mass.phase_cost_mm_per_m(1.0, P.MS_CORR_TARGET_MM), 0.2)


class ContractTest(unittest.TestCase):
    def test_residual_offset_keeps_rolling_quiet(self):
        d = mass.residual_limit_d_mm()
        self.assertGreater(d, 0.2)
        self.assertLess(d, 0.6)
        self.assertAlmostEqual(mass.accel_mps2(d_mm=d), P.MS_RESID_ACCEL_FRAC * mass.slip_ceiling(),
                               delta=1e-6)
        self.assertLess(mass.com_offset_mm(d), 0.1)
        self.assertLess(mass.bob_mm_per_rev(d), 0.2)

    def test_stuck_at_max_is_visible_not_catastrophic(self):
        st = mass.stuck_contract()
        self.assertGreater(st["slip_frac"], 0.4)
        self.assertLess(st["slip_frac"], 1.0)
        self.assertGreater(st["bob_mm"], 5.0)
        self.assertLess(st["turn_radius_0.3"], 0.2)


class EnergyTest(unittest.TestCase):
    def test_cycle_energy_and_battery(self):
        e = mass.energy_per_correction_j()
        self.assertGreater(e, 0.010)
        self.assertLess(e, 0.040)
        self.assertGreater(mass.corrections_per_charge(), 20000)
        self.assertLess(mass.corrections_per_charge(), 200000)
        self.assertAlmostEqual(mass.corrections_per_charge() * e, mass.battery_j(), places=6)
        self.assertGreater(mass.standby_hours(), 50.0)      # заряд ограничен ожиданием
        self.assertLess(mass.standby_hours(), 300.0)

    def test_return_and_holding(self):
        self.assertAlmostEqual(mass.return_time_s(), P.MS_STROKE_S)
        self.assertLess(mass.return_energy_j(), mass.energy_per_correction_j())
        self.assertLess(mass.holding_power_w(), 0.1)
        self.assertLess(mass.holding_energy_j(), 0.010)


class SummaryTest(unittest.TestCase):
    def test_summary_uses_model_numbers(self):
        summary = dict(mass.summary())
        self.assertEqual(summary["I/(m·r²) в покое"], f"{mass.inertia_ratio(axis='iso'):.3f}")
        self.assertEqual(summary["ход груза d_max"],
                         f"{mass.max_offset_mm():.1f} мм (заявлено {P.MS_D_CLAIM_MM:.0f})")
        self.assertEqual(summary["момент при d_max"], f"{mass.torque_nm()*1000:.2f} мН·м")


if __name__ == "__main__":
    unittest.main(verbosity=2)
