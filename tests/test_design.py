"""Проверки инженерной модели.

Тесты держат не «код компилируется», а инварианты конструкции: бюджет масс
сходится, инерция не уплывает, импульс остаётся короче оборота шара и
гиро-паразит не выходит за порог трения. Если поменять параметры и сломать
конструкцию — тест упадёт раньше, чем начнётся железяка.
"""

import math
import unittest

from apool import params as P
from apool import ball, control, impact, vision


class GeometryTest(unittest.TestCase):
    def test_wall_and_void(self):
        self.assertAlmostEqual(ball.inner_r(), ball.outer_r() - P.WALL / 1000.0, places=12)
        self.assertAlmostEqual(2 * ball.inner_r() * 1000, P.BALL_D - 2 * P.WALL, places=9)

    def test_void_big_enough_for_rotor(self):
        # полость обязана вмещать ротор с зазором: иначе компоновка не сходится
        clearance = ball.inner_r() * 1000 - P.ROTOR_OD / 2
        self.assertGreater(clearance, 2.0)

    def test_shell_mass_is_dominant(self):
        # корпус должен быть самым тяжёлым элементом, иначе балласт не наберётся
        self.assertGreater(ball.shell_mass() * 1000, 0.5 * P.BALL_M)


class MassBudgetTest(unittest.TestCase):
    def test_budget_closes(self):
        self.assertAlmostEqual(ball.closure_error(), 0.0, places=9)

    def test_all_positions_positive(self):
        for n, name, m in ball.mass_budget():
            with self.subTest(position=n):
                self.assertGreaterEqual(m, 0.0, msg=name)

    def test_no_negative_ballast(self):
        # отрицательный балласт = конструкция тяжелее шара, бюджет нереален
        self.assertGreater(ball.ballast_hub_mass(), 0.0)
        self.assertGreater(ball.ballast_rim_mass(), 0.0)


class InertiaTest(unittest.TestCase):
    def test_ratio_near_solid_ball(self):
        self.assertGreater(ball.inertia_ratio(), 0.90)
        self.assertLess(ball.inertia_ratio(), 1.10)

    def test_hollow_shell_alone_is_low(self):
        # без балласта полый шар «звенит»: это и есть причина балласта
        self.assertLess(ball.shell_inertia() / ball.solid_ball_inertia(), 0.85)


class ControlTest(unittest.TestCase):
    def test_impulse_shorter_than_revolution(self):
        # иначе импульс размазывается в дугу и направление теряется
        period_ms = control.revolution_period(P.NOMINAL_ROLL) * 1000
        for cm in P.TARGETS_CM:
            with self.subTest(target_cm=cm):
                self.assertLess(control.dump_time(cm / 100.0) * 1000, period_ms / 4.0)

    def test_phase_drift_small(self):
        for cm in P.TARGETS_CM:
            with self.subTest(target_cm=cm):
                self.assertLess(control.phase_drift_deg(cm / 100.0), 20.0)

    def test_gyro_below_friction_threshold(self):
        # паразитный гиромомент не должен сам двигать шар
        self.assertLess(control.gyro_parasite(P.NOMINAL_ROLL), control.friction_torque())

    def test_windup_does_not_move_ball(self):
        # раскрутка 600 об/мин занимает заметное, но приемлемое время
        self.assertLess(control.windup_time(600), 0.10)
        self.assertGreater(control.windup_time(600), 0.005)

    def test_monotonic_in_distance(self):
        prev = 0.0
        for cm in P.TARGETS_CM:
            rpm = control.wheel_spin_for(cm / 100.0)[1]
            self.assertGreater(rpm, prev)
            prev = rpm

    def test_reference_numbers(self):
        # эталон: 3 см коррекции — сотни оборотов, единицы миллисекунд сброса
        d = 0.03
        self.assertAlmostEqual(control.momentum_for(d), 1.83e-4, delta=0.10e-4)
        rpm = control.wheel_spin_for(d)[1]
        self.assertAlmostEqual(rpm, 430.0, delta=40.0)
        self.assertAlmostEqual(control.dump_time(d) * 1000, 3.0, delta=0.6)

    def test_lateral_authority(self):
        # на остатке 1 м при 1 м/с шар обязан уметь хотя бы 10 см в сторону
        cap = control.lateral_capacity()
        self.assertGreater(cap, 0.10)
        self.assertLess(cap, 0.25)

    def test_small_correction_is_cheap(self):
        # типичная ошибка прицела не должна выедать бюджет
        rows = {cm: rpm for cm, _, _, rpm, _ in control.lateral_table()}
        self.assertLess(rows[3.0], 0.25 * P.OMEGA_CLEAN_RPM)

    def test_lateral_table_monotonic(self):
        prev = 0.0
        for cm, dv, l, rpm, tms in control.lateral_table():
            self.assertGreater(dv, prev)
            self.assertGreater(rpm, 0.0)
            self.assertLess(tms, control.revolution_period(P.NOMINAL_ROLL) * 1000 / 4.0)
            prev = dv

    def test_range_change_is_metres(self):
        # 0.14 м/с приращения при 1 м/с стоят около метра дальности
        self.assertAlmostEqual(control.range_change(1.0, control.max_delta_v()), 1.0, delta=0.15)

    def test_can_stop_only_slow_ball(self):
        self.assertLess(control.stop_speed(), 0.25)
        self.assertGreater(control.stop_speed(), 0.05)

    def test_gyro_limit_consistency(self):
        # на границе чистого режима паразит равен порогу трения — это не совпадение,
        # а определение режима
        l_wheel = ball.rotor_inertia() * control.omega_clean()
        self.assertAlmostEqual(35.0 * l_wheel, control.friction_torque(), delta=0.002)

    def test_spin_to_roll_efficiency(self):
        # доля энергии спина, уходящая в кат (остальное — проскальзывание)
        v = control.rolling_speed(0.3)
        e_spin = 0.5 * ball.ball_inertia() * (v * 7.0 / (2.0 * ball.outer_r())) ** 2
        e_roll = 0.5 * (P.BALL_M / 1000.0) * v ** 2
        self.assertGreater(e_roll / e_spin, 0.2)
        self.assertLess(e_roll / e_spin, 0.4)


class ImpactTest(unittest.TestCase):
    def test_contact_patch_smaller_than_wall(self):
        for v, dt in ((8.0, 1.5e-4), (5.0, 1.8e-4)):
            with self.subTest(speed=v):
                _, a, _ = impact.hertz(v, dt)
                self.assertLess(a * 1000, P.WALL)

    def test_force_scale(self):
        self.assertAlmostEqual(impact.contact_force(8.0, 1.5e-4), 9000.0, delta=400.0)

    def test_g_load_bearing(self):
        # подшипник видит сотни ньютонов — это верхняя граница для узла ротора
        load = impact.bearing_load(8.0, 1.5e-4, 20.0)
        self.assertGreater(load, 300.0)
        self.assertLess(load, 2000.0)


class VisionTest(unittest.TestCase):
    def test_resolution(self):
        self.assertAlmostEqual(vision.mm_per_px(), 0.661, delta=0.01)
        self.assertGreater(vision.ball_px(), 80.0)

    def test_parallax_matters(self):
        self.assertGreater(vision.parallax_mm() / P.BALL_D, 0.2)

    def test_latency_budget(self):
        self.assertLess(vision.latency_ms(), 120.0)
        self.assertLess(vision.travel_during_latency(1.0), 0.15)


class RoverTest(unittest.TestCase):
    """Версия 0: шар, который ездит по клавишам и бьёт другие шары."""

    def test_authority_falls_with_speed(self):
        # выше 1 м/с допустимый импульс падает как 1/v: шар перестаёт слушаться
        prev = 1e9
        for v in (0.2, 0.5, 1.0, 1.5, 2.0):
            cur = control.dv_friction_limited(v)
            self.assertLessEqual(cur, prev + 1e-12)
            prev = cur
        self.assertAlmostEqual(control.dv_friction_limited(0.5), control.max_delta_v(), delta=1e-6)

    def test_turn_radius_grows(self):
        # R = v^2 * cycle / dv; на малой скорости цикл ~ 1/v, поэтому R ~ v,
        # а не v^2: удвоение скорости даёт чуть больше двух раз, не четыре
        self.assertLess(control.turn_radius(0.2), control.turn_radius(0.4))
        ratio = control.turn_radius(0.4, 2) / control.turn_radius(0.2, 2)
        self.assertGreater(ratio, 1.8)
        self.assertLess(ratio, 2.6)

    def test_two_axes_turn_tighter(self):
        for v in (0.2, 0.3, 0.5):
            self.assertLess(control.turn_radius(v, 2), control.turn_radius(v, 1))

    def test_struck_ball_moves(self):
        # прямой ответ на "шар не может толкнуть другой шар": может
        self.assertGreater(control.struck_travel(0.3), 0.2)
        self.assertGreater(control.struck_travel(0.5), control.struck_travel(0.3) * 2.0)
        self.assertAlmostEqual(control.struck_speed(1.0), 0.975, delta=0.01)

    def test_struck_ball_outruns_table_at_high_speed(self):
        self.assertGreater(control.struck_travel(1.0), 2.54)


if __name__ == "__main__":
    unittest.main(verbosity=2)
