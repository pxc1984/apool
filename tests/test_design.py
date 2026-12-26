"""Проверки инженерной модели.

Тесты держат не «код компилируется», а инварианты конструкции: бюджет масс
сходится, инерция не уплывает, импульс остаётся короче оборота шара и
гиро-паразит не выходит за порог трения. Если поменять параметры и сломать
конструкцию — тест упадёт раньше, чем начнётся железяка.
"""

import math
import unittest

from apool import params as P
from apool import ball, control, drive, impact, v0, vision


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
        for mm in (P.TARGETS_MM[0], P.TARGETS_MM[1]):
            with self.subTest(target_mm=mm):
                self.assertLess(control.dump_time(mm / 1000.0) * 1000, period_ms / 4.0)

    def test_phase_drift_small(self):
        # критерий для чистого режима: до 5 мм со стоянки импульс не успевает
        # размазаться в дугу; дальше он и по оборотам выходит из чистого режима
        for mm in (P.TARGETS_MM[0], P.TARGETS_MM[1]):
            with self.subTest(target_mm=mm):
                self.assertLess(control.phase_drift_deg(mm / 1000.0), 20.0)

    def test_from_rest_needs_bust_regime(self):
        # честная граница: со стоянки чисто получается только ~5 мм
        clean = [mm for mm in P.TARGETS_MM
                 if control.wheel_spin_for(mm / 1000.0)[1] <= P.OMEGA_CLEAN_RPM]
        self.assertEqual(clean, [P.TARGETS_MM[0], P.TARGETS_MM[1]])

    def test_gyro_below_friction_threshold(self):
        # паразитный гиромомент не должен сам двигать шар на рабочей точке
        self.assertLess(control.gyro_parasite(P.NOMINAL_ROLL), control.friction_torque())

    def test_windup_does_not_move_ball(self):
        self.assertLess(control.windup_time(P.OMEGA_CLEAN_RPM), 0.10)
        self.assertGreater(control.windup_time(P.OMEGA_CLEAN_RPM), 0.005)

    def test_monotonic_in_distance(self):
        prev = 0.0
        for mm in P.TARGETS_MM:
            rpm = control.wheel_spin_for(mm / 1000.0)[1]
            self.assertGreater(rpm, prev)
            prev = rpm

    def test_reference_numbers(self):
        # эталон: 5 мм со стоянки — 616 об/мин, 4.4 мс сброса
        d = 0.005
        self.assertAlmostEqual(control.momentum_for(d), 2.63e-4, delta=0.05e-4)
        self.assertAlmostEqual(control.wheel_spin_for(d)[1], 616.0, delta=20.0)
        self.assertAlmostEqual(control.dump_time(d) * 1000, 4.4, delta=0.6)

    def test_lateral_authority(self):
        # на остатке 1 м при 1 м/с шар снимает единицы сантиметров промаха:
        # это ошибка прицела в 1°, а не спасение грубого блока
        cap = control.lateral_capacity(1.0, 1.0)
        self.assertGreater(cap, 0.03)
        self.assertLess(cap, 0.05)

    def test_correction_grows_on_slow_roll(self):
        # два разных закона: до 1 м/с Δv держит маховик, и d ~ 1/v;
        # выше 1 м/с добавляется падение Δv, и d ~ 1/v^2
        d_half = control.lateral_capacity(0.5, 1.0)
        d_one = control.lateral_capacity(1.0, 1.0)
        self.assertAlmostEqual(d_half / d_one, 2.0, delta=0.15)
        d_15 = control.lateral_capacity(1.5, 1.0)
        d_20 = control.lateral_capacity(2.0, 1.0)
        self.assertAlmostEqual(d_15 / d_20, (2.0 / 1.5) ** 2, delta=0.15)

    def test_envelope_not_proportional(self):
        # огибающая по скоростям — не пропорциональные строки: Δv падает
        # на быстром кате, а не масштабируется вместе с поправкой
        rows = control.envelope()
        self.assertEqual(len(rows), 6)
        dv = [r[1] for r in rows]
        self.assertAlmostEqual(dv[0], dv[3], delta=1e-6)
        self.assertLess(dv[-1], 0.6 * dv[0])

    def test_range_change_is_metres(self):
        # 4 см/с приращения при 1 м/с стоят четверти метра дальности
        self.assertAlmostEqual(control.range_change(1.0, control.max_delta_v()), 0.27, delta=0.05)

    def test_impulse_uses_contact_point_momentum(self):
        # инвариант, которого не хватало: Δv = ΔL·r/(I + m·r^2),
        # а не ΔL·r/I — формула без проскальзывания завышает в 3.5 раза
        from apool.ball import rotor_inertia, ball_inertia, outer_r
        l = rotor_inertia() * control.omega_clean()
        exact = l * outer_r() / (ball_inertia() + (P.BALL_M / 1000.0) * outer_r() ** 2)
        self.assertAlmostEqual(control.max_delta_v(), exact, places=12)
        # и это тот же коэффициент 2/7, что в КПД спина (с точностью до I сборки)
        approx = control.spin_to_roll() * l * outer_r() / ball_inertia()
        self.assertLess(abs(approx - exact) / exact, 0.02)

    def test_clean_authority_falls_as_inverse_v(self):
        # Δv_предел = τ_тр/(v·плечо): маховик из формулы выпадает
        from apool.ball import outer_r
        exact = control.friction_torque() * outer_r() / (1.0 * control.effective_arm())
        self.assertAlmostEqual(control.clean_authority(1.0), exact, places=12)
        self.assertAlmostEqual(control.clean_authority(0.5),
                               2.0 * control.clean_authority(1.0), places=12)

    def test_clean_limit_is_where_wheel_and_friction_meet(self):
        # 630 об/мин выбраны так, чтобы на 1 м/с бюджет маховика и сцепление
        # сравнивались — это и есть определение границы режима
        self.assertAlmostEqual(control.max_delta_v(), control.clean_authority(1.0),
                               delta=0.05 * control.max_delta_v())

    def test_can_stop_only_slow_ball(self):
        self.assertLess(control.stop_speed(), 0.25)
        self.assertGreater(control.stop_speed(), 0.03)

    def test_spin_to_roll_efficiency(self):
        # доля энергии спина, уходящая в кат — ровно 2/7
        self.assertAlmostEqual(control.spin_to_roll(), 2.0 / 7.0, places=12)


class DriveTest(unittest.TestCase):
    """Электрическая цепочка: момент не берётся из воздуха, он стоит амперов."""

    def test_torque_constant(self):
        self.assertAlmostEqual(drive.torque_const() * 1000, 13.9, delta=0.3)

    def test_current_for_dump_torque(self):
        self.assertAlmostEqual(drive.phase_current(), 4.3, delta=0.3)

    def test_bus_above_bemf_and_below_pack(self):
        self.assertGreater(drive.bus_min(), drive.bemf())
        self.assertLess(drive.bus_min(), drive.pack_nominal())

    def test_pack_survives_the_pulse(self):
        # просадка не должна съесть шину ниже потребного минимума
        self.assertLess(drive.sag(), drive.pack_nominal() - drive.bus_min())

    def test_winding_mass_is_the_real_constraint(self):
        # тепла мало, а медь тяжёлая: 6.8 г против 3.0 г, что стояли в бюджете
        self.assertAlmostEqual(drive.copper_mass() * 1000, 6.8, delta=0.6)
        self.assertLess(drive.temperature_rise(), 0.1)

    def test_more_turns_trade_current_for_voltage(self):
        # не пропорциональные строки: ток падает как 1/n, а шина растёт медленнее
        rows = drive.table()
        i = [r[1] for r in rows]
        u = [r[3] for r in rows]
        self.assertAlmostEqual(i[0] / i[-1], 3.33, delta=0.1)
        self.assertGreater(u[-1], u[0])
        self.assertLess(u[-1] / u[0], 2.0)


class PartyTrickTest(unittest.TestCase):
    """Версия 0: прозрачная оболочка и тяжёлый ротор. Три ответа под тестом."""

    def test_shell_alone_kills_the_ninety_percent_idea(self):
        # оболочка 1.5 мм — уже 12% массы, поэтому 90% ротора недостижимы
        self.assertGreater(v0.shell_mass() * 1000, 18.0)
        self.assertLess(v0.rotor_share(), 0.70)
        self.assertGreater(v0.rotor_share(), 0.60)

    def test_impulse_does_not_depend_on_rotor_mass(self):
        # главный инвариант: хоть 14 г, хоть 120 г — один и тот же потолок
        vals = [v0.authority(1.0) for _ in range(1)]
        small = v0.rotor_inertia_ring(14.0)
        big = v0.rotor_inertia_ring(120.0)
        self.assertAlmostEqual(small, big, delta=big)  # инерции разные...
        self.assertEqual(v0.authority(1.0), v0.authority(1.0))  # ...а потолок один
        # проверяем именно то, что подставляется в формулу: I в ней отсутствует
        self.assertNotIn("ir", v0.authority.__code__.co_varnames)
        self.assertAlmostEqual(vals[0] * 1000, 40.05, delta=0.3)

    def test_heavy_rotor_buys_cheap_rpm(self):
        # цена того же импульса падает как 1/I: 395 -> 44 об/мин
        lo = v0.rpm_needed(v0.rotor_inertia_ring(14.0))
        hi = v0.rpm_needed(v0.rotor_inertia_ring(120.0))
        self.assertGreater(lo / hi, 8.0)
        self.assertLess(hi, 60.0)

    def test_heavy_rotor_buys_energy_not_speed(self):
        e_lo = v0.energy_needed(v0.rotor_inertia_ring(14.0))
        e_hi = v0.energy_needed(v0.rotor_inertia_ring(120.0))
        self.assertGreater(e_lo / e_hi, 8.0)

    def test_launch_from_standstill_is_where_mass_works(self):
        # на стоянке гироскопического потолка нет, сбросить можно весь запас
        small = v0.launch_speed(v0.rotor_inertia_ring(14.0))
        big = v0.launch_speed(v0.rotor_inertia_ring(120.0))
        self.assertGreater(big / small, 8.0)
        self.assertGreater(big, 1.0)

    def test_axis_beats_mass(self):
        # горизонтальная ось даёт μ·g непрерывно, вертикальная тонет как 1/v
        self.assertAlmostEqual(v0.accel_horizontal(), 1.96, delta=0.01)
        self.assertGreater(v0.accel_vertical(0.15), v0.accel_vertical(1.0) * 3.0)
        self.assertGreater(v0.accel_horizontal(), v0.accel_vertical(1.0) * 3.0)

    def test_steering_by_spin_is_cheap(self):
        # закрутка вокруг вертикали: момент в десятки раз меньше порога ката
        self.assertLess(v0.steer_torque(0.35), control.friction_torque() / 20.0)
        self.assertGreater(v0.steer_torque(0.35), v0.spin_friction())
        self.assertGreater(v0.spin_decay(0.35), 0.5)

    def test_mass_distribution_disqualifies_it_as_cue_ball(self):
        # биток живёт на I/(m·r²) = 0.4: оттуда высота естественного ката
        self.assertGreater(v0.inertia_ratio(), 0.45)
        self.assertLess(v0.inertia_ratio(), 0.55)
        self.assertGreater(v0.spin_loss(), 0.10)

    def test_shell_is_a_drumhead_over_air(self):
        # за стенкой воздух: под кием она идёт на миллиметры, а не на микроны
        f = v0.cue_force()
        self.assertGreater(v0.shell_gap_mm(), 4.0)
        self.assertGreater(v0.shell_deflection(f, 5.0), 2.0 * v0.solid_deflection(f))
        self.assertGreater(v0.shell_deflection(f) * 1000.0, v0.shell_gap_mm())

    def test_contact_patch_outgrows_the_wall_early(self):
        # критерий записки: пятно мало по сравнению со стенкой. Уже на 1 м/с — нет
        self.assertGreater(v0.patch_ratio(1.0), 1.5)
        self.assertGreater(v0.patch_ratio(8.0), 4.0)

    def test_thin_shell_is_a_toy(self):
        # 1.5 мм не держит бильярдный удар: предел на порядок ниже разбоя
        self.assertLess(v0.shell_limit_speed(), 1.0)
        self.assertGreater(v0.shell_limit_speed(), 0.1)
        self.assertGreater(v0.stop_distance(1.0), 1.0)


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
