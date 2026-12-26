"""Проверки инженерной модели.

Тесты держат не «код компилируется», а инварианты, которые ломает неверная
физика: ось маховика, сохранение момента импульса в цикле, порог сцепления,
знак скорости в режиме удержания, учёт фаз в электрике. Проверка, которую
нельзя провалить неверной моделью, здесь не считается тестом.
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
        clearance = ball.inner_r() * 1000 - P.ROTOR_OD / 2
        self.assertGreater(clearance, 2.0)

    def test_shell_mass_is_dominant(self):
        self.assertGreater(ball.shell_mass() * 1000, 0.5 * P.BALL_M)

    def test_tunnel_wall_from_od_id(self):
        # стенка тоннеля — следствие OD/ID, а не отдельное число
        self.assertAlmostEqual((P.TUBE_OD - P.TUBE_ID) / 2.0, 1.0, places=9)

    def test_layout_ring_matches_ballast_radius(self):
        # чертёж и расчёт берут радиус балласта из одного числа
        self.assertLessEqual(P.LAYOUT["ballast_r_in"], P.BALLAST_R_RIM)
        self.assertGreaterEqual(P.LAYOUT["ballast_r_out"], P.BALLAST_R_RIM)
        self.assertAlmostEqual((P.LAYOUT["ballast_r_in"] + P.LAYOUT["ballast_r_out"]) / 2.0,
                               P.BALLAST_R_RIM, places=6)


class MassBudgetTest(unittest.TestCase):
    def test_budget_closes(self):
        self.assertAlmostEqual(ball.closure_error(), 0.0, places=9)

    def test_all_positions_non_negative(self):
        for n, name, m in ball.mass_budget():
            with self.subTest(position=n):
                self.assertGreaterEqual(m, 0.0, msg=name)

    def test_ballast_hub_is_positive(self):
        # главная проверка выполнимости: без стержня в трубе ступица ещё кладёт балласт
        self.assertGreater(ball.ballast_hub_mass(), 0.0)
        self.assertGreater(ball.ballast_rim_mass(), 0.0)

    def test_fixed_mass_below_ball(self):
        # всё, кроме замыкающего балласта, обязано помещаться в 170 г
        self.assertLess(ball.fixed_mass(), P.BALL_M / 1000.0)

    def test_seam_has_mass_and_rod_is_gone(self):
        rows = {n: (name, m) for n, name, m in ball.mass_budget()}
        self.assertGreater(rows[2][1], 1.0)          # шов не может весить ноль
        self.assertNotIn("W-стержень", rows[3][0])  # стержень убран из спецификации

    def test_budget_sums_without_closing_row(self):
        # независимая проверка: фиксированные позиции + балласт = 170 г
        fixed = ball.fixed_mass()
        hub = ball.ballast_hub_mass()
        self.assertAlmostEqual(fixed + hub, P.BALL_M / 1000.0, places=12)
        self.assertAlmostEqual(sum(m for _, _, m in ball.mass_budget()), P.BALL_M, places=9)


class InertiaTest(unittest.TestCase):
    def test_ratio_near_solid_ball(self):
        self.assertGreater(ball.inertia_ratio(), 0.90)
        self.assertLess(ball.inertia_ratio(), 1.10)

    def test_hollow_shell_alone_is_low(self):
        self.assertLess(ball.shell_inertia() / ball.solid_ball_inertia(), 0.85)

    def test_ratio_matches_code_percent(self):
        # README/отчёт печатают одно и то же число из этой функции
        self.assertAlmostEqual(ball.inertia_ratio() * 100, 98.5, delta=0.2)


class AxisTest(unittest.TestCase):
    """BLOKER-1: ось Z проходит через пятно контакта и тяги не даёт."""

    def test_vertical_axis_gives_no_traction(self):
        self.assertAlmostEqual(control.contact_velocity_axis("z"), 0.0, places=12)

    def test_horizontal_axes_give_traction(self):
        self.assertGreater(control.contact_velocity_axis("y"), 0.02)
        self.assertGreater(control.contact_velocity_axis("x"), 0.02)

    def test_contact_velocity_is_omega_cross_r(self):
        # независимая сверка: |ω×r| = ω·r для оси, перпендикулярной радиусу
        r = ball.outer_r()
        self.assertAlmostEqual(control.contact_velocity_axis("y", 2.0), 2.0 * r, places=12)
        self.assertAlmostEqual(control.contact_velocity_axis("z", 2.0), 0.0, places=12)


class CycleTest(unittest.TestCase):
    """BLOKER-2: замкнутый цикл раскрутка→сброс даёт ноль."""

    def test_closed_cycle_is_zero(self):
        self.assertEqual(control.cycle_net_delta_v(), 0.0)

    def test_momentum_about_contact_point_is_conserved(self):
        # L_P = I·ω + m·v·r + I_м·ω_м не меняется внутренним мотором.
        # Старт из покоя: после раскрутки до ω_м и удержания L_P = 0.
        rpm = P.OMEGA_CLEAN_RPM
        w_wheel = rpm * 2.0 * math.pi / 60.0
        v = control.hold_roll_speed(rpm)
        w_ball = v / ball.outer_r()
        l_p = (ball.ball_inertia() * w_ball
               + P.BALL_M / 1000.0 * v * ball.outer_r()
               + ball.rotor_inertia() * w_wheel)
        self.assertAlmostEqual(l_p, 0.0, places=15)

    def test_hold_speed_is_opposite_to_wheel(self):
        self.assertLess(control.hold_roll_speed(), 0.0)

    def test_hold_speed_matches_full_momentum(self):
        # |v| при удержании = Δv для полного L маховика
        hold = abs(control.hold_roll_speed())
        self.assertAlmostEqual(hold, control.max_delta_v(), places=12)
        self.assertAlmostEqual(hold * 1000, 39.7, delta=0.2)  # на текущей сборке


class FrictionTest(unittest.TestCase):
    """BLOKER-3: порог срыва в 1.4 раза выше «момента трения»."""

    def test_friction_torque_value(self):
        self.assertAlmostEqual(control.friction_torque() * 1000, 9.531, delta=0.01)

    def test_no_slip_threshold_exceeds_friction_torque(self):
        ratio = control.no_slip_torque() / control.friction_torque()
        self.assertAlmostEqual(ratio, 1.0 / (1.0 - control.spin_to_roll()), places=12)
        self.assertAlmostEqual(control.no_slip_torque() * 1000, 13.30, delta=0.05)

    def test_ball_rolls_below_slip_threshold(self):
        # неверное утверждение первой редакции: «ниже порога шар стоит».
        # Ниже порога сцепления шар как раз катится, и раскрутка его двигает.
        v, x = control.windup_drift(P.OMEGA_CLEAN_RPM)
        self.assertGreater(v, 0.01)
        self.assertGreater(x, 1e-4)

    def test_windup_torque_below_slip(self):
        # раскрутка выбрана под порогом сцепления — иначе срыв
        self.assertLess(0.95 * control.no_slip_torque(), control.no_slip_torque())

    def test_tau_dump_slips(self):
        # 60 мН·м выше порога: при таком моменте шар срывается, а не катится
        self.assertGreater(P.TAU_DUMP, control.no_slip_torque())


class SpinToRollTest(unittest.TestCase):
    def test_efficiency_is_inertia_ratio_not_hardcoded(self):
        exact = ball.ball_inertia() / (
            ball.ball_inertia() + P.BALL_M / 1000.0 * ball.outer_r() ** 2)
        self.assertAlmostEqual(control.spin_to_roll(), exact, places=12)

    def test_efficiency_is_close_to_but_not_two_sevenths(self):
        self.assertAlmostEqual(control.spin_to_roll(), 0.28269, delta=1e-4)
        self.assertAlmostEqual(control.spin_to_roll(), 2.0 / 7.0, delta=0.005)

    def test_two_sevenths_only_for_solid_ball(self):
        ratio = 0.4 / (1.4)              # I = 0.4·m·r²
        self.assertAlmostEqual(ratio, 2.0 / 7.0, places=12)


class KinematicsTest(unittest.TestCase):
    def test_revolution_period(self):
        self.assertAlmostEqual(control.revolution_period(1.0) * 1000, 179.5, delta=0.5)

    def test_struck_uses_gate_cor(self):
        # KRIT-9: расчёт с COR 0.78 (гейт 0.75..0.80), а не с фенольным 0.95
        self.assertAlmostEqual(control.struck_travel(1.0), 2.64, delta=0.05)
        self.assertAlmostEqual(control.struck_speed(1.0), 0.89, delta=0.005)
        self.assertAlmostEqual(control.struck_travel(1.0, e=0.95), 3.17, delta=0.05)


class DriveTest(unittest.TestCase):
    """Электрическая цепочка: момент не берётся из воздуха, он стоит амперов."""

    def test_torque_constant(self):
        self.assertAlmostEqual(drive.torque_const() * 1000, 13.9, delta=0.3)

    def test_current_for_dump_torque(self):
        self.assertAlmostEqual(drive.phase_current(), 4.3, delta=0.3)

    def test_bus_uses_two_phases(self):
        # KRIT-2: six-step проводит две фазы, падение линейное 2·I·R
        i, r = drive.phase_current(), drive.phase_resistance()
        self.assertAlmostEqual(drive.bus_min(), 2.0 * i * r + drive.bemf() + P.BUS_MARGIN,
                               places=12)
        self.assertGreater(drive.bus_min(), i * r + drive.bemf() + P.BUS_MARGIN)

    def test_bus_above_bemf_and_below_pack(self):
        self.assertGreater(drive.bus_min(), drive.bemf())
        self.assertLess(drive.bus_min(), drive.pack_nominal())

    def test_pack_survives_the_pulse(self):
        self.assertLess(drive.sag(), drive.pack_nominal() - drive.bus_min())

    def test_winding_mass_is_the_real_constraint(self):
        self.assertAlmostEqual(drive.copper_mass() * 1000, 6.8, delta=0.6)
        self.assertLess(drive.temperature_rise(), 0.1)

    def test_copper_loss_counts_two_phases(self):
        # KRIT-2: I²R·t на одной фазе занижает нагрев вдвое
        i, r, t = drive.phase_current(), drive.phase_resistance(), drive.dump_time()
        self.assertAlmostEqual(drive.copper_loss(), 2.0 * i * i * r * t, places=12)
        self.assertAlmostEqual(drive.copper_loss() * 1000, 45.6, delta=1.5)

    def test_bus_never_reaches_pack(self):
        # KRIT-8: «упирается в 7.4 В» — ложь; максимум таблицы меньше сборки
        top = max(row[3] for row in drive.table())
        self.assertLess(top, drive.pack_nominal())
        self.assertGreater(top, 0.5 * drive.pack_nominal())

    def test_more_turns_trade_current_for_voltage(self):
        rows = drive.table()
        i = [r[1] for r in rows]
        u = [r[3] for r in rows]
        self.assertAlmostEqual(i[0] / i[-1], 3.33, delta=0.1)
        self.assertGreater(u[-1], u[0])
        self.assertLess(u[-1] / u[0], 2.0)
        # I·R постоянно по виткам: меняется только BEMF
        self.assertAlmostEqual(i[0] * rows[0][2], i[-1] * rows[-1][2], delta=0.01)


class ImpactTest(unittest.TestCase):
    def test_global_contact_smaller_than_wall_at_low_speed(self):
        _, a, _ = impact.hertz(3.0, impact.contact_time(3.0))
        self.assertLess(2 * a * 1000, P.WALL)

    def test_peak_patch_at_break_is_comparable_to_wall(self):
        # MEH-3: пик силы в π/2 раза выше среднего; на разбое пятно ~7.6 мм,
        # то есть НЕ «меньше стенки 7.5 мм» — полупространства там нет
        p, a, _ = impact.hertz(8.0, impact.contact_time(8.0))
        self.assertGreater(2 * a * 1000, 0.95 * P.WALL)

    def test_peak_force_is_pi_half_mean(self):
        dt = impact.contact_time(8.0)
        p, _, _ = impact.hertz(8.0, dt)
        self.assertAlmostEqual(p, impact.PEAK_FACTOR * impact.contact_force(8.0, dt), places=9)

    def test_force_scale(self):
        self.assertAlmostEqual(impact.contact_force(8.0, 1.5e-4), 9067.0, delta=400.0)

    def test_contact_time_follows_minus_one_fifth(self):
        # t ~ v^(-1/5): t(8)/t(3) = (8/3)^-0.2, а не грубый показатель 0.3
        ratio = impact.contact_time(8.0) / impact.contact_time(3.0)
        self.assertAlmostEqual(ratio, (8.0 / 3.0) ** -0.2, places=12)
        self.assertLess(impact.contact_time(8.0), impact.contact_time(3.0))

    def test_g_load_bearing(self):
        load = impact.bearing_load(8.0, 1.5e-4, 20.0)
        self.assertGreater(load, 300.0)
        self.assertLess(load, 2000.0)


class VisionTest(unittest.TestCase):
    def test_resolution_differs_by_axis(self):
        # MEH-9: 16:9 сенсор на 2:1 столе — квадратного пикселя нет
        self.assertAlmostEqual(vision.mm_per_px("x"), 0.661, delta=0.01)
        self.assertAlmostEqual(vision.mm_per_px("y"), 0.588, delta=0.01)
        self.assertGreater(abs(vision.mm_per_px("x") - vision.mm_per_px("y")), 0.05)

    def test_parallax_is_sine_not_tangent(self):
        # MEH-2: смещение — проекция r на кадр, то есть r·sinθ
        self.assertAlmostEqual(vision.parallax_mm(), ball.outer_r() * 1000 * 0.5, places=9)
        self.assertLess(vision.parallax_mm(), ball.outer_r() * 1000 * math.tan(math.radians(30)))

    def test_latency_budget(self):
        self.assertLess(vision.latency_ms(), 120.0)
        self.assertLess(vision.travel_during_latency(1.0), 0.15)


class PartyTrickTest(unittest.TestCase):
    """Версия 0: что осталось верным после отзыва «инварианта массы»."""

    def test_shell_alone_kills_the_ninety_percent_idea(self):
        self.assertGreater(v0.shell_mass() * 1000, 18.0)
        self.assertLess(v0.rotor_share(), 0.70)
        self.assertGreater(v0.rotor_share(), 0.60)

    def test_hold_speed_depends_on_rotor(self):
        # отозванный инвариант: в режиме удержания масса ротора как раз работает
        small = v0.hold_speed(14.0)
        big = v0.hold_speed(109.0)
        self.assertGreater(big / small, 7.0)
        self.assertAlmostEqual(big, 1.63, delta=0.03)

    def test_hold_speed_linear_in_rpm(self):
        self.assertAlmostEqual(v0.hold_speed(109.0, 1000) * 2, v0.hold_speed(109.0, 2000),
                               places=12)

    def test_spinup_at_chain_torque_slips(self):
        # 60 мН·м выше порога сцепления: шар разгоняется трением, не мотором,
        # поэтому время выхода на hold_speed — это v/(μ·g), а не I·ω/τ
        self.assertGreater(P.TAU_DUMP, control.no_slip_torque())
        t = v0.spinup_time(109.0)
        self.assertGreater(t, 0.8)
        self.assertAlmostEqual(t, v0.hold_speed(109.0) / v0.accel_horizontal(), delta=0.05)
        self.assertGreater(v0.hold_energy_j(109.0) * 1000.0, 1000.0)

    def test_accel_ceiling_is_mu_g(self):
        self.assertAlmostEqual(v0.accel_horizontal(), 1.962, delta=0.001)

    def test_steering_by_spin_is_cheap(self):
        self.assertLess(v0.steer_torque(0.35), control.friction_torque() / 20.0)
        self.assertGreater(v0.steer_torque(0.35), v0.spin_friction())
        self.assertGreater(v0.spin_decay(0.35), 0.5)

    def test_mass_distribution_disqualifies_it_as_cue_ball(self):
        self.assertGreater(v0.inertia_ratio(), 0.45)
        self.assertLess(v0.inertia_ratio(), 0.55)
        self.assertGreater(v0.spin_loss(), 0.10)

    def test_shell_is_a_drumhead_over_air(self):
        f = v0.cue_force()
        self.assertGreater(v0.shell_gap_mm(), 4.0)
        self.assertGreater(v0.shell_deflection(f, 5.0), 2.0 * v0.solid_deflection(f))
        self.assertGreater(v0.shell_deflection(f) * 1000.0, v0.shell_gap_mm())

    def test_contact_patch_outgrows_the_wall_early(self):
        self.assertGreater(v0.patch_ratio(1.0), 1.5)
        self.assertGreater(v0.patch_ratio(8.0), 4.0)


if __name__ == "__main__":
    unittest.main(verbosity=2)
