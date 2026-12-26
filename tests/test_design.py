"""Проверки инженерной модели.

Тесты держат не «код компилируется», а инварианты, которые ломает неверная
физика: ось маховика, сохранение момента импульса в цикле, порог сцепления,
знак скорости в режиме удержания, учёт фаз в электрике, полноту тензора
инерции. Проверка, которую нельзя провалить неверной моделью, здесь не
считается тестом: формулы-копии и арифметические тождества итерации 01
заменены независимыми сверками.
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

    def test_shell_inertia_by_wall(self):
        # KRIT-10: 5 мм — 61.8% сплошного, а не 56%; 7.5 мм — 78.2%
        i5, m5 = ball.shell_inertia_wall(5.0)
        i75, m75 = ball.shell_inertia_wall(7.5)
        self.assertAlmostEqual(i5 / ball.solid_ball_inertia() * 100, 61.80, delta=0.3)
        self.assertAlmostEqual(i75 / ball.solid_ball_inertia() * 100, 78.20, delta=0.3)
        self.assertGreater(m75, m5)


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

    def test_stator_row_is_pcb_plus_copper(self):
        # BLOKER-04: статор — это голый PCB ПЛЮС медь обмотки, а не 6.5 г на всё.
        # 20 витков дают 6.756 г меди: строка «6.5 г» была меньше одной меди.
        rows = {n: m for n, _, m in ball.mass_budget()}
        copper = P.winding_copper_mass() * 1000.0
        self.assertAlmostEqual(copper, 6.756, delta=0.002)
        self.assertAlmostEqual(rows[6], P.MASS_EXTRA["stator_pcb"] + copper, places=9)
        self.assertGreater(rows[6], copper)

    def test_copper_mass_from_wire_length(self):
        # независимая сверка: 6 м провода Ø0.4 мм при 8960 кг/м³
        length = P.COIL_TURNS * P.PHASES * P.COILS_PER_PHASE * P.MEAN_TURN_MM / 1000.0
        area = math.pi * (P.WIRE_D_MM / 1000.0 / 2.0) ** 2
        self.assertAlmostEqual(P.winding_copper_mass(), length * area * P.CU_RHO, places=15)
        self.assertAlmostEqual(drive.copper_mass(), P.winding_copper_mass(), places=15)

    def test_budget_sums_without_closing_row(self):
        # сумма строк бюджета — 170 г; это сверка спецификации, а не тождество
        self.assertAlmostEqual(sum(m for _, _, m in ball.mass_budget()), P.BALL_M, places=9)


class InertiaTest(unittest.TestCase):
    """BLOKER-02/05: тензор по всем 170 г и по той оси, о которой говорит функция."""

    def test_all_mass_is_in_the_tensor(self):
        self.assertAlmostEqual(ball.inertia_mass_error(), 0.0, places=9)
        self.assertAlmostEqual(sum(c[1] for c in ball.inertia_components()) * 1000.0,
                               P.BALL_M, places=9)

    def test_internals_contribute_to_rolling_inertia(self):
        # старая ball_inertia() складывала только оболочку/обод/ступицу и теряла
        # 47 г. Здесь: вклад остальных узлов больше 8e-6 кг·м² (≈17% момента).
        keys = {"тоннель", "ротор", "магниты", "статор", "платы полюсов",
                "ячейки", "Qi", "клей"}
        inner = [c for c in ball.inertia_components() if c[0] in keys]
        self.assertEqual(len(inner), len(keys))
        self.assertGreater(sum(c[1] for c in inner) * 1000.0, 45.0)
        self.assertGreater(sum(c[2] for c in inner), 8.0e-6)

    def test_roll_inertia_is_target_and_z_is_higher(self):
        # качение нормировано на цель 98%; у экватора масса даёт больший I_z
        self.assertAlmostEqual(ball.inertia_ratio(), P.INERTIA_TARGET, places=9)
        self.assertGreater(ball.ball_inertia_z(), ball.ball_inertia())
        self.assertAlmostEqual(ball.inertia_ratio_z() * 100, 100.66, delta=0.1)

    def test_hollow_shell_alone_is_low(self):
        self.assertLess(ball.shell_inertia() / ball.solid_ball_inertia(), 0.85)

    def test_rolling_and_spin_axes_are_different_numbers(self):
        # одна и та же функция не может отдавать I_z под видом момента качения
        self.assertGreater(abs(ball.ball_inertia_z() / ball.ball_inertia() - 1.0), 0.01)
        self.assertAlmostEqual(ball.ball_inertia(), ball.ball_inertia_axis("roll"), places=15)
        self.assertAlmostEqual(ball.ball_inertia_z(), ball.ball_inertia_axis("z"), places=15)


class AxisTest(unittest.TestCase):
    """Статическая тяга: ось Z проходит через пятно; x/y дают кат."""

    def test_vertical_axis_gives_no_traction(self):
        self.assertAlmostEqual(control.contact_velocity_axis("z"), 0.0, places=12)

    def test_horizontal_axes_give_traction_with_direction(self):
        # направление, а не только модуль: перепутанные x/y дают тот же |v|
        vx = control.contact_velocity_vector("x")
        vy = control.contact_velocity_vector("y")
        r = ball.outer_r()
        self.assertAlmostEqual(vx[0], 0.0, places=12)
        self.assertAlmostEqual(vx[1], r, places=12)   # ось X -> пятно едет по +Y
        self.assertAlmostEqual(vy[0], -r, places=12)  # ось Y -> пятно едет по −X
        self.assertAlmostEqual(vy[1], 0.0, places=12)

    def test_contact_velocity_is_omega_cross_r(self):
        r = ball.outer_r()
        self.assertAlmostEqual(control.contact_velocity_axis("y", 2.0), 2.0 * r, places=12)
        self.assertAlmostEqual(control.contact_velocity_axis("z", 2.0), 0.0, places=12)


class CycleTest(unittest.TestCase):
    """KRIT-05: ноль цикла — результат суммы импульсов, а не литерал."""

    def test_closed_cycle_is_zero_within_rounding(self):
        self.assertLess(abs(control.cycle_net_delta_v()), 1e-15)
        self.assertLess(abs(control.cycle_net_delta_v("z")), 1e-15)

    def test_open_cycle_is_not_zero(self):
        # если маховик вернулся не к тем же оборотам, сумма не может быть нулём;
        # независимая сверка: -(L(100) - L(0))/arm
        expected = -(ball.rotor_inertia() * 100.0 * 2.0 * math.pi / 60.0) / control.effective_arm()
        self.assertAlmostEqual(control.cycle_net_delta_v(return_rpm=100.0), expected, places=15)

    def test_cycle_has_nonzero_transient(self):
        # ноль в конце — сумма двух равных импульсов, а не отсутствие движения
        peak = control.cycle_peak_delta_v()
        self.assertAlmostEqual(peak, abs(control.hold_roll_speed()), delta=1e-9)
        self.assertGreater(peak, 0.03)

    def test_impulse_uses_contact_point_momentum(self):
        # восстановленный тест итерации 01: Δv = ΔL·r/(I + m·r²), а не ΔL·r/I.
        # Вторая формула завышает в 1 + m·r²/I = 3.55 раза.
        l = ball.rotor_inertia() * control.omega_clean()
        exact = l * ball.outer_r() / (ball.ball_inertia() + (P.BALL_M / 1000.0) * ball.outer_r() ** 2)
        self.assertAlmostEqual(control.max_delta_v(), exact, places=15)
        naive = l * ball.outer_r() / ball.ball_inertia()
        self.assertAlmostEqual(naive / exact, 3.55, delta=0.02)

    def test_impulse_shorter_than_revolution(self):
        # восстановленный тест: 4.5 мс сброса против 45 мс половины оборота
        self.assertLess(drive.dump_time(), control.revolution_period(1.0) / 4.0)

    def test_hold_speed_is_opposite_to_wheel(self):
        self.assertLess(control.hold_roll_speed(), 0.0)

    def test_hold_speed_matches_full_momentum(self):
        self.assertAlmostEqual(abs(control.hold_roll_speed()), control.max_delta_v(), places=12)
        self.assertAlmostEqual(abs(control.hold_roll_speed()) * 1000, 39.8, delta=0.2)


class GyroTest(unittest.TestCase):
    """BLOKER-03/DELE-16: гиромомент на Z есть при кате, 630 — не «выбор без цены»."""

    def test_gyro_torque_at_one_mps(self):
        self.assertAlmostEqual(control.gyro_torque(1.0) * 1000, 9.42, delta=0.02)
        self.assertAlmostEqual(control.gyro_slip_fraction(1.0), 0.9885, delta=0.002)

    def test_gyro_torque_at_03_mps(self):
        self.assertAlmostEqual(control.gyro_torque(0.3) * 1000, 2.83, delta=0.01)
        self.assertAlmostEqual(control.gyro_slip_fraction(0.3), 0.2966, delta=0.002)

    def test_clean_rolling_limit(self):
        # на пределе гиромомент равен μ·m·g·R, а не «630 об/мин — произвольный выбор»
        limit = control.gyro_clean_limit()
        self.assertAlmostEqual(limit, 1.012, delta=0.002)
        self.assertAlmostEqual(control.gyro_slip_fraction(limit), 1.0, places=9)
        self.assertLess(control.gyro_torque(1.0), control.friction_torque())
        self.assertGreater(control.gyro_torque(1.0), 0.98 * control.friction_torque())

    def test_gyro_small_at_hold_but_above_torsion(self):
        # восстановленный gyro-тест: на рабочей точке эффект мал, но он не ноль
        v = abs(control.hold_roll_speed())
        self.assertLess(control.gyro_torque(v), control.friction_torque())
        self.assertGreater(control.gyro_torque(v) / v0.spin_friction(), 8.0)

    def test_tilt_makes_spin_slip(self):
        # 5 мм качения = 10°, вертикальный спин даёт 327 мм/с по пятну
        self.assertAlmostEqual(control.spin_contact_slip(1.0, 0.005) * 1000, 327.4, delta=1.0)
        self.assertGreater(control.spin_contact_slip(1.0, 0.010),
                           control.spin_contact_slip(1.0, 0.005))

    def test_turn_radius_grows_with_speed(self):
        # восстановленный тест turn radius: a ∝ v, поэтому R = v²/a ∝ v
        self.assertAlmostEqual(control.gyro_turn_radius(0.3), 0.1547, delta=0.002)
        self.assertAlmostEqual(control.gyro_turn_radius(1.0), 0.5156, delta=0.005)
        self.assertGreater(control.gyro_turn_radius(1.0), 3.0 * control.gyro_turn_radius(0.3))


class FrictionTest(unittest.TestCase):
    def test_friction_torque_value(self):
        self.assertAlmostEqual(control.friction_torque() * 1000, 9.531, delta=0.01)

    def test_no_slip_threshold_uses_friction_limit(self):
        # независимая проверка: при τ = порогу требуемая сила трения равна μ·m·g
        tau = control.no_slip_torque()
        f = tau * (P.BALL_M / 1000.0) * ball.outer_r() / (
            ball.ball_inertia() + (P.BALL_M / 1000.0) * ball.outer_r() ** 2)
        self.assertAlmostEqual(f, P.MU_CLOTH * P.BALL_M / 1000.0 * P.G, places=9)
        self.assertAlmostEqual(control.no_slip_torque() * 1000, 13.27, delta=0.05)

    def test_windup_moves_ball_only_on_rolling_axis(self):
        # BLOKER-06: на Z сдвига нет; на Y — 0.425 мм и 21.4 мс
        v_y, x_y = control.windup_drift(P.OMEGA_CLEAN_RPM, axis="y")
        self.assertLess(v_y, -0.039)
        self.assertAlmostEqual(abs(x_y) * 1000, 0.425, delta=0.01)
        v_z, x_z = control.windup_drift(P.OMEGA_CLEAN_RPM, axis="z")
        self.assertEqual((v_z, x_z), (0.0, 0.0))
        # на Z шар не стоит, а крутится на месте — эффект не стёрт
        self.assertGreater(control.windup_yaw_rate(P.OMEGA_CLEAN_RPM), 1.0)

    def test_windup_time_in_range(self):
        # восстановленный тест: раскрутка 5..100 мс, а не только v>0
        t = control.windup_time(P.OMEGA_CLEAN_RPM)
        self.assertGreater(t, 0.005)
        self.assertLess(t, 0.100)
        self.assertAlmostEqual(t * 1000, 21.4, delta=0.3)

    def test_windup_torque_below_slip(self):
        # при 95% порога требуемая сила трения 0.95·μmg < μmg
        tau = 0.95 * control.no_slip_torque()
        f = tau * (P.BALL_M / 1000.0) * ball.outer_r() / (
            ball.ball_inertia() + (P.BALL_M / 1000.0) * ball.outer_r() ** 2)
        self.assertAlmostEqual(f, 0.95 * P.MU_CLOTH * P.BALL_M / 1000.0 * P.G, places=9)

    def test_tau_dump_slips_and_pack_cap_also_slips(self):
        # 60 мН·м выше порога; даже честный потолок пакета 39.7 мН·м выше него
        self.assertGreater(P.TAU_DUMP, control.no_slip_torque())
        self.assertGreater(drive.torque_cap_for_pack(), control.no_slip_torque())


class SpinToRollTest(unittest.TestCase):
    def test_efficiency_value(self):
        self.assertAlmostEqual(control.spin_to_roll(), 0.28161, delta=1e-4)
        self.assertLess(control.spin_to_roll(), 2.0 / 7.0)

    def test_efficiency_is_not_two_sevenths(self):
        # у сплошного шара 2/7 = 0.2857; у сборки 0.2816 — разница видна
        self.assertGreater(abs(control.spin_to_roll() - 2.0 / 7.0), 0.003)


class KinematicsTest(unittest.TestCase):
    def test_revolution_period(self):
        self.assertAlmostEqual(control.revolution_period(1.0) * 1000, 179.5, delta=0.5)

    def test_struck_uses_gate_cor(self):
        self.assertAlmostEqual(control.struck_travel(1.0), 2.64, delta=0.05)
        self.assertAlmostEqual(control.struck_speed(1.0), 0.89, delta=0.005)
        self.assertAlmostEqual(control.struck_travel(1.0, e=0.95), 3.17, delta=0.05)


class DriveTest(unittest.TestCase):
    """BLOKER-01/04: six-step проводит две фазы из трёх, и это стоит амперов."""

    def test_active_sides_is_sixteen(self):
        self.assertEqual(drive.active_sides(), 2 * P.COILS_PER_PHASE * P.CONDUCTING_PHASES)
        self.assertEqual(drive.active_sides(), 16)

    def test_torque_constant_from_active_sides(self):
        # независимая сверка: k_t = 16·B·l·r·n
        expected = (16 * P.MAG_B_GAP * P.MAG_BAND_MM / 1000.0
                    * P.MAG_R_MEAN_MM / 1000.0 * P.COIL_TURNS)
        self.assertAlmostEqual(drive.torque_const(), expected, places=15)
        self.assertAlmostEqual(drive.torque_const() * 1000, 9.28, delta=0.02)

    def test_current_for_dump_torque(self):
        self.assertAlmostEqual(drive.phase_current(), 6.466, delta=0.02)
        self.assertAlmostEqual(P.TAU_DUMP / drive.torque_const(), drive.phase_current(), places=15)

    def test_bus_uses_two_phases(self):
        i, r = drive.phase_current(), drive.phase_resistance()
        self.assertAlmostEqual(drive.bus_min(), 2.0 * i * r + drive.bemf() + P.BUS_MARGIN,
                               places=12)
        self.assertAlmostEqual(drive.bus_min(), 4.652, delta=0.01)
        self.assertAlmostEqual(2.0 * i * r, 3.540, delta=0.01)

    def test_pack_limit_and_c_rate(self):
        self.assertAlmostEqual(drive.cell_current_limit(), 4.28, delta=0.001)
        self.assertAlmostEqual(drive.c_rate(), 161.6, delta=0.3)
        self.assertAlmostEqual(drive.torque_cap_for_pack() * 1000, 39.72, delta=0.05)

    def test_requirement_is_not_funded(self):
        # 60 мН·м требует 162C при пределе 107C — это открытая развилка
        fs = drive.feasibility()
        self.assertFalse(fs["feasible"])
        self.assertTrue(any("107C" in reason for reason in fs["reasons"]))

    def test_turns_trade_current_for_copper(self):
        # 20 витков: 162C — не проходит. 40 витков: 81C проходит, но 13.5 г меди.
        self.assertFalse(drive.feasibility(20)["feasible"])
        self.assertFalse(drive.feasibility(12)["feasible"])
        fs40 = drive.feasibility(40)
        self.assertTrue(fs40["feasible"])
        self.assertAlmostEqual(fs40["current"], 3.23, delta=0.02)
        self.assertAlmostEqual(fs40["copper_g"], 13.51, delta=0.02)
        self.assertGreater(fs40["copper_g"], 2.0 * drive.copper_mass(20) * 1000.0 - 0.01)

    def test_bus_above_bemf_and_below_pack(self):
        self.assertGreater(drive.bus_min(), drive.bemf())
        self.assertLess(drive.bus_min(), drive.pack_nominal())

    def test_pack_survives_the_pulse(self):
        self.assertLess(drive.sag(), drive.pack_nominal() - drive.bus_min())
        self.assertAlmostEqual(drive.sag(), 2.328, delta=0.005)

    def test_copper_loss_counts_two_phases(self):
        # I²R·t на одной фазе занижает нагрев вдвое
        i, r, t = drive.phase_current(), drive.phase_resistance(), drive.dump_time()
        self.assertAlmostEqual(drive.copper_loss(), 2.0 * i * i * r * t, places=15)
        self.assertAlmostEqual(drive.copper_loss() * 1000, 102.7, delta=0.5)
        self.assertLess(drive.temperature_rise(), 0.1)

    def test_bus_never_reaches_pack(self):
        # «упирается в 7.4 В» — ложь; максимум таблицы меньше сборки
        top = max(row[3] for row in drive.table())
        self.assertAlmostEqual(top, 5.264, delta=0.01)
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
        # пик силы в π/2 раза выше среднего; на разбое пятно ~7.6 мм,
        # то есть НЕ «меньше стенки 7.5 мм» — полупространства там нет
        p, a, _ = impact.hertz(8.0, impact.contact_time(8.0))
        self.assertGreater(2 * a * 1000, 0.95 * P.WALL)

    def test_hertz_uses_peak_not_mean(self):
        # пик выше среднего ровно в π/2; подстановка среднего ломает масштаб
        v, dt = 8.0, impact.contact_time(8.0)
        p, a, _ = impact.hertz(v, dt)
        mean = impact.contact_force(v, dt)
        self.assertAlmostEqual(p / mean, math.pi / 2.0, places=12)
        self.assertGreater(p, mean)
        self.assertGreater(a, 0.0)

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
        # 16:9 сенсор на 2:1 столе — квадратного пикселя нет
        self.assertAlmostEqual(vision.mm_per_px("x"), 0.661, delta=0.01)
        self.assertAlmostEqual(vision.mm_per_px("y"), 0.588, delta=0.01)
        self.assertGreater(abs(vision.mm_per_px("x") - vision.mm_per_px("y")), 0.05)

    def test_parallax_is_sine_not_tangent(self):
        self.assertAlmostEqual(vision.parallax_mm(), ball.outer_r() * 1000 * 0.5, places=9)
        self.assertLess(vision.parallax_mm(), ball.outer_r() * 1000 * math.tan(math.radians(30)))

    def test_latency_budget(self):
        self.assertLess(vision.latency_ms(), 120.0)
        self.assertLess(vision.travel_during_latency(1.0), 0.15)


class PartyTrickTest(unittest.TestCase):
    """Версия 0: её собственный момент, а не момент основного шара."""

    def test_shell_alone_kills_the_ninety_percent_idea(self):
        self.assertGreater(v0.shell_mass() * 1000, 18.0)
        self.assertLess(v0.rotor_share(), 0.70)
        self.assertGreater(v0.rotor_share(), 0.60)

    def test_own_inertia_differs_from_main_ball(self):
        # KRIT-06: v0 — другой шар; подставлять ball_inertia() нельзя (завышало v на 6%)
        self.assertGreater(v0.ball_inertia_v0() / ball.ball_inertia(), 1.15)
        m = P.BALL_M / 1000.0
        self.assertAlmostEqual(v0.ball_inertia_v0(), v0.inertia_ratio() * m * ball.outer_r() ** 2,
                               places=15)

    def test_hold_speed_uses_own_inertia(self):
        m = P.BALL_M / 1000.0
        mass = v0.rotor_share() * P.BALL_M
        expected = (v0.rotor_inertia_ring(mass) * v0.RPM_MAX * 2.0 * math.pi / 60.0 * ball.outer_r()
                    / (v0.ball_inertia_v0() + m * ball.outer_r() ** 2))
        self.assertAlmostEqual(v0.hold_speed(mass), expected, places=15)
        self.assertAlmostEqual(v0.hold_speed(109.0) * 1000, 1537.8, delta=1.0)

    def test_hold_speed_depends_on_rotor(self):
        # инвариант массы отозван: в режиме удержания масса ротора как раз работает
        small = v0.hold_speed(14.0)
        big = v0.hold_speed(109.0)
        self.assertGreater(big / small, 7.0)

    def test_hold_speed_linear_in_rpm(self):
        self.assertAlmostEqual(v0.hold_speed(109.0, 1000) * 2, v0.hold_speed(109.0, 2000),
                               places=12)

    def test_spinup_at_chain_torque_slips(self):
        # 60 мН·м выше порога сцепления: шар разгоняется трением, не мотором,
        # поэтому время выхода на hold_speed — это v/(μ·g), а не I·ω/τ
        self.assertGreater(P.TAU_DUMP, control.no_slip_torque())
        t = v0.spinup_time(109.0)
        self.assertAlmostEqual(t, 0.784, delta=0.005)
        self.assertAlmostEqual(t, v0.hold_speed(109.0) / v0.accel_horizontal(), places=9)
        self.assertGreater(v0.hold_energy_j(109.0) * 1000.0, 1000.0)

    def test_accel_ceiling_is_mu_g(self):
        self.assertAlmostEqual(v0.accel_horizontal(), 1.962, delta=0.001)

    def test_steering_by_spin_is_cheap(self):
        # KRIT-06: момент и жизнь закрутки считаются по I версии 0, а не по шару
        self.assertAlmostEqual(v0.steer_torque(0.35) * 1000, 0.190, delta=0.002)
        self.assertAlmostEqual(v0.spin_decay(0.35), 1.390, delta=0.01)
        self.assertLess(v0.steer_torque(0.35), control.friction_torque() / 20.0)
        self.assertGreater(v0.steer_torque(0.35), v0.spin_friction())

    def test_patch_ratio_at_walking_speed(self):
        # KRIT-09: на 1 м/с 2a = 3.28 мм и отношение 2.19, а не 1.8/2.7
        self.assertAlmostEqual(v0.patch_ratio(1.0), 2.188, delta=0.005)
        self.assertAlmostEqual(v0.patch_ratio(1.0) * v0.SHELL_T_MM, 3.282, delta=0.01)
        self.assertAlmostEqual(v0.patch_ratio(3.0) * v0.SHELL_T_MM, 5.093, delta=0.01)

    def test_mass_distribution_disqualifies_it_as_cue_ball(self):
        self.assertAlmostEqual(v0.inertia_ratio(), 0.4791, delta=0.001)
        self.assertGreater(v0.spin_loss(), 0.10)

    def test_shell_is_a_drumhead_over_air(self):
        f = v0.cue_force()
        self.assertGreater(v0.shell_gap_mm(), 4.0)
        self.assertGreater(v0.shell_deflection(f, 5.0), 2.0 * v0.solid_deflection(f))
        self.assertGreater(v0.shell_deflection(f) * 1000.0, v0.shell_gap_mm())


if __name__ == "__main__":
    unittest.main(verbosity=2)
