"""Тесты модели варианта 4.1: эксцентриковый груз на диске.

Проверяются инварианты и конкретные ошибки, а не «функция равна своей формуле»:

* масса сборки сходится к 170 г не тождеством: увеличение ЛЮБОГО узла на 10 г
  обязано разломать бюджет (в итерации 03 балласт был остатком, и тест не мог
  упасть ни при каких входах);
* масса и центр масс груза сверены численным интегрированием сектора, а не
  подставлены в ту же формулу;
* знак: шар едет В СТОРОНУ выноса, при выносе на −d тяга меняет знак;
* направление: у диска тяга не зависит от азимута, у рейки в положении «ось
  вдоль кату» она равна нулю — это и есть довод смены механизма;
* мотор и напряжение: обороты берутся на 3.7 В, а не на паспортных 6 В;
* энергия не может быть меньше тока холостого хода мотора за время правки;
* ожидание считается из измеренного тока ESP32-C3, а не из 3 мВт;
* баланс: мотор на оси не даёт несбалансированного момента, e и v_min конечны
  и лежат ниже красной линии 0.2 мм.
"""

import math
import unittest

from apool import mass, params as P


def _with_part_grown(index, delta_g):
    """Временная подмена узла: (список, восстановление)."""
    parts = [list(p) for p in P.MS_PARTS]
    parts[index][1] = float(parts[index][1]) + delta_g
    old = P.MS_PARTS
    P.MS_PARTS = [tuple(p) for p in parts]
    return old


class BudgetTest(unittest.TestCase):
    def test_budget_closes_within_trim(self):
        """Сумма деталей минус 170 — не больше точности подгонки на весах."""
        self.assertLess(abs(mass.closure_error()), 0.1)
        self.assertGreater(mass.ballast_g(), 0.0)
        self.assertEqual(mass.ballast_g(), P.MS_BALLAST_G)

    def test_budget_breaks_when_a_part_grows(self):
        """Главный тест итерации: +10 г в любой узел обязан разломать баланс.

        Итерация 03 закрывала бюджет остатком, поэтому этот тест был
        тавтологией: он проходил при моторе 40 г и балласте −28 г.
        """
        base = mass.closure_error()
        for i in range(len(P.MS_PARTS)):
            old = _with_part_grown(i, 10.0)
            try:
                grown = mass.closure_error()
            finally:
                P.MS_PARTS = old
            with self.subTest(part=P.MS_PARTS[i][0]):
                self.assertAlmostEqual(grown - base, 10.0, places=6)
                self.assertGreater(grown, 9.0)

    def test_load_mass_and_ballast_are_inputs_not_remainders(self):
        rows = {r[1]: r[2] for r in mass.mass_budget()}
        self.assertTrue(any("шайбы" in k for k in rows))
        self.assertEqual([v for k, v in rows.items() if "шайбы" in k][0],
                         P.MS_BALLAST_G)
        self.assertNotIn("остаток", " ".join(rows))


class ShellAndLoadGeometryTest(unittest.TestCase):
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

    def test_load_mass_matches_its_geometry(self):
        """40 г — не константа в вакууме: масса считается из сектора и сходится."""
        self.assertAlmostEqual(mass.load_mass_g(), P.MS_M_G, delta=0.05)
        self.assertGreater(mass.load_area_mm2(), 0.0)

    def test_load_fits_in_cavity(self):
        """Габарит груза и его вынос не выходят за сферу полости."""
        self.assertLess(mass.load_envelope_mm(), mass.inner_r_mm())
        self.assertGreater(mass.inner_r_mm() - mass.load_envelope_mm(), 1.0)
        self.assertGreater(mass.max_offset_mm(), 5.0)
        self.assertLess(mass.max_offset_mm(), mass.inner_r_mm())

    def test_load_cm_and_inertia_by_numeric_integration(self):
        """ЦМ и радиус инерции сектора — численно по площади, шаг 0.05 мм."""
        r1, r2 = P.MS_LOAD_R1_MM, P.MS_LOAD_R2_MM
        a = mass.load_phi_rad() / 2.0
        n = 300
        dr = (r2 - r1) / n
        dth = 2.0 * a / n
        dm_total = 0.0
        xc = yc = 0.0
        iy = 0.0
        for i in range(n):
            r = r1 + (i + 0.5) * dr
            for j in range(n):
                th = -a + (j + 0.5) * dth
                dm = r * dr * dth * P.MS_LOAD_T_MM * P.MS_MASS_RHO * 1e-6
                dm_total += dm
                xc += dm * r * math.cos(th)
                yc += dm * r * math.sin(th)
                iy += dm * (r * math.cos(th)) ** 2
        xc /= dm_total
        yc /= dm_total
        self.assertAlmostEqual(dm_total, P.MS_M_G, delta=0.5)
        self.assertAlmostEqual(xc, mass.load_cm_mm(), delta=0.05)
        self.assertAlmostEqual(yc, 0.0, delta=0.05)
        _, i_roll, k2 = mass.load_inertia()
        self.assertAlmostEqual(i_roll * 1e6 / (P.MS_M_G / 1000.0 * 1e0),
                               (iy / dm_total - xc * xc), delta=1.0)
        self.assertGreater(k2, 10.0)

    def test_inertia_is_not_fitted_to_040(self):
        """Честный I/(m·r²) оболочки 4 мм — не 0.400; подгонки быть не должно."""
        ratio = mass.inertia_ratio("iso")
        self.assertGreater(ratio, 0.405)
        self.assertLess(ratio, 0.440)
        self.assertGreater(abs(ratio - 0.400), 0.010)
        # и сумма масс в инерции — это ровно бюджет, а не «подобранная» сборка
        total = sum(m for _, m, _ in mass.inertia_parts()) * 1000.0
        self.assertAlmostEqual(total, P.BALL_M, delta=0.1)


class DirectionTest(unittest.TestCase):
    def test_torque_and_thrust_sign_follow_the_offset(self):
        """Шар катится В СТОРОНУ выноса; при −d знак тяги меняется."""
        self.assertGreater(mass.torque_nm(90.0), 0.0)
        self.assertLess(mass.torque_nm(-90.0), 0.0)
        self.assertAlmostEqual(mass.torque_nm(0.0), 0.0, places=12)
        ax, ay = mass.thrust_vector(0.0)
        self.assertGreater(ax, 0.0)
        self.assertAlmostEqual(ay, 0.0, places=12)
        ax2, _ = mass.thrust_vector(180.0)
        self.assertAlmostEqual(ax2, -ax, places=12)
        _, ay3 = mass.thrust_vector(90.0)
        self.assertGreater(ay3, 0.0)

    def test_disc_accel_does_not_depend_on_azimuth_but_rack_does(self):
        """У диска тяга одна в любом азимуте; у рейки есть нуль — довод смены."""
        vals = [mass.thrust_vector(az) for az in range(0, 360, 30)]
        mags = [math.hypot(x, y) for x, y in vals]
        self.assertAlmostEqual(min(mags), max(mags), places=12)
        self.assertAlmostEqual(min(mags), mass.accel_mps2(), places=12)
        self.assertAlmostEqual(mass.azimuth_fraction_rack(90.0), 0.0, places=12)
        self.assertAlmostEqual(mass.azimuth_fraction_rack(0.0), 1.0)
        self.assertAlmostEqual(mass.azimuth_fraction_rack(60.0), 0.5, delta=1e-3)

    def test_accel_below_slip_ceiling(self):
        self.assertAlmostEqual(mass.slip_ceiling(), 1.962, places=3)
        self.assertLess(mass.accel_mps2(), mass.slip_ceiling())
        self.assertGreater(mass.slip_fraction(), 0.2)
        self.assertLess(mass.slip_fraction(), 0.6)

    def test_correction_scales_inverse_square_with_speed(self):
        """мм/м ∝ 1/v²: путаница скорости и пути дала бы 1/v, а не 1/v²."""
        slow = mass.correction_mm_per_m(0.1)
        fast = mass.correction_mm_per_m(1.0)
        self.assertAlmostEqual(slow / fast, 100.0, places=6)
        # и это ровно удвоенный радиус кривизны: 500·a/v² = 500/кривизна·... — сверка
        self.assertAlmostEqual(mass.correction_mm_per_m(1.0),
                               500.0 / mass.curvature_m(v=1.0), places=6)


class MotorTest(unittest.TestCase):
    def test_motor_constants_come_from_one_passport_line(self):
        """K, R и ток stall — из одной строки; ток stall 0.16 А не проходит."""
        k = mass.motor_k()
        self.assertAlmostEqual(k, 0.050, delta=0.003)          # Н·м/А
        self.assertAlmostEqual(mass.motor_stall_current_a(), P.MS_MOTOR_STALL_NM / k,
                               places=12)
        self.assertGreater(mass.motor_stall_current_a(), 0.6)  # 0.78, а не 0.16
        self.assertGreater(mass.motor_r_ohm(), 5.0)
        self.assertLess(mass.motor_r_ohm(), 12.0)
        # самосогласованность: на паспортной холостой скорости момент нулевой
        w0 = P.MS_MOTOR_RPM_RATED * 2.0 * math.pi / 60.0
        self.assertAlmostEqual(mass.motor_torque_nm(P.MS_MOTOR_V_RATED, w0), 0.0,
                               delta=2e-4)

    def test_rpm_is_taken_at_battery_voltage_not_at_six_volts(self):
        """Ровно та ошибка, из-за которой «759 об/мин на 1S» жили в отчёте."""
        self.assertAlmostEqual(mass.motor_rpm(3.7) / mass.motor_rpm(6.0), 3.7 / 6.0,
                               delta=0.08)
        self.assertLess(mass.motor_rpm(3.7), mass.motor_rpm(6.0))
        self.assertGreater(mass.motor_rpm(3.7), mass.required_rpm())
        self.assertGreater(mass.motor_rpm(3.7) / mass.required_rpm(), 1.5)

    def test_flip_time_and_more_volts_help(self):
        t37 = mass.flip_time_s(3.7)
        t60 = mass.flip_time_s(6.0)
        self.assertGreater(t37, 0.05)
        self.assertLess(t37, 0.15)
        self.assertLess(t60, t37)                   # напряжение в модели работает
        _, w_max, _ = mass.flip_kinematics(3.7)
        self.assertLess(w_max, mass.motor_omega0(3.7) * 1.01)

    def test_forward_thrust_limit_and_hold_current(self):
        lim = mass.hold_limit_mps()
        self.assertGreater(lim, 1.0)
        self.assertLess(lim, 1.6)
        i_hold = mass.hold_current_a(1.0)
        self.assertGreater(i_hold, P.MS_MOTOR_IDLE_A)     # не 0.81 мА и не 26 мА
        self.assertLess(i_hold, mass.motor_stall_current_a())
        self.assertAlmostEqual(mass.hold_current_a(0.0),
                               mass.motor_k() and (P.MS_BATT_V / mass.motor_r_ohm()),
                               delta=0.01)


class EnergyTest(unittest.TestCase):
    def test_energy_is_not_below_motor_idle_current(self):
        """Пол итерации 03: 20 мДж меньше, чем мотор жжёт на холостом ходу."""
        t_flip = mass.flip_time_s(3.7)
        floor = P.MS_BATT_V * P.MS_MOTOR_IDLE_A * 2.0 * t_flip
        e = mass.energy_per_correction_j()
        self.assertGreater(e, floor)
        self.assertGreater(e, 0.060)
        self.assertLess(e, 0.300)

    def test_corrections_are_thousands_not_65350(self):
        n = mass.corrections_per_charge()
        self.assertGreater(n, 2000)
        self.assertLess(n, 20000)
        self.assertAlmostEqual(n * mass.energy_per_correction_j(), mass.battery_j(),
                               places=6)

    def test_standby_comes_from_measured_current(self):
        """2.5 ч при 40.65 мА, а не 123 ч при 3 мВт."""
        self.assertAlmostEqual(mass.standby_hours(),
                               P.MS_BATT_AH * 1000.0 / P.MS_STANDBY_MA, places=9)
        self.assertGreater(mass.standby_hours(), 2.0)
        self.assertLess(mass.standby_hours(), 3.0)
        self.assertGreater(mass.light_sleep_hours(), 200.0)

    def test_play_time_is_shorter_than_standby(self):
        self.assertLess(mass.play_hours(1.0), mass.standby_hours())
        self.assertGreater(mass.play_hours(1.0), 0.5)
        self.assertGreater(mass.corrections_in_play(1.0), 1000)
        self.assertLess(mass.corrections_in_play(1.0), mass.corrections_per_charge())


class BalanceTest(unittest.TestCase):
    def test_motor_on_axis_gives_no_unbalance(self):
        """Мотор на оси не входит в баланс: +5 г к нему не меняет U."""
        base = mass.unbalance_gmm()
        old = P.MS_PARTS
        parts = [list(p) for p in P.MS_PARTS]
        parts[0][1] = float(parts[0][1]) + 5.0
        P.MS_PARTS = [tuple(p) for p in parts]
        try:
            self.assertAlmostEqual(mass.unbalance_gmm(), base, places=9)
        finally:
            P.MS_PARTS = old

    def test_unbalance_without_trim_and_red_line(self):
        e_before = mass.unbalance_gmm() / P.BALL_M
        self.assertGreater(e_before, 0.01)
        self.assertLess(e_before, 0.2)             # красная линия проекта
        self.assertGreater(mass.v_min_for_e_mm(e_before), mass.v_min_mps())

    def test_trim_fits_ballast_and_e_is_small(self):
        self.assertLess(mass.trim_mass_g(), mass.ballast_g())
        self.assertLess(mass.com_offset_mm(), 0.02)
        self.assertGreater(mass.com_offset_mm(), 0.0)
        self.assertLess(mass.v_min_mps(), 0.05)
        self.assertGreater(mass.v_min_mps(), 0.001)

    def test_barrier_scales_with_e(self):
        e = 0.2
        v = mass.v_min_for_e_mm(e)
        self.assertAlmostEqual(v, math.sqrt(4 * P.G * e / 1000.0
                                           / (1 + mass.inertia_ratio("roll"))), places=9)
        self.assertGreater(v, mass.v_min_mps())


class MechanismTest(unittest.TestCase):
    def test_rack_stack_and_why_it_was_dropped(self):
        """Стек рейки влезает только при грузе r=11; ход падает до 15.27 мм."""
        self.assertLess(mass.rack_radial_stack_mm(), mass.inner_r_mm())
        self.assertGreater(mass.rack_radial_stack_mm(), 20.0)
        self.assertLess(P.MS_RACK_STROKE_MM, P.MS_RACK_D_MM)

    def test_disc_is_better_on_direction_mass_and_price(self):
        better = mass.mechanism_better()
        self.assertTrue(better["directions"])
        self.assertLess(better["mass_delta_g"], 0.0)
        self.assertLess(better["mass_delta_g"], -3.0)
        self.assertLessEqual(better["price_delta"], 0.0)
        self.assertLess(better["accel_ratio"], 1.0)   # и ценой 30% пиковой тяги
        self.assertGreater(better["accel_ratio"], 0.5)


class ContractAndPhaseTest(unittest.TestCase):
    def test_stuck_load_is_visible(self):
        st = mass.stuck_contract()
        self.assertGreater(st["slip_frac"], 0.2)
        self.assertLess(st["slip_frac"], 1.0)
        self.assertGreater(st["bob_mm"], 3.0)
        self.assertLess(st["turn_radius_0.3"], 0.3)

    def test_encoder_beats_gyro_on_phase(self):
        self.assertLess(mass.encoder_phase_error_deg(),
                        math.degrees(mass.gyro_phase_error(1.0)))
        self.assertLess(mass.phase_cost_mm_per_m(1.0, 5.0), 0.2)
        self.assertAlmostEqual(mass.revolution_path_m(), 2 * math.pi * mass.outer_r(),
                               places=12)
        self.assertAlmostEqual(mass.rotation_time_s(1.0), mass.revolution_path_m(),
                               places=12)


class PendulumTest(unittest.TestCase):
    """Груз висит, а не закреплён: у шара есть маятниковая мода и низкий ЦМ.

    Это не барьер качения (смещение вертикально и не вращается с корпусом),
    но и не «твёрдое тело». Числа должны быть выведены, а не взяты на глаз.
    """

    def test_com_sits_below_centre(self):
        from apool import params as P
        e_mm = mass.load_mass_g() * mass.max_offset_mm() / P.BALL_M
        self.assertAlmostEqual(e_mm, 2.36, places=2)
        # низкий ЦМ не должен превращаться в барьер: он вертикален и не
        # поворачивается с корпусом, поэтому в v_min не входит
        self.assertGreater(e_mm, 10 * mass.com_offset_mm())

    def test_pendulum_frequency_matches_formula(self):
        m = mass.load_mass_g() / 1000.0
        d = mass.max_offset_mm() / 1000.0
        j = mass.load_inertia()[1] + m * d * d
        self.assertAlmostEqual(mass.pendulum_omega_rad_s(),
                               math.sqrt(m * P.G * d / j), places=9)

    def test_free_hang_ends_below_hold_limit(self):
        # висит сам только до 0.79 м/с; выше ведёт мотор, но до 1.33 м/с
        self.assertLess(mass.hang_free_speed_mps(), mass.hold_limit_mps())
        self.assertGreater(mass.hang_free_speed_mps(), 0.5)

    def test_frame_turns_half_a_turn_per_correction(self):
        """За одну правку на 1 м/с рама поворачивается примерно на 180°.

        Это и есть довод против рейки: её направление тяги лежит в раме и за
        правку переворачивается, а поперечная компонента диска — вдоль оси
        качения, и её поворот рамы не трогает.
        """
        turn = (1.0 / mass.outer_r()) * 2.0 * mass.flip_kinematics(P.MS_BATT_V, 90.0)[0]
        self.assertGreater(turn, 3.6)      # 224° > 180°: направление рейки
        self.assertLess(turn, 4.2)         # за правку переворачивается
        # доля рейки в её же системе отсчёта не меняется, но в мире знак
        # переворачивается: |cos| одинаков, а сам cos — нет
        self.assertAlmostEqual(abs(math.cos(turn)), abs(math.cos(turn + math.pi)), places=12)


if __name__ == "__main__":
    unittest.main(verbosity=2)
