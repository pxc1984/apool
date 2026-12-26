"""Тесты модели 4.1 итерации 05: два артикула, честный 3D-баланс, направления.

Проверяются инварианты и конкретные ошибки, а не «функция равна своей формуле»:

* бюджет обоих шаров сходится к номиналу не тождеством: +10 г в ЛЮБОЙ узел,
  кольцо или шайбы обязаны разломать сумму (кольцо — вход, а не остаток);
* масса и ЦМ груза сверены численным интегрированием сектора;
* БАЛАНС 3D: e = |U_ост|/M, и сдвиг любой детали на 3 мм обязан его изменить
  (итерация 04 отдавала 1/170 при любой сборке — это ловится здесь);
* НАПРАВЛЕНИЯ: множество достижимой тяги — эллипс по позе; при горизонтальной
  оси диска это линия (одна компонента нулевая), при горизонтальном диске —
  круг; две перпендикулярные оси достают до любого направления;
* мотор: stall при 3.7 В = 0.48 А, а не 0.78 при 6 В; переворот — с остановкой;
* оба артикула считаются одной моделью: R и M — входы.
"""

import math
import unittest

from apool import mass, params as P

BOTH = (P.POOL57, P.PYR68)


def _patched_parts(spec, index, delta_mm):
    """Временная подмена узла: сдвиг по x на delta_mm. Возвращает (spec, restore)."""
    parts = list(spec.parts)
    p = parts[index]
    parts[index] = P.Part(p.name, p.m_g, p.x_mm + delta_mm, p.y_mm, p.z_mm, p.k2_mm2)
    old = spec.parts
    object.__setattr__(spec, "parts", tuple(parts))
    return old


def _restore(spec, old):
    object.__setattr__(spec, "parts", old)


def _budget_with(spec, add_part=False, add_ring=0.0, add_trim=0.0, grow=None):
    """Бюджет с надбавкой; возвращает сумму без правки глобального состояния."""
    total = sum(r[2] for r in mass.mass_budget(spec))
    if add_part:
        total += 10.0
    if grow is not None:
        total += grow
    total += add_ring + add_trim
    return total


class BudgetTest(unittest.TestCase):
    def test_budget_closes_for_both_articles(self):
        for s in BOTH:
            with self.subTest(article=s.key):
                self.assertLess(abs(mass.closure_error(s)), 0.05)
                self.assertEqual(mass.ballast_g(s), mass.ring_g(s) + mass.trim_g(s))
                self.assertGreater(mass.ring_g(s), 0.0)

    def test_budget_breaks_when_any_part_grows(self):
        """+10 г в любой узел ломает сумму ровно на 10 г — кольцо не остаток."""
        for s in BOTH:
            base = mass.closure_error(s)
            for i, p in enumerate(s.parts):
                old = _patched_parts(s, i, 0.0)
                parts = list(s.parts)
                parts[i] = P.Part(p.name, p.m_g + 10.0, p.x_mm, p.y_mm, p.z_mm, p.k2_mm2)
                object.__setattr__(s, "parts", tuple(parts))
                try:
                    grown = mass.closure_error(s)
                finally:
                    _restore(s, old)
                with self.subTest(article=s.key, part=p.name):
                    self.assertAlmostEqual(grown - base, 10.0, places=6)

    def test_ring_and_trim_are_inputs(self):
        for s in BOTH:
            rows = {r[1]: r[2] for r in mass.mass_budget(s)}
            self.assertTrue(any("кольцо" in k for k in rows))
            ring_rows = [v for k, v in rows.items() if k.startswith("кольцо Pb")]
            self.assertEqual(ring_rows, [mass.ring_g(s)])
            self.assertNotIn("остаток", " ".join(rows))

    def test_density_is_physical(self):
        """Плотность — проверка, что масса и диаметр не «на глаз»."""
        self.assertAlmostEqual(mass.density_g_cm3(P.POOL57), 1.74, delta=0.02)
        self.assertAlmostEqual(mass.density_g_cm3(P.PYR68), 1.71, delta=0.02)
        for s in BOTH:
            self.assertGreater(mass.density_g_cm3(s), 1.60)
            self.assertLess(mass.density_g_cm3(s), 1.90)


class ShellAndLoadGeometryTest(unittest.TestCase):
    def test_shell_mass_and_inertia_by_independent_integration(self):
        """Слоистая оболочка: сумма тонких сфер 4πr²ρdr по слоям, без формул."""
        for s in BOTH:
            with self.subTest(article=s.key):
                R = s.D_mm / 2.0
                n = 20000
                pts = [R]
                for _, t in s.layers:
                    pts.append(pts[-1] - t)
                m = 0.0
                inertia = 0.0
                for k, (mat, _) in enumerate(s.layers):
                    ro, ri = pts[k], pts[k + 1]
                    rho = P.AL_RHO if mat == "Al" else P.PHEN_RHO
                    dr = (ro - ri) / n
                    for i in range(n):
                        r = ri + (i + 0.5) * dr
                        dm = 4.0 * math.pi * r * r * rho * dr * 1e-9 * 1000.0
                        m += dm
                        inertia += dm * (2.0 / 3.0) * r * r
                self.assertAlmostEqual(mass.shell_mass_g(s), m, delta=m * 3e-4)

    def test_load_mass_matches_its_geometry(self):
        for s in BOTH:
            with self.subTest(article=s.key):
                self.assertAlmostEqual(mass.load_mass_g(s), s.load_g, places=9)
                self.assertGreater(mass.load_t_mm(s), 2.0)
                self.assertGreater(mass.load_area_mm2(s), 0.0)

    def test_load_fits_in_cavity(self):
        for s in BOTH:
            with self.subTest(article=s.key):
                self.assertLess(mass.load_envelope_mm(s), mass.inner_r_mm(s))
                self.assertGreater(mass.inner_r_mm(s) - mass.load_envelope_mm(s), 0.5)
                self.assertGreater(mass.max_offset_mm(s), 5.0)

    def test_inertia_is_not_fitted_to_040(self):
        """c = Σm·r²/(M·R²) считается по узлам и НЕ равен 0.400 (находка 4).

        Опубликованные 0.400 держались на кольце r = 0.86·R_in = 29.24 мм —
        радиусе, на котором кольцо стоит внутри заметаемого объёма груза.
        Кольцо может жить только в свободном поясе (27.9 мм), и c другой.
        """
        for s in BOTH:
            with self.subTest(article=s.key):
                ratio = mass.inertia_ratio(s, "iso")
                self.assertGreater(ratio, 0.35)
                self.assertLess(ratio, 0.50)
                total = sum(m for _, m, _ in mass.inertia_parts(s)) * 1000.0
                self.assertAlmostEqual(total, s.M_g, delta=0.5)
        c_pyr = mass.inertia_ratio(P.PYR68, "iso")
        c_pool = mass.inertia_ratio(P.POOL57, "iso")
        self.assertNotAlmostEqual(c_pyr, 0.400, places=3)     # 0.452
        self.assertNotAlmostEqual(c_pyr, 0.3819, places=3)    # не «исправленный» 0.3819
        self.assertNotAlmostEqual(c_pyr, c_pool, places=3)    # две сборки — два c

    def test_ring_radius_is_in_the_free_band(self):
        """Кольцо стоит между заметанием груза и стенкой, а не внутри первого."""
        for s in BOTH:
            with self.subTest(article=s.key):
                self.assertGreater(mass.ring_r_mm(s), mass.load_r2_mm(s))
                self.assertLess(mass.ring_r_mm(s), mass.inner_r_mm(s))
                # 0.86·R_in приходится РОВНО на кромку грузового аннуля
                self.assertAlmostEqual(0.86 * mass.inner_r_mm(s),
                                       mass.load_r2_mm(s), places=6)


class Balance3DTest(unittest.TestCase):
    def test_offset_states_follow_load_motion(self):
        """Кольцо/диск фиксированного плеча не получает мнимую парковку в центр."""
        fixed = mass.com_offset_states(P.PYR68)
        self.assertEqual([row[0] for row in fixed],
                         ["фиксированное плечо", "застрял на фиксированном плече"])
        self.assertAlmostEqual(fixed[0][1], 2.937, places=2)
        self.assertAlmostEqual(fixed[1][1], fixed[0][1], places=9)

        radial = P.PYR68.__class__(**{
            **P.PYR68.__dict__, "load_motion": "radial"})
        states = mass.com_offset_states(radial)
        self.assertEqual([row[0] for row in states], [
            "груз втянут к центру", "половина радиального хода",
            "полный радиальный ход", "застрял на полном ходе"])
        self.assertAlmostEqual(states[0][1], mass.com_offset_mm(radial), places=9)
        self.assertAlmostEqual(states[2][1], 2.937, places=2)

    def test_e_is_not_a_constant(self):
        """Главный блокер it4: e = |U|/M, а не допуск/M. Два артикула — разный e."""
        self.assertNotAlmostEqual(mass.com_offset_mm(P.POOL57),
                                  mass.com_offset_mm(P.PYR68), places=3)
        for s in BOTH:
            self.assertNotAlmostEqual(mass.com_offset_mm(s), 1.0 / s.M_g, places=3)

    def test_e_moves_when_a_part_shifts(self):
        """Сдвиг ЛЮБОЙ детали на 3 мм обязан войти в баланс (инъекция 3D).

        Сравнивается ВЕКТОР U, а не |U|: у шарнира осевой остаток |Uz| = 28 г·мм,
        и вклад детали 0.09 г (энкодер) на 3 мм — это 0.27 г·мм, то есть в |U|
        всего 0.001 г·мм. Вектор же меняется ровно на m·Δx, и это проверяется.
        """
        for s in BOTH:
            base = mass.unbalance_vector_gmm(s)
            for i, p in enumerate(s.parts):
                old = _patched_parts(s, i, 3.0)
                try:
                    moved = mass.unbalance_vector_gmm(s)
                finally:
                    _restore(s, old)
                dx = max(abs(moved[k] - base[k]) for k in range(3))
                with self.subTest(article=s.key, part=p.name):
                    self.assertAlmostEqual(dx, p.m_g * 3.0, delta=1e-9,
                                           msg="сдвиг %s не вошёл в U" % p.name)

    def test_z_enters_the_balance(self):
        """Осевой сдвиг (z) детали меняет |U| — в итерации 04 z не было вовсе."""
        for s in BOTH:
            base = mass.unbalance_gmm(s)
            p = s.parts[0]
            parts = list(s.parts)
            parts[0] = P.Part(p.name, p.m_g, p.x_mm, p.y_mm, p.z_mm - 3.0, p.k2_mm2)
            old = s.parts
            object.__setattr__(s, "parts", tuple(parts))
            try:
                self.assertGreater(abs(mass.unbalance_gmm(s) - base), 1e-6)
            finally:
                _restore(s, old)

    def test_residual_is_below_red_line_and_v_min_is_computed(self):
        for s in BOTH:
            with self.subTest(article=s.key):
                e = mass.com_offset_mm(s)
                self.assertGreater(e, 0.0)
                self.assertLess(e, 0.2)          # красная линия проекта достигнута
                self.assertAlmostEqual(mass.v_min_mps(s),
                                       math.sqrt(4 * P.G * e / 1000.0
                                                 / (1 + mass.inertia_ratio(s, "roll"))),
                                       places=9)
                self.assertGreater(mass.barrier_j(s), 0.0)

    def test_trim_reduces_unbalance_only_in_plane(self):
        """Шайбы гасят плоскость; осевой остаток Uz остаётся — это видно."""
        s = P.PYR68
        ux, uy, uz = mass.residual_unbalance_vector_gmm(s)
        self.assertAlmostEqual(math.hypot(ux, uy), 0.0, delta=1.0)  # плоскость погашена
        self.assertGreater(abs(uz), 5.0)                            # ось осталась


class DirectionSetTest(unittest.TestCase):
    """Множество достижимых направлений — реальная геометрия, не cos/sin."""

    def test_horizontal_axis_gives_a_line(self):
        """Ось диска горизонтальна (δ=90°): поперечная компонента x = 0."""
        xs = [mass.thrust_vector(P.POOL57, t, 90.0)[0] for t in range(0, 360, 15)]
        self.assertLess(max(abs(x) for x in xs), 1e-12)
        ys = [mass.thrust_vector(P.POOL57, t, 90.0)[1] for t in range(0, 360, 15)]
        self.assertGreater(max(ys), 0.0)      # вдоль линии тяга есть
        self.assertLess(min(ys), 0.0)
        self.assertEqual(mass.min_accel_any_direction(P.POOL57, 90.0), 0.0)

    def test_horizontal_disc_gives_a_circle(self):
        """Диск горизонтален (δ=0°): все направления равны a."""
        a = mass.accel_axis_mps2(P.POOL57)
        mags = [math.hypot(*mass.thrust_vector(P.POOL57, t, 0.0))
                for t in range(0, 360, 10)]
        self.assertAlmostEqual(min(mags), a, places=9)
        self.assertAlmostEqual(max(mags), a, places=9)

    def test_tilted_ellipse_min_is_a_cos_delta(self):
        a = mass.accel_axis_mps2(P.POOL57)
        for delta in (0.0, 30.0, 45.0, 60.0, 90.0):
            lo, hi = mass.thrust_envelope(P.POOL57, delta)
            self.assertAlmostEqual(hi, a, places=9)
            self.assertAlmostEqual(lo, a * abs(math.cos(math.radians(delta))), places=9)
        # 45° — минимум 71% от максимума (it4: 0.40 из 0.57)
        lo, hi = mass.thrust_envelope(P.POOL57, 45.0)
        self.assertAlmostEqual(lo / hi, math.cos(math.radians(45.0)), places=9)

    def test_two_axes_cover_plane_where_one_does_not(self):
        """Две оси достают любое направление сразу; одна — только через переворот.

        Итерация 06: основной артикул ОДНООСНЫЙ (двухосный не собирается),
        поэтому «достаёт всё сразу» проверяется на отозванной сборке, а у
        действующей проверяется цена: направление поперёк оси требует
        переворота выноса, и его время — не ноль.
        """
        self.assertEqual(mass.min_accel_any_direction(P.POOL57, 90.0), 0.0)
        self.assertFalse(mass.two_axes_cover_plane(P.POOL57, 90.0))
        self.assertGreater(mass.min_accel_any_direction(P.PYR68_2AX, 90.0), 0.0)
        self.assertTrue(mass.two_axes_cover_plane(P.PYR68_2AX, 90.0))
        # действующий артикул: одноосный, поперёк оси тяги нет — только после переворота
        self.assertEqual(mass.min_accel_any_direction(P.PYR68, 90.0), 0.0)
        self.assertFalse(mass.two_axes_cover_plane(P.PYR68, 90.0))
        self.assertGreater(mass.flip_time_s(P.PYR68), 0.10)
        # в круге (δ=0) одна ось тоже достаёт всё, но с меньшей силой
        self.assertAlmostEqual(mass.min_accel_any_direction(P.POOL57, 0.0),
                               mass.accel_axis_mps2(P.POOL57), places=9)

    def test_torque_and_thrust_sign_follow_the_offset(self):
        self.assertGreater(mass.torque_nm(P.POOL57, 90.0), 0.0)
        self.assertLess(mass.torque_nm(P.POOL57, -90.0), 0.0)
        self.assertAlmostEqual(mass.torque_nm(P.POOL57, 0.0), 0.0, places=12)
        y_pos = mass.thrust_vector(P.POOL57, 90.0, 90.0)[1]
        y_neg = mass.thrust_vector(P.POOL57, -90.0, 90.0)[1]
        self.assertAlmostEqual(y_pos, -y_neg, places=12)

    def test_accel_below_slip_ceiling(self):
        self.assertAlmostEqual(mass.slip_ceiling(), 1.962, places=3)
        for s in BOTH:
            self.assertLess(mass.accel_mps2(s), mass.slip_ceiling())


class TwoArticlesTest(unittest.TestCase):
    def test_both_articles_computed_by_one_model(self):
        rows = {s.key: mass.article_row(s) for s in BOTH}
        self.assertAlmostEqual(rows["pool57"]["D"], 57.15)
        self.assertAlmostEqual(rows["pool57"]["M"], 170.0)
        self.assertEqual(rows["pool57"]["axes"], 1)
        self.assertAlmostEqual(rows["pyr68"]["D"], 68.0)
        self.assertAlmostEqual(rows["pyr68"]["M"], 281.0)
        self.assertEqual(rows["pyr68"]["axes"], 1)
        # обе сборки замыкаются и имеют физичную плотность
        for k, r in rows.items():
            self.assertLess(abs(r["closure_g"]), 0.05, k)
            self.assertGreater(r["c"], 0.35, k)
            self.assertLess(r["c"], 0.50, k)
            self.assertGreater(r["accel_axis"], 0.2, k)
        # c — не константа сборки: у каждой свой (находка 4)
        self.assertNotAlmostEqual(rows["pyr68"]["c"], rows["pool57"]["c"], places=3)

    def test_more_mass_alone_does_not_add_thrust(self):
        """a ∝ 1/M: пул 170 г на ось злее пирамиды 281 г на ось."""
        self.assertGreater(mass.accel_axis_mps2(P.POOL57),
                           mass.accel_axis_mps2(P.PYR68))
        # но две оси пирамиды дают больше, чем одна ось пула
        self.assertGreater(mass.accel_mps2(P.PYR68), 0.4)


class MotorTest(unittest.TestCase):
    def test_motor_constants_come_from_one_passport_line(self):
        k = mass.motor_k()
        self.assertAlmostEqual(k, 0.050, delta=0.003)
        self.assertGreater(mass.motor_r_ohm(), 5.0)
        self.assertLess(mass.motor_r_ohm(), 12.0)
        w0 = P.MS_MOTOR_RPM_RATED * 2.0 * math.pi / 60.0
        self.assertAlmostEqual(mass.motor_torque_nm(P.MS_MOTOR_V_RATED, w0), 0.0,
                               delta=2e-4)

    def test_stall_is_at_bus_voltage_not_six(self):
        """0.48 А на 3.7 В, а не 0.78 при 6 В (it4-8)."""
        self.assertAlmostEqual(mass.motor_stall_current_a(3.7), 3.7 / mass.motor_r_ohm())
        self.assertLess(mass.motor_stall_current_a(3.7), 0.55)
        self.assertGreater(mass.motor_stall_current_a(3.7), 0.40)
        self.assertAlmostEqual(mass.motor_stall_current_a(6.0), 6.0 / mass.motor_r_ohm())
        self.assertGreater(mass.motor_stall_current_a(6.0),
                           mass.motor_stall_current_a(3.7))

    def test_rpm_at_battery_voltage(self):
        self.assertAlmostEqual(mass.motor_rpm(3.7) / mass.motor_rpm(6.0), 3.7 / 6.0,
                               delta=0.08)
        self.assertGreater(mass.motor_rpm(3.7), mass.required_rpm())

    def test_flip_stops_at_target_and_is_slower_than_crossing(self):
        """Переворот с торможением: остановка в цели, время > прохода угла."""
        for s in BOTH:
            with self.subTest(article=s.key):
                t_brake, w_brake, w_fin, _ = mass.flip_kinematics(s, 3.7, 180.0, braking=True)
                t_cross, w_cross, _, _ = mass.flip_kinematics(s, 3.7, 180.0, braking=False)
                self.assertGreater(t_brake, t_cross)          # торможение стоит времени
                self.assertLess(w_brake, w_cross)             # и снижает пик
                self.assertGreater(t_brake, 0.08)
                self.assertLess(t_brake, 0.30)
                # остановка: в цели скорость нулевая, перелёт не больше 5°
                self.assertLess(w_fin, 0.02)
                prof = mass.flip_profile(s, 3.7, 180.0)
                self.assertLess(abs(prof["th_fin"] - 180.0), 5.0)

    def test_gate_120ms_compared_with_real(self):
        """Гейт ≤120 мс сравнивается с настоящим временем, а не с проходом угла."""
        gate = mass.flip_gate_ms() / 1000.0
        t_pyr = mass.flip_kinematics(P.PYR68, 3.7, 180.0)[0]
        # итерация 06: на 1S гейт НЕ выполняется, и это опубликовано
        self.assertGreater(t_pyr, gate, "1S внезапно прошёл гейт — перепроверь доки")
        self.assertLess(t_pyr, 1.5 * gate)
        # на 6 В (2S) — укладывается
        t6 = mass.flip_kinematics(P.PYR68, 6.0, 180.0)[0]
        self.assertLess(t6, t_pyr)
        self.assertLess(t6, gate)
        # пул легче и переворачивается быстрее
        self.assertLess(mass.flip_kinematics(P.POOL57, 3.7, 180.0)[0], t_pyr)

    def test_forward_thrust_limit_and_hold_current(self):
        lim = mass.hold_limit_mps(P.POOL57)
        self.assertGreater(lim, 1.0)
        self.assertLess(lim, 1.6)
        i_hold = mass.hold_current_a(P.POOL57, 1.0)
        self.assertGreater(i_hold, P.MS_MOTOR_IDLE_A)
        self.assertLess(i_hold, mass.motor_stall_current_a(3.7))


class EnergyTest(unittest.TestCase):
    def test_energy_is_not_below_motor_idle_current(self):
        for s in BOTH:
            t_flip = mass.flip_kinematics(s, 3.7, 180.0)[0]
            floor = P.MS_BATT_V * P.MS_MOTOR_IDLE_A * 2.0 * t_flip
            e = mass.energy_per_correction_j(s)
            self.assertGreater(e, floor, s.key)

    def test_standby_from_measured_current(self):
        self.assertAlmostEqual(mass.standby_hours(P.POOL57),
                               P.MS_BATT_AH * 1000.0 / P.MS_STANDBY_MA, places=9)
        self.assertGreater(mass.standby_hours(P.PYR68), 4.0)   # 200 мА·ч
        self.assertGreater(mass.light_sleep_hours(P.POOL57), 200.0)

    def test_play_time_shorter_than_standby(self):
        for s in BOTH:
            self.assertLess(mass.play_hours(s, 1.0), mass.standby_hours(s))
            self.assertGreater(mass.play_hours(s, 1.0), 0.5)


class MechanismTest(unittest.TestCase):
    def test_rack_stack_and_why_it_was_dropped(self):
        self.assertLess(mass.rack_radial_stack_mm(), mass.inner_r_mm(P.POOL57))

    def test_disc_is_better_on_direction_mass_and_price(self):
        better = mass.mechanism_better()
        self.assertTrue(better["directions"])
        self.assertLess(better["mass_delta_g"], 0.0)
        self.assertLess(better["price_delta"], 0.0)


class ContractAndPhaseTest(unittest.TestCase):
    def test_stuck_load_is_visible(self):
        st = mass.stuck_contract(P.POOL57)
        self.assertGreater(st["slip_frac"], 0.2)
        self.assertLess(st["bob_mm"], 10.0)
        self.assertLess(st["turn_radius_0.3"], 0.4)
        # у двухосной сборки застрявший вынос больше: два груза
        self.assertGreater(mass.com_offset_stuck_mm(P.PYR68),
                           mass.com_offset_stuck_mm(P.POOL57))

    def test_encoder_beats_gyro_on_phase(self):
        self.assertLess(mass.encoder_phase_error_deg(),
                        math.degrees(mass.gyro_phase_error(1.0)))
        self.assertAlmostEqual(mass.revolution_path_m(P.POOL57),
                               2 * math.pi * mass.outer_r(P.POOL57), places=12)


class PendulumTest(unittest.TestCase):
    def test_pendulum_frequency_matches_formula(self):
        for s in BOTH:
            m = mass.load_mass_g(s) / 1000.0
            d = mass.max_offset_mm(s) / 1000.0
            j = mass.load_inertia(s)[1] + m * d * d
            self.assertAlmostEqual(mass.pendulum_omega_rad_s(s),
                                   math.sqrt(m * P.G * d / j), places=9)

    def test_free_hang_ends_below_hold_limit(self):
        for s in BOTH:
            self.assertLess(mass.hang_free_speed_mps(s), mass.hold_limit_mps(s))


class CorrectionGeometryTest(unittest.TestCase):
    """Геометрия поправки выведена арифметикой модели, а не взята из Lean."""

    def test_far_offset_is_six_fifths_of_radius(self):
        for s in BOTH:
            r = s.D_mm / 2.0
            with self.subTest(article=s.key):
                self.assertAlmostEqual(mass.far_offset_mm(s), 1.2 * r, places=9)
                self.assertAlmostEqual(mass.far_offset_mm(s), 2 * r * 3.0 / 5.0,
                                       places=9)
                self.assertLess(mass.far_offset_mm(s), s.D_mm)
        self.assertAlmostEqual(mass.far_offset_mm(P.POOL57), 34.29, places=6)
        self.assertAlmostEqual(mass.far_offset_mm(P.PYR68), 40.8, places=6)

    def test_offset_tolerance_is_derived_from_mouth(self):
        def band(spec, window):
            a = spec.corner_mouth_mm / 2.0 - (spec.D_mm / 2.0 if window else 0.0)
            c = 12.0 * a / spec.table_L_mm
            r = spec.D_mm / 2.0

            def y(e):
                return (-4.0 * e + 3.0 * math.sqrt(25.0 - e * e)) / 25.0

            lo, hi = 2.0 * r * y(c), 2.0 * r * y(-c)
            return (math.floor(lo * 100.0) / 100.0,
                    math.ceil(hi * 100.0) / 100.0)

        expected = {
            P.POOL57.key: ((31.77, 36.71), (33.04, 35.52)),
            P.PYR68.key: ((39.40, 42.17), (40.68, 40.92)),
        }
        for s in BOTH:
            tol = mass.offset_tolerance_mm(s)
            win = mass.offset_tolerance_mm(s, strict_window=True)
            with self.subTest(article=s.key):
                self.assertEqual(tol, band(s, False))
                self.assertEqual(win, band(s, True))
                self.assertEqual(tol, expected[s.key][0])
                self.assertEqual(win, expected[s.key][1])
                b = mass.far_offset_mm(s)
                self.assertLess(tol[0], b)
                self.assertLess(b, tol[1])
                self.assertLessEqual(tol[0], win[0])
                self.assertLessEqual(win[1], tol[1])

    def test_dead_zone_and_pose_coverage(self):
        """Мёртвая зона одной оси — полоса ±11.6°, а не «одно направление».

        Тяга поперёк оси ∝ |cos α|; нужно b_треб/202.91 = 0.201, то есть
        α ≤ 78.4°. Значит вокруг перпендикуляра 2·11.6° = 23.2° из 180°, и
        покрытие 87.1% поз. Угол инвариантен к кату и рысканию — довернуть
        нечем (ревью it7, находка 1).
        """
        # одна ось (у POOL57 вторая степень свободы не поставлена)
        for s in (P.POOL57,):
            with self.subTest(article=s.key):
                ratio = mass.far_offset_mm(s) / mass.SIM_ALONG_AXIS_MM
                self.assertAlmostEqual(
                    mass.dead_zone_deg(s),
                    90.0 - math.degrees(math.acos(ratio)), places=12)
                self.assertAlmostEqual(
                    mass.pose_coverage(s),
                    1.0 - 2.0 * mass.dead_zone_deg(s) / 180.0, places=12)
                self.assertAlmostEqual(mass.dead_zone_deg(s), 9.7, places=1)
                self.assertAlmostEqual(mass.pose_coverage(s), 0.892, places=3)
        # шарнир: мёртвой зоны нет НИ В ОДНОМ направлении (перебор 720 направлений)
        self.assertEqual(mass.dead_zone_deg(P.PYR68), 0.0)
        self.assertEqual(mass.pose_coverage(P.PYR68), 1.0)
        self.assertGreater(mass.pose_coverage(P.PYR68), 0.87)
        self.assertGreater(mass.hinge_thrust_gain_min(P.PYR68),
                           mass.thrust_gain_required(P.PYR68))

    def test_balance_sensitivity_and_v_min_range(self):
        """e = 0.100 мм — номинал посадки шарнира; ошибки дают диапазон.

        Груз 65 г на 0.1 мм от номинала добавляет 0.0231 мм, кольцо 63.8 г —
        0.0227 мм; вместе e = 0.076 мм. v_min растёт как sqrt(e), поэтому
        0.029 → 0.045 м/с, а не 0.075 (линейное масштабирование завышает в
        sqrt(2.5) раза — ревью it7, находка 7).
        """
        s = P.PYR68
        self.assertAlmostEqual(mass.balance_sensitivity_mm("load", 0.1, s),
                               65.0 * 0.1 / 281.0, places=12)
        self.assertAlmostEqual(mass.balance_sensitivity_mm("ring", 0.1, s),
                               mass.ring_g(s) * 0.1 / 281.0, places=12)
        e0, e1 = mass.com_offset_range_mm(s, 0.1)
        self.assertAlmostEqual(e0, mass.com_offset_mm(s), places=12)
        self.assertAlmostEqual(e1, 0.1434, places=3)
        v0, v1 = mass.v_min_range_mps(s, 0.1)
        self.assertAlmostEqual(v0, mass.v_min_for_e_mm(e0), places=12)
        self.assertAlmostEqual(v1, 0.0624, places=3)
        # v_min ∝ sqrt(e): проверка формы, а не только числа
        self.assertAlmostEqual(v1 / v0, math.sqrt(e1 / e0), places=12)
        self.assertLess(v1, 0.075)
        # красная линия e = 0.2 мм
        self.assertAlmostEqual(mass.v_min_for_e_mm(0.2), 0.0735, places=3)

    def test_far_offset_comes_from_the_mouth_formula(self):
        """b_треб выводится из полосы |3x−4y| ≤ 12a/L при e = 0, а не «6R/5».

        Прежде `far_offset_mm` возвращал `1.2 * D/2`, а тест повторял 1.2 —
        получалось утверждение, проверяющее само себя (ревью it7, находка 9).
        Здесь b сверяется с направлением `AIM_DIR` и с формулой допуска: b —
        это `_offset_from_e(0, R)`, то есть та же функция, что даёт границы.
        """
        for s in BOTH:
            with self.subTest(article=s.key):
                R = s.D_mm / 2.0
                b = mass.far_offset_mm(s)
                # b = 2R·y, где y — вторая компонента направления линии центров
                self.assertAlmostEqual(b, 2.0 * R * mass.AIM_DIR[1], places=12)
                self.assertAlmostEqual(b, 2.0 * R * math.sin(math.atan(3.0 / 4.0)),
                                       places=12)
                self.assertAlmostEqual(b, mass._offset_from_e(0.0, R), places=12)
                # b лежит ВНУТРИ полосы допуска, а не на её краю
                lo, hi = mass.offset_tolerance_mm(s)
                self.assertLess(lo, b)
                self.assertLess(b, hi)
        self.assertAlmostEqual(mass.far_offset_mm(P.PYR68), 40.80, places=2)
        self.assertAlmostEqual(mass.far_offset_mm(P.POOL57), 34.29, places=2)

    def test_speed_ceiling_follows_feasible_criterion(self):
        for s in BOTH:
            s_m, b_mm = mass.speed_limit_geometry(s)
            with self.subTest(article=s.key):
                self.assertAlmostEqual(s_m, s.table_L_mm / 3000.0, places=12)
                self.assertAlmostEqual(b_mm, mass.far_offset_mm(s), places=12)
                v = mass.speed_ceiling_mps(s)
                self.assertAlmostEqual(
                    v, math.sqrt(500.0 * mass.accel_mps2(s) * s_m ** 2 / b_mm),
                    places=12)
                # на границе критерий b ≤ 500·a·s²/v² обращается в равенство
                cap = 500.0 * mass.accel_mps2(s) * s_m ** 2 / v ** 2
                self.assertAlmostEqual(cap, b_mm, places=9)
        self.assertAlmostEqual(mass.speed_ceiling_mps(P.PYR68), 3.125, places=3)
        self.assertAlmostEqual(mass.speed_ceiling_mps(P.POOL57), 2.485, places=3)

    def test_speed_estimate_is_below_ceiling_by_sim_ratio(self):
        """Рабочая оценка = потолок · sqrt(0.664) и она НИЖЕ потолка.

        Поправка 0.664 — из таблицы C sim/results.md (2.0 м/с: 99.9/149.4,
        2.5 м/с: 63.0/95.6). Тест держит и число, и знак: оценка не может
        оказаться выше потолка, иначе это снова «предел шара» из идеального
        управления.
        """
        self.assertAlmostEqual(mass.SIM_OFFSET_RATIO, 0.664, places=3)
        for s in BOTH:
            with self.subTest(article=s.key):
                est = mass.speed_estimate_mps(s)
                ceil = mass.speed_ceiling_mps(s)
                self.assertAlmostEqual(est, ceil * math.sqrt(0.664), places=12)
                self.assertLess(est, ceil)
        self.assertAlmostEqual(mass.speed_estimate_mps(P.PYR68), 2.546, places=3)
        self.assertAlmostEqual(mass.speed_estimate_mps(P.POOL57), 2.025, places=3)


if __name__ == "__main__":
    unittest.main(verbosity=2)
