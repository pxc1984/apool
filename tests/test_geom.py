"""Геометрия сборки: влезают ли детали друг в друга (итерация 06).

Ревью it5, находка 1: бюджет масс сходился при деталях, которые физически
стоят друг в друге. Эти тесты считают ОБЪЁМ пересечения габаритов, а не массу,
и падают, если сборка не собирается.

Тест обязан уметь падать: на двухосной сборке Ø68 он падает (и это его
работа — артикул отозван), на одноосной проходит.
"""

import math
import unittest

from apool import geom, mass, params as P


BOTH = (P.POOL57, P.PYR68)
R_IN = 30.0          # внутренний радиус оболочки Ø68 [дано, design.md]


def _by_name(shapes, name):
    for s in shapes:
        if s.name == name:
            return s
    raise KeyError(name)


class OverlapArithmeticTest(unittest.TestCase):
    """Счёт объёма пересечения — на задачах с аналитическим ответом."""

    def test_same_box_is_its_own_volume(self):
        a = geom.Prism("a", "rot1", "z", 0.0, 10.0, "rect", a0=-5.0, a1=5.0,
                       b0=-5.0, b1=5.0)
        b = geom.Prism("b", "stator", "z", 0.0, 10.0, "rect", a0=-5.0, a1=5.0,
                       b0=-5.0, b1=5.0)
        self.assertAlmostEqual(geom.overlap_mm3(a, b, step=0.05), 1000.0, delta=5.0)

    def test_coaxial_rings_overlap_by_the_smaller_disc(self):
        c = geom.Prism("c", "rot1", "z", 0.0, 1.0, "annulus", r2=10.0)
        d = geom.Prism("d", "stator", "z", 0.0, 1.0, "annulus", r2=5.0)
        self.assertAlmostEqual(geom.overlap_mm3(c, d, step=0.05),
                               math.pi * 25.0, delta=2.0)

    def test_ring_and_plate_of_same_radius(self):
        c = geom.Prism("c", "rot1", "z", 0.0, 2.0, "annulus", r2=10.0)
        e = geom.Prism("e", "stator", "z", 0.0, 2.0, "rect", a0=-10.0, a1=10.0,
                       b0=-10.0, b1=10.0)
        # пересечение = объём самого кольца: r ≤ 10 внутри квадрата, толщина 2
        self.assertAlmostEqual(geom.overlap_mm3(c, e, step=0.05),
                               math.pi * 100.0 * 2.0, delta=8.0)

    def test_perpendicular_motors_overlap_by_their_shared_12x10x5(self):
        """Два N20 в перпендикулярных плоскостях: общий объём 6·5·2·5·... мм3.

        Мотор 24 длиной (z −25..−1) и сечением 12×10; второй — тот же вдоль x.
        Пересечение: |z| ≤ 5 (сечение второго по z), |x| ≤ 5, y общий ±5 → 
        10 (по y) × 6 (z от −5 до −1) × 10 (x ±5) ... считается по сетке, но
        ответ обязан быть положительным и того же порядка, что 200 мм3 ревью.
        """
        m1 = geom.Prism("m1", "rot1", "z", -25.0, -1.0, "rect",
                        a0=-6.0, a1=6.0, b0=-5.0, b1=5.0)
        m2 = geom.Prism("m2", "rot2", "x", -25.0, -1.0, "rect",
                        a0=-6.0, a1=6.0, b0=-5.0, b1=5.0)
        v = geom.overlap_mm3(m1, m2, step=0.05)
        self.assertGreater(v, 150.0)
        self.assertLess(v, 260.0)

    def test_disjoint_boxes_do_not_overlap(self):
        a = geom.Prism("a", "stator", "z", 0.0, 5.0, "rect", a0=-2.0, a1=2.0,
                       b0=-2.0, b1=2.0)
        b = geom.Prism("b", "stator", "x", 0.0, 5.0, "rect", a0=-2.0, a1=2.0,
                       b0=10.0, b1=14.0)
        self.assertEqual(geom.overlap_mm3(a, b, step=0.05), 0.0)

    def test_gap_below_clearance_is_caught(self):
        """0.4 мм зазора при требовании 0.5 — это пересечение, а не «почти»."""
        a = geom.Prism("a", "rot1", "z", 0.0, 1.0, "annulus", r2=10.0)
        b = geom.Prism("b", "stator", "z", 1.4, 2.0, "annulus", r2=10.0)
        self.assertEqual(geom.overlap_mm3(a, b, step=0.05), 0.0)
        self.assertGreater(geom.overlap_mm3(geom.inflate(a, 0.25),
                                            geom.inflate(b, 0.25), step=0.05), 0.0)


class SingleAxisAssemblesTest(unittest.TestCase):
    """Действующие артикулы обязаны собираться."""

    def test_check_layout_flags_mass_over_capacity(self):
        """Инъекция тяжёлой детали обязана поймать её габаритный дефект.

        Материал: Al в кубе 1 мм³, ёмкость ровно 0.0027 г. Масса 1 г
        заведомо не помещается; этот тест падал со старым множителем ×1000.
        """
        too_heavy = geom.Prism("инъекция тяжёлой детали", "stator", "z",
                               0.0, 1.0, "rect", a0=0.0, a1=1.0,
                               b0=0.0, b1=1.0, fill=1.0,
                               m_g=1.0, rho=2700.0)
        rep = geom.check_layout((too_heavy,), r_in_mm=10.0)
        self.assertEqual(len(rep.thin_shapes), 1)
        name, actual_g, capacity_g = rep.thin_shapes[0]
        self.assertEqual(name, "инъекция тяжёлой детали")
        self.assertEqual(actual_g, 1.0)
        self.assertAlmostEqual(capacity_g, 0.0027)
        self.assertFalse(rep.assembles)

    def test_mass_capacity_unit_conversion(self):
        """1 мм³ Al имеет ёмкость 0.0027 г, не 2.7 г."""
        cube = geom.Prism("Al", "stator", "z", 0.0, 1.0, "rect",
                          a0=0.0, a1=1.0, b0=0.0, b1=1.0,
                          rho=2700.0)
        self.assertAlmostEqual(cube.mass_capacity_g(), 0.0027)

    def test_active_articles_assemble(self):
        for s in BOTH:
            with self.subTest(article=s.key):
                rep = mass.layout(s)
                self.assertEqual(rep.body_cross, ())
                self.assertEqual(rep.body_inside, ())
                self.assertEqual(rep.outside_cavity, ())
                self.assertEqual(rep.thin_shapes, ())
                self.assertTrue(rep.assembles)

    def test_every_part_has_a_shape(self):
        """Ни одна деталь бюджета не осталась без габарита (и наоборот)."""
        for s in BOTH:
            with self.subTest(article=s.key):
                seen = {sh.src for sh in mass.shapes(s) if sh.src}
                self.assertEqual(seen, {p.name for p in s.parts})

    def test_shapes_fit_inside_the_cavity(self):
        for s in BOTH:
            with self.subTest(article=s.key):
                r_in = mass.inner_r_mm(s)
                for sh in mass.shapes(s):
                    self.assertLess(sh.corner_mm(), r_in + 1e-9, sh.name)

    def test_mass_fits_its_own_envelope(self):
        """Масса сверяется с габаритом: 1.02 для выведенных, 1.15 для [дано]."""
        for s in BOTH:
            with self.subTest(article=s.key):
                for sh in mass.shapes(s):
                    if sh.m_g <= 0.0:
                        continue
                    lim = sh.mass_capacity_g() * (sh.slack or 1.02)
                    self.assertLessEqual(sh.m_g, lim,
                                         "%s: %.2f г в %.2f г габарита"
                                         % (sh.name, sh.m_g, sh.mass_capacity_g()))

    def test_overweight_part_is_caught(self):
        """Инъекция +20% в деталь обязана попасть в thin_shapes.

        Проверка массы в габарите была мертва дважды: множитель ×1000 (it8) и
        слэк 1.15, который пропускал перевес 6.3% (ревью it7, находка 4).
        Здесь инъекция в мотор — деталь с паспортной массой 10.0 г и
        габаритом 12×10×24 мм (ёмкость 10.08 г): её допуск 1.15, и +20% его
        пробивает.
        """
        s = P.PYR68
        shapes = list(mass.shapes(s))
        idx = next(i for i, sh in enumerate(shapes)
                   if sh.name == "мотор N20 (азимут)")
        shapes[idx] = geom.replace(shapes[idx], m_g=shapes[idx].m_g * 1.20)
        rep = geom.check_layout(shapes, mass.inner_r_mm(s), mass.mates(s),
                                mass_slack=1.02, clearance=0.25)
        self.assertEqual([n for n, _, _ in rep.thin_shapes], ["мотор N20 (азимут)"])
        self.assertFalse(rep.assembles)

    def test_load_hangs_on_the_elevation_axle_not_on_a_carrier_disc(self):
        """Итерация 10: диска-носителя нет, груз висит на оси возвышения.

        Проверяется состав: ни одного габарита «диск ... (заметание)», ось
        возвышения проходит сквозь ступицы и сквозь вилку, и обе ступицы
        посажены в груз. Масса ступиц при этом влезает в их габарит.
        """
        for s in BOTH:
            with self.subTest(article=s.key):
                if s.elev_deg <= 0.0:
                    continue      # второй артикул остаётся на диске
                names = [sh.name for sh in mass.shapes(s)]
                self.assertFalse([n for n in names if n.startswith("диск")])
                mates = {frozenset(m) for m in mass.mates(s)}
                axle = _by_name(mass.shapes(s), "ось возвышения Ø2.6 с цапфами")
                self.assertEqual(axle.axis, "y")
                self.assertAlmostEqual(axle.r2, s.axle2_r_mm, places=12)
                self.assertAlmostEqual(2.0 * axle.hi, 2.0 * mass.load_r1_mm(s) + 1.4,
                                       delta=0.75)
                for tag in ("#1", "#2"):
                    hub = [sh for sh in mass.shapes(s)
                           if sh.name == "ступицы груза (2 шт) " + tag][0]
                    self.assertIn(frozenset((hub.name, "груз-сектор #1 (заметание)")),
                                  mates)
                self.assertIn(frozenset(("ось возвышения Ø2.6 с цапфами",
                                         "серьга (вилка) Al")), mates)

    def test_ballast_ring_sits_outside_the_load_sweep(self):
        """Кольцо — сферический пояс с зазором 0.25 мм к грузу и к стенке.

        Прямоугольный аннуль той же массы упирался в стенку углом: 29.902 при
        R_in = 30.00, зазор 0.098 мм — меньше допусков полости и кольца
        (ревью it7, находка 3). Здесь зазор проверяется как число, а не как
        «на глаз»: r1 − r2_груза и R_in − r2.
        """
        for s in BOTH:
            with self.subTest(article=s.key):
                load = _by_name(mass.shapes(s), "груз-сектор #1 (заметание)")
                for tag in ("низ", "верх"):
                    ring = _by_name(mass.shapes(s), "кольцо Pb (%s)" % tag)
                    self.assertEqual(ring.kind, "band")
                    self.assertAlmostEqual(ring.r1 - load.r2,
                                           mass.RING_CLEARANCE_MM, places=9)
                    self.assertAlmostEqual(mass.inner_r_mm(s) - ring.r2,
                                           mass.RING_CLEARANCE_MM, places=9)
                    # угол пояса лежит на сфере, а не выходит за неё
                    self.assertAlmostEqual(ring.corner_mm(), ring.r2, places=9)

    def test_ring_does_not_stand_on_the_seam_plane(self):
        """Шов 1 мм имеет массу и теперь имеет место: кольцо начинается на ±0.5 мм."""
        for s in BOTH:
            with self.subTest(article=s.key):
                bed = mass.SEAM_BED_MM / 2.0
                low = _by_name(mass.shapes(s), "кольцо Pb (низ)")
                up = _by_name(mass.shapes(s), "кольцо Pb (верх)")
                self.assertAlmostEqual(low.hi, -bed, places=9)
                self.assertAlmostEqual(up.lo, bed, places=9)
                self.assertLess(low.lo, low.hi)
                self.assertGreater(up.hi, up.lo)

    def test_ring_mass_fits_the_belt_with_the_model_clearance(self):
        """Кольцо влезает в пояс при норме 0.25 мм, и это НЕ тавтология.

        Предел — геометрия пояса (h_max = sqrt(R_out² − r_in²)), а не масса:
        ёмкость 133.6 г при кольце 57.2 г. Прямоугольная модель при той же
        норме 0.25 мм давала 51.94 г, то есть бюджет терял 11.9 г.
        """
        for s in BOTH:
            with self.subTest(article=s.key):
                cap = mass.ring_capacity_g(s)
                self.assertGreater(cap, mass.ring_g(s))
                self.assertGreater(mass.ring_half_height_mm(s),
                                   mass.SEAM_BED_MM / 2.0)
                self.assertLess(mass.ring_half_height_mm(s),
                                math.sqrt(mass.ring_outer_r_mm(s) ** 2
                                          - mass.ring_inner_r_mm(s) ** 2))
        self.assertAlmostEqual(mass.ring_capacity_g(P.PYR68), 133.6, places=1)
        self.assertAlmostEqual(mass.ring_half_height_mm(P.PYR68), 4.5388, places=3)

    def test_load_sweep_is_a_full_ring(self):
        """Сектор 176.6° + переворот 180° = 356.6°: заметание — почти полное кольцо."""
        for s in BOTH:
            with self.subTest(article=s.key):
                self.assertGreater(s.load_angle_deg + 180.0, 356.0)
                load = _by_name(mass.shapes(s), "груз-сектор #1 (заметание)")
                self.assertEqual(load.r1, mass.load_r1_mm(s))
                self.assertEqual(load.r2, mass.load_r2_mm(s))

    def test_geometry_is_deterministic(self):
        a = mass.shapes(P.PYR68)
        b = mass.shapes(P.PYR68)
        self.assertEqual(a, b)


class TwoAxisDoesNotAssemble(unittest.TestCase):
    """ГЛАВНЫЙ вывод итерации 06: Ø68 с двумя осями не собирается.

    Тест держит три независимых признака, каждый из которых ревью it5 назвал
    отдельно: грузовые аннули в перпендикулярных плоскостях, корпус мотора в
    чужом грузе, кольцо/шайбы внутри габарита груза.
    """

    def test_layout_reports_crossings(self):
        rep = mass.layout(P.PYR68_2AX)
        self.assertFalse(rep.assembles)
        self.assertGreaterEqual(len(rep.body_cross), 10)
        self.assertGreater(rep.total_cross_mm3(), 3000.0)

    def test_load_annuli_intersect(self):
        shapes = mass.shapes(P.PYR68_2AX)
        v = geom.overlap_mm3(_by_name(shapes, "груз-сектор #1 (заметание)"),
                             _by_name(shapes, "груз-сектор #2 (заметание)"),
                             step=0.08)
        # по габариту заметания (полное кольцо) — 1130 мм3; ревьюер считал
        # сектор без заметания и получил 564 — примерно вдвое меньше
        self.assertGreater(v, 900.0)
        self.assertLess(v, 1400.0)

    def test_motor_bodies_intersect(self):
        names = [p.name for p in P.PYR68_2AX.parts if p.name.startswith("мотор")]
        self.assertEqual(len(names), 2)
        shapes = mass.shapes(P.PYR68_2AX)
        v = geom.overlap_mm3(_by_name(shapes, names[0]), _by_name(shapes, names[1]),
                             step=0.08)
        self.assertGreater(v, 150.0)

    def test_no_second_axis_fits_through_the_load_plane(self):
        """Доказательство от габарита: диск второй оси проходит через центр.

        Диск второй оси (r ≤ r2_груза, толщина 1 мм) в плоскости z=0 обязан
        пересечь грузовой аннуль первой оси, потому что оба занимают r 8.4..25.8
        на одном и том же z. Пересечение не зависит от того, как повёрнуты
        секторы: заметание делает кольца полными.
        """
        shapes = mass.shapes(P.PYR68_2AX)
        load1 = _by_name(shapes, "груз-сектор #1 (заметание)")
        disc2 = _by_name(shapes, "диск #2 (заметание)")
        v = geom.overlap_mm3(load1, disc2, step=0.08)
        self.assertGreater(v, 150.0)     # диск 1 мм проходит сквозь аннуль
        # аннуль груза 11.5..25.8 мм: 1 мм диска даёт ~1870 мм3, а не 198
        self.assertLess(v, 2600.0)
        # и геометрически: интервалы r и z пересекаются
        self.assertTrue(min(load1.r2, disc2.r2) > max(load1.r1, disc2.r1))
        self.assertTrue(min(load1.hi, disc2.hi) > max(load1.lo, disc2.lo))

    def test_two_axis_without_flip_is_geometrically_possible(self):
        """Перебор компоновок двух осей (задание A итерации 06).

        Скелет без электроники: грузы, два мотора, R_in = 30 мм. Результат
        перебора — не «две оси невозможны», а «невозможна конкретная схема»:

        V1 диск+переворот (как PYR68_2AX): груз заметает полное кольцо ->
           два кольца в перпендикулярных плоскостях пересекаются;
        V2 пазы без переворота, моторы НА осях: мотор одной оси стоит в пазу
           другой (паз идёт вдоль этой оси);
        V3 пазы, мотор уведён на другую сторону своей оси: собирается, но
           противовес первой оси падает на мотор второй -> V5 не собирается;
        V4 пазы + мотор на ремне ВНЕ оси: собирается, 0 мм3.

        Значит при Ø68 две оси возможны без переворота и с ремённым приводом.
        """
        R1, R2, T = 8.4, 25.8, 2.6

        def rect(n, body, ax, lo, hi, a0, a1, b0, b1):
            return geom.Prism(n, body, ax, lo, hi, "rect",
                              a0=a0, a1=a1, b0=b0, b1=b1)

        def ann(n, body, ax, lo, hi, r1, r2):
            return geom.Prism(n, body, ax, lo, hi, "annulus", r1=r1, r2=r2)

        def lanes(body_a="rot1", body_b="rot2"):
            return [
                rect("груз A (паз)", body_a, "x", R1, R2, -4.0, 4.0, -T, T),
                rect("груз B (паз)", body_b, "y", R1, R2, -4.0, 4.0, -T, T),
            ]

        motor_a = ann("мотор A", "rot1", "z", 7.0, 20.0, 0.0, 6.0)

        # V1: заметание делает из паза полное кольцо
        v1 = [ann("груз A", "rot1", "z", -T, T, R1, R2),
              ann("груз B", "rot2", "x", -T, T, R1, R2),
              motor_a, ann("мотор B", "rot2", "x", 7.0, 20.0, 0.0, 6.0)]
        r1 = geom.check_layout(v1, R_IN)
        self.assertFalse(r1.assembles)
        self.assertGreater(r1.total_cross_mm3(), 1500.0)   # ~2420

        # V2: мотор на оси перекрывает паз другой оси
        v2 = lanes() + [motor_a, ann("мотор B", "rot2", "x", 7.0, 20.0, 0.0, 6.0)]
        r2 = geom.check_layout(v2, R_IN)
        self.assertFalse(r2.assembles)
        self.assertGreater(r2.total_cross_mm3(), 300.0)    # ~483

        # V3: мотор на другой стороне — пересечений нет
        v3 = lanes() + [motor_a, ann("мотор B", "rot2", "x", -20.0, -7.0, 0.0, 6.0)]
        r3 = geom.check_layout(v3, R_IN)
        self.assertTrue(r3.assembles)
        self.assertEqual(r3.total_cross_mm3(), 0.0)

        # V5: но противовес первой оси встаёт на мотор второй
        v5 = [rect("противовес A", "rot1", "x", -R2, -R1, -4.0, 4.0, -T, T)] + v3
        r5 = geom.check_layout(v5, R_IN)
        self.assertFalse(r5.assembles)
        self.assertGreater(r5.total_cross_mm3(), 300.0)    # ~483

        # V4: мотор на ремне вне оси — собирается
        v4 = lanes() + [
            motor_a,
            rect("мотор B (ремень)", "stator", "x", -2.0, 12.0, 9.0, 15.0, 9.0, 15.0),
            rect("шкив B", "rot2", "x", -1.0, 1.0, -3.0, 3.0, -3.0, 3.0),
        ]
        r4 = geom.check_layout(v4, R_IN)
        self.assertTrue(r4.assembles)
        self.assertEqual(r4.total_cross_mm3(), 0.0)

    def test_withdrawn_article_is_still_reproducible(self):
        """Отозванный артикул не удалён: его числа считаются и совпадают с it5."""
        s = P.PYR68_2AX
        self.assertEqual(s.axes, 2)
        self.assertAlmostEqual(s.load_g, 41.0)
        self.assertAlmostEqual(s.ring_g, 27.723)
        self.assertLess(abs(mass.closure_error(s)), 0.05)
        self.assertNotIn(s.key, {a.key for a in P.ARTICLE_LIST})


if __name__ == "__main__":
    unittest.main()
