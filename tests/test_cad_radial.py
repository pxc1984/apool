"""CAD радиального артикула `pyr68_radial` (итерация 13).

Тесты НЕ требуют OCP: ядро B-rep нужно только цели `make cad`. Здесь читаются
закоммиченные `cad/radial/model.json`, `cad/radial/manifest.json`, STEP/STL/SVG/
PNG и проверяется:

1. масса: каждое тело против СВОЕГО бюджета, сумма + шов против 281 г (±0.5 г);
2. габариты: размеры каждого тела пересчитаны из `params.py`/`mass.py` заново,
   независимой арифметикой — подмена числа в `cad.py` обязана уронить тест;
3. вода-tight STL: каждое ребро встречается ровно дважды, вырожденных нет;
4. экспорт: файлы непусты, шаг треугольников/пикселей не «пустышка», STEP
   по деталям и сборка содержат имена деталей;
5. согласие с `geom`: интерференций ноль, как и пересечений тел в `mass.layout`;
6. чертежи шарнира не тронуты: набор имён `cad/radial/` не пересекается с `cad/`.
"""

import json
import math
import os
import struct
import unittest
import dataclasses

from apool import cad, geom, mass, params as P

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
CAD = os.path.join(ROOT, "cad")
RD = os.path.join(CAD, "radial")
S = P.PYR68_RADIAL


def read_json(path):
    with open(path, encoding="utf-8") as f:
        return json.load(f)


DOC = read_json(os.path.join(RD, cad.DOC_NAME))
MANIFEST = read_json(os.path.join(RD, cad.MANIFEST_NAME))
BODIES = {b["slug"]: b for b in DOC["bodies"]}
SHAPES = {sh.name: sh for sh in mass.shapes(S)}


def xyz(sh):
    """Габарит прямоугольной призмы -> ((x0,x1),(y0,y1),(z0,z1)), мм."""
    u, v = geom._CROSS[sh.axis]
    d = {sh.axis: (sh.lo, sh.hi), u: (sh.a0, sh.a1), v: (sh.b0, sh.b1)}
    return (d["x"], d["y"], d["z"])


def shoelace(pts):
    s = 0.0
    for i in range(len(pts)):
        x0, y0 = pts[i]
        x1, y1 = pts[(i + 1) % len(pts)]
        s += x0 * y1 - x1 * y0
    return abs(s) / 2.0


def spring_wire_r(coil_od, turns, m_g, rho):
    """Независимая бисекция: turns*2*pi^2*(od/2 - r)*r^2 = m/rho."""
    target = m_g / (rho * 1e-6)
    lo, hi = 1e-6, coil_od / 2.0 - 1e-6
    for _ in range(200):
        mid = 0.5 * (lo + hi)
        if turns * 2.0 * math.pi ** 2 * (coil_od / 2.0 - mid) * mid * mid < target:
            lo = mid
        else:
            hi = mid
    return 0.5 * (lo + hi)


class RadialMassTest(unittest.TestCase):
    def test_model_check_is_clean(self):
        self.assertEqual(cad.radial_check(DOC, S), [])

    def test_total_with_seam_is_281(self):
        tot = DOC["totals"]
        self.assertAlmostEqual(tot["mass_model_g"] + tot["seam_g"], 281.0, delta=0.5)
        self.assertAlmostEqual(tot["mass_with_seam_g"], 281.0, delta=0.5)
        self.assertLessEqual(abs(tot["closure_g"]), 0.5)

    def test_every_body_within_its_budget(self):
        for b in DOC["bodies"]:
            self.assertAlmostEqual(b["mass_cad_g"], b["m_budget_g"],
                                   delta=0.2 * max(b["m_budget_g"], 1e-9),
                                   msg=b["slug"])

    def test_kernel_volume_matches_formula(self):
        for b in DOC["bodies"]:
            self.assertAlmostEqual(b["volume_kernel_mm3"], b["volume_mm3"],
                                   delta=max(0.05, 0.002 * b["volume_mm3"]),
                                   msg=b["slug"])

    def test_mechanism_sum(self):
        """Механизм — 11 позиций бюджета, ~30 г: сверка с `parts`, не с CAD."""
        mech = sum(p.m_g for p in S.parts)
        self.assertAlmostEqual(DOC["totals"]["mechanism_g"], mech, delta=0.01)
        self.assertGreater(mech, 25.0)
        self.assertLess(mech, 35.0)


class RadialDimsFromParamsTest(unittest.TestCase):
    """Каждый размер — заново из params/mass; подмена числа в cad.py падает."""

    def test_shell_halves(self):
        ro = S.D_mm / 2.0
        lm = mass.layer_masses_g(S)
        for i, (mat, t) in enumerate(S.layers):
            ri = ro - t
            for up, tag in ((1, "up"), (-1, "low")):
                b = BODIES["shell-%s-%s" % (tag, mat.lower())]
                self.assertAlmostEqual(b["r_out"], ro, delta=1e-3)
                self.assertAlmostEqual(b["r_in"], ri, delta=1e-3)
                self.assertAlmostEqual(b["lo"], 0.0 if up > 0 else -ro, delta=1e-3)
                self.assertAlmostEqual(b["hi"], ro if up > 0 else 0.0, delta=1e-3)
                v = 2.0 / 3.0 * math.pi * (ro ** 3 - ri ** 3)
                if i == 0:                       # шовный вырез только в PHEN
                    d = P.SEAM_DEPTH_MM
                    v -= math.pi * (ro ** 2 - (ro - d) ** 2) * (P.SEAM_BED_MM / 2.0)
                self.assertAlmostEqual(b["volume_mm3"], v, delta=0.05 * max(1.0, v))
                self.assertAlmostEqual(b["mass_cad_g"], lm[i] / 2.0,
                                       delta=0.05 * lm[i] / 2.0)
            ro = ri

    def test_ballast_ring_halves(self):
        rh = mass.ring_half_height_mm(S)
        bed = P.SEAM_BED_MM / 2.0
        for slug, lo, hi in (("ballast-ring-low", -rh, -bed),
                             ("ballast-ring-high", bed, rh)):
            b = BODIES[slug]
            self.assertAlmostEqual(b["lo"], lo, delta=1e-3)
            self.assertAlmostEqual(b["hi"], hi, delta=1e-3)
            self.assertAlmostEqual(b["r2"], mass.ring_outer_r_mm(S), delta=1e-3)
            self.assertAlmostEqual(b["r1"], mass.ring_inner_r_mm(S), delta=1e-3)
            self.assertAlmostEqual(b["mass_cad_g"], mass.ring_g(S) / 2.0, delta=0.02)

    def test_tubes_wall_from_mass(self):
        # ползун — не «стенка из массы», а честный канал Ø4: r1 = bore/2
        sh = SHAPES["груз-ползун (заметание)"]
        b = BODIES["load"]
        self.assertAlmostEqual(b["r2"], S.load_d_mm / 2.0, delta=1e-3)
        self.assertAlmostEqual(b["r1"], S.load_bore_mm / 2.0, delta=1e-3)
        v = math.pi * (b["r2"] ** 2 - b["r1"] ** 2) * S.load_len_mm
        self.assertAlmostEqual(b["volume_mm3"], v, delta=0.01 * max(1.0, v))
        self.assertAlmostEqual(b["mass_cad_g"], sh.m_g, delta=1e-4)
        for slug, name in (("guide", "направляющая Al Ø4"),
                            ("carriage", "каретка Al Ø22"),
                            ("detent", "магнит детента")):
            sh = SHAPES[name]
            b = BODIES[slug]
            length = sh.hi - sh.lo
            area = sh.m_g / (sh.rho * 1e-6) / length
            r1 = math.sqrt(max(0.0, sh.r2 ** 2 - area / math.pi))
            self.assertAlmostEqual(b["r2"], sh.r2, delta=1e-3, msg=slug)
            self.assertAlmostEqual(b["r1"], r1, delta=1e-3, msg=slug)
            v = math.pi * (sh.r2 ** 2 - r1 ** 2) * length
            self.assertAlmostEqual(b["volume_mm3"], v, delta=0.01 * max(1.0, v))

    def test_boxes_thin_dimension_from_mass(self):
        seen = 0
        for b in DOC["bodies"]:
            if b["kind"] != "box":
                continue
            seen += 1
            sh = SHAPES[b["src"]]
            env = xyz(sh)
            ext = [r[1] - r[0] for r in env]
            vol = ext[0] * ext[1] * ext[2]
            f = min(1.0, sh.m_g / (vol * sh.rho * 1e-6))
            k = min(range(3), key=lambda i: ext[i])
            c = 0.5 * (env[k][0] + env[k][1])
            h = ext[k] * f
            self.assertAlmostEqual(b["a0"], env[0][0] if k else c - h / 2.0, delta=1e-3)
            self.assertAlmostEqual(b["b0"], env[1][0] if k != 1 else c - h / 2.0, delta=1e-3)
            self.assertAlmostEqual(b["lo"], env[2][0] if k != 2 else c - h / 2.0, delta=1e-3)
            # плата не влезает в бюджет: 32x7x8 при 2400 кг/м3 — 4.30 г, а в
            # бюджете 4.4 г. Тонкое измерение уже сжато до габарита, дальше
            # «масса из габарита» не выводится — деталь остаётся лёгкой.
            self.assertLessEqual(b["mass_cad_g"], sh.m_g + 1e-6, b["slug"])
            self.assertAlmostEqual(b["mass_cad_g"], sh.m_g,
                                   delta=0.05 * sh.m_g, msg=b["slug"])
        self.assertEqual(seen, 5)            # мотор, энкодер, батарея, плата, провод

    def test_pinion_is_real_gear(self):
        b = BODIES["pinion"]
        module = P.MS_RACK_PINION_MODULE
        teeth = int(round(2.0 * S.pinion_r_mm / module))
        self.assertEqual(b["teeth"], teeth)
        self.assertEqual(teeth, 18)
        self.assertAlmostEqual(b["r2"], S.pinion_r_mm + module, delta=1e-3)
        self.assertAlmostEqual(b["r1"], S.pinion_r_mm - 1.25 * module, delta=1e-3)
        area = shoelace(cad.gear_profile(S.pinion_r_mm, module)[0])
        t = SHAPES["пинион m0.5 z18"].m_g / (SHAPES["пинион m0.5 z18"].rho * 1e-6 * area)
        self.assertAlmostEqual(b["hi"] - b["lo"], t, delta=1e-3)
        self.assertAlmostEqual(b["mass_cad_g"], SHAPES["пинион m0.5 z18"].m_g, delta=1e-3)

    def test_rack_teeth_are_cut(self):
        """Рейка — профиль с зубьями, а не брусок: число зубьев из шага
        π·module, вершина на z1, впадина на z1 − module, масса = бюджет."""
        b = BODIES["rack"]
        sh = SHAPES["рейка стальная m0.5"]
        module = P.MS_RACK_PINION_MODULE
        x0, x1, z0, z1 = sh.lo, sh.hi, sh.b0, sh.b1
        teeth = int(round((x1 - x0) / (math.pi * module)))
        self.assertEqual(b["kind"], "rack")
        self.assertEqual(b["teeth"], teeth)
        self.assertEqual(b["teeth"], 29)
        self.assertAlmostEqual(b["module"], module, delta=1e-9)
        self.assertAlmostEqual(b["a0"], z0, delta=1e-6)
        self.assertAlmostEqual(b["a1"], z1, delta=1e-6)
        root = z1 - module
        pitch = (x1 - x0) / teeth
        tooth = 0.67 * pitch * module
        width = sh.a1 - sh.a0
        vol = width * ((x1 - x0) * (root - z0) + teeth * tooth)
        self.assertAlmostEqual(b["volume_mm3"], vol, delta=1e-3)
        self.assertAlmostEqual(b["mass_cad_g"], sh.m_g, delta=1e-4)
        self.assertAlmostEqual(b["mass_cad_g"], vol * sh.rho * 1e-6, delta=1e-4)
        # зубья реально выступают над телом: вершина на габарите, впадина ниже
        pts, prof_root, prof_pitch = cad.rack_profile(x0, x1, z0, z1, module, teeth)
        self.assertAlmostEqual(max(z for _, z in pts), z1, delta=1e-9)
        self.assertAlmostEqual(min(z for _, z in pts), z0, delta=1e-9)
        self.assertAlmostEqual(prof_root, root, delta=1e-9)
        self.assertAlmostEqual(prof_pitch, pitch, delta=1e-9)
        self.assertLess(root, z1)

    def test_spring_wire_from_mass(self):
        sh = SHAPES["пружина возврата (2 шт)"]
        coil_od = min(xyz(sh)[1][1] - xyz(sh)[1][0], xyz(sh)[2][1] - xyz(sh)[2][0])
        turns = P.RADIAL_SPRING_TURNS
        r = spring_wire_r(coil_od, turns, sh.m_g / 2.0, 7850.0)
        for slug in ("spring-1", "spring-2"):
            b = BODIES[slug]
            self.assertEqual(b["coils"], turns)
            self.assertAlmostEqual(b["r_wire"], r, delta=1e-4)
            self.assertAlmostEqual(b["r_mean"] + b["r_wire"], coil_od / 2.0, delta=1e-4)
            v = turns * 2.0 * math.pi ** 2 * b["r_mean"] * b["r_wire"] ** 2
            self.assertAlmostEqual(b["volume_mm3"], v, delta=0.01 * v)
            self.assertAlmostEqual(b["mass_cad_g"], sh.m_g / 2.0, delta=1e-3)
            # витки не наезжают друг на друга: шаг больше диаметра провода
            pitch = (b["hi"] - b["lo"]) / turns
            self.assertGreater(pitch, 2.0 * b["r_wire"])

    def test_no_body_leaves_its_envelope(self):
        for b in DOC["bodies"]:
            if not b["env_mm"]:
                continue
            for (lo, hi), (elo, ehi) in zip(b["bbox_mm"], b["env_mm"]):
                self.assertGreaterEqual(lo, elo - 1e-6, msg=b["slug"])
                self.assertLessEqual(hi, ehi + 1e-6, msg=b["slug"])


class RadialSeamAndSpringParamsTest(unittest.TestCase):
    """Параметры, добавленные для чертежа, помечены [дано] и посчитаны."""

    def test_seam_params(self):
        self.assertGreater(P.SEAM_BED_MM, 0.0)
        self.assertGreater(P.SEAM_DEPTH_MM, 0.0)
        self.assertLess(P.SEAM_DEPTH_MM, P.SEAM_BED_MM)   # вырез мельче ширины
        self.assertLess(2.0 * P.SEAM_BED_MM, S.D_mm / 10.0)
        # вырез снимает ровно столько, сколько даёт формула кольца
        ro = S.D_mm / 2.0
        v = 2.0 * math.pi * (ro ** 2 - (ro - P.SEAM_DEPTH_MM) ** 2) * (P.SEAM_BED_MM / 2.0)
        g = v * P.PHEN_RHO * 1e-6
        phen = mass.layer_masses_g(S)[0]
        self.assertAlmostEqual(phen - 2.0 * BODIES["shell-up-phen"]["mass_cad_g"], g,
                               delta=0.01)

    def test_spring_turns(self):
        self.assertIsInstance(P.RADIAL_SPRING_TURNS, int)
        self.assertGreaterEqual(P.RADIAL_SPRING_TURNS, 4)
        b = BODIES["spring-1"]
        self.assertEqual(b["coils"], P.RADIAL_SPRING_TURNS)


class RadialWatertightTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        path = os.path.join(RD, cad.RADIAL_STL_NAME)
        with open(path, "rb") as f:
            f.read(80)
            n = int.from_bytes(f.read(4), "little")
            cls.tris = []
            for _ in range(n):
                v = struct.unpack("<12fH", f.read(50))
                cls.tris.append(((v[3], v[4], v[5]), (v[6], v[7], v[8]),
                                 (v[9], v[10], v[11])))

    def test_edge_count_is_even_twice(self):
        edges = {}
        for a, b, c in self.tris:
            pts = [tuple(round(x, 5) for x in p) for p in (a, b, c)]
            for i in range(3):
                e = tuple(sorted((pts[i], pts[(i + 1) % 3])))
                edges[e] = edges.get(e, 0) + 1
        bad = {e: n for e, n in edges.items() if n != 2}
        self.assertEqual(bad, {}, "незамкнутые рёбра: %d" % len(bad))

    def test_no_degenerate_triangles(self):
        def area2(a, b, c):
            u = [b[i] - a[i] for i in range(3)]
            v = [c[i] - a[i] for i in range(3)]
            n = (u[1] * v[2] - u[2] * v[1], u[2] * v[0] - u[0] * v[2],
                 u[0] * v[1] - u[1] * v[0])
            return math.sqrt(sum(x * x for x in n))
        zero = [t for t in self.tris if area2(*t) <= 1e-9]
        self.assertEqual(zero, [])

    def test_stl_is_the_ball_shell(self):
        xs = [p[0] for t in self.tris for p in t]
        zs = [p[2] for t in self.tris for p in t]
        self.assertAlmostEqual(max(xs), S.D_mm / 2.0, delta=0.2)
        self.assertAlmostEqual(min(zs), -S.D_mm / 2.0, delta=0.2)
        self.assertAlmostEqual(max(zs), S.D_mm / 2.0, delta=0.2)
        self.assertEqual(len(self.tris), DOC["totals"]["stl_triangles"])
        self.assertGreater(len(self.tris), 500)


class RadialExportTest(unittest.TestCase):
    def test_all_files_present_and_not_empty(self):
        for name, meta in MANIFEST["files"].items():
            path = os.path.join(RD, name)
            self.assertTrue(os.path.exists(path), name)
            self.assertGreater(os.path.getsize(path), 500, name)
            self.assertEqual(os.path.getsize(path), meta["bytes"], name)
            self.assertGreater(meta["sha256"].__len__(), 32)

    def test_hashes_match_files(self):
        import hashlib
        for name, meta in MANIFEST["files"].items():
            if name == cad.DOC_NAME:
                continue
            with open(os.path.join(RD, name), "rb") as f:
                data = f.read()
            self.assertEqual(hashlib.sha256(data).hexdigest(), meta["sha256"], name)

    def test_step_per_part(self):
        for b in DOC["bodies"]:
            p = os.path.join(RD, "step", "%s.step" % b["slug"])
            self.assertTrue(os.path.exists(p), b["slug"])
            self.assertGreater(os.path.getsize(p), 1000, b["slug"])

    def test_assembly_step_names_parts(self):
        with open(os.path.join(RD, cad.RADIAL_STEP_NAME), "rb") as f:
            data = f.read()
        self.assertIn(b"ISO-10303-21", data)
        for b in DOC["bodies"]:
            self.assertIn(b["slug"].encode(), data, b["slug"])

    def test_svg_and_png_not_blank(self):
        svg = os.path.join(RD, cad.RADIAL_SVG_NAME)
        png = os.path.join(RD, cad.RADIAL_PNG_NAME)
        with open(svg, encoding="utf-8") as f:
            body = f.read()
        self.assertIn("<polygon", body)
        self.assertGreater(body.count("<polygon"), 500)
        self.assertGreater(os.path.getsize(png), 40000)
        with open(png, "rb") as f:
            head = f.read(8)
        self.assertEqual(head, b"\x89PNG\r\n\x1a\n")

    def test_no_name_clash_with_hinge(self):
        """Артефакты радиальной модели живут ТОЛЬКО в cad/radial/.

        Имена шарнира (`apool-pyr68.step`, `.stl`, `.svg` и `step/`) при этом
        остаются на месте: `make cad` пишет их тем же кодом, что и раньше, а
        радиальный артикул получает свой префикс `apool-pyr68-radial`.
        """
        top = set(os.listdir(CAD))
        radial_names = {cad.RADIAL_STEP_NAME, cad.RADIAL_STL_NAME,
                        cad.RADIAL_SVG_NAME, cad.RADIAL_SECTION_SVG_NAME,
                        cad.RADIAL_PNG_NAME, cad.RADIAL_SECTION_PNG_NAME}
        self.assertEqual(top & radial_names, set(),
                         "радиальные файлы попали в каталог шарнира")
        self.assertEqual(set(os.listdir(RD)),
                         radial_names | {cad.DOC_NAME, cad.MANIFEST_NAME, "step"})
        # в корне cad/ по-прежнему лежат артефакты шарнира
        for name in ("apool-pyr68.step", "apool-pyr68.stl", "apool-pyr68.svg"):
            self.assertIn(name, top)


class RadialAgreesWithGeomTest(unittest.TestCase):
    def test_zero_interference(self):
        self.assertEqual(DOC["checks"]["interference"], [])

    def test_geom_layout_assembles_without_crossings(self):
        rep = mass.layout(S, clearance_mm=0.0)
        self.assertTrue(rep.assembles)
        self.assertEqual(rep.body_cross, ())

    def test_min_clearance_is_ring_to_shell(self):
        c = DOC["checks"]
        self.assertIsNotNone(c["min_clearance_mm"])
        self.assertGreater(c["min_clearance_mm"], 0.05)
        self.assertLess(c["min_clearance_mm"], 1.0)
        self.assertEqual(sorted(c["min_clearance_pair"]),
                         ["ballast-ring-low", "shell-low-al"])

    def test_fits_are_declared_mates(self):
        """Каждое перекрытие в CAD — объявленная посадка из mass.mates()."""
        mates = {tuple(sorted(p)) for p in DOC["mates"]}
        for f in DOC["checks"]["fits"]:
            self.assertIn((f["a"], f["b"]), mates, f["a"])
            self.assertGreater(f["overlap_mm3"], 0.0)

    def test_mate_gaps_are_sane(self):
        """Посадка — «можно стоять друг в друге»: зазор >= 0; у перекрывающихся
        пар зазор 0, у обоймы вокруг направляющей — до габарита."""
        fits = {(f["a"], f["b"]) for f in DOC["checks"]["fits"]}
        for m in DOC["checks"]["mates"]:
            self.assertGreaterEqual(m["gap_mm"], -1e-6,
                                    "%s: отрицательный зазор" % m["a"])
            self.assertLess(m["gap_mm"], 20.0, "%s/%s" % (m["a"], m["b"]))
            if (m["a"], m["b"]) in fits:
                self.assertAlmostEqual(m["gap_mm"], 0.0, delta=1e-3,
                                       msg="%s/%s перекрывается, но зазор %r"
                                       % (m["a"], m["b"], m["gap_mm"]))


    def test_pinion_env_is_physical(self):
        """Габарит пиниона в PART_SHAPES — Ø10 по вершинам зубьев m0.5 z18,
        а не прежняя коробка 6×6 (иначе geom проверял фантом)."""
        b = BODIES["pinion"]
        module = P.MS_RACK_PINION_MODULE
        d = 2.0 * (S.pinion_r_mm + module)
        self.assertAlmostEqual(b["bbox_mm"][0][1] - b["bbox_mm"][0][0], d, delta=1e-6)
        self.assertAlmostEqual(b["bbox_mm"][1][1] - b["bbox_mm"][1][0], d, delta=1e-6)
        self.assertAlmostEqual(b["bbox_mm"][2][0], 13.0, delta=1e-6)
        env = BODIES["pinion"]["env_mm"]
        self.assertAlmostEqual(env[0][1] - env[0][0], d, delta=1e-6)
        self.assertAlmostEqual(env[1][1] - env[1][0], d, delta=1e-6)

    def test_every_body_mass_recounted_from_params(self):
        """Масса КАЖДОГО тела — независимо из params/mass, не из model.json."""
        s = S
        ro = s.D_mm / 2.0
        lm = mass.layer_masses_g(s)
        bed, depth = P.SEAM_BED_MM, P.SEAM_DEPTH_MM
        rebate = (math.pi * (ro ** 2 - (ro - depth) ** 2) * (bed / 2.0)
                  * P.PHEN_RHO * 1e-6)
        expected = {}
        for i, (mat, t) in enumerate(s.layers):
            for up, tag in ((1, "up"), (-1, "low")):
                m = lm[i] / 2.0
                if i == 0:
                    m -= rebate
                expected["shell-%s-%s" % (tag, mat.lower())] = m
        for slug in ("ballast-ring-low", "ballast-ring-high"):
            expected[slug] = mass.ring_g(s) / 2.0
        expected["load"] = (P.MS_MASS_RHO * math.pi
                             * ((s.load_d_mm / 2.0) ** 2 - (s.load_bore_mm / 2.0) ** 2)
                             * s.load_len_mm * 1e-6)
        part_g = {p.name: p.m_g for p in s.parts}
        for slug, name in (("motor", "мотор N20 (радиальный)"),
                            ("encoder", "энкодер AS5600 (радиальный)"),
                            ("battery", "батарея 1S 200 мА·ч (радиальная)"),
                            ("wiring", "провод, разъём, клей, крепёж (радиальный)"),
                            ("rack", "рейка стальная m0.5"),
                            ("pinion", "пинион m0.5 z18"),
                            ("guide", "направляющая Al Ø4"),
                            ("carriage", "каретка Al Ø22"),
                            ("detent", "магнит детента")):
            expected[slug] = part_g[name]
        for slug in ("spring-1", "spring-2"):
            expected[slug] = part_g["пружина возврата (2 шт)"] / 2.0
        # плата не влезает в бюджет физически: 32×7×8 при 2400 = 4.30 г
        sh = SHAPES["плата ESP32-C3, IMU, DRV8833 (радиальная)"]
        env = xyz(sh)
        vol = (env[0][1] - env[0][0]) * (env[1][1] - env[1][0]) * (env[2][1] - env[2][0])
        expected["pcb"] = min(sh.m_g, vol * sh.rho * 1e-6)
        for b in DOC["bodies"]:
            self.assertIn(b["slug"], expected)
            self.assertAlmostEqual(b["mass_cad_g"], expected[b["slug"]],
                                   delta=1e-4, msg=b["slug"])

    def test_total_recounted_closes_to_281(self):
        total = sum(b["mass_cad_g"] for b in DOC["bodies"]) + mass.seam_g(S)
        self.assertAlmostEqual(total, 281.0, delta=0.5)
        self.assertAlmostEqual(DOC["totals"]["closure_g"],
                               DOC["totals"]["mass_with_seam_g"] - S.M_g,
                               delta=1e-3)

    def test_bore_offset_caught_by_model_check(self):
        s = dataclasses.replace(S, load_bore_offset_mm=1.0)
        errs = cad.radial_verify(cad.radial_bodies(S), s)
        self.assertTrue(any("канал ползуна сдвинут" in e for e in errs), errs)

    def test_zero_bore_breaks_mass_check(self):
        s = dataclasses.replace(S, load_bore_mm=0.0)
        errs = cad.radial_verify(cad.radial_bodies(s), s)
        self.assertTrue(any("масса CAD" in e for e in errs), errs)

    def test_model_json_is_byte_stable_across_two_runs(self):
        """Два прогона генератора в памяти дают байт-в-байт один JSON;
        STEP/STL/SVG байт-в-байт проверяются `make cad` дважды (док)."""
        a = json.dumps(cad.radial_model(S), sort_keys=True, ensure_ascii=False)
        b = json.dumps(cad.radial_model(S), sort_keys=True, ensure_ascii=False)
        self.assertEqual(a, b)
        self.assertEqual(DOC["rev"], P.REV)


class RadialInjectionTest(unittest.TestCase):
    """Тест обязан падать на подмене: сдвиг, лишняя деталь, чужой номер."""

    def _doc(self):
        return json.loads(json.dumps(DOC))

    def test_shifted_body_is_caught(self):
        doc = self._doc()
        doc["bodies"][0]["lo"] += 1.0
        self.assertNotEqual(cad.radial_check(doc, S), [])

    def test_dropped_body_is_caught(self):
        doc = self._doc()
        doc["bodies"] = doc["bodies"][:-1]
        self.assertNotEqual(cad.radial_check(doc, S), [])

    def test_changed_mass_is_caught(self):
        doc = self._doc()
        doc["totals"]["mass_model_g"] += 2.0
        self.assertNotEqual(cad.radial_check(doc, S), [])

    def test_wrong_rev_is_caught(self):
        doc = self._doc()
        doc["rev"] = "x"
        self.assertNotEqual(cad.radial_check(doc, S), [])

    def test_nonzero_interference_is_caught(self):
        doc = self._doc()
        doc["checks"]["interference"] = [{"a": "load", "b": "rack", "overlap_mm3": 1.0}]
        self.assertNotEqual(cad.radial_check(doc, S), [])


if __name__ == "__main__":
    unittest.main()
