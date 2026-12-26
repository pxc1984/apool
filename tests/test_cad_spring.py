"""CAD артикула `pyr68_spring` (итерация 17), папка `cad/spring/`.

Тесты не требуют OCP: ядро B-rep нужно только цели `make cad`. Здесь читаются
закоммиченные `cad/spring/model.json`, `manifest.json`, STEP/STL/SVG/PNG и
проверяется то же, что у радиального артикула, плюс своё:

1. масса каждого тела против СВОЕГО бюджета и против независимого пересчёта из
   `params.py`/`mass.shapes` (труба, коробка, пружина, пояс, полусфера);
2. габарит каждого тела внутри габарита-заметания из `mass.shapes`;
3. вода-tight STL: каждое ребро ровно дважды, вырожденных нет;
4. имена файлов не пересекаются ни с `cad/` шарнира, ни с `cad/radial/`;
5. интерференций ноль, «fits» — подмножество объявленных посадок;
6. инъекции: сдвиг тела, выброс тела, подмена массы, чужая ревизия — каждая
   обязана дать ошибку `cad.radial_check`.
"""

import dataclasses
import json
import math
import os
import struct
import unittest

from apool import cad, geom, mass, params as P

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
CAD = os.path.join(ROOT, "cad")
SP = os.path.join(CAD, "spring")
S = P.PYR68_SPRING


def read_json(path):
    with open(path, encoding="utf-8") as f:
        return json.load(f)


DOC = read_json(os.path.join(SP, cad.DOC_NAME))
MANIFEST = read_json(os.path.join(SP, cad.MANIFEST_NAME))
BODIES = {b["slug"]: b for b in DOC["bodies"]}
BY_SRC = {}
for _b in DOC["bodies"]:
    if _b["src"]:
        BY_SRC.setdefault(_b["src"], []).append(_b)
SHAPES = {}


def xyz(sh):
    u, v = geom._CROSS[sh.axis]
    d = {sh.axis: (sh.lo, sh.hi), u: (sh.a0, sh.a1), v: (sh.b0, sh.b1)}
    return (d["x"], d["y"], d["z"])


def stl_edges(path):
    """(число граней, число вырожденных, чётность рёбер, бокс) из двоичного STL."""
    with open(path, "rb") as f:
        data = f.read()
    n = struct.unpack("<I", data[80:84])[0]
    edges, degen = {}, 0
    lo = [1e9] * 3
    hi = [-1e9] * 3
    off = 84
    for _ in range(n):
        vals = struct.unpack("<12fH", data[off:off + 50])
        pts = [vals[3:6], vals[6:9], vals[9:12]]
        off += 50
        if len(set(pts)) < 3:
            degen += 1
        for p in pts:
            for k in range(3):
                lo[k] = min(lo[k], p[k])
                hi[k] = max(hi[k], p[k])
        for i in range(3):
            a, b = pts[i], pts[(i + 1) % 3]
            key = tuple(sorted((tuple(round(c, 5) for c in a),
                                tuple(round(c, 5) for c in b))))
            edges[key] = edges.get(key, 0) + 1
    odd = sum(1 for v in edges.values() if v % 2)
    return n, degen, odd, (lo, hi)


class SpringModelTest(unittest.TestCase):
    def test_model_check_is_clean(self):
        self.assertEqual(cad.radial_check(DOC, S), [])

    def test_spec_and_rev(self):
        self.assertEqual(DOC["spec"], "pyr68_spring")
        self.assertEqual(DOC["rev"], P.REV)
        self.assertEqual(DOC["model"], cad.SPRING_MODEL)

    def test_totals_close_to_281(self):
        tot = DOC["totals"]
        self.assertEqual(tot["bodies"], 23)
        self.assertAlmostEqual(tot["mass_with_seam_g"], 281.0, delta=0.5)
        self.assertLessEqual(abs(tot["closure_g"]), 0.5)
        self.assertAlmostEqual(tot["mechanism_g"],
                               sum(p.m_g for p in S.parts), delta=0.01)

    def test_each_body_within_its_budget(self):
        for slug, b in BODIES.items():
            with self.subTest(slug=slug):
                budget = b["m_budget_g"]
                if b["name"].startswith("оболочка") or b["kind"] == "band":
                    continue        # у слоёв и пояса бюджет общий на пару тел
                # плата физически легче бюджета на 0.1 г (32×7×8 при 2400), правило
                # «тонкое измерение из массы» габарит не раздувает — как у радиального
                self.assertLessEqual(abs(b["mass_cad_g"] - budget),
                                     max(0.11, 0.025 * budget))

    def test_kernel_volume_matches_formula(self):
        for slug, b in BODIES.items():
            with self.subTest(slug=slug):
                self.assertLessEqual(abs(b["volume_mm3"] - b["volume_kernel_mm3"]),
                                     0.15)

    def test_mechanism_bodies_present(self):
        want = {"lever", "sear", "solenoid", "stop", "bumper",
                "spring-toggle-1", "spring-toggle-2",
                "washer-rear", "washer-bottom"}
        self.assertTrue(want <= set(BODIES), want - set(BODIES))
        # и ни одного тела рейки: их тут быть не должно
        self.assertFalse({"rack", "pinion", "detent"} & set(BODIES))


class SpringGeometryTest(unittest.TestCase):
    """Размеры тел пересчитаны заново из `params.py` — не прочитаны из модели."""

    @classmethod
    def setUpClass(cls):
        global SHAPES
        SHAPES = {sh.name: sh for sh in mass.shapes(S)}

    def test_tubes_wall_from_mass(self):
        """Упор, гаситель, шайбы, соленоид: r1 из бюджета, r2 из габарита."""
        for name in ("упор жёсткий Al", "эластомер упора",
                     "шайба балансировочная (задний полюс)",
                     "шайба балансировочная (нижний полюс)", "соленоид Ø8×11"):
            sh = SHAPES[name]
            body = BY_SRC[name][0]
            L = (body["hi"] - body["lo"]) if False else (sh.hi - sh.lo)
            want = math.sqrt(max(0.0, sh.r2 ** 2
                                 - sh.m_g / (sh.rho * 1e-6 * math.pi * L)))
            with self.subTest(name=name):
                if name.startswith("шайба") or name in ("упор жёсткий Al",
                                                        "эластомер упора"):
                    # у этих колец r1 задан каналом, а масса выведена из объёма
                    self.assertAlmostEqual(body["r1"], sh.r1, delta=1e-3)
                    self.assertAlmostEqual(body["r2"], sh.r2, delta=1e-3)
                else:
                    self.assertAlmostEqual(body["r1"], want, delta=2e-3)
                    self.assertAlmostEqual(body["r2"], sh.r2, delta=1e-3)

    def test_boxes_are_budget_boxes(self):
        """Коромысло и собачка — бруски по габариту бюджета, без подгонки."""
        for name in ("коромысло перекидное", "защёлка-собачка"):
            sh = SHAPES[name]
            body = BY_SRC[name][0]
            v = ((sh.a1 - sh.a0) * (sh.b1 - sh.b0) * (sh.hi - sh.lo))
            with self.subTest(name=name):
                self.assertAlmostEqual(body["volume_mm3"], v, delta=0.05)
                self.assertAlmostEqual(body["mass_cad_g"],
                                       v * sh.rho * 1e-6, delta=1e-3)

    def test_spring_wire_from_mass(self):
        coils = int(P.RADIAL_SPRING_TURNS)
        for name in ("пружина перекидная #1", "пружина перекидная #2"):
            sh = SHAPES[name]
            body = BY_SRC[name][0]
            coil_od = min(sh.a1 - sh.a0, sh.b1 - sh.b0)
            target = sh.m_g / (sh.rho * 1e-6)
            lo, hi = 1e-6, coil_od / 2.0
            for _ in range(200):
                mid = 0.5 * (lo + hi)
                if (coils * 2.0 * math.pi ** 2 * (coil_od / 2.0 - mid) * mid ** 2
                        < target):
                    lo = mid
                else:
                    hi = mid
            with self.subTest(name=name):
                self.assertAlmostEqual(body["r_wire"], 0.5 * (lo + hi), delta=2e-3)
                self.assertEqual(body["coils"], coils)
                self.assertAlmostEqual(body["r_mean"],
                                       coil_od / 2.0 - body["r_wire"], delta=1e-3)

    def test_no_body_leaves_its_envelope(self):
        for src, bodies in BY_SRC.items():
            env = bodies[0]["env_mm"]
            for b in bodies:
                for k in range(3):
                    with self.subTest(slug=b["slug"], axis=k):
                        self.assertGreaterEqual(b["bbox_mm"][k][0],
                                                env[k][0] - 0.05)
                        self.assertLessEqual(b["bbox_mm"][k][1],
                                             env[k][1] + 0.05)

    def test_washer_positions_are_the_poles(self):
        rear = BODIES["washer-rear"]
        self.assertLess(rear["hi"], -22.9)     # за габаритом хода ползуна
        bottom = BODIES["washer-bottom"]
        self.assertLess(bottom["hi"], -20.0)   # напротив соленоида
        self.assertGreater(BODIES["solenoid"]["lo"], 15.0)


class SpringStlTest(unittest.TestCase):
    def setUp(self):
        self.path = os.path.join(SP, cad.SPRING_STL_NAME)
        self.n, self.degen, self.odd, self.box = stl_edges(self.path)

    def test_stl_is_present(self):
        self.assertGreater(os.path.getsize(self.path), 10000)

    def test_every_edge_appears_twice(self):
        self.assertEqual(self.odd, 0)

    def test_no_degenerate_triangles(self):
        self.assertEqual(self.degen, 0)

    def test_triangle_count_matches_model(self):
        self.assertEqual(self.n, DOC["totals"]["stl_triangles"])
        self.assertGreater(self.n, 500)

    def test_stl_is_the_ball_shell(self):
        lo, hi = self.box
        for k in range(3):
            self.assertAlmostEqual(hi[k] - lo[k], S.D_mm, delta=0.2)


class SpringFilesTest(unittest.TestCase):
    def test_all_files_present_and_not_empty(self):
        for name in (cad.SPRING_STEP_NAME, cad.SPRING_STL_NAME, cad.SPRING_SVG_NAME,
                     cad.SPRING_SECTION_SVG_NAME, cad.SPRING_PNG_NAME,
                     cad.SPRING_SECTION_PNG_NAME, cad.DOC_NAME, cad.MANIFEST_NAME):
            p = os.path.join(SP, name)
            with self.subTest(name=name):
                self.assertTrue(os.path.exists(p), p)
                self.assertGreater(os.path.getsize(p), 1000)

    def test_hashes_match_files(self):
        import hashlib
        for name, meta in MANIFEST["files"].items():
            p = os.path.join(SP, name)
            with self.subTest(name=name):
                with open(p, "rb") as f:
                    self.assertEqual(hashlib.sha256(f.read()).hexdigest(),
                                     meta["sha256"])
        self.assertEqual(MANIFEST["rev"], P.REV)
        self.assertEqual(MANIFEST["step_header_time"], "%sT00:00:00" % P.DATE)

    def test_step_per_part(self):
        for b in DOC["bodies"]:
            p = os.path.join(SP, "step", "%s.step" % b["slug"])
            with self.subTest(slug=b["slug"]):
                self.assertTrue(os.path.exists(p))
                self.assertGreater(os.path.getsize(p), 1000)

    def test_assembly_step_names_parts(self):
        with open(os.path.join(SP, cad.SPRING_STEP_NAME), encoding="utf-8",
                  errors="ignore") as f:
            text = f.read()
        for b in DOC["bodies"]:
            self.assertIn(b["slug"], text)

    def test_svg_and_png_not_blank(self):
        for name in (cad.SPRING_SVG_NAME, cad.SPRING_SECTION_SVG_NAME):
            with open(os.path.join(SP, name), encoding="utf-8") as f:
                self.assertIn("<svg", f.read(400))
        for name in (cad.SPRING_PNG_NAME, cad.SPRING_SECTION_PNG_NAME):
            with open(os.path.join(SP, name), "rb") as f:
                self.assertEqual(f.read(8), b"\x89PNG\r\n\x1a\n")

    def test_no_name_clash_with_hinge_or_radial(self):
        top = set(os.listdir(CAD))
        radial = set(os.listdir(os.path.join(CAD, "radial")))
        mine = set(os.listdir(SP))
        # model.json/manifest.json — имена ВНУТРИ папки артикула, они не
        # пересекаются с файлами верхнего `cad/` (там свои model.json)
        self.assertEqual(mine & (top - {"step", cad.DOC_NAME, cad.MANIFEST_NAME}),
                         set())
        self.assertEqual((mine & radial) - {"step", cad.DOC_NAME, cad.MANIFEST_NAME},
                         set())
        self.assertNotIn("apool-pyr68.step", mine)
        self.assertNotIn("apool-pyr68-radial.step", mine)


class SpringChecksTest(unittest.TestCase):
    def test_zero_interference(self):
        self.assertEqual(DOC["checks"]["interference"], [])

    def test_min_clearance_is_positive(self):
        self.assertGreater(DOC["checks"]["min_clearance_mm"], 0.1)
        self.assertEqual(DOC["checks"]["min_clearance_pair"],
                         ["ballast-ring-low", "washer-rear"])

    def test_geom_layout_assembles_without_crossings(self):
        for clearance in (0.0, 0.25):
            rep = mass.layout(S, clearance_mm=clearance)
            with self.subTest(clearance=clearance):
                self.assertTrue(rep.assembles)
                self.assertEqual(rep.body_cross, ())

    def test_fits_are_declared_mates(self):
        mates = {frozenset(m) for m in DOC["mates"]}
        for fit in DOC["checks"]["fits"]:
            self.assertIn(frozenset((fit["a"], fit["b"])), mates)

    def test_contacts_are_the_declared_ones(self):
        """Груз садится на гаситель и на упор по конструкции — это не зазор."""
        gaps = {frozenset((m["a"], m["b"])): m["gap_mm"] for m in DOC["checks"]["mates"]}
        self.assertAlmostEqual(gaps[frozenset(("load", "bumper"))],
                               S.stroke_mm - S.stop_elastomer_mm, delta=0.01)
        self.assertAlmostEqual(gaps[frozenset(("load", "stop"))], S.stroke_mm,
                               delta=0.01)
        for pair in (frozenset(("guide", "load")), frozenset(("carriage", "load")),
                     frozenset(("bumper", "stop"))):
            self.assertAlmostEqual(gaps[pair], 0.0, delta=0.01)


class SpringInjectionTest(unittest.TestCase):
    """Модель обязана падать, когда её ломают."""

    def test_shifted_body_is_caught(self):
        doc = json.loads(json.dumps(DOC))
        doc["bodies"][7]["lo"] += 1.0
        doc["bodies"][7]["hi"] += 1.0
        self.assertNotEqual(cad.radial_check(doc, S), [])

    def test_dropped_body_is_caught(self):
        doc = json.loads(json.dumps(DOC))
        doc["bodies"] = [b for b in doc["bodies"] if b["slug"] != "sear"]
        self.assertNotEqual(cad.radial_check(doc, S), [])

    def test_changed_mass_is_caught(self):
        doc = json.loads(json.dumps(DOC))
        doc["bodies"][7]["m_budget_g"] += 0.5
        self.assertNotEqual(cad.radial_check(doc, S), [])

    def test_wrong_rev_is_caught(self):
        doc = json.loads(json.dumps(DOC))
        doc["rev"] = "00.00"
        self.assertNotEqual(cad.radial_check(doc, S), [])

    def test_nonzero_interference_is_caught(self):
        doc = json.loads(json.dumps(DOC))
        doc["checks"]["interference"] = [["a", "b", 1.0]]
        self.assertNotEqual(cad.radial_check(doc, S), [])

    def test_model_is_byte_stable_across_two_runs(self):
        a = json.dumps(cad.radial_model(S), sort_keys=True, ensure_ascii=False)
        b = json.dumps(cad.radial_model(S), sort_keys=True, ensure_ascii=False)
        self.assertEqual(a, b)

    def test_committed_model_matches_fresh(self):
        """Закоммиченный model.json — это то, что модель даёт сейчас.

        Ядро (OCP) добавляет к телам `volume_kernel_mm3`, а к документу —
        `checks`; всё остальное обязано совпасть поле в поле, иначе чертёж
        отстал от `params.py`.
        """
        fresh = cad.radial_model(S)
        for key in ("model", "spec", "rev", "date", "d_mm", "m_g", "r_in_mm",
                    "stroke_mm", "mates", "errors"):
            self.assertEqual(DOC[key], fresh[key], key)
        for got, want in zip(DOC["bodies"], fresh["bodies"]):
            for key, val in want.items():
                self.assertEqual(got[key], val, "%s.%s" % (want["slug"], key))
        for key, val in fresh["totals"].items():
            self.assertEqual(DOC["totals"][key], val, key)


if __name__ == "__main__":
    unittest.main()
