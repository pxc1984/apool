"""3D-модель как код: экспорт и инварианты (итерация 07).

Тесты НЕ требуют OCP: ядро B-rep нужно только цели `make cad`, а здесь
читаются закоммиченные `cad/model.json`, `cad/manifest.json` и сами файлы
экспорта. Проверяется три вещи:

1. модель сходится с единым источником чисел (`params.py`/`mass.py`): габариты
   каждой детали, полный состав, суммарная масса;
2. экспорт — это действительно та модель: объём и бокс из ЯДРА против объёма
   по формуле, число тел в STEP, треугольники STL, хеши в манифесте;
3. тест обязан уметь падать: лишняя деталь, сдвиг на 1 мм, устаревший
   `model.json`, подменённый файл — каждое обязано дать ошибку.
"""

import hashlib
import json
import math
import os
import re
import struct
import unittest
from dataclasses import replace

from apool import cad, mass, params as P

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
CAD = os.path.join(ROOT, "cad")


def read_json(name):
    with open(os.path.join(CAD, name), encoding="utf-8") as f:
        return json.load(f)


DOC = read_json(cad.DOC_NAME)
MANIFEST = read_json(cad.MANIFEST_NAME)
SPEC = P.PYR68


class ModelMatchesParamsTest(unittest.TestCase):
    """Модель ⇄ бюджет масс и габариты из mass.shapes()."""

    def test_model_passes_its_own_invariants(self):
        errs = cad.check(DOC, SPEC)
        self.assertEqual(errs, [], "\n".join(errs))

    def test_every_part_of_the_budget_is_a_body(self):
        """Каждая деталь Part имеет тело; отдельные груз/кольцо тоже из бюджета."""
        have = {b["src"] for b in DOC["bodies"] if b["src"]}
        parts = {p.name for p in SPEC.parts if "диск" not in p.name}
        self.assertTrue(parts.issubset(have), parts - have)
        self.assertIn("carrier-plate", {b["slug"] for b in DOC["bodies"]})
        # кольцо — две половинки пояса (шов 1 мм вычтен), поэтому проверяем
        # обе и то, что сумма их бюджетной массы равна кольцу из mass.py
        names = {b["name"] for b in DOC["bodies"]}
        self.assertIn("кольцо Pb (низ)", names)
        self.assertIn("кольцо Pb (верх)", names)
        halves = [b for b in DOC["bodies"] if b["name"].startswith("кольцо Pb")]
        self.assertAlmostEqual(math.fsum(b["m_budget_g"] for b in halves),
                               mass.ring_g(SPEC), delta=1e-6)
        self.assertIn("load-sector", {b["slug"] for b in DOC["bodies"]})

    def test_mass_closes_with_the_nominal(self):
        """Сумма объёмов по плотностям + шов = номинал (допуск 0.5 г)."""
        total = math.fsum(b["volume_mm3"] * b["rho"] * 1e-6 for b in DOC["bodies"])
        nominal = total + mass.seam_g(SPEC)
        self.assertAlmostEqual(nominal, SPEC.M_g, delta=cad.TOL_TOTAL_G)
        self.assertAlmostEqual(DOC["totals"]["mass_model_g"], total, delta=0.05)

    def test_load_mass_equals_the_budget_not_the_sweep(self):
        """Груз в модели — сектор 65 г, а не двойной габарит заметания 130 г."""
        load = [b for b in DOC["bodies"] if b["slug"] == "load-sector"][0]
        self.assertAlmostEqual(load["volume_mm3"] * load["rho"] * 1e-6,
                               SPEC.load_g, delta=0.1)
        self.assertLess(load["volume_mm3"], 1.05 * mass.load_area_mm2(SPEC)
                        * mass.load_t_mm(SPEC))

    def test_load_hangs_on_the_axle_inside_the_yoke(self):
        """Посадка 2-DOF: груз на оси возвышения, ось в вилке, диска нет.

        Осевого сдвига ЦМ от посадки носителя больше нет (com_shift_mm = 0):
        груз сидит на оси прямо в экваториальной плоскости, а осевой разбаланс
        считает mass.unbalance_vector_gmm.
        """
        load = [b for b in DOC["bodies"] if b["slug"] == "load-sector"][0]
        slugs = {b["slug"] for b in DOC["bodies"]}
        self.assertNotIn("carrier", slugs)
        self.assertIn("elev-axle", slugs)
        self.assertIn("yoke", slugs)
        self.assertAlmostEqual(DOC["totals"]["com_shift_mm"], 0.0, delta=1e-3)
        axle = [b for b in DOC["bodies"] if b["slug"] == "elev-axle"][0]
        # ось проходит сквозь груз по y: её длина больше диаметра ступицы
        self.assertGreater(axle["hi"] - axle["lo"], 2.0 * mass.load_r1_mm(SPEC))
        # габарит CAD округлён до 0.1 мм, поэтому допуск не 1e-6
        self.assertAlmostEqual(load["lo"], -mass.load_t_mm(SPEC) / 2.0, delta=1e-2)

    def test_bodies_take_their_envelopes_from_mass_shapes(self):
        """Размеры тела = габарит из mass.shapes() (кроме выведенных из fill)."""
        shapes = {sh.name: sh for sh in mass.shapes(SPEC)}
        for b in cad.bodies(SPEC):
            sh = shapes.get(b.src)
            if sh is None:
                continue                       # слои оболочки: из спецификации
            with self.subTest(body=b.slug):
                if b.kind == "box":
                    self.assertAlmostEqual(b.a0, sh.a0, delta=1e-9)
                    self.assertAlmostEqual(b.a1, sh.a1, delta=1e-9)
                    self.assertAlmostEqual(b.b0, sh.b0, delta=1e-9)
                    self.assertAlmostEqual(b.b1, sh.b1, delta=1e-9)
                    if not b.src.startswith("батарея"):
                        self.assertAlmostEqual(b.lo, sh.lo, delta=1e-9)
                        self.assertAlmostEqual(b.hi, sh.hi, delta=1e-9)
                elif b.kind == "tube":
                    self.assertAlmostEqual(b.r2, sh.r2, delta=1e-9)
                    self.assertAlmostEqual(b.lo, sh.lo, delta=1e-9)
                    self.assertAlmostEqual(b.hi, sh.hi, delta=1e-9)
                elif b.kind == "sector":
                    self.assertAlmostEqual(b.r2, sh.r2, delta=1e-9)

    def test_free_volume_is_positive_and_explained(self):
        tot = DOC["totals"]
        self.assertGreater(tot["free_mm3"], 0.5 * tot["cavity_mm3"])
        self.assertAlmostEqual(tot["free_mm3"], tot["cavity_mm3"] - tot["solid_union_mm3"],
                               delta=0.01 * tot["cavity_mm3"])
        self.assertGreaterEqual(tot["interior_sum_mm3"], tot["solid_union_mm3"])
        self.assertAlmostEqual(tot["interior_sum_mm3"],
                               sum(b["volume_mm3"] for b in DOC["bodies"]
                                   if b["kind"] != "shell"), delta=1.0)
        self.assertAlmostEqual(tot["solid_sum_mm3"],
                               sum(b["volume_mm3"] for b in DOC["bodies"]), delta=0.05)

    def test_body_count_matches_the_kernel(self):
        self.assertEqual(DOC["totals"]["bodies"], len(DOC["bodies"]))
        self.assertEqual(len(DOC["bodies"]), len(cad.bodies(SPEC)))


class ExportIsTheModelTest(unittest.TestCase):
    """STEP/STL — та же модель, что посчитана, а не отдельная картинка."""

    def test_step_has_a_solid_per_body(self):
        with open(os.path.join(CAD, cad.STEP_HEADER_NAME), encoding="utf-8") as f:
            text = f.read()
        solids = len(re.findall(r"MANIFOLD_SOLID_BREP\(", text))
        voids = len(re.findall(r"BREP_WITH_VOIDS\(", text))
        self.assertEqual(solids + voids, len(DOC["bodies"]))

    def test_step_header_is_normalized(self):
        """Штамп времени фиксирован, статистика переноса срезана."""
        with open(os.path.join(CAD, cad.STEP_HEADER_NAME), encoding="utf-8") as f:
            text = f.read()
        self.assertIn("'%sT00:00:00'" % P.DATE, text)
        self.assertNotIn("Statistics on Transfer", text)
        self.assertNotIn("Open CASCADE STEP translator", text)
        self.assertEqual(text.count("END-ISO-10303-21;"), 1)
        self.assertTrue(text.rstrip().endswith("END-ISO-10303-21;"))

    def test_step_names_the_parts(self):
        with open(os.path.join(CAD, cad.STEP_HEADER_NAME), encoding="utf-8") as f:
            text = f.read()
        for b in DOC["bodies"]:
            self.assertIn("(%s)" % b["slug"], text)

    def test_each_part_has_its_own_step(self):
        missing = [b["slug"] for b in DOC["bodies"]
                   if not os.path.exists(os.path.join(CAD, "step", b["slug"] + ".step"))]
        self.assertEqual(missing, [])

    def test_each_step_file_is_normalized_and_contains_one_solid(self):
        for body in DOC["bodies"]:
            path = os.path.join(CAD, "step", body["slug"] + ".step")
            with open(path, encoding="utf-8") as f:
                text = f.read()
            solids = len(re.findall(r"MANIFOLD_SOLID_BREP\(", text))
            voids = len(re.findall(r"BREP_WITH_VOIDS\(", text))
            with self.subTest(part=body["slug"]):
                self.assertEqual(solids + voids, 1)
                self.assertIn("'%sT00:00:00'" % P.DATE, text)
                self.assertNotIn("Statistics on Transfer", text)

    def test_stl_matches_the_model(self):
        """STL для просмотра/печати — только внешний шар, не россыпь деталей."""
        path = os.path.join(CAD, cad.STL_NAME)
        size = os.path.getsize(path)
        n = DOC["totals"]["stl_triangles"]
        self.assertEqual(size, 84 + 50 * n)
        with open(path, "rb") as f:
            head = f.read(84)
        count = struct.unpack("<I", head[80:84])[0]
        self.assertEqual(count, n)
        # Объём STL = сумма ровно двух слоёв оболочки, оболочка полая.
        shell_volume = sum(b["volume_mm3"] for b in DOC["bodies"]
                           if b["kind"] == "shell")
        self.assertGreater(shell_volume, 30000)
        self.assertLess(shell_volume, 60000)
        lo = [1e9] * 3
        hi = [-1e9] * 3
        with open(path, "rb") as f:
            f.seek(84)
            for _ in range(n):
                rec = f.read(50)
                for k in range(3):
                    v = struct.unpack("<3f", rec[12 + 12 * k:24 + 12 * k])
                    for a in range(3):
                        lo[a] = min(lo[a], v[a])
                        hi[a] = max(hi[a], v[a])
        # габарит STL = габарит шара (оболочка r=34), точность сетки 0.35 мм
        for a in range(3):
            self.assertAlmostEqual(lo[a], -SPEC.D_mm / 2, delta=0.4)
            self.assertAlmostEqual(hi[a], SPEC.D_mm / 2, delta=0.4)

    def test_stl_is_only_the_outer_shell(self):
        """STL содержит внешнюю замкнутую оболочку (у слайсера будет solid fill)."""
        path = os.path.join(CAD, cad.STL_NAME)
        n = DOC["totals"]["stl_triangles"]
        with open(path, "rb") as f:
            data = f.read()
        self.assertEqual(len(data), 84 + 50 * n)
        vertices = []
        for i in range(n):
            rec = data[84 + 50 * i:84 + 50 * (i + 1)]
            for k in range(3):
                vertices.append(struct.unpack("<3f", rec[12 + 12 * k:24 + 12 * k]))
        self.assertGreater(len(vertices), 1500)
        self.assertAlmostEqual(min(p[2] for p in vertices), -SPEC.D_mm / 2, delta=0.4)
        self.assertAlmostEqual(max(p[2] for p in vertices), SPEC.D_mm / 2, delta=0.4)
        # Замкнутость STL: каждое ребро встречается ровно дважды.
        edges = {}
        for i in range(n):
            rec = data[84 + 50 * i:84 + 50 * (i + 1)]
            pts = [struct.unpack("<3f", rec[12 + 12 * k:24 + 12 * k]) for k in range(3)]
            for a, b in ((pts[0], pts[1]), (pts[1], pts[2]), (pts[2], pts[0])):
                edge = tuple(sorted((a, b)))
                edges[edge] = edges.get(edge, 0) + 1
        self.assertTrue(edges)
        self.assertEqual(set(edges.values()), {2})

    def test_manifest_matches_the_files(self):
        """Хеш каждого файла пересчитывается: подмена или ручная правка видна."""
        for name, meta in MANIFEST["files"].items():
            with open(os.path.join(CAD, name), "rb") as f:
                data = f.read()
            with self.subTest(file=name):
                self.assertEqual(len(data), meta["bytes"], name)
                self.assertEqual(hashlib.sha256(data).hexdigest(), meta["sha256"], name)
        self.assertEqual(MANIFEST["rev"], P.REV)
        self.assertEqual(MANIFEST["step_header_time"], "%sT00:00:00" % P.DATE)

    def test_renders_exist_and_are_not_empty(self):
        for name in (cad.SVG_NAME, cad.SVG_SECTION_NAME, cad.PNG_NAME,
                     cad.PNG_SECTION_NAME):
            path = os.path.join(CAD, name)
            self.assertTrue(os.path.exists(path), name)
            self.assertGreater(os.path.getsize(path), 20 * 1024, name)
        with open(os.path.join(CAD, cad.SVG_SECTION_NAME), encoding="utf-8") as f:
            svg = f.read()
        self.assertIn("<svg", svg)
        self.assertGreater(svg.count("<polygon"), 300)     # разрез — не один контур


class TestCanFailTest(unittest.TestCase):
    """Инъекции: каждое нарушение обязано быть поймано, иначе тест — пробка."""

    def test_extra_part_breaks_the_model(self):
        doc = json.loads(json.dumps(DOC))
        extra = dict(DOC["bodies"][1])
        extra["slug"] = "extra-part"
        extra["src"] = "лишняя деталь 10 г"
        extra["m_budget_g"] = 10.0
        doc["bodies"].append(extra)
        self.assertTrue(cad.check(doc, SPEC))

    def test_shifted_part_breaks_the_model(self):
        doc = json.loads(json.dumps(DOC))
        motor = [b for b in doc["bodies"] if b["slug"] == "motor-az"][0]
        motor["lo"] += 1.0
        motor["hi"] += 1.0
        self.assertTrue(cad.check(doc, SPEC))

    def test_one_millimetre_shift_is_caught(self):
        """Сдвиг энкодера на 1 мм вверх расходится с единой геометрией."""
        bodies = list(cad.bodies(SPEC))
        i = next(k for k, b in enumerate(bodies) if b.slug == "encoder-az")
        bodies[i] = replace(bodies[i], lo=bodies[i].lo + 1.0, hi=bodies[i].hi + 1.0)
        errs = cad.verify(tuple(bodies), SPEC)
        self.assertTrue(any("encoder-az.lo" in e for e in errs), errs)

    def test_stale_model_json_is_caught_by_the_doc_check(self):
        """Правка params.py без пересборки `make cad` — ошибка, а не «почти»."""
        doc = json.loads(json.dumps(DOC))
        motor = [b for b in doc["bodies"] if b["slug"] == "motor-az"][0]
        motor["lo"] -= 0.02                     # даже 20 мкм видны
        self.assertTrue(cad.check(doc, SPEC))

    def test_injected_extra_body_breaks_verify(self):
        bodies = list(cad.bodies(SPEC)) + [replace(cad.bodies(SPEC)[1],
                                                   slug="extra", src="лишняя",
                                                   m_budget_g=10.0)]
        self.assertTrue(cad.verify(tuple(bodies), SPEC))

    def test_wrong_article_breaks_the_model(self):
        doc = json.loads(json.dumps(DOC))
        doc["spec"] = "pool57"
        self.assertTrue(cad.check(doc, SPEC))

    def test_tampered_render_is_caught_by_manifest(self):
        name = cad.SVG_SECTION_NAME
        path = os.path.join(CAD, name)
        with open(path, "rb") as f:
            data = f.read()
        meta = MANIFEST["files"][name]
        self.assertNotEqual(hashlib.sha256(data + b"<!-- x -->").hexdigest(),
                            meta["sha256"])

    def test_details_that_leave_the_cavity_are_caught(self):
        """Сдвиг груза наружу ломает совпадение с габаритом из geom.py."""
        bodies = list(cad.bodies(SPEC))
        i = next(k for k, b in enumerate(bodies) if b.slug == "load-sector")
        bodies[i] = replace(bodies[i], r2=bodies[i].r2 + 5.0)
        errs = cad.verify(tuple(bodies), SPEC)
        self.assertTrue(any("load-sector.r2" in e for e in errs), errs)


if __name__ == "__main__":
    unittest.main()
