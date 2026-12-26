"""Сверка документов с кодом: одно число — один источник.

Числа в README/chain/design/cost не переписываются вручную «на глаз»: тест
берёт их из модели и требует, чтобы та же строка была в документе. Он же
запрещает возвращать старые числа, из-за которых документы расходились с
отчётом (98.5%, 13.9 мН·м/А, 4.3 А, 3.78 В, 0.424 мм, $290).
"""

import os
import re
import unittest

from apool import ball, control, drive, mass, params as P, v0

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))


def read(name):
    with open(os.path.join(ROOT, name), encoding="utf-8") as f:
        return f.read()


# Числа прежней (двухосной и 170-граммовой) сборки. Живут только с пометкой.
STALE = (
    (re.compile(r"91\s*мс"), "91 мс"),
    (re.compile(r"0\.57(?!\d)\s*м/с²"), "0.57 м/с²"),
    (re.compile(r"1\.33(?!\d)\s*м/с"), "1.33 м/с"),
    # 0.006 мм снято в итерации 17: это законное e парковки pyr68_spring, а не
    # число двухосной сборки. Адресную проверку «e = число модели» делает
    # test_e_claims_are_model_values, она и ловит подмену.
    (re.compile(r"2\.199(?!\d)"), "2.199 м/с"),
    (re.compile(r"0\.400(?!\d)"), "0.400"),
)

# Слова, которыми текст обязан признать число старым. Не «грамотность»: любое
# из них означает, что читатель видит источник числа, а не принимает его за текущее.
MARKERS = ("отозван", "бейзлайн", "истори", "стар", "двухосн", "было",
           "итераци", "не этот артикул", "ошибк", "прежн")


def scan_stale(text):
    """[(строка, абзац, число)] — устаревшие числа без пометки в абзаце."""
    out = []
    pos = 0
    for para in text.split("\n\n"):
        line_no = text.count("\n", 0, pos) + 1
        low = para.lower()
        if not any(word in low for word in MARKERS):
            for rx, label in STALE:
                if rx.search(para):
                    out.append((line_no, para, label))
        pos += len(para) + 2
    return out


# ---------------------------------------------------------------------------
# АДРЕСНЫЕ ПРОВЕРКИ: число ищется в СВОЕЙ строке таблицы или в паре
# «подпись = число», а не подстрокой во всём файле.
#
# Ревью it7 (находки 5 и 8) показало, почему `assertIn(value, doc)` не работает:
# подмена ОДНОЙ ячейки таблицы (e 0.030 -> 0.038, 0.591 -> 0.691) проходила при
# зелёных тестах, потому что то же число встречалось где-то ещё. Здесь проверка
# адресная: берётся строка таблицы с нужной подписью и сверяется её ячейка.

def table_rows(text):
    """[(номер строки, [ячейки])] для всех строк markdown-таблиц."""
    out = []
    for i, line in enumerate(text.split("\n"), 1):
        s = line.strip()
        if not s.startswith("|") or set(s) <= set("|-: "):
            continue
        out.append((i, [c.strip() for c in s.strip("|").split("|")]))
    return out


def rows_labelled(text, label):
    """Строки таблиц, у которых первая ячейка РАВНА подписи (без регистра).

    Равенство, а не вхождение: «момент» не должен цеплять «постоянная момента»
    и «момент при полном выносе» — иначе проверка снова смотрит не туда.
    """
    low = label.lower().replace("*", "").strip()
    return [(i, c) for i, c in table_rows(text)
            if c[0].lower().replace("*", "").strip() == low]


def numbers_in(cell):
    """Все числа ячейки как float: «10 289» -> 10289.0, «39.40, 42.17» -> [39.4, 42.17]."""
    c = cell.replace("\u00a0", " ").replace(" ", "")
    return [float(x.replace(",", ".")) for x in re.findall(r"-?\d+(?:[.,]\d+)?", c)]


def decimals_in(cell, idx):
    """Сколько знаков после точки у `idx`-го числа ячейки (для допуска)."""
    c = cell.replace("\u00a0", " ").replace(" ", "")
    found = re.findall(r"-?\d+(?:[.,](\d+))?", c)
    if idx >= len(found):
        return 0
    return len(found[idx])


def cell_value(text, label, col, idx=0, where=0):
    """Значение `idx`-го числа ячейки `col` строки таблицы с подписью `label`.

    Возвращает (значение | None, допуск, причина отказа).
    """
    rows = rows_labelled(text, label)
    if len(rows) <= where:
        return None, 0.0, "нет строки таблицы с подписью %r" % label
    line, cells = rows[where]
    if col >= len(cells):
        return None, 0.0, "строка %d: нет ячейки %d" % (line, col)
    nums = numbers_in(cells[col])
    if len(nums) <= idx:
        return None, 0.0, "строка %d: в ячейке %r нет числа %d" % (line, cells[col], idx)
    dec = decimals_in(cells[col], idx)
    return nums[idx], 0.5 * 10 ** (-dec) + 1e-9, None


def audit(text, checks):
    """[(подпись, ожидалось, найдено, причина)] — расхождения адресных проверок.

    `checks` — [(подпись, колонка, индекс числа в ячейке, ожидаемое, where)].
    Допуск берётся из числа знаков в самой ячейке: 0.030 сверяется до 0.0005,
    0.03 — до 0.005, 259 — до 0.5.
    """
    bad = []
    for label, col, idx, want, where in checks:
        got, tol, why = cell_value(text, label, col, idx, where)
        if got is None:
            bad.append((label, want, None, why))
        elif abs(got - want) > tol:
            bad.append((label, want, got, "число не совпало (допуск %.4g)" % tol))
    return bad


def readme_checks():
    """Адресные числа README: (подпись, колонка, индекс, значение модели, where)."""
    pyr, pool = P.PYR68, P.POOL57
    e_load = mass.com_offset_states(pyr)[0][1]
    v_load = mass.v_min_for_e_mm(e_load, pyr)
    lo, hi = mass.offset_tolerance_mm(pyr)
    return [
        # сравнительная таблица артикулов: колонка 1 — пул, 2 — пирамида
        ("вынос ЦМ груза", 1, 0, mass.max_offset_mm(pool), 0),
        ("вынос ЦМ груза", 2, 0, mass.max_offset_mm(pyr), 0),
        ("момент", 1, 0, mass.torque_nm(pool) * 1000.0, 0),
        ("момент", 2, 0, mass.torque_nm(pyr) * 1000.0, 0),
        ("разгон", 1, 0, mass.accel_mps2(pool), 0),
        ("разгон", 2, 0, mass.accel_mps2(pyr), 0),
        ("`I/(m·r²)`", 1, 0, mass.inertia_ratio(pool, "iso"), 0),
        ("`I/(m·r²)`", 2, 0, mass.inertia_ratio(pyr, "iso"), 0),
        ("e после подгонки, **без груза**", 1, 0, mass.com_offset_mm(pool), 0),
        ("e после подгонки, **без груза**", 2, 0, mass.com_offset_mm(pyr), 0),
        ("v_min остатка деталей, **без груза**", 1, 0,
         mass.v_min_for_e_mm(mass.com_offset_mm(pool), pool), 0),
        ("v_min остатка деталей, **без груза**", 2, 0,
         mass.v_min_for_e_mm(mass.com_offset_mm(pyr), pyr), 0),
        ("v_min с грузом на фиксированном плече", 1, 0,
         mass.v_min_for_e_mm(mass.com_offset_states(pool)[0][1], pool), 0),
        ("v_min с грузом на фиксированном плече", 2, 0, v_load, 0),
        # таблица параметров Ø68
        ("вынос центра масс груза", 1, 0, mass.max_offset_mm(pyr), 0),
        ("момент при полном выносе", 1, 0, mass.torque_nm(pyr) * 1000.0, 0),
        ("разгон", 1, 0, mass.accel_mps2(pyr), 1),      # вторая строка «разгон»
        ("потолок сцепления", 1, 0, mass.slip_ceiling(), 0),
        ("`I/(m·r²)`", 1, 0, mass.inertia_ratio(pyr, "iso"), 1),
        ("кольцо балласта", 1, 0, mass.ring_g(pyr), 0),
        ("кольцо балласта", 1, 1, mass.ring_r_mm(pyr), 0),
        ("продольная тяга держится до", 1, 0, mass.hold_limit_mps(pyr), 0),
        ("энергия правки (90°+90°)", 1, 0,
         mass.energy_per_correction_j(pyr) * 1000.0, 0),
        ("правок на заряд", 1, 0, mass.corrections_per_charge(pyr), 0),
        ("остаточный вынос ЦМ e без подвижного груза", 1, 0,
         mass.com_offset_mm(pyr), 0),
        ("v_min остатка деталей без груза", 1, 0,
         mass.v_min_for_e_mm(mass.com_offset_mm(pyr), pyr), 0),
        ("e с текущим грузом", 1, 0, e_load, 0),
        ("v_min с текущим грузом", 1, 0, v_load, 0),
        ("b_треб / допуск", 1, 0, mass.far_offset_mm(pyr), 0),
        ("b_треб / допуск", 1, 1, lo, 0),
        ("b_треб / допуск", 1, 2, hi, 0),
        ("потолок по тяге", 1, 0, mass.speed_ceiling_mps(pyr), 0),
        ("рабочая оценка предела", 1, 0, mass.speed_estimate_mps(pyr), 0),
    ]


def design_checks():
    """Адресные числа docs/design.md: колонка 1 — Ø68, 2 — Ø57.15."""
    pyr, pool = P.PYR68, P.POOL57
    return [
        ("момент", 1, 0, mass.torque_nm(pyr) * 1000.0, 0),
        ("момент", 2, 0, mass.torque_nm(pool) * 1000.0, 0),
        ("разгон", 1, 0, mass.accel_mps2(pyr), 0),
        ("разгон", 2, 0, mass.accel_mps2(pool), 0),
        ("радиус кривизны на 1 м/с", 1, 0, mass.curvature_m(pyr, v=1.0), 0),
        ("радиус кривизны на 1 м/с", 2, 0, mass.curvature_m(pool, v=1.0), 0),
        ("смещение на метр пути", 1, 0, mass.correction_mm_per_m(pyr, v=1.0), 0),
        ("смещение на метр пути", 2, 0, mass.correction_mm_per_m(pool, v=1.0), 0),
        ("масса", 1, 0, mass.load_mass_g(pyr), 0),
        ("масса", 2, 0, mass.load_mass_g(pool), 0),
        ("вынос ЦМ `r_c`", 1, 0, mass.max_offset_mm(pyr), 0),
        ("вынос ЦМ `r_c`", 2, 0, mass.max_offset_mm(pool), 0),
        ("габарит", 1, 0, mass.load_envelope_mm(pyr), 0),
        ("габарит", 2, 0, mass.load_envelope_mm(pool), 0),
        ("площадь", 1, 0, mass.load_area_mm2(pyr), 0),
        ("площадь", 2, 0, mass.load_area_mm2(pool), 0),
        ("e без подвижного груза", 1, 0, mass.com_offset_mm(pyr), 0),
        ("e без подвижного груза", 2, 0, mass.com_offset_mm(pool), 0),
        ("v_min без подвижного груза", 1, 0,
         mass.v_min_for_e_mm(mass.com_offset_mm(pyr), pyr), 0),
        ("v_min без подвижного груза", 2, 0,
         mass.v_min_for_e_mm(mass.com_offset_mm(pool), pool), 0),
        ("кольцо Pb на экваторе", 1, 0, mass.ring_g(pyr), 0),
        ("кольцо Pb на экваторе", 2, 0, mass.ring_g(pool), 0),
        # сумма строк бюджета, а не номинал: в таблице стоит фактическая сумма
        ("сумма деталей", 1, 0, sum(r[2] for r in mass.mass_budget(pyr)), 0),
        ("сумма деталей", 2, 0, sum(r[2] for r in mass.mass_budget(pool)), 0),
        ("оболочка", 1, 0, mass.shell_mass_g(pyr), 1),
        ("оболочка", 2, 0, mass.shell_mass_g(pool), 1),
    ]


def e_claims(text):
    """[(номер строки, значение)] для всех «e = X мм» в тексте."""
    out = []
    for i, line in enumerate(text.split("\n"), 1):
        for m in re.finditer(r"e\s*=\s*(\d+(?:[.,]\d+)?)\s*мм", line):
            out.append((i, float(m.group(1).replace(",", "."))))
    return out


class DocsNumbersTest(unittest.TestCase):
    def test_electrical_numbers_are_in_chain(self):
        doc = read("docs/chain.md")
        for value in (f"{drive.torque_const()*1000:.2f}",       # 9.28
                      f"{drive.phase_current():.2f}",           # 6.47
                      f"{drive.bus_min():.2f}",                 # 4.65
                      f"{drive.copper_mass()*1000:.3f}",        # 6.756
                      f"{drive.copper_loss()*1000:.0f}",        # 103
                      f"{max(r[3] for r in drive.table()):.2f}"):  # 5.26
            with self.subTest(value=value):
                self.assertIn(value, doc)

    def test_inertia_and_thresholds_are_in_docs(self):
        design = read("docs/design.md")
        chain = read("docs/chain.md")
        self.assertIn(f"{control.no_slip_torque()*1000:.2f}", chain)    # 13.27
        self.assertIn(f"{control.gyro_torque(1.0)*1000:.2f}", chain)    # 9.42
        self.assertIn(f"{control.gyro_clean_limit():.2f}", chain)       # 1.01
        self.assertIn("61.8", design)
        self.assertIn("0.425", design)

    def test_cost_has_labor_and_total(self):
        doc = read("docs/cost.md")
        self.assertIn("$51", doc)
        self.assertIn("$251", doc)
        self.assertIn("$351", doc)
        self.assertIn("$50", doc)          # ставка в разделе «Труд»
        self.assertNotIn("труд не считается", doc)

    def test_v0_numbers_are_in_docs(self):
        doc = read("docs/design.md")
        mass = v0.rotor_share() * P.BALL_M
        self.assertIn(f"{v0.hold_speed(mass):.2f}", doc)               # 1.53
        self.assertIn(f"{mass:.1f}", doc)                              # 108.8
        self.assertIn(f"{v0.spinup_time(mass):.2f}", doc)              # 0.78
        self.assertIn(f"{v0.patch_ratio(1.0):.2f}", doc)               # 2.19

    def test_cost_bom_sums_to_its_total(self):
        doc = read("docs/cost.md")
        for head, total in (("## BOM Ø68 (основной, пирамида, 2-DOF шарнир)", 70),
                            ("## BOM Ø57.15 (второй, пул, одна ось)", 51)):
            block = doc.split(head)[1].split("\n## ")[0]
            amounts = [int(x) for x in re.findall(r"\$(\d+)(?![\d–-])", block)]
            # в блоке итог тоже с $, поэтому сумма строк = 2 × итог
            self.assertEqual(sum(amounts) - total, total, f"{head}: {amounts}")
            self.assertIn(f"**${total}**", block)

    def test_n_ball_totals_are_consistent(self):
        doc = read("docs/cost.md")
        for name in ("1 шар, Ø68", "2 шара, Ø68"):
            pass
        def get(row):
            return int(re.search(re.escape(row) + r" \| \$(\d+) \| \$(\d+)", doc).group(2))
        one, two = get("1 шар, Ø68"), get("2 шара, Ø68")
        self.assertEqual(two, 2 * one)
        one57, two57 = get("1 шар, Ø57.15"), get("2 шара, Ø57.15")
        self.assertEqual(two57, 2 * one57)

    def test_stale_numbers_do_not_come_back(self):
        """Старое число допустимо только там, где текст прямо говорит, что оно было ошибкой."""
        text = "\n".join(read(n) for n in
                         ("README.md", "docs/chain.md", "docs/design.md",
                          "docs/cost.md", "docs/decision.md", "docs/plan.md"))
        history = ("итерации 01", "итерации 02", "итерации 03", "первой редакции",
                   "было", "отозван", "удалён")
        for stale in ("98.5%", "$290", "$1200", "24 проводника", "13.9 мН·м/А",
                      "45.6 мДж", "3.78 В", "0.424 мм", "1.63 м/с", "0.83 с",
                      "1628 мм", "Ø2.7 мм", "4.70 В",
                      # числа итерации 03, которые ревью признало ошибками
                      "65 350", "65350", "0.92 м/с²", "64 мм/м", "82 мм/м"):
            with self.subTest(stale=stale):
                for para in text.split("\n\n"):
                    if stale not in para:
                        continue
                    self.assertTrue(any(word in para for word in history),
                                    f"{stale} в тексте без пометки, что это старая ошибка: {para[:200]}")

    def test_it05_numbers_are_marked_withdrawn(self):
        """Числа прежней сборки живут только с пометкой (находка 4-6 ревью it5).

        Сканер нужен потому, что «поправить текст руками» уже не работало дважды:
        модель считала одно, README публиковал другое. Здесь проверяется пара
        «устаревшее число + пометка в том же абзаце», а не грамотность текста.
        """
        docs = ("README.md", "docs/design.md", "docs/decision.md",
                "docs/plan.md", "docs/chain.md", "docs/cost.md")
        for name in docs:
            for line_no, para, stale in scan_stale(read(name)):
                self.fail(f"{name}:{line_no}: {stale} без пометки, что число "
                          f"отозвано: {para[:160]}")

    def test_stale_scanner_can_fail(self):
        """Сам сканер обязан ловить: без пометки — падение, с пометкой — нет."""
        bad = "Шар переворачивается за 91 мс, тяга 0.57 м/с² на ось.\n"
        hits = list(scan_stale(bad))
        self.assertEqual(len(hits), 2)
        good = ("Шар переворачивается за 91 мс — это старое число другой сборки, "
                "отозвано.\n")
        self.assertEqual(list(scan_stale(good)), [])

    def test_no_active_correction_promise(self):
        text = read("README.md") + read("build/report.txt")
        self.assertNotIn("активной коррекцией", text)
        self.assertNotIn("активная коррекция", text)


class DocNumbersAddressTest(unittest.TestCase):
    """Числа сверяются АДРЕСНО: строка таблицы или пара «подпись = число».

    Ревью it7, находки 5 и 8: 42 проверки `assertIn(value, doc)` искали число во
    всём файле, поэтому подмена одной ячейки (e 0.030 -> 0.038, 0.591 -> 0.691)
    проходила при зелёных тестах. Здесь каждое число привязано к своей подписи,
    а инъекция в тесте доказывает, что подмена ловится.
    """

    def test_readme_table_numbers_match_model(self):
        bad = audit(read("README.md"), readme_checks())
        self.assertEqual(bad, [], "README: " + repr(bad))

    def test_design_table_numbers_match_model(self):
        bad = audit(read("docs/design.md"), design_checks())
        self.assertEqual(bad, [], "design: " + repr(bad))

    def test_status_line_matches_model(self):
        """Строка статуса — первое, что читает человек, и она была не связана ни с чем.

        Ревью it7, находка 5: в README стояли ДВА разных e для одного шара —
        0.038/0.033 в строке «статический баланс» и 0.030/0.029 в тексте, при
        зелёных тестах. Здесь строка статуса сверяется с моделью по числам.
        """
        text = read("README.md")
        lines = [l for l in text.split("\n") if l.startswith("- [x] статический баланс")]
        self.assertEqual(len(lines), 1, "строка статуса о балансе должна быть одна")
        line = lines[0]
        e0 = mass.com_offset_mm(P.PYR68)
        e_load = mass.com_offset_states(P.PYR68)[0][1]
        v0 = mass.v_min_for_e_mm(e0, P.PYR68)
        v_load = mass.v_min_for_e_mm(e_load, P.PYR68)
        for want in (e0, e_load):
            self.assertIn("%.3f" % want, line, line)
        for want in (v0, v_load):
            self.assertIn("%.3f" % want, line, line)
        # и ни одного чужого e в строке статуса
        self.assertEqual([round(v, 3) for _, v in e_claims(line)],
                         [round(e0, 3), round(e_load, 3)])

    def test_no_stale_e_for_the_active_ball(self):
        """0.038 мм — e двухосной сборки; в README его быть не должно вовсе."""
        readme = read("README.md")
        self.assertNotIn("0.038", readme)
        self.assertNotIn("0.033", readme)

    def test_e_claims_are_model_values(self):
        """Любое «e = X мм» вне исторического абзаца обязано быть числом модели."""
        pyr, pool = P.PYR68, P.POOL57
        allowed = set()
        # все действующие артикулы: с итерации 12 их три, и радиальный пишет
        # своё e (0.032 в парковке) в тех же документах
        for s in (pyr, pool, P.PYR68_RADIAL, P.PYR68_SPRING):
            allowed.add(round(mass.com_offset_mm(s), 3))
            allowed.add(round(mass.com_offset_states(s)[0][1], 3))
            for e in mass.com_offset_range_mm(s, 0.1):
                allowed.add(round(e, 3))
            for e in mass.com_offset_range_mm(s, 0.25):
                allowed.add(round(e, 3))
        allowed.add(0.2)          # красная линия, [дано]
        allowed.add(1.33)         # потолок трёхосной схемы, docs/decision.md [выведено]
        for name in ("README.md", "docs/design.md", "docs/decision.md",
                     "docs/prototypes.md"):
            text = read(name)
            for para in text.split("\n\n"):
                low = para.lower()
                if any(word in low for word in MARKERS):
                    continue      # исторический абзац: там числа прежних сборок
                for line_no, value in e_claims(para):
                    with self.subTest(doc=name, value=value):
                        self.assertIn(round(value, 3), allowed,
                                      f"{name}: e = {value} мм вне модели: {para[:160]}")

    def test_readme_names_all_three_tolerances(self):
        """Три допуска (1.38 / 1.1 / 0.11) — три разных вопроса, и все названы.

        Ревью it7, находка 12: печаталось самое широкое число без указания
        критерия. Здесь проверяется, что в README есть и полоса рта, и строгая
        модель «шар в створе», и что они не равны.
        """
        text = read("README.md")
        lo, hi = mass.offset_tolerance_mm(P.PYR68)
        slo, shi = mass.offset_tolerance_mm(P.PYR68, strict_window=True)
        self.assertIn("%.2f, %.2f" % (lo, hi), text)
        self.assertIn("%.2f, %.2f" % (slo, shi), text)
        self.assertIn("1.1 мм", text)          # симуляция по центру цели
        self.assertLess(shi - slo, hi - lo)

    def test_readme_states_dead_zone_from_model(self):
        """Мёртвая зона в README — число модели, а не «одно направление»."""
        text = read("README.md")
        self.assertIn("%.1f°" % mass.dead_zone_deg(P.PYR68), text)
        self.assertIn("%.1f%%" % (mass.pose_coverage(P.PYR68) * 100.0), text)

    def test_single_number_substitution_is_caught(self):
        """ИНЪЕКЦИЯ: подмена ОДНОГО числа в таблице обязана уронить проверку.

        Это и есть доказательство, что проверки адресные. Каждая подмена —
        ровно одна ячейка; всё остальное в файле остаётся верным.
        """
        readme = read("README.md")
        design = read("docs/design.md")
        self.assertEqual(audit(readme, readme_checks()), [])
        self.assertEqual(audit(design, design_checks()), [])
        cases = [
            ("README.md", readme, readme_checks(),
             "| 0.100 мм, U = 28.1 г·мм (весь осевой)", "| 0.108 мм, U = 28.1 г·мм (весь осевой)"),
            ("README.md", readme, readme_checks(),
             "| 0.282 м/с (в том числе без питания)", "| 0.260 м/с (в том числе без питания)"),
            ("README.md", readme, readme_checks(),
             "| 40.8 мм / [39.40, 42.17] мм", "| 41.8 мм / [39.40, 42.17] мм"),
            ("README.md", readme, readme_checks(),
             "| 3.125 м/с (100% тяги", "| 3.225 м/с (100% тяги"),
            ("README.md", readme, readme_checks(),
             "| 57.20 г Pb на r = 27.9 мм", "| 57.20 г Pb на r = 26.9 мм"),
            ("docs/design.md", design, design_checks(),
             "| разгон | 0.585 м/с² | 0.591 м/с² |", "| разгон | 0.585 м/с² | 0.691 м/с² |"),
            ("docs/design.md", design, design_checks(),
             "| e без подвижного груза | 0.100 мм | 0.177 мм |",
             "| e без подвижного груза | 0.108 мм | 0.177 мм |"),
            ("docs/design.md", design, design_checks(),
             "| момент | 8.09 мН·м | 4.03 мН·м |", "| момент | 8.19 мН·м | 4.03 мН·м |"),
        ]
        for name, text, checks, old, new in cases:
            with self.subTest(doc=name, old=old):
                self.assertIn(old, text)
                mutated = text.replace(old, new, 1)
                self.assertNotEqual(mutated, text)
                self.assertTrue(audit(mutated, checks),
                                f"{name}: подмена {old!r} -> {new!r} не поймана")

    def test_audit_catches_missing_row(self):
        """Пропавшая строка таблицы — тоже расхождение, а не «нет числа — нет проверки»."""
        text = read("README.md")
        stripped = "\n".join(l for l in text.split("\n")
                             if not l.startswith("| v_min с текущим грузом"))
        self.assertNotEqual(stripped, text)
        bad = audit(stripped, readme_checks())
        self.assertTrue(any("v_min с текущим грузом" == b[0] for b in bad), bad)


if __name__ == "__main__":
    unittest.main(verbosity=2)
