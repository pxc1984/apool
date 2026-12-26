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
    (re.compile(r"0\.006(?!\d)\s*мм"), "0.006 мм"),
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

    def test_mass_numbers_are_in_readme_and_design(self):
        readme = read("README.md")
        design = read("docs/design.md")
        checks = {
            readme: [
                f"{mass.max_offset_mm():.2f} мм",                       # 12.05
                f"{mass.torque_nm()*1000:.2f} мН·м",                    # 7.68
                f"{mass.accel_mps2():.3f} м/с²",                        # 0.554
                f"{mass.inertia_ratio(axis='iso'):.3f}",                # 0.452
                f"{mass.curvature_m(v=1.0):.2f} м",                     # 1.80
                f"{mass.correction_mm_per_m(v=1.0):.0f} мм",            # 277
                f"{mass.corrections_per_charge():,.0f}".replace(",", " "),  # 10 289
                f"{mass.v_min_for_e_mm(mass.com_offset_states()[0][1]):.3f} м/с",
                f"{mass.com_offset_states()[0][1]:.3f} мм",
                f"{mass.standby_hours():.1f} ч",                        # 4.9
                f"{mass.hold_limit_mps():.2f} м/с",                     # 1.20
                f"{mass.motor_rpm(P.MS_BATT_V):.0f}",                   # 561
                f"{mass.energy_per_correction_j()*1000:.0f} мДж",       # 259
                f"{mass.pendulum_omega_rad_s():.1f} рад/с",             # 25.1
                f"{mass.load_mass_g()*mass.max_offset_mm()/P.ACTIVE.M_g:.2f} мм",  # 2.79
                "$70",
                f"{mass.far_offset_mm(P.PYR68):.1f} мм",                 # 40.8
                f"{mass.speed_ceiling_mps():.3f} м/с",                  # 3.040 — потолок по тяге
            ],
            design: [
                f"{mass.energy_per_correction_j()*1000:.0f} мДж",       # 259
                f"{mass.unbalance_gmm():.1f} г·мм",                     # 8.5
                f"{mass.slip_ceiling():.2f} м/с²",                      # 1.96
                f"{mass.flip_kinematics(v_bus=P.MS_BATT_V, angle_deg=180.0)[0]*1000:.0f} мс",  # 151
                f"{mass.motor_stall_current_a(P.MS_BATT_V):.2f} А",     # 0.48
                f"{mass.motor_r_ohm():.2f} Ом",                         # 7.65
                f"{mass.load_envelope_mm():.2f}",                       # 26.19
                f"{mass.ring_g():.2f}",                                 # 63.82
                f"{mass.ring_r_mm():.1f}",                              # 27.9
                "180°",
                f"{mass.pendulum_omega_rad_s():.1f} рад/с",
                f"{mass.hang_free_speed_mps():.2f} м/с",                # 0.85
                f"e без груза = {mass.com_offset_mm():.3f} мм",         # e = 0.030 мм
                f"e с текущим грузом = {mass.com_offset_states()[0][1]:.3f} мм",  # 2.787
                f"{mass.far_offset_mm(P.PYR68):.1f} мм",
                f"{mass.offset_tolerance_mm(P.PYR68)[0]:.2f}, "
                f"{mass.offset_tolerance_mm(P.PYR68)[1]:.2f}",         # 39.40, 42.17
                f"{mass.speed_ceiling_mps():.3f}",                      # 3.040
            ],
        }
        for doc, values in checks.items():
            for value in values:
                with self.subTest(value=value):
                    self.assertIn(value, doc)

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
        for head, total in (("## BOM Ø68 (основной, пирамида, две оси — отозвано)", 70),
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


if __name__ == "__main__":
    unittest.main(verbosity=2)
