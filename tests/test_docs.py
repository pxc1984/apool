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
        dmax = mass.max_offset_mm()
        checks = {
            readme: [
                f"{dmax:.1f} мм",
                f"{mass.torque_nm()*1000:.2f} мН·м",
                f"{mass.accel_mps2():.2f} м/с²",
                f"{mass.inertia_ratio(axis='iso'):.3f}",
                f"{mass.inertia_ratio(d_mm=dmax, axis='perp'):.3f}",
                f"{mass.correction_mm_per_m(1.0):.0f}",
                f"{mass.correction_mm_per_m(1.0, axis_factor=0.5):.0f}",
                f"{mass.correction_mm_per_m(1.0, axis_factor=3.141592653589793/4):.0f}",
                f"{mass.corrections_per_charge():,.0f}".replace(",", " "),
                "$60",
            ],
            design: [
                f"{mass.energy_per_correction_j()*1000:.0f} мДж",
                f"{mass.residual_limit_d_mm():.2f} мм",
                f"{mass.slip_ceiling():.2f} м/с²",
                f"{mass.geometry_table()[-1]['a_real']:.2f} м/с²",
            ],
        }
        for doc, values in checks.items():
            for value in values:
                with self.subTest(value=value):
                    self.assertIn(value, doc)

    def test_v0_numbers_are_in_docs(self):
        doc = read("docs/design.md")
        mass = v0.rotor_share() * P.BALL_M
        self.assertIn(f"{v0.hold_speed(mass):.2f}", doc)               # 1.53
        self.assertIn(f"{mass:.1f}", doc)                              # 108.8
        self.assertIn(f"{v0.spinup_time(mass):.2f}", doc)              # 0.78
        self.assertIn(f"{v0.patch_ratio(1.0):.2f}", doc)               # 2.19

    def test_cost_bom_sums_to_its_total(self):
        doc = read("docs/cost.md")
        block = doc.split("## BOM на один шар")[1].split("## Что выброшено")[0]
        amounts = [int(x) for x in re.findall(r"\$(\d+)(?![\d–-])", block)]
        # в блоке итог тоже с $, поэтому сумма строк = итог - он же
        total = max(amounts)
        self.assertEqual(sum(amounts) - total, total)
        self.assertIn(f"**${total}**", block)

    def test_n_ball_totals_are_consistent(self):
        doc = read("docs/cost.md")
        one = int(re.search(r"1 шар, вариант 4 \| \$(\d+)", doc).group(1))
        two = int(re.search(r"2 шара, вариант 4 \| \$(\d+)", doc).group(1))
        three = int(re.search(r"3 шара, вариант 4 \| \$(\d+)", doc).group(1))
        self.assertEqual(two, 2 * one)
        self.assertEqual(three, 3 * one)

    def test_stale_numbers_do_not_come_back(self):
        """Старое число допустимо только там, где текст прямо говорит, что оно было ошибкой."""
        text = "\n".join(read(n) for n in
                         ("README.md", "docs/chain.md", "docs/design.md",
                          "docs/cost.md", "docs/decision.md", "docs/plan.md"))
        history = ("итерации 01", "первой редакции", "было", "отозван", "удалён")
        for stale in ("98.5%", "$290", "$1200", "24 проводника", "13.9 мН·м/А",
                      "45.6 мДж", "3.78 В", "0.424 мм", "1.63 м/с", "0.83 с",
                      "1628 мм", "Ø2.7 мм", "4.70 В"):
            with self.subTest(stale=stale):
                for para in text.split("\n\n"):
                    if stale not in para:
                        continue
                    self.assertTrue(any(word in para for word in history),
                                    f"{stale} в тексте без пометки, что это старая ошибка: {para[:200]}")

    def test_no_active_correction_promise(self):
        text = read("README.md") + read("build/report.txt")
        self.assertNotIn("активной коррекцией", text)
        self.assertNotIn("активная коррекция", text)


if __name__ == "__main__":
    unittest.main(verbosity=2)
