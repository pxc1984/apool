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
        checks = {
            readme: [
                f"{mass.max_offset_mm():.1f} мм",                       # 10.0
                f"{mass.torque_nm()*1000:.2f} мН·м",                    # 3.94
                f"{mass.accel_mps2():.2f} м/с²",                        # 0.57
                f"{mass.inertia_ratio('iso'):.3f}",                     # 0.418
                f"{mass.curvature_m():.2f} м",                          # 1.75
                f"{mass.correction_mm_per_m(1.0):.0f} мм",              # 286
                f"{mass.corrections_per_charge():,.0f}".replace(",", " "),  # 10 769
                f"{mass.v_min_mps():.3f} м/с",                          # 0.013
                f"{mass.com_offset_mm():.3f} мм",                       # 0.006
                f"{mass.standby_hours():.1f} ч",                        # 2.5
                f"{mass.hold_limit_mps():.2f} м/с",                     # 1.33
                f"{mass.motor_rpm(P.MS_BATT_V):.0f}",                   # 561
                f"{mass.energy_per_correction_j()*1000:.0f} мДж",       # 124
                f"{mass.pendulum_omega_rad_s():.1f} рад/с",             # 27.5
                f"{mass.load_mass_g()*mass.max_offset_mm()/P.BALL_M:.2f} мм",  # 2.36
                "$51",
            ],
            design: [
                f"{mass.energy_per_correction_j()*1000:.0f} мДж",
                f"{mass.unbalance_gmm():.1f} г·мм",                     # 5.5
                f"{mass.slip_ceiling():.2f} м/с²",                      # 1.96
                f"{mass.flip_kinematics()[0]*1000:.0f} мс",             # 91
                f"{mass.motor_stall_current_a():.2f} А",                # 0.78
                f"{mass.motor_r_ohm():.2f} Ом",                         # 7.65
                f"{mass.trim_mass_g():.2f}",                            # 0.23
                f"{mass.closure_error():+.2f}".replace("-", "−"),       # +0.02
                f"{mass.load_envelope_mm():.2f}",                       # 21.87
                "перпендикулярна оси",                                  # геометрия диска
                "180°",
                f"{mass.pendulum_omega_rad_s():.1f} рад/с",             # 27.5
                f"{mass.hang_free_speed_mps():.2f} м/с",                # 0.79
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
        # только блок BOM: до следующего заголовок второго уровня (там уже труд и история)
        block = doc.split("## BOM на один шар")[1].split("\n## ")[0]
        amounts = [int(x) for x in re.findall(r"\$(\d+)(?![\d–-])", block)]
        # в блоке итог тоже с $, поэтому сумма строк = итог - он же
        total = max(amounts)
        self.assertEqual(sum(amounts) - total, total)
        self.assertIn(f"**${total}**", block)

    def test_n_ball_totals_are_consistent(self):
        doc = read("docs/cost.md")
        one = int(re.search(r"1 шар, вариант 4\.1 \| \$(\d+)", doc).group(1))
        two = int(re.search(r"2 шара, вариант 4\.1 \| \$(\d+)", doc).group(1))
        three = int(re.search(r"3 шара, вариант 4\.1 \| \$(\d+)", doc).group(1))
        self.assertEqual(two, 2 * one)
        self.assertEqual(three, 3 * one)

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

    def test_no_active_correction_promise(self):
        text = read("README.md") + read("build/report.txt")
        self.assertNotIn("активной коррекцией", text)
        self.assertNotIn("активная коррекция", text)


if __name__ == "__main__":
    unittest.main(verbosity=2)
