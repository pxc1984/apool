"""Консольные команды проекта.

    python -m apool report          — все расчёты таблицами
    python -m apool figure <path>   — чертёжный лист в SVG (компоновка)
    python -m apool charts <path>   — лист характеристик в SVG (графики)
    python -m apool pdf <svg> <pdf> — SVG в PDF (нужен cairosvg)

Ничего не считает само: только собирает модули в отчёт, чтобы цифры в
документации и в чертеже брались из одного места.
"""

import sys

from . import params as P
from . import ball, control, impact, vision


def fmt_row(cols, widths):
    return "  ".join(str(c).rjust(w) for c, w in zip(cols, widths))


def report():
    out = []
    add = out.append

    add(f"APOOL {P.REV} / {P.DATE} — шар с активной коррекцией курса\n")

    add("ГЕОМЕТРИЯ И МАССА")
    add(f"  диаметр {P.BALL_D} мм, масса {P.BALL_M} г, стенка {P.WALL} мм")
    add(f"  полость Ø{2*ball.inner_r()*1000:.2f} мм, {ball.void_volume_cm3():.1f} см3")
    add(f"  I сборки {ball.ball_inertia():.3e} кг·м² = {ball.inertia_ratio()*100:.1f}% "
        f"от сплошного шара")
    add("")
    add(f"  {'№':>3} {'масса, г':>9}  позиция")
    for n, name, m in ball.mass_budget():
        add(f"  {n:>3} {m:>9.2f}  {name}")
    add(f"  {'':>3} {sum(r[2] for r in ball.mass_budget()):>9.2f}  ИТОГО "
        f"(неувязка {ball.closure_error():+.6f} г)")
    add("")

    add("ВОЗМОЖНОСТИ (боковая поправка на остатке пути %.1f м при %.1f м/с)"
        % (P.TARGET_SPAN_M, P.NOMINAL_ROLL))
    add(fmt_row(["поправка", "Δv⊥, м/с", "ΔL, кг·м²/с", "маховик", "импульс"],
                [9, 9, 12, 11, 9]))
    for cm, dv, l, rpm, tms in control.lateral_table():
        add(fmt_row([f"{cm:.0f} см", f"{dv:.3f}", f"{l:.2e}", f"{rpm:.0f} об/мин",
                     f"{tms:.1f} мс"], [9, 9, 12, 11, 9]))
    add(f"  предел чистого режима: Δv {control.max_delta_v():.3f} м/с "
        f"({P.OMEGA_CLEAN_RPM} об/мин) -> боковая поправка {control.lateral_capacity()*100:.0f} см")
    add(f"  предел по подшипникам: {P.OMEGA_BURST_RPM} об/мин -> "
        f"Δv {control.max_delta_v(control.omega_burst()):.3f} м/с, но с уводом")
    add(f"  дальность битка при 1 м/с: +{abs(control.range_change(1.0, control.max_delta_v()))*100:.0f} / "
        f"-{abs(control.range_change(1.0, -control.max_delta_v()))*100:.0f} см")
    add(f"  гасит себя полностью при v < {control.stop_speed():.2f} м/с")
    add("")

    add("ПРИВОД")
    add(f"  I маховика {ball.rotor_inertia():.3e} кг·м²")
    add(f"  порог трения сукна {control.friction_torque()*1000:.2f} мН·м")
    add(f"  пиковый момент сброса {P.TAU_DUMP*1000:.0f} мН·м")
    add("")
    add("СДВИГ СО СТОЯНКИ (отдельный трюк: шар трогается с места сам)")
    add(fmt_row(["цель", "v, м/с", "ΔL, кг·м²/с", "маховик", "сброс", "дрейф"],
                [6, 8, 12, 11, 9, 7]))
    for cm, v, l, rpm, tms, drift in control.table():
        add(fmt_row([f"{cm:.0f} см", f"{v:.3f}", f"{l:.2e}", f"{rpm:.0f} об/мин",
                     f"{tms:.1f} мс", f"{drift:.1f}°"], [6, 8, 12, 11, 9, 7]))
    add(f"  раскрутка до 600 об/мин без сдвига шара: {control.windup_time(600)*1000:.0f} мс")
    add(f"  гиро-паразит на пределе чистого режима: "
        f"{35.0*ball.rotor_inertia()*control.omega_clean()*1000:.1f} мН·м "
        f"(порог трения {control.friction_torque()*1000:.1f})")
    add(f"  энергия импульса на 3 см: {control.pulse_energy_j(0.03)*1000:.2f} мДж")
    add("")

    add("УДАР")
    add(fmt_row(["скорость", "F, Н", "пятно", "p0, МПа", "перегрузка", "на ротор"],
                [9, 7, 8, 9, 11, 9]))
    for v, f, a, p0, gg, fr in impact.table():
        add(fmt_row([f"{v:.0f} м/с", f"{f:.0f}", f"{a:.1f} мм", f"{p0:.0f}",
                     f"{gg:.0f} g", f"{fr:.0f} Н"], [9, 7, 8, 9, 11, 9]))
    add(f"  стенка {P.WALL} мм: пятно контакта меньше стенки — под ним работает "
        f"полупространство материала")
    add("")

    add("КАМЕРА")
    add(f"  {vision.mm_per_px():.2f} мм/пиксель, шар {vision.ball_px():.0f} px")
    add(f"  параллакс при наклоне {P.CAM_TILT_DEG:.0f}°: {vision.parallax_mm():.1f} мм "
        f"({vision.parallax_mm()/P.BALL_D*100:.0f}% диаметра шара)")
    add(f"  задержка цепочки {vision.latency_ms():.0f} мс = "
        f"{vision.travel_during_latency(1.0)*100:.0f} см хода при 1 м/с")
    add("")
    add("ВЫВОД: управление возможно только моментом (спин -> кат через трение), "
        "бюджет коррекции 2..5 см закрывает ошибку прицела.")
    return "\n".join(out)


def seal_pdf(src, dst):
    """SVG -> PDF с погашенной датой сборки.

    Иначе PDF меняется от прогона к прогону и `make verify` теряет смысл:
    сверять надо геометрию, а не время компиляции.
    """
    import re

    import cairosvg

    raw = cairosvg.svg2pdf(url=src)
    stamp = (P.DATE.replace("-", "") + "120000Z").encode()
    raw = re.sub(rb"/CreationDate \(D:\d{14}Z\)", b"/CreationDate (D:" + stamp + b")", raw)
    with open(dst, "wb") as f:
        f.write(raw)


def main(argv):
    if not argv:
        print(__doc__)
        return 1
    cmd, rest = argv[0], argv[1:]
    if cmd == "report":
        print(report())
        return 0
    if cmd == "figure":
        from . import draw
        path = rest[0] if rest else "fig/apool-layout.svg"
        draw.write(path)
        print(f"SVG: {path}")
        return 0
    if cmd == "charts":
        from . import sheet2
        path = rest[0] if rest else "fig/apool-charts.svg"
        sheet2.write(path)
        print(f"SVG: {path}")
        return 0
    if cmd == "pdf":
        src, dst = rest[0], rest[1]
        seal_pdf(src, dst)
        print(f"PDF: {dst}")
        return 0
    print(f"неизвестная команда: {cmd}", file=sys.stderr)
    return 2


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
