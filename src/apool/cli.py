"""Консольные команды проекта.

    python -m apool report          — все расчёты таблицами
    python -m apool figure <path>   — чертёжный лист в SVG (компоновка)
    python -m apool charts <path>   — листы характеристик в SVG (графики, версия 0)
    python -m apool pdf <svg> <pdf> — SVG в PDF (нужен cairosvg)

Ничего не считает само: только собирает модули в отчёт, чтобы цифры в
документации и в чертеже брались из одного места.
"""

import sys

from . import params as P
from . import ball, control, drive, impact, vision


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

    add("ВОЗМОЖНОСТИ — замкнутая форма, не таблица пропорций")
    add(f"  управление моментом: Δv = ΔL/(1.4·m·r), КПД спина в кат {control.spin_to_roll():.4f} = 2/7")
    add(f"  предел сцепления: Δv = μ·g·r/(1.4·v) = {control.clean_authority(1.0)*1000:.1f} мм/с при 1 м/с")
    add(f"  поправка курса: d = s·Δv/v = s·μ·g·r/(1.4·v²) — падает как квадрат скорости")
    add(fmt_row(["кат", "Δv, мм/с", "поправка", "сдвиг дальн."], [7, 10, 12, 12]))
    for v, dv, d, ds in control.envelope():
        add(fmt_row([f"{v:.2f}", f"{dv*1000:>8.1f}", f"{d*100:>9.1f} см", f"{ds*100:>9.0f} см"],
                    [7, 10, 12, 12]))
    add(f"  остаток пути {P.TARGET_SPAN_M:.1f} м; за один сброс маховик даёт "
        f"{control.max_delta_v()*1000:.1f} мм/с")
    add(f"  гасит себя полностью только при v < {control.stop_speed()*1000:.0f} мм/с")
    add("")

    add("ПРИВОД")
    add(f"  I маховика {ball.rotor_inertia():.3e} кг·м²")
    add(f"  порог трения сукна {control.friction_torque()*1000:.2f} мН·м")
    add(f"  пиковый момент сброса {P.TAU_DUMP*1000:.0f} мН·м")
    add("")
    add("СДВИГ СО СТОЯНКИ (сколько надо оборотов, чтобы стронуть шар с места)")
    add(fmt_row(["цель", "v, м/с", "ΔL, кг·м²/с", "маховик", "режим", "сброс"],
                [6, 8, 12, 11, 9, 8]))
    for mm, v, l, rpm, tms, drift in control.table():
        regime = "чисто" if rpm <= P.OMEGA_CLEAN_RPM else (
            "гуляет" if rpm <= P.OMEGA_BURST_RPM else "нет")
        add(fmt_row([f"{mm:.0f} мм", f"{v:.3f}", f"{l:.2e}", f"{rpm:.0f} об/мин",
                     regime, f"{tms:.1f} мс"], [6, 8, 12, 11, 9, 8]))
    add(f"  раскрутка до {P.OMEGA_CLEAN_RPM} об/мин без сдвига шара: "
        f"{control.windup_time(P.OMEGA_CLEAN_RPM)*1000:.0f} мс")
    add(f"  гиро-паразит на пределе чистого режима: "
        f"{35.0*ball.rotor_inertia()*control.omega_clean()*1000:.1f} мН·м "
        f"(порог трения {control.friction_torque()*1000:.1f})")
    add(f"  энергия импульса на 3 см: {control.pulse_energy_j(0.03)*1000:.2f} мДж")
    add("")

    add("КАК ПОЛУЧАЕТСЯ МОМЕНТ (магнитная цепь -> ток -> провод -> сборка)")
    for what, val, why in drive.chain():
        add(f"  {what:<24} {val:<22} {why}")
    add(f"  {'выбор витков:':<24} ток / R фазы / шина")
    for n, i, r, u in drive.table():
        add(f"    {n:>2} витков                {i:>5.1f} А  {r:>5.2f} Ом  {u:>5.2f} В")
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
    add(f"ВЫВОД: управление только моментом (спин -> кат через трение). На 1 м/с шар "
        f"снимает {control.lateral_capacity(1.0)*100:.0f} см промаха за метровый остаток — "
        f"это ошибка прицела 1°, и на медленном кате 0.5 м/с уже "
        f"{control.lateral_capacity(0.5)*100:.0f} см.")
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
        from . import sheet2, sheet3
        path = rest[0] if rest else "fig/apool-charts.svg"
        v0_path = path.replace("charts", "v0") if "charts" in path else "fig/apool-v0.svg"
        sheet2.write(path)
        sheet3.write(v0_path)
        print(f"SVG: {path}")
        print(f"SVG: {v0_path}")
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
