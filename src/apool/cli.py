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
from . import ball, control, drive, impact, vision, v0


def fmt_row(cols, widths):
    return "  ".join(str(c).rjust(w) for c, w in zip(cols, widths))


def report():
    out = []
    add = out.append

    add(f"APOOL {P.REV} / {P.DATE} — шар с активной коррекцией курса\n")

    add("ГЕОМЕТРИЯ И МАССА")
    add(f"  диаметр {P.BALL_D} мм, масса {P.BALL_M} г, стенка {P.WALL} мм")
    add(f"  полость Ø{2*ball.inner_r()*1000:.2f} мм, {ball.void_volume_cm3():.1f} см3")
    add(f"  I сборки {ball.ball_inertia():.3e} кг·м² = {ball.inertia_ratio()*100:.2f}% "
        f"от сплошного шара")
    add("")
    add(f"  {'№':>3} {'масса, г':>9}  позиция")
    for n, name, m in ball.mass_budget():
        add(f"  {n:>3} {m:>9.2f}  {name}")
    add(f"  {'':>3} {sum(r[2] for r in ball.mass_budget()):>9.2f}  ИТОГО "
        f"(неувязка {ball.closure_error():+.6f} г)")
    add("")

    add("ФИЗИКА ПРИВОДА (что следует из сохранения момента импульса)")
    add(f"  ось маховика Z проходит через пятно контакта: |v пятна| = "
        f"{control.contact_velocity_axis('z')*1000:.2f} мм/с на 1 рад/с -> тяги нет")
    add(f"  ось Y (поперёк кату): |v пятна| = {control.contact_velocity_axis('y')*1000:.1f} мм/с на 1 рад/с")
    add(f"  замкнутый цикл «раскрутка -> сброс»: Δv = {control.cycle_net_delta_v()*1000:.1f} мм/с")
    add(f"  скорость удержания от момента маховика: v = ±L·r/(I+m·r²) = "
        f"±L/{control.effective_arm():.4f} (L = I_м·ω)")
    add(f"  КПД спина в кат I/(I+m·r²) = {control.spin_to_roll():.4f} "
        f"(2/7 = {2/7:.4f} только для сплошного шара)")
    add(f"  режим удержания на {P.OMEGA_CLEAN_RPM} об/мин (поперёк кату): v = "
        f"{control.hold_roll_speed()*1000:+.1f} мм/с (знак против вращения маховика)")
    add(f"  энергия маховика на {P.OMEGA_CLEAN_RPM} об/мин: {control.wheel_energy_j()*1000:.2f} мДж")
    add("")

    add("ПРИВОД")
    add(f"  I маховика {ball.rotor_inertia():.3e} кг·м²")
    add(f"  момент трения о сукно μ·m·g·r = {control.friction_torque()*1000:.2f} мН·м")
    add(f"  порог сцепления μ·g·(I+m·r²)/r = {control.no_slip_torque()*1000:.2f} мН·м")
    add(f"  пиковый момент цепи {P.TAU_DUMP*1000:.0f} мН·м "
        f"(выше порога сцепления в {P.TAU_DUMP/control.no_slip_torque():.1f}x -> срыв)")
    add(f"  раскрутка до {P.OMEGA_CLEAN_RPM} об/мин под порогом сцепления: "
        f"{control.windup_time(P.OMEGA_CLEAN_RPM)*1000:.1f} мс")
    v, x = control.windup_drift(P.OMEGA_CLEAN_RPM)
    add(f"  за эту раскрутку шар уползает: {v*1000:.1f} мм/с, {x*1000:.1f} мм (обратный ход)")
    add("")

    add("КАК ПОЛУЧАЕТСЯ МОМЕНТ (магнитная цепь -> ток -> провод -> сборка)")
    for what, val, why in drive.chain():
        add(f"  {what:<24} {val:<24} {why}")
    add(f"  {'выбор витков:':<24} ток / R фазы / шина")
    for n, i, r, u in drive.table():
        add(f"    {n:>2} витков                {i:>5.1f} А  {r:>5.2f} Ом  {u:>5.2f} В")
    add(f"  максимум шины в таблице {max(r[3] for r in drive.table()):.2f} В "
        f"против сборки {drive.pack_nominal():.1f} В")
    add("")

    add("УДАР (оценка по Герцу, пик силы, не FEM)")
    add(fmt_row(["скорость", "F пик, Н", "пятно Ø", "p0, МПа", "ср. перегр.", "на ротор"], [9, 9, 8, 9, 12, 9]))
    for v_row, f, a, p0, gg, fr in impact.table():
        add(fmt_row([f"{v_row:.0f} м/с", f"{f:.0f}", f"{a:.1f} мм", f"{p0:.0f}",
                     f"{gg:.0f} g", f"{fr:.0f} Н"], [9, 9, 8, 9, 12, 9]))
    add(f"  стенка {P.WALL} мм: на 8 м/с пятно Ø{impact.table()[0][2]:.1f} мм "
        f"сопоставимо со стенкой — полупространства на разбое нет, нужен FEA")
    add("")

    add("КАМЕРА")
    add(f"  {vision.mm_per_px('x'):.3f} мм/px по x, {vision.mm_per_px('y'):.3f} мм/px по y "
        f"(сенсор 16:9, стол 2:1)")
    add(f"  шар {vision.ball_px('x'):.0f} px по x, {vision.ball_px('y'):.0f} px по y")
    add(f"  параллакс при наклоне {P.CAM_TILT_DEG:.0f}°: {vision.parallax_mm():.1f} мм "
        f"({vision.parallax_mm()/P.BALL_D*100:.0f}% диаметра)")
    add(f"  задержка цепочки {vision.latency_ms():.0f} мс = "
        f"{vision.travel_during_latency(1.0)*100:.0f} см хода при 1 м/с")
    add("")

    add("ВЕРСИЯ 0 (прозрачные полулуны, тяжёлый ротор)")
    s = v0.summary()
    add(f"  оболочка {s['shell_g']:.1f} г, на ротор остаётся {s['share']*100:.0f}% "
        f"({s['share']*P.BALL_M:.0f} г)")
    add(f"  режим удержания {v0.RPM_MAX:.0f} об/мин: {s['hold_mms']:.0f} мм/с "
        f"(непрерывно, против вращения ротора)")
    add(f"  выход на него: {v0.spinup_time(s['share']*P.BALL_M):.2f} с, "
        f"{v0.hold_energy_j(s['share']*P.BALL_M)*1000:.0f} мДж в ротор (буксует: τ выше порога)")
    add(f"  потолок ускорения по сцеплению μ·g = {s['a_horiz']:.2f} м/с²")
    add(f"  I/(m·r²) = {v0.inertia_ratio():.2f} против 0.40 у битка, спин меньше на "
        f"{v0.spin_loss()*100:.1f}%")
    add(f"  прогиб оболочки под кием {v0.cue_force():.0f} Н: "
        f"{v0.shell_deflection(v0.cue_force())*1000:.1f} мм против "
        f"{v0.solid_deflection(v0.cue_force())*1000:.2f} мм у сплошного")
    add("")

    add("ВЫВОД")
    add("  На компоновке с осью Z шар не получает тяги: скорость пятна от вращения вокруг")
    add("  этой оси равна нулю, а замкнутый цикл раскрутка->сброс по сохранению момента")
    add("  импульса даёт ноль. Поэтому поправка курса, дальность и само-гашение в основной")
    add("  модели не выводятся и в отчёт не входят. Вариант v0 с осью поперёк кату даёт")
    add("  удержание 1.63 м/с, но это другая конструкция с двумя осями и рулём через english.")
    add("  Альтернативы (горизонтальная ось, перемещаемая масса, тележка, камера-проектор) —")
    add("  docs/decision.md; решение не принято, требуется выбор владельца.")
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
