"""Консольные команды проекта.

    python -m apool report          — все расчёты таблицами
    python -m apool figure <path>   — чертёжный лист в SVG (компоновка)
    python -m apool charts <path>   — листы характеристик в SVG (графики, версия 0)
    python -m apool pdf <svg> <pdf> — SVG в PDF (нужен cairosvg)

Ничего не считает само: только собирает модули в отчёт, чтобы цифры в
документации и в чертеже брались из одного места.
"""

import math
import sys

from . import params as P
from . import ball, control, drive, impact, mass, vision, v0


def fmt_row(cols, widths):
    return "  ".join(str(c).rjust(w) for c, w in zip(cols, widths))


def report():
    out = []
    add = out.append

    add(f"APOOL {P.REV} / {P.DATE} — вариант 4: перемещаемая масса внутри шара\n")

    add("ПЕРЕМЕЩАЕМАЯ МАССА (вариант 4, принято 2026-12-26)")
    for k, v in mass.summary():
        add(f"  {k:<26} {v}")
    add("")
    add("  бюджет массы:")
    add(f"  {'№':>3} {'масса, г':>9}  позиция")
    for n, name, g in mass.mass_budget():
        add(f"  {n:>3} {g:>9.3f}  {name}")
    add(f"  {'':>3} {sum(r[2] for r in mass.mass_budget()):>9.3f}  ИТОГО "
        f"(неувязка {mass.closure_error():+.6f} г)")
    add("")
    add("  геометрия хода: заявленный ход 25 мм против того, что влезает в сферу")
    add(f"  {'m, г':>5} {'d_max, мм':>10} {'τ, мН·м':>9} {'a, м/с²':>8} {'доля μ·g':>9}")
    for row in mass.geometry_table():
        add(f"  {row['m_g']:>5.0f} {row['d_max']:>10.2f} "
            f"{row['tau_real_mNm']:>9.2f} {row['a_real']:>8.2f} {row['slip_frac']:>9.2f}")
    add(f"  заявленные 9.81 мН·м и 1.45 м/с²: момент сходится, разгон — только "
        f"при I=0.40·m·r²; честный I даёт {mass.accel_mps2(40.0, 25.0):.2f} м/с², "
        f"а реальный ход {mass.max_offset_mm():.1f} мм даёт {mass.accel_mps2():.2f} м/с²")
    add("")
    add("  механизмы хода (16.1 мм, 90 мс):")
    add(f"  {'механизм':<28} {'об/мин':>7} {'момент':>7} {'масса':>6} {'цена':>5} {'время':>6}")
    for row in mass.mechanism_rows():
        rpm = "-" if row["rpm"] is None else f"{row['rpm']:.0f}"
        tq = "-" if row["torque_mNm"] is None else f"{row['torque_mNm']:.2f}"
        add(f"  {row['name']:<28} {rpm:>7} {tq:>7} {row['mass_g']:>6.1f} "
            f"{row['price']:>5.0f} {row['time_s']*1000:>6.0f}")
    add("")
    add("  ориентация и фаза:")
    add(f"  правка полным ходом: 1.0 м/с — {mass.correction_mm_per_m(1.0):.0f} мм/м, "
        f"0.3 м/с — {mass.correction_mm_per_m(0.3):.0f} мм/м, "
        f"0.1 м/с — {mass.correction_mm_per_m(0.1):.0f} мм/м (ось поперёк кату)")
    add(f"  одна случайная ось даёт в среднем {mass.axis_factor_single():.2f} от этого, "
        f"две ортогональные — {mass.axis_factor_two():.2f}")
    add(f"  фазовая память оси в плоскости кату: "
        f"{mass.phase_factor(0.1):.2f} / {mass.phase_factor(0.3):.2f} / {mass.phase_factor(1.0):.2f} "
        f"на 0.1 / 0.3 / 1.0 м/с")
    add(f"  ошибка фазы от гироскопа: {math.degrees(mass.gyro_phase_error(0.1)):.1f}° … "
        f"{math.degrees(mass.gyro_phase_error(1.0)):.1f}°, цена при правке 5 мм/м — "
        f"{mass.phase_cost_mm_per_m(1.0, 5.0):.3f} мм/м")
    add("")
    add("  контракт битка: I/(m·r²) в покое "
        f"{mass.inertia_ratio(axis='iso'):.3f}, при d_max "
        f"{mass.inertia_ratio(d_mm=mass.max_offset_mm(), axis='perp'):.3f}; "
        f"остаточный вынос {mass.residual_limit_d_mm():.2f} мм, "
        f"биение {mass.bob_mm_per_rev(mass.residual_limit_d_mm()):.2f} мм/об")
    st = mass.stuck_contract()
    add(f"  груз застрял на d_max: разгон {st['accel']:.2f} м/с² "
        f"({st['slip_frac']*100:.0f}% μ·g), ЦМ {st['com_mm']:.1f} мм, "
        f"биение {st['bob_mm']:.1f} мм/об")
    add("")
    add("  энергия: правка туда-обратно "
        f"{mass.energy_per_correction_j()*1000:.0f} мДж, на заряд "
        f"{mass.corrections_per_charge():.0f} правок; возврат в центр "
        f"{mass.return_time_s()*1000:.0f} мс, {mass.return_energy_j()*1000:.0f} мДж; "
        f"ожидание {mass.standby_hours():.0f} ч при {P.MS_STANDBY_MW:.0f} мВт")
    add("")

    add("МАХОВИК (отозвано 2026-12-26, tag flywheel-v0; числа остаются для истории)")

    add("ГЕОМЕТРИЯ И МАССА")
    add(f"  диаметр {P.BALL_D} мм, масса {P.BALL_M} г, стенка {P.WALL} мм")
    add(f"  полость Ø{2*ball.inner_r()*1000:.2f} мм, {ball.void_volume_cm3():.1f} см3")
    add(f"  I качения {ball.ball_inertia():.3e} кг·м² = {ball.inertia_ratio()*100:.2f}% "
        f"от сплошного шара (все 170 г, горизонтальная ось)")
    add(f"  I вокруг Z {ball.ball_inertia_z():.3e} кг·м² = {ball.inertia_ratio_z()*100:.2f}% "
        f"(ось маховика и закрутки)")
    add("")
    add(f"  {'№':>3} {'масса, г':>9}  позиция")
    for n, name, m in ball.mass_budget():
        add(f"  {n:>3} {m:>9.2f}  {name}")
    add(f"  {'':>3} {sum(r[2] for r in ball.mass_budget()):>9.2f}  ИТОГО "
        f"(неувязка {ball.closure_error():+.6f} г)")
    add("")

    add("ФИЗИКА ПРИВОДА (что следует из сохранения момента импульса)")
    add(f"  ось маховика Z статически проходит через пятно контакта: |v пятна| = "
        f"{control.contact_velocity_axis('z')*1000:.2f} мм/с на 1 рад/с -> статической тяги нет")
    add(f"  ось Y (поперёк кату): |v пятна| = {control.contact_velocity_axis('y')*1000:.1f} мм/с на 1 рад/с")
    add(f"  замкнутый цикл «раскрутка -> сброс»: Δv = {control.cycle_net_delta_v()*1000:.2e} мм/с "
        f"(сумма импульсов; за цикл маховик возвращается к тем же оборотам)")
    add(f"  гиромомент при кате: τ = (v/R)·I_м·ω_м; на 1.0 м/с "
        f"{control.gyro_torque(1.0)*1000:.2f} мН·м = {control.gyro_slip_fraction(1.0)*100:.1f}% μmg. "
        f"Предел чистого качения {control.gyro_clean_limit():.2f} м/с")
    add(f"  на скорости удержания ({abs(control.hold_roll_speed())*1000:.1f} мм/с) гиромомент "
        f"{control.gyro_torque(abs(control.hold_roll_speed()))*1000:.2f} мН·м = "
        f"{control.gyro_slip_fraction(abs(control.hold_roll_speed()))*100:.1f}% μmg")
    add(f"  скорость удержания от момента маховика: v = ±L·r/(I+m·r²) = "
        f"±L/{control.effective_arm():.4f} (L = I_м·ω)")
    add(f"  КПД спина в кат I/(I+m·r²) = {control.spin_to_roll():.4f} "
        f"(2/7 = {2/7:.4f} только для сплошного шара)")
    add(f"  режим удержания на {P.OMEGA_CLEAN_RPM} об/мин (ось Y, поперёк кату): v = "
        f"{control.hold_roll_speed()*1000:+.1f} мм/с (знак против вращения маховика)")
    add(f"  энергия маховика на {P.OMEGA_CLEAN_RPM} об/мин: {control.wheel_energy_j()*1000:.2f} мДж")
    add("")

    add("ПРИВОД")
    add(f"  I маховика {ball.rotor_inertia():.3e} кг·м²")
    add(f"  момент трения о сукно μ·m·g·r = {control.friction_torque()*1000:.2f} мН·м")
    add(f"  порог сцепления μ·g·(I+m·r²)/r = {control.no_slip_torque()*1000:.2f} мН·м")
    add(f"  пиковый момент цепи (требование) {P.TAU_DUMP*1000:.0f} мН·м "
        f"(выше порога сцепления в {P.TAU_DUMP/control.no_slip_torque():.1f}x -> срыв)")
    add(f"  раскрутка до {P.OMEGA_CLEAN_RPM} об/мин под порогом сцепления: "
        f"{control.windup_time(P.OMEGA_CLEAN_RPM)*1000:.1f} мс")
    v, x = control.windup_drift(P.OMEGA_CLEAN_RPM, axis="y")
    add(f"  за эту раскрутку шар на оси Y уползает: {v*1000:+.1f} мм/с, {x*1000:+.3f} мм "
        f"(против вращения ротора)")
    vz, xz = control.windup_drift(P.OMEGA_CLEAN_RPM, axis="z")
    add(f"  на оси Z тот же момент: сдвиг {vz*1000:.1f} мм/с, {xz*1000:.1f} мм, "
        f"рыскание {control.windup_yaw_rate(P.OMEGA_CLEAN_RPM):.1f} рад/с на месте")
    add("")

    add("КАК ПОЛУЧАЕТСЯ МОМЕНТ (магнитная цепь -> ток -> провод -> сборка)")
    for what, val, why in drive.chain():
        add(f"  {what:<24} {val:<24} {why}")
    add(f"  {'выбор витков:':<24} ток / R фазы / шина / C-rate")
    for n, i, r, u in drive.table():
        add(f"    {n:>2} витков                {i:>5.1f} А  {r:>5.2f} Ом  {u:>5.2f} В  "
            f"{drive.c_rate(n):>5.0f}C")
    add(f"  максимум шины в таблице {max(r[3] for r in drive.table()):.2f} В "
        f"против сборки {drive.pack_nominal():.1f} В")
    add(f"  предел пакета {P.CELL_AH*1000:.0f} мА·ч по {P.CELL_PULSE_C:.0f}C: "
        f"{drive.cell_current_limit():.2f} А -> момент не больше "
        f"{drive.torque_cap_for_pack()*1000:.1f} мН·м при {P.COIL_TURNS} витках")
    fs = drive.feasibility()
    add(f"  требование {P.TAU_DUMP*1000:.0f} мН·м: {'проходит' if fs['feasible'] else 'НЕ обеспечено'} — "
        + ("; ".join(fs['reasons']) if fs['reasons'] else "ток и шина в норме"))
    fs40 = drive.feasibility(40)
    add(f"  рабочая точка только одна: 40 витков — {fs40['current']:.2f} А = {fs40['c_rate']:.0f}C, "
        f"{fs40['copper_g']:.1f} г меди, {fs40['bus']:.2f} В; балласта в ступице остаётся "
        f"{fs40['hub_ballast_g']:.1f} г")
    add(f"  и это не закрытие: {fs40['notes'][0]}")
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
        f"({s['share']*P.BALL_M:.1f} г)")
    add(f"  режим удержания {v0.RPM_MAX:.0f} об/мин: {s['hold_mms']:.0f} мм/с "
        f"(непрерывно, против вращения ротора; I свой, {v0.ball_inertia_v0():.3e} кг·м²)")
    add(f"  выход на него: {v0.spinup_time(s['share']*P.BALL_M):.2f} с, "
        f"{v0.hold_energy_j(s['share']*P.BALL_M)*1000:.0f} мДж в ротор (буксует: τ выше порога)")
    add(f"  потолок ускорения по сцеплению μ·g = {s['a_horiz']:.2f} м/с²")
    add(f"  I/(m·r²) = {v0.inertia_ratio():.3f} против 0.40 у битка, спин меньше на "
        f"{v0.spin_loss()*100:.1f}%")
    add(f"  руль закруткой: {s['steer_tau']:.2f} мН·м на 0.35 м, жизнь {s['steer_life']:.2f} с")
    add(f"  прогиб оболочки под кием {v0.cue_force():.0f} Н: "
        f"{v0.shell_deflection(v0.cue_force())*1000:.1f} мм против "
        f"{v0.solid_deflection(v0.cue_force())*1000:.2f} мм у сплошного")
    add("")

    add("ВЫВОД ПО МАХОВИКУ (отозвано 2026-12-26, tag flywheel-v0)")
    add("  Статически на оси Z шар тяги не получает: скорость пятна от вращения вокруг")
    add("  оси, проходящей через пятно, равна нулю, а замкнутый цикл раскрутка->сброс")
    add("  даёт ноль. Но при кате ось наклоняется, и гиромомент даёт поперечную силу:")
    add(f"  на 1 м/с это {control.gyro_torque(1.0)*1000:.1f} мН·м, {control.gyro_slip_fraction(1.0)*100:.0f}% сцепления;")
    add(f"  предел чистого качения {control.gyro_clean_limit():.2f} м/с. Это история:")
    add("  числа оставлены, чтобы старый тег оставался воспроизводимым.")
    add("")
    add("ВЫВОД ПО ВАРИАНТУ 4")
    add("  Груз 40 г на рейке: ход 16.1 мм (в 25 мм не влезает), момент 6.31 мН·м,")
    add(f"  разгон {mass.accel_mps2():.2f} м/с² = {mass.slip_fraction()*100:.0f}% μ·g; сцепление не предел.")
    add(f"  Полный ход даёт {mass.stroke_impulse()*1000:.0f} мм/с поперечной скорости, то есть")
    add(f"  {mass.correction_mm_per_m(1.0):.0f} мм/м на 1 м/с, "
        f"{mass.correction_mm_per_m(0.3):.0f} мм/м на 0.3 м/с, "
        f"{mass.correction_mm_per_m(0.1):.0f} мм/м на 0.1 м/с.")
    add(f"  Одна ось в среднем даёт половину ({mass.correction_mm_per_m(1.0, axis_factor=0.5):.0f} мм/м),")
    add("  а в положении «ось вдоль пути» — ноль. Две оси дают π/4 и не имеют нуля;")
    add("  это +$20, и без второй оси направление правки не произвольно.")
    add("  Смета $60 против $214: десятки долларов, но не $21. Решение — docs/decision.md.")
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
        from . import sheet2, sheet3, sheet4
        path = rest[0] if rest else "fig/apool-charts.svg"
        v0_path = path.replace("charts", "v0") if "charts" in path else "fig/apool-v0.svg"
        mass_path = path.replace("charts", "mass") if "charts" in path else "fig/apool-mass.svg"
        sheet2.write(path)
        sheet3.write(v0_path)
        sheet4.write(mass_path)
        print(f"SVG: {path}")
        print(f"SVG: {v0_path}")
        print(f"SVG: {mass_path}")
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
