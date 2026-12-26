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

    add(f"APOOL {P.REV} / {P.DATE} — вариант 4.1: груз на диске внутри шара\n")

    add("ГРУЗ НА ДИСКЕ (вариант 4.1, принято 2026-12-26, итерация 04)")
    for k, v in mass.summary():
        add(f"  {k:<26} {v}")
    add("")
    add("  бюджет массы (сверху вниз, балласт — вход, а не остаток):")
    add(f"  {'№':>3} {'масса, г':>9}  позиция")
    for n, name, g in mass.mass_budget():
        add(f"  {n:>3} {g:>9.3f}  {name}")
    add(f"  {'':>3} {sum(r[2] for r in mass.mass_budget()):>9.3f}  СУММА ДЕТАЛЕЙ")
    add(f"  {'':>3} {P.BALL_M:>9.3f}  цель; неувязка {mass.closure_error():+.3f} г "
        f"(подгоняется шайбами на весах)")
    add("")
    add("  груз и полость:")
    add(f"  сектор r {P.MS_LOAD_R1_MM:.0f}..{P.MS_LOAD_R2_MM:.1f} мм, "
        f"{P.MS_LOAD_ANGLE_DEG:.1f}°, {P.MS_LOAD_T_MM:.0f} мм по оси: "
        f"масса {mass.load_mass_g():.2f} г, площадь {mass.load_area_mm2():.0f} мм²")
    add(f"  вынос ЦМ {mass.max_offset_mm():.2f} мм, габарит в сфере "
        f"{mass.load_envelope_mm():.2f} мм против R_in {mass.inner_r_mm():.2f} мм")
    add(f"  I осях: оси диска {mass.load_inertia()[0]:.2e}, оси качения "
        f"{mass.load_inertia()[1]:.2e} кг·м²")
    add("")
    add("  механизм: диск 4.1 против рейки 4.0 (рейка — история):")
    add(f"  {'механизм':<24} {'тяга, м/с²':>10} {'масса, г':>8} {'цена':>5} "
        f"{'время':>6}  направление")
    for row in mass.mechanism_rows():
        add(f"  {row['name']:<24} {row['accel_mps2']:>10.2f} {row['mass_g']:>8.1f} "
            f"{row['price']:>5.0f} {row['time_s']*1000:>6.0f}  {row['directions']}")
    better = mass.mechanism_better()
    add(f"  диск лучше по направлению, на {better['mass_delta_g']:+.1f} г и "
        f"{better['price_delta']:+.0f}$; пиковая тяга — {better['accel_ratio']:.2f} "
        f"от рейки ({better['accel_ratio']-1:+.0%})")
    add(f"  рейка: радиальный стек {mass.rack_radial_stack_mm():.1f} мм при "
        f"R_in {mass.inner_r_mm():.2f} мм, ход падает до {P.MS_RACK_STROKE_MM:.2f} мм")
    add("")
    add("  мотор: одна паспортная строка (6 В, 1000 об/мин, 0.10 А, 39.2 мН·м)")
    add(f"  K = {mass.motor_k():.4f} Н·м/А, R = {mass.motor_r_ohm():.2f} Ом, "
        f"ток stall {mass.motor_stall_current_a():.2f} А [выведено]")
    add(f"  на шине {P.MS_BATT_V:.1f} В: {mass.motor_rpm(P.MS_BATT_V):.0f} холостых "
        f"об/мин против нужных {mass.required_rpm():.0f} "
        f"({mass.motor_rpm(P.MS_BATT_V)/mass.required_rpm()-1:+.0%})")
    t_flip, w_max, e_flip = mass.flip_kinematics(P.MS_BATT_V)
    add(f"  переворот выноса 180°: {t_flip*1000:.0f} мс, ω_max {w_max:.0f} рад/с, "
        f"{e_flip*1000:.0f} мДж; правка 90°+90° — "
        f"{mass.energy_per_correction_j()*1000:.0f} мДж")
    add(f"  продольная тяга держится до {mass.hold_limit_mps():.2f} м/с; на 1 м/с "
        f"ток удержания {mass.hold_current_a(1.0)*1000:.0f} мА")
    add("")
    add("  статический баланс:")
    add(f"  {'узел':<32} {'г':>5} {'r, мм':>6} {'азимут':>7} {'момент, г·мм':>13}")
    for name, m_g, r_mm, az, _ in P.MS_PARTS:
        add(f"  {name:<32} {m_g:>5.1f} {r_mm:>6.1f} {az:>7.0f} "
            f"{m_g*r_mm:>13.1f}")
    add(f"  несбалансированный момент {mass.unbalance_gmm():.1f} г·мм -> "
        f"e {mass.unbalance_gmm()/P.BALL_M:.3f} мм; мотор на оси в баланс не входит")
    add(f"  подгонка: {mass.trim_mass_g():.2f} г на азимут "
        f"{mass.unbalance_azimuth_deg():.0f}° из балласта {mass.ballast_g():.1f} г")
    add(f"  остаток после подгонки e = {mass.com_offset_mm():.3f} мм, барьер "
        f"{mass.barrier_j()*1000:.2f} мДж, v_min = {mass.v_min_mps():.3f} м/с")
    add(f"  груз висит: ЦМ ниже центра на {mass.load_mass_g()*mass.max_offset_mm()/P.BALL_M:.2f} мм, "
        f"маятник {mass.pendulum_omega_rad_s():.1f} рад/с, висит сам до "
        f"{mass.hang_free_speed_mps():.2f} м/с; за правку оболочка уходит на то же "
        f"смещение")
    add("")
    add("  энергия и батарея:")
    add(f"  правка (вынос и возврат) {mass.energy_per_correction_j()*1000:.0f} мДж; "
        f"пол по току холостого хода "
        f"{P.MS_BATT_V*P.MS_MOTOR_IDLE_A*2*t_flip*1000:.0f} мДж")
    add(f"  правок на заряд (только мотор) {mass.corrections_per_charge():.0f}; "
        f"ожидание {mass.standby_hours():.1f} ч при {P.MS_STANDBY_MA:.2f} мА; "
        f"игра при 1 правке/с {mass.play_hours(1.0):.2f} ч "
        f"({mass.corrections_in_play(1.0):.0f} правок)")
    add(f"  хранение в light sleep ({P.MS_LIGHTSLEEP_MA:.2f} мА): "
        f"{mass.light_sleep_hours():.0f} ч")
    add("")
    add("  I/(m·r²) по узлам:")
    for name, m_kg, c in mass.inertia_parts():
        add(f"    {name:<32} {m_kg*1000:>6.2f} г × {c:.3f}")
    add(f"    итого {mass.inertia_ratio('iso'):.3f} — не 0.400: подгонки нет, "
        f"оболочка 4 мм даёт 0.582")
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
    add("ВЫВОД ПО ВАРИАНТУ 4.1")
    add("  Груз 40 г на диске: вынос 10.0 мм, момент 3.94 мН·м, разгон "
        f"{mass.accel_mps2():.2f} м/с² = {mass.slip_fraction()*100:.0f}% μ·g")
    add("  в ЛЮБОМ азимуте и с любым знаком — это и есть управление направлением.")
    add(f"  Кривизна на 1 м/с: радиус {mass.curvature_m():.2f} м, смещение "
        f"{mass.correction_mm_per_m(1.0):.0f} мм на метр пути; на 0.3 м/с — "
        f"{mass.curvature_m(v=0.3):.2f} м.")
    add(f"  Ниже v_min = {mass.v_min_mps():.3f} м/с шар может встать тяжёлой "
        f"стороной: e = {mass.com_offset_mm():.3f} мм после подгонки.")
    add(f"  Батарея: {mass.standby_hours():.1f} ч ожидания или "
        f"{mass.play_hours(1.0):.2f} ч игры с правкой раз в секунду; "
        f"{mass.corrections_per_charge():.0f} правок по мотору.")
    add("  Рейка 4.0 оставлена историей: она давала 0.87 м/с² на одной прямой и")
    add("  ноль в 30% ориентаций. Решение — docs/decision.md §1a.")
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
