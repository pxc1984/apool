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
from . import ball, control, drive, impact, mass, radial, spring, vision, v0


def fmt_row(cols, widths):
    return "  ".join(str(c).rjust(w) for c, w in zip(cols, widths))


def report():
    out = []
    add = out.append

    add(f"APOOL {P.REV} / {P.DATE} — вариант 4.1: груз на диске, три артикула "
        f"(+ радиальный ход, итерация 12)\n")

    add("АРТИКУЛЫ (R и M — входы модели, итерация 05)")
    add(f"  {'артикул':24} {'Ø, мм':>6} {'M, г':>6} {'осей':>5} {'a на ось':>9} "
        f"{'a сумма':>8} {'I/mr²':>7} {'e без груза':>11} {'v_min без груза':>15}")
    for s in (P.POOL57, P.PYR68, P.PYR68_RADIAL):
        r = mass.article_row(s)
        add(f"  {s.key:24} {r['D']:>6.2f} {r['M']:>6.0f} {r['axes']:>5} "
            f"{r['accel_axis']:>9.3f} {r['accel_sum']:>8.3f} {r['c']:>7.3f} "
            f"{r['e_mm']:>11.3f} {r['v_min']:>15.3f}")
    add("  основной артикул — pyr68 (Ø68, 281 г, ОДНА ось); pool57 — второй.")
    add("  отозванные (числа воспроизводимы, в сборку не идут):")
    for s in P.WITHDRAWN:
        r = mass.article_row(s)
        add(f"  {s.key:24} {r['D']:>6.2f} {r['M']:>6.0f} {r['axes']:>5} "
            f"{r['accel_axis']:>9.3f} {r['accel_sum']:>8.3f} {r['c']:>7.3f} "
            f"{r['e_mm']:>11.3f} {r['v_min']:>15.3f}")
    add("")

    act = P.ACTIVE
    add(f"ГРУЗ НА ДИСКЕ — основной: {act.label}")
    for k, v in mass.summary(act):
        add(f"  {k:<26} {v}")
    add("")
    add("  бюджет массы (сверху вниз, кольцо и шайбы — вход, а не остаток):")
    add(f"  {'№':>3} {'масса, г':>9}  позиция")
    for n, name, g in mass.mass_budget(act):
        add(f"  {n:>3} {g:>9.3f}  {name}")
    add(f"  {'':>3} {sum(r[2] for r in mass.mass_budget(act)):>9.3f}  СУММА ДЕТАЛЕЙ")
    add(f"  {'':>3} {act.M_g:>9.3f}  цель; неувязка {mass.closure_error(act):+.3f} г")
    add("")
    add("  груз и полость:")
    add(f"  сектор r {mass.load_r1_mm(act):.1f}..{mass.load_r2_mm(act):.1f} мм, "
        f"{act.load_angle_deg:.1f}°, t {mass.load_t_mm(act):.2f} мм по оси: "
        f"масса {mass.load_mass_g(act):.2f} г на ось, площадь {mass.load_area_mm2(act):.0f} мм²")
    add(f"  вынос ЦМ {mass.max_offset_mm(act):.2f} мм, габарит в сфере "
        f"{mass.load_envelope_mm(act):.2f} мм против R_in {mass.inner_r_mm(act):.2f} мм")
    add("")
    add("  направления тяги (множество зависит от позы диска):")
    a_ax = mass.accel_axis_mps2(act)
    for delta in (90.0, 45.0, 0.0):
        lo, hi = mass.thrust_envelope(act, delta)
        add(f"    δ={delta:>4.0f}°: min {lo:.3f} .. max {hi:.3f} м/с²")
    add(f"    одноосная сборка в направлении оси диска: "
        f"{mass.min_accel_any_direction(act, 90.0):.3f} м/с² — чтобы дать тягу "
        f"поперёк, вынос сначала переворачивают ({mass.flip_time_s(act)*1000:.0f} мс)")
    add(f"    две оси (артикул отозван) достают до любого направления: "
        f"{'да' if mass.two_axes_cover_plane(P.PYR68_2AX, 90.0) else 'нет'}, "
        f"минимум {mass.min_accel_any_direction(P.PYR68_2AX, 90.0):.3f} м/с² — "
        f"но эта сборка не собирается, см. ГЕОМЕТРИЮ СБОРКИ")
    add("")
    add("  механизм: диск 4.1 против рейки 4.0 (рейка — история):")
    add(f"  {'механизм':<24} {'тяга, м/с²':>10} {'масса, г':>8} {'цена':>5} "
        f"{'время':>6}  направление")
    for row in mass.mechanism_rows(act):
        add(f"  {row['name']:<24} {row['accel_mps2']:>10.2f} {row['mass_g']:>8.1f} "
            f"{row['price']:>5.0f} {row['time_s']*1000:>6.0f}  {row['directions']}")
    add("")
    add("  мотор: одна паспортная строка (6 В), числа — на шине батареи")
    add(f"  K = {mass.motor_k():.4f} Н·м/А, R = {mass.motor_r_ohm():.2f} Ом; "
        f"stall на {P.MS_BATT_V:.1f} В = {mass.motor_stall_current_a(P.MS_BATT_V):.2f} А "
        f"(на 6 В — {mass.motor_stall_current_a(6.0):.2f} А)")
    add(f"  на шине {P.MS_BATT_V:.1f} В: {mass.motor_rpm(P.MS_BATT_V):.0f} холостых "
        f"об/мин против нужных {mass.required_rpm():.0f} "
        f"({mass.motor_rpm(P.MS_BATT_V)/mass.required_rpm()-1:+.0%})")
    t_flip, w_max, w_fin, e_flip = mass.flip_kinematics(act, P.MS_BATT_V, 180.0)
    prof = mass.flip_profile(act, P.MS_BATT_V, 180.0)
    t6 = mass.flip_kinematics(act, 6.0, 180.0)[0]
    add(f"  переворот выноса 180° С ОСТАНОВКОЙ: {t_flip*1000:.0f} мс (гейт "
        f"{mass.flip_gate_ms():.0f} — {'пройден' if t_flip*1000 <= mass.flip_gate_ms() else 'НЕ пройден'}), "
        f"ω_max {w_max:.0f} рад/с, ω в цели {w_fin:.2f}, перелёт {prof['th_fin']-180.0:+.1f}°")
    add(f"  тот же переворот на 6 В (2S): {t6*1000:.0f} мс — "
        f"{'укладывается в гейт' if t6*1000 <= mass.flip_gate_ms() else 'тоже нет'}; "
        f"правка 90°+90° — {mass.energy_per_correction_j(act)*1000:.0f} мДж")
    add(f"  продольная тяга держится до {mass.hold_limit_mps(act):.2f} м/с; на 1 м/с "
        f"ток удержания {mass.hold_current_a(act, 1.0)*1000:.0f} мА")
    add("")
    add("  статический баланс 3D:")
    add(f"  {'узел':<32} {'г':>5} {'x, мм':>6} {'y, мм':>6} {'z, мм':>6} {'Ux':>7} {'Uy':>7} {'Uz':>7}")
    for p in act.parts:
        add(f"  {p.name:<32} {p.m_g:>5.1f} {p.x_mm:>6.1f} {p.y_mm:>6.1f} {p.z_mm:>6.1f} "
            f"{p.m_g*p.x_mm:>7.1f} {p.m_g*p.y_mm:>7.1f} {p.m_g*p.z_mm:>7.1f}")
    ux, uy, uz = mass.residual_unbalance_vector_gmm(act)
    add(f"  |U| до подгонки {mass.unbalance_gmm(act):.1f} г·мм; шайбы "
        f"{mass.trim_g(act):.2f} г гасят плоскость; остаток "
        f"({ux:.1f}, {uy:.1f}, {uz:.1f}) -> e = {mass.com_offset_mm(act):.3f} мм")
    add(f"  барьер {mass.barrier_j(act)*1000:.2f} мДж, v_min = {mass.v_min_mps(act):.3f} м/с "
        f"(e считается из |U|, а не из допуска)")
    add("")
    add("  энергия и батарея:")
    add(f"  батарея {mass.battery_ah(act)*1000:.0f} мА·ч: ожидание "
        f"{mass.standby_hours(act):.1f} ч при {P.MS_STANDBY_MA:.2f} мА; игра при 1 правке/с "
        f"{mass.play_hours(act, 1.0):.2f} ч ({mass.corrections_in_play(act, 1.0):.0f} правок)")
    add(f"  правок на заряд (только мотор) {mass.corrections_per_charge(act):.0f}; "
        f"light sleep {mass.light_sleep_hours(act):.0f} ч")
    add("")
    add("  e С ГРУЗОМ: достижимые состояния по степени свободы груза")
    add(f"  {'состояние':<38} {'e, мм':>7} {'v_min, м/с':>11}")
    for lab, e_mm, v_min in mass.com_offset_states(act):
        add(f"  {lab:<38} {e_mm:>7.3f} {v_min:>11.3f}")
    add(f"  ниже v_min шар не держит линию; выше — катится и вынос оплачивается "
        f"на каждом обороте (ценой {mass.barrier_j(act)*1000:.2f} мДж)")
    e0, e1 = mass.com_offset_range_mm(act, 0.1)
    vm0, vm1 = mass.v_min_range_mps(act, 0.1)
    add(f"  e без груза: {e0:.3f} мм номинал (точная посадка) -> {e1:.3f} мм "
        f"при ошибках посадки груза и кольца по 0.10 мм")
    add(f"  v_min без груза: {vm0:.3f} -> {vm1:.3f} м/с (v_min ~ sqrt(e))")
    add("")
    add("  ПРЕДЕЛ СКОРОСТИ (одно место расчёта: b ≤ 500·a·s²/v²)")
    s_m, b_mm = mass.speed_limit_geometry(act)
    add(f"  s = {s_m*1000:.0f} мм (L/3), b_треб = {b_mm:.1f} мм (2R·y при e=0), "
        f"a = {mass.accel_mps2(act):.3f} м/с²")
    add(f"  потолок по тяге (100% тяги на всём подходе, недостижим) "
        f"{mass.speed_ceiling_mps(act):.3f} м/с")
    add(f"  рабочая оценка по симуляции (·sqrt({mass.SIM_OFFSET_RATIO:.3f})) "
        f"{mass.speed_estimate_mps(act):.3f} м/с")
    add(f"  сверка: при 1.00 м/с смещение за путь {mass.correction_at_speed_mm(act):.0f} мм "
        f"(допуск {b_mm:.1f}); до допуска хватает пути "
        f"{mass.path_to_required_m(act):.2f} м")
    add("  допуск выноса (рот угловой лузы): "
        f"[{mass.offset_tolerance_mm(act)[0]:.2f}, "
        f"{mass.offset_tolerance_mm(act)[1]:.2f}] мм")
    add("")
    add("  ГЕОМЕТРИЯ СБОРКИ (габариты деталей, а не только массы)")
    for s in (P.PYR68, P.PYR68_2AX, P.POOL57, P.PYR68_RADIAL):
        L = mass.layout(s)
        add(f"    {s.key:<12} деталей {len(mass.shapes(s)):>2}, собирается: "
            f"{'да' if L.assembles else 'НЕТ'}  (пересечений разных тел "
            f"{len(L.body_cross)}, внутри тела {len(L.body_inside)}, "
            f"сумма {L.total_cross_mm3():.0f} мм3)")
        for a, b, v in L.body_cross[:4]:
            add(f"       {a} × {b}: {v:.0f} мм3")
        for name, r_, r_in in L.outside_cavity[:2]:
            add(f"       {name} вылезает из полости: {r_:.1f} > {r_in:.1f} мм")
    add("")
    add("  I/(m·r²) по узлам (ось качения):")
    for name, m_kg, c in mass.inertia_parts(act):
        add(f"    {name:<32} {m_kg*1000:>6.2f} г × {c:.3f}")
    add(f"    итого {mass.inertia_ratio(act, 'iso'):.3f} ")
    add("")

    rad = P.PYR68_RADIAL
    add("РАДИАЛЬНЫЙ ХОД ГРУЗА — артикул pyr68_radial (итерация 12)")
    add(f"  груз-ползун Ø{rad.load_d_mm:.1f}×{rad.load_len_mm:.2f} мм на направляющей "
        f"через центр; ход {rad.stroke_mm:.2f} мм; привод: {rad.drive}")
    for k, v in mass.summary(rad):
        add(f"  {k:<26} {v}")
    add("")
    add("  достижимые состояния (все четыре честно, втягивание — есть):")
    add(f"  {'состояние':<38} {'e, мм':>7} {'v_min, м/с':>11}")
    for lab, e_mm, v_min in mass.com_offset_states(rad):
        add(f"  {lab:<38} {e_mm:>7.3f} {v_min:>11.3f}")
    add("")
    add("  мёртвая зона кинематики (перебор 3601 направления, не формула):")
    add(f"  доля тяги = |cos φ|, требуется {mass.thrust_gain_required(rad):.3f} "
        f"(b={mass.far_offset_mm(rad):.1f} мм / {mass.SIM_ALONG_AXIS_MM:.2f} мм)")
    add(f"  мёртвая зона ±{mass.dead_zone_deg(rad):.2f}°, покрытие "
        f"{mass.pose_coverage(rad)*100:.1f}% направлений")
    add(f"  предел скорости: потолок {mass.speed_ceiling_mps(rad):.2f} м/с, "
        f"рабочая оценка {mass.speed_estimate_mps(rad):.2f} м/с")
    add("")
    add("  привод: кандидаты и почему отпали (числа модели):")
    add(f"  {'механизм':<24} {'время':>8} {'сила':>7} {'масса':>6} {'цена':>5}  вердикт")
    for row in radial.candidates(rad):
        add(f"  {row['name']:<24} {row['time_ms']:>6.0f} мс {row['force_n']:>5.1f} Н "
            f"{row['mass_g']:>5.1f} г {row['price']:>5.0f}  {row['verdict']}")
    add("")
    add("  бюджет батареи (только радиальный привод):")
    for k, v in radial.battery_rows(rad):
        add(f"  {k:<26} {v}")
    add("")
    add("  радиальный против шарнира pyr68:")
    add(f"  {'что':<26} {'радиальный':>12} {'шарнир':>12}")
    for k, a, b in radial.compare_to_hinge(rad):
        if isinstance(a, float) and a < 10.0:
            add(f"  {k:<26} {a:>12.3f} {b:>12.3f}")
        else:
            add(f"  {k:<26} {a:>12.1f} {b:>12.1f}")
    add("")

    sp = P.PYR68_SPRING
    add("ПЕРЕКИДНАЯ ПРУЖИНА С ЖЁСТКИМ УПОРОМ — артикул pyr68_spring (итерация 17)")
    add("  тот же Ø%.0f / %.0f г и тот же ползун %.2f г; амплитуду задаёт упор,"
        % (sp.D_mm, sp.M_g, sp.load_g))
    add("  а не мотор — мотор только взводит пружину между выстрелами")
    for k, v in mass.summary(sp):
        add(f"  {k:<26} {v}")
    add("")
    add("  бюджет постоянного времени: джиттер спуска -> доза -> промах у лузы")
    add(f"  {'джиттер, мс':>12} {'доза, мм':>10} {'у лузы, мм':>11}")
    for sig, dx, dp in spring.jitter_table(sp):
        add(f"  {sig:>12.1f} {dx:>10.3f} {dp:>11.1f}")
    add(f"  допуск у лузы 1.1 мм требует джиттера <= {spring.repeatable_jitter_ms(sp):.3f} мс;"
        f" у соленоида {sp.sol_jitter_ms:.1f} мс — {'НЕ' if sp.sol_jitter_ms > spring.repeatable_jitter_ms(sp) else ''}проходит")
    add("")
    add("  взвод пружины (мотор N20, шина 3.7 В):")
    for lab, t_ms, margin, verdict in spring.recock_options(sp):
        add(f"  {lab:<28} {t_ms:>8.0f} мс  запас {margin:>4.2f}  {verdict}")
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
    add("ВЫВОД ПО ВАРИАНТУ 4.2 (2-DOF ШАРНИР)")
    add(f"  {P.ACTIVE.label}: груз {P.ACTIVE.load_g:.0f} г на ось, вынос "
        f"{mass.max_offset_mm(P.ACTIVE):.1f} мм, момент {mass.torque_nm(P.ACTIVE)*1000:.2f} мН·м,")
    add(f"  разгон {mass.accel_mps2(P.ACTIVE):.2f} м/с² в любом направлении "
        f"({mass.slip_fraction(P.ACTIVE)*100:.0f}% μ·g), момент "
        f"{mass.torque_nm(P.ACTIVE)*1000:.2f} мН·м.")
    add(f"  Направления: азимут 360° + возвышение {P.ACTIVE.elev_deg:.0f}°; "
        f"минимум проекции выноса {mass.hinge_thrust_gain(P.ACTIVE):.3f} "
        f"({mass.hinge_thrust_gain(P.ACTIVE)*mass.accel_mps2(P.ACTIVE):.3f} м/с²), "
        f"хуже всего вдоль оси каретки.")
    add(f"  мёртвая зона {mass.dead_zone_deg(P.ACTIVE):.1f}° по перебору 720 "
        f"направлений, покрытие {mass.pose_coverage(P.ACTIVE)*100:.1f}%")
    lim, who = mass.elevation_limit_deg(P.ACTIVE)
    cl, _ = mass.hinge_clearance_mm(P.ACTIVE)
    add(f"  ход возвышения ±{P.ACTIVE.elev_deg:.0f}°: зазор {cl:.3f} мм, предел "
        f"{lim:.2f}° по «{who}»")
    add(f"  шарнир: {mass.hinge_mass_g(P.ACTIVE):.1f} г, {len(mass.hinge_parts(P.ACTIVE))} "
        f"деталей; сборка {len(mass.shapes(P.ACTIVE))} тел, "
        f"{len(mass.mates(P.ACTIVE))} посадок, пересечений "
        f"{'ноль' if mass.layout_ok(P.ACTIVE) else 'ЕСТЬ'}")
    st = mass.hold_stall_fraction(P.ACTIVE)
    add(f"  удержание выноса: {mass.hold_torque_nm(P.ACTIVE)*1000:.2f} мН·м = "
        f"{st*100:.0f}% стойла, {mass.hold_current_hinge_a(P.ACTIVE)*1000:.0f} мА, "
        f"{mass.hold_hours(P.ACTIVE)*60:.0f} мин на {mass.battery_ah(P.ACTIVE)*1000:.0f} мА·ч")
    pk = mass.parking(P.ACTIVE)
    add(f"  парковка без питания: уклон {pk['slope_deg']:.2f}°, клевок "
        f"{pk['hold_force_n']:.3f} Н против {pk['roll_force_n']:.3f} Н качения "
        f"({pk['ratio']:.1f}x) — ОТКРЫТО")
    add(f"  Кривизна на 1 м/с: радиус {mass.curvature_m(P.ACTIVE, v=1.0):.2f} м, смещение "
        f"{mass.correction_mm_per_m(P.ACTIVE, 1.0):.0f} мм на метр пути; на 0.3 м/с — "
        f"{mass.curvature_m(P.ACTIVE, v=0.3):.2f} м.")
    add(f"  |U| деталей без груза = {mass.unbalance_gmm(act):.1f} г·мм -> "
        f"e без груза = {mass.com_offset_mm(act):.3f} мм; "
        f"v_min без груза = {mass.v_min_mps(act):.3f} м/с")
    add(f"  с фиксированным грузом на плече {mass.max_offset_mm(act):.2f} мм: "
        f"e = {mass.com_offset_states(act)[0][1]:.3f} мм, "
        f"v_min = {mass.com_offset_states(act)[0][2]:.3f} м/с")

    add(f"  Батарея: {mass.standby_hours(P.ACTIVE):.1f} ч ожидания или "
        f"{mass.play_hours(P.ACTIVE, 1.0):.2f} ч игры с правкой раз в секунду; "
        f"{mass.corrections_per_charge(P.ACTIVE):.0f} правок по мотору.")
    add("  Рейка 4.0 и диск 4.1 оставлены историей. Решение — docs/decision.md §1e.")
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
        from . import sheet2, sheet3, sheet4, sheet5
        path = rest[0] if rest else "fig/apool-charts.svg"
        v0_path = path.replace("charts", "v0") if "charts" in path else "fig/apool-v0.svg"
        mass_path = path.replace("charts", "mass") if "charts" in path else "fig/apool-mass.svg"
        rad_path = path.replace("charts", "radial") if "charts" in path else "fig/apool-radial.svg"
        sheet2.write(path)
        sheet3.write(v0_path)
        sheet4.write(mass_path)
        sheet5.write(rad_path)
        print(f"SVG: {path}")
        print(f"SVG: {v0_path}")
        print(f"SVG: {mass_path}")
        print(f"SVG: {rad_path}")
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
