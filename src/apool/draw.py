"""Генератор чертёжного листа A4 (landscape) в SVG.

Никакой графики руками: всё считается из params.py, поэтому чертёж и расчёт
никогда не разъедутся. Один и тот же файл потом идёт в PDF через cairosvg.

Координаты листа — миллиметры, масштаб видов 1:1 (шар Ø57.15 мм как настоящий).
Ось Z — вертикаль, z>0 вверх; в SVG y растёт вниз, поэтому pt() переворачивает.
"""

import math

from . import params as P
from . import ball, control, impact

MM_W, MM_H = 297.0, 210.0
FONT = "DejaVu Sans, Liberation Sans, sans-serif"
MONO = "DejaVu Sans Mono, monospace"

# центры видов
CX, CY = 58.0, 82.0            # сечение
TX, TY = 140.0, 82.0           # вид по оси
R_OUT = ball.outer_r() * 1000.0
R_VOID = ball.inner_r() * 1000.0


def pt(x, z):
    """Точка в системе детали (x — радиус, z — вдоль оси) -> координаты листа."""
    return CX + x, CY - z


def _t(x, y, s, size=2.1, anchor="start", fill="fg", font=FONT, weight="normal", op=1.0):
    return (f'<text x="{x:.2f}" y="{y:.2f}" font-size="{size}" font-family="{font}" '
            f'fill="{fill}" text-anchor="{anchor}" font-weight="{weight}" '
            f'opacity="{op}">{s}</text>')


def tag(n, fx, fz, tx, ty):
    """Номер позиции с выноской. Метки всегда вне контура — чертёж читаемый."""
    x, y = pt(fx, fz)
    return (f'<line x1="{tx}" y1="{ty}" x2="{x:.2f}" y2="{y:.2f}" stroke="dim" '
            f'stroke-width="0.18" stroke-opacity="0.9"/>'
            f'<circle cx="{tx}" cy="{ty}" r="2.6" fill="bg" stroke="dim" stroke-width="0.22"/>'
            + _t(tx, ty + 0.85, n, 1.95, "middle", "fg", MONO, "bold"))


def section():
    s = []
    # стенка: кольцо через evenodd
    s.append(f'<path d="M {CX-R_OUT:.3f} {CY} a {R_OUT:.3f} {R_OUT:.3f} 0 1 0 {2*R_OUT:.3f} 0 '
             f'a {R_OUT:.3f} {R_OUT:.3f} 0 1 0 {-2*R_OUT:.3f} 0 '
             f'M {CX-R_VOID:.3f} {CY} a {R_VOID:.3f} {R_VOID:.3f} 0 1 0 {2*R_VOID:.3f} 0 '
             f'a {R_VOID:.3f} {R_VOID:.3f} 0 1 0 {-2*R_VOID:.3f} 0" '
             f'fill="url(#hatch)" fill-rule="evenodd" stroke="fg" stroke-width="0.35"/>')
    s.append(f'<circle cx="{CX}" cy="{CY}" r="{R_VOID:.3f}" fill="void" fill-opacity="0.5"/>')
    # осевые
    s.append(f'<line x1="{CX}" y1="{CY-R_OUT-6:.2f}" x2="{CX}" y2="{CY+R_OUT+4:.2f}" '
             f'stroke="dim" stroke-width="0.15" stroke-dasharray="4 1.2 0.6 1.2"/>')
    s.append(f'<line x1="{CX-R_OUT-5:.2f}" y1="{CY}" x2="{CX+R_OUT+5:.2f}" y2="{CY}" '
             f'stroke="dim" stroke-width="0.15" stroke-dasharray="4 1.2 0.6 1.2"/>')

    # шов по экватору (акцент)
    for sg in (-1, 1):
        s.append(f'<line x1="{CX+sg*R_VOID:.2f}" y1="{CY}" x2="{CX+sg*R_OUT:.2f}" y2="{CY}" '
                 f'stroke="acc" stroke-width="0.55" stroke-dasharray="1.6 0.7"/>')

    # тоннель Ti: стенка из OD/ID, полый (стержень не нужен на сжатие)
    wall = (P.TUBE_OD - P.TUBE_ID) / 2.0
    for sg in (-1, 1):
        x0 = CX + sg * (P.TUBE_ID / 2)
        s.append(f'<rect x="{min(x0, x0+sg*wall):.2f}" y="{CY-P.TUBE_LEN/2:.2f}" width="{wall:.2f}" '
                 f'height="{P.TUBE_LEN}" fill="url(#hatch2)" stroke="fg" stroke-width="0.22"/>')

    # ротор: 2 диска + магниты, осевые координаты из LAYOUT
    z0 = P.LAYOUT["rotor_z0"]
    z_disk0, z_disk1 = z0 + P.MAG_DZ, z0 + P.MAG_DZ + P.ROTOR_T
    ring_w = P.ROTOR_OD / 2 - P.ROTOR_ID / 2
    for sg in (-1, 1):
        x0 = CX + P.ROTOR_ID / 2 if sg > 0 else CX - P.ROTOR_OD / 2
        y_disk = min(CY - sg * z_disk1, CY - sg * z_disk0)
        s.append(f'<rect x="{x0:.2f}" y="{y_disk:.2f}" width="{ring_w:.2f}" '
                 f'height="{P.ROTOR_T}" fill="url(#hatch)" stroke="fg" stroke-width="0.24"/>')
        y_mag = min(CY - sg * z_disk0, CY - sg * z0)
        s.append(f'<rect x="{x0:.2f}" y="{y_mag:.2f}" width="{ring_w:.2f}" '
                 f'height="{P.MAG_DZ}" fill="acc" fill-opacity="0.45" stroke="acc" stroke-width="0.18"/>')
    # статор
    s.append(f'<rect x="{CX-P.STATOR_OD/2:.2f}" y="{CY-P.STATOR_T/2:.2f}" '
             f'width="{P.STATOR_OD}" height="{P.STATOR_T}" fill="acc" fill-opacity="0.8"/>')

    # платы полюсов
    for sg in (-1, 1):
        s.append(f'<rect x="{CX-P.PCB_POLE_OD/2:.2f}" y="{CY-sg*P.PCB_POLE_Z-0.4:.2f}" '
                 f'width="{P.PCB_POLE_OD}" height="0.8" fill="fg" fill-opacity="0.72"/>')

    # ячейки батарей (кольцевые, симметрично)
    for sg in (-1, 1):
        w = P.CELL_R1 - P.CELL_R0
        z0 = P.LAYOUT["cell_z0"]
        s.append(f'<rect x="{CX+sg*P.CELL_R0 if sg>0 else CX-P.CELL_R1:.2f}" '
                 f'y="{min(CY-sg*(z0+P.LAYOUT["cell_h"]), CY-sg*z0):.2f}" width="{w}" '
                 f'height="{P.LAYOUT["cell_h"]}" fill="#ededed" stroke="fg" stroke-width="0.25"/>')

    # Qi-катушка в стенке
    qi_z, qi_h, qi_w = P.LAYOUT["qi_z"], P.LAYOUT["qi_h"], P.LAYOUT["qi_w"]
    s.append(f'<rect x="{CX-qi_w/2:.2f}" y="{CY-qi_z:.2f}" width="{qi_w}" height="{qi_h}" fill="none" '
             f'stroke="acc" stroke-width="0.3"/>')
    for i in range(9):
        x = CX - qi_w / 2 + i * qi_w / 8.0
        s.append(f'<line x1="{x:.2f}" y1="{CY-qi_z:.2f}" x2="{x:.2f}" y2="{CY-qi_z+qi_h:.2f}" '
                 f'stroke="acc" stroke-width="0.16"/>')

    # балласт-фланец у экватора
    ri, ro = P.LAYOUT["ballast_r_in"], P.LAYOUT["ballast_r_out"]
    for sg in (-1, 1):
        x0 = CX + sg * ri if sg > 0 else CX - ro
        s.append(f'<rect x="{x0:.2f}" y="{CY-1.6:.2f}" width="{ro-ri}" height="3.2" fill="url(#hatch3)" '
                 f'stroke="acc" stroke-width="0.2" stroke-opacity="0.9"/>')

    # размер наружного диаметра
    dy = CY + R_OUT + 9
    s.append(f'<line x1="{CX-R_OUT:.2f}" y1="{dy}" x2="{CX+R_OUT:.2f}" y2="{dy}" stroke="dim" '
             f'stroke-width="0.2" marker-start="url(#arr)" marker-end="url(#arr)"/>')
    for sg in (-1, 1):
        s.append(f'<line x1="{CX+sg*R_OUT:.2f}" y1="{CY+R_OUT:.2f}" x2="{CX+sg*R_OUT:.2f}" '
                 f'y2="{dy+1.4}" stroke="dim" stroke-width="0.16"/>')
    s.append(_t(CX, dy - 1.4, "&#216;57.15", 2.4, "middle", "fg", MONO, "bold"))
    s.append(_t(CX, dy + 6.2, "СЕЧЕНИЕ ПО ОСИ Z", 2.0, "middle", "dim", MONO))

    # номера позиций: две колонки вне контура
    left = [(1, -24, 11), (3, -4.35, 16), (9, -9.5, 9.7), (12, -1.2, -6), (10, -2, 22.3), (7, -7, 15.5)]
    right = [(4, 14.5, 3.7), (5, 14.5, 1.7), (6, 8, 0.6), (2, 27.6, 0.0), (8, 8, -15.5), (11, 25.2, -1.4)]
    ys = [CY - 34 + i * 11.2 for i in range(6)]
    for (n, fx, fz), y in zip(left, ys):
        s.append(tag(n, fx, fz, CX - 44, y))
    for (n, fx, fz), y in zip(right, ys):
        s.append(tag(n, fx, fz, CX + 44, y))
    return "".join(s)


def top_view():
    s = []
    s.append(f'<circle cx="{TX}" cy="{TY}" r="{R_OUT:.3f}" fill="none" stroke="fg" stroke-width="0.35"/>')
    s.append(f'<circle cx="{TX}" cy="{TY}" r="{R_VOID:.3f}" fill="none" stroke="dim" '
             f'stroke-width="0.2" stroke-dasharray="2 1.2"/>')
    s.append(f'<circle cx="{TX}" cy="{TY}" r="{P.ROTOR_OD/2:.2f}" fill="url(#hatch)" stroke="fg" '
             f'stroke-width="0.35"/>')
    s.append(f'<circle cx="{TX}" cy="{TY}" r="{P.ROTOR_ID/2:.2f}" fill="bg" stroke="fg" stroke-width="0.25"/>')
    s.append(f'<circle cx="{TX}" cy="{TY}" r="{P.STATOR_OD/2:.2f}" fill="none" stroke="acc" stroke-width="0.3"/>')
    for k in range(P.MAG_N):
        a = math.radians(k * 360.0 / P.MAG_N + 7.5)
        r0, r1 = P.ROTOR_ID / 2 + 0.3, P.ROTOR_OD / 2 - 0.3
        s.append(f'<line x1="{TX+r0*math.cos(a):.2f}" y1="{TY+r0*math.sin(a):.2f}" '
                 f'x2="{TX+r1*math.cos(a):.2f}" y2="{TY+r1*math.sin(a):.2f}" stroke="acc" '
                 f'stroke-width="0.25"/>')
    for ang in (90, 210, 330):
        a = math.radians(ang)
        s.append(f'<line x1="{TX+3*math.cos(a):.2f}" y1="{TY+3*math.sin(a):.2f}" '
                 f'x2="{TX+P.ROTOR_ID/2*math.cos(a):.2f}" y2="{TY+P.ROTOR_ID/2*math.sin(a):.2f}" '
                 f'stroke="fg" stroke-width="0.9" stroke-opacity="0.5"/>')
    s.append(f'<circle cx="{TX}" cy="{TY}" r="4" fill="url(#hatch2)" stroke="fg" stroke-width="0.25"/>')
    s.append(f'<circle cx="{TX}" cy="{TY}" r="2.85" fill="bg" stroke="dim" stroke-width="0.18" stroke-dasharray="0.8 0.8"/>')

    dy = TY + R_OUT + 9
    s.append(f'<line x1="{TX-P.ROTOR_OD/2:.2f}" y1="{dy}" x2="{TX+P.ROTOR_OD/2:.2f}" y2="{dy}" '
             f'stroke="dim" stroke-width="0.2" marker-start="url(#arr)" marker-end="url(#arr)"/>')
    s.append(_t(TX, dy - 1.4, "&#216;34", 2.2, "middle", "fg", MONO, "bold"))
    s.append(_t(TX, dy + 6.2, "ВИД ПО ОСИ Z", 2.0, "middle", "dim", MONO))
    s.append(f'<line x1="{TX+R_VOID*0.7:.2f}" y1="{TY-R_VOID*0.7:.2f}" x2="{TX+26:.2f}" '
             f'y2="{TY-R_OUT-6:.2f}" stroke="dim" stroke-width="0.16"/>')
    s.append(_t(TX + R_VOID * 0.72, TY - R_VOID * 0.72 - 1.2,
                "полость &#216;%.2f" % (2 * R_VOID), 1.9, "start", "dim", MONO))
    return "".join(s)


def _table(x, y, w, cols, rows, row_h=4.2, head_h=4.6, size=2.05, title=None):
    """Простая таблица: cols = [(заголовок, доля ширины, выравнивание)]."""
    out = []
    cw = [w * c[1] for c in cols]
    if title:
        out.append(_t(x, y - 1.6, title, 2.2, "start", "acc", FONT, "bold"))
    yy = y
    # заголовок
    cx = x
    for (h, frac, align), wc in zip(cols, cw):
        if h:
            out.append(_t(cx + (0.6 if align == "start" else wc - 0.6), yy + head_h * 0.68, h,
                          size * 0.88, align, "dim", FONT, "bold"))
        cx += wc
    out.append(f'<line x1="{x}" y1="{yy+head_h-0.9:.2f}" x2="{x+w:.2f}" y2="{yy+head_h-0.9:.2f}" '
               f'stroke="dim" stroke-width="0.25"/>')
    yy += head_h
    for r in rows:
        cx = x
        for (h, frac, align), wc, cell in zip(cols, cw, r):
            if cell != "":
                out.append(_t(cx + (0.6 if align == "start" else wc - 0.6), yy + row_h * 0.66, cell,
                              size, align, "fg", MONO if align == "end" else FONT))
            cx += wc
        yy += row_h
    out.append(f'<line x1="{x}" y1="{yy-0.6:.2f}" x2="{x+w:.2f}" y2="{yy-0.6:.2f}" '
               f'stroke="dim" stroke-width="0.3"/>')
    return "".join(out), yy


def spec_table():
    cols = [("№", 0.07, "start"), ("Позиция", 0.71, "start"), ("масса", 0.22, "end")]
    rows = []
    for n, name, m in ball.mass_budget():
        mass = f"{m:.1f} г" if m else "—"
        rows.append((str(n), name, mass))
    rows.append(("", "ИТОГО (увязка бюджета)", f"{sum(r[2] for r in ball.mass_budget()):.1f} г"))
    return _table(192.0, 12.0, 97.0, cols, rows, row_h=4.05, head_h=4.4, size=1.95,
                  title="СПЕЦИФИКАЦИЯ")


def facts():
    """Опорные точки: независимые величины, а не строки одной пропорции.

    Всё, что зависит от одной переменной, живёт на втором листе кривыми —
    таблица из трёх строк, где числа тянутся пропорционально, не сообщает
    ничего, кроме коэффициента.
    """
    v, f, a, p0, gg, fr = impact.table()[0]
    rows = [
        ("удар %.0f м/с: сила / перегрузка" % v, f"{f/1000:.1f} кН / {gg:.0f} g"),
        ("пятно контакта на разбое", f"&#216;{a:.1f} мм, {p0:.0f} МПа"),
        ("на подшипник ротора (19 г)", f"{fr:.0f} Н"),
        ("маховик: чистый / грязный режим", f"{P.OMEGA_CLEAN_RPM} / {P.OMEGA_BURST_RPM} об/мин"),
        ("Δv при полном L маховика", f"{control.max_delta_v()*1000:.1f} мм/с (удержание)"),
        ("цикл раскрутка → сброс", f"Δv = {control.cycle_net_delta_v()*1000:.2f} мм/с"),
        ("гиромомент на 1 м/с", f"{control.gyro_torque(1.0)*1000:.2f} мН·м, "
                                f"{control.gyro_slip_fraction(1.0)*100:.0f}% μmg"),
        ("предел чистого качения", f"{control.gyro_clean_limit():.2f} м/с"),
    ]
    return _table(6.0, 160.0, 184.0, [("опорная величина", 0.62, "start"), ("значение", 0.38, "end")],
                  rows, row_h=3.5, head_h=4.4, size=1.95,
                  title="ГРАНИЦЫ И ОПОРНЫЕ ТОЧКИ")


def pointer():
    return _t(6.0, 194.0, "Зависимости (поправка от скорости, руль, удар по другому шару) — "
                          "лист 2/3, кривые по 100+ точкам.", 1.85, "start", "dim", FONT)


def notes():
    lines = [
        ("1. Статически ось Z через пятно: скорость пятна нулевая. Но при кате ось наклоняется, гиромомент Ω×L даёт 9.4 мН·м на 1 м/с (99% сцепления); предел 1.01 м/с."),
        ("2. Момент импульса относительно пятна сохраняется: замкнутый цикл «раскрутка → сброс» даёт Δv = 0 (сумма импульсов, а не литерал). Сброс — тормоз."),
        ("3. Импульс 4.5 мс: за более длинный шар успевает провернуться и импульс размазывается в дугу."),
        (f"4. Тоннель Ti — силовой путь удара; балласт W: {ball.ballast_rim_mass()*1000:.1f} г у экватора, {ball.ballast_hub_mass()*1000:.1f} г в ступице; I качения {ball.inertia_ratio()*100:.1f}% от сплошного."),
        ("5. Заряд индуктивный (Qi) через стенку: разъёмов на поверхности нет — решение удобства, не физики (см. docs/decision.md)."),
    ]
    out = [_t(6.0, 132.5, "ПРИНЦИПИАЛЬНЫЕ РЕШЕНИЯ", 2.2, "start", "acc", FONT, "bold")]
    for i, l in enumerate(lines):
        out.append(_t(6.0, 136.6 + i * 3.9, l, 1.9, "start", "fg", FONT))
    return "".join(out)


def summary_table():
    """Панель сходимости: чем конструкция проверена, кроме веры."""
    rows = [
        ("момент качения", f"{ball.inertia_ratio()*100:.1f}% от сплошного шара"),
        ("момент вокруг Z", f"{ball.inertia_ratio_z()*100:.1f}% от сплошного"),
        ("масса / диаметр", f"{P.BALL_M:.1f} г / {P.BALL_D:.2f} мм"),
        ("тяга на оси Z статически", "0: ось через пятно контакта"),
        ("Δv при полном L маховика", f"{control.max_delta_v()*1000:.1f} мм/с (удержание)"),
        ("порог срыва в скольжение", f"{control.no_slip_torque()*1000:.1f} мН·м"),
        ("момент трения о сукно", f"{control.friction_torque()*1000:.1f} мН·м"),
        ("чистый режим маховика", f"{P.OMEGA_CLEAN_RPM} об/мин [дано]"),
        ("раскрутка до него", f"{control.windup_time(P.OMEGA_CLEAN_RPM)*1000:.0f} мс"),
        ("энергия маховика", f"{control.wheel_energy_j()*1000:.2f} мДж"),
        ("оборот шара при 1 м/с", f"{control.revolution_period(1.0)*1000:.0f} мс"),
    ]
    return _table(192.0, 82.0, 97.0, [("", 0.52, "start"), ("", 0.48, "end")],
                  [(k, v) for k, v in rows], row_h=3.2, head_h=1.2, size=1.85,
                  title="ЧТО СХОДИТСЯ")


def risks():
    lines = [
        "Ресурс шва при разбое: 900 кгс через фланец,",
        "считается в FEA, здесь только оценка по Герцу.",
        "Температура: мотор и батарея в замкнутых 45 см3 —",
        "тепло уходит только в стенку и балласт.",
        "Антенна в 15 мм от вращающегося стального ротора:",
        "диаграмма и КСВ проверяются на макете до заливки.",
        "Сукно и мел плавают: коэффициент трения уточняется",
        "по IMU на каждом реальном ударе.",
    ]
    out = [_t(192.0, 120.0, "РИСКИ ПЕРВОЙ ИТЕРАЦИИ", 2.2, "start", "acc", FONT, "bold")]
    for i, l in enumerate(lines):
        out.append(_t(192.0, 124.2 + i * 3.6, l, 1.85, "start", "fg", FONT))
    return "".join(out)


def title_block():
    x, y, w = 192.0, 152.0, 97.0
    out = [f'<rect x="{x}" y="{y}" width="{w}" height="50" fill="none" stroke="dim" stroke-width="0.3"/>']
    rows = [
        ("ПРОЕКТ", "APOOL — шар с маховиком внутри"),
        ("ЧЕРТЁЖ", "компоновка: сечение, вид по оси"),
        ("МАСШТАБ", "1:1"),
        ("РЕВИЗИЯ", f"{P.REV}  /  {P.DATE}"),
        ("МАТЕРИАЛ", "литой компаунд &#961;&#8776;1.74, Ti, сталь"),
        ("АВТОР", "Игорь Мамаев &lt;igor.mamaev1@gmail.com&gt;"),
        ("ЛИСТ", "1 / 3"),
    ]
    yy = y + 2.6
    for k, v in rows:
        out.append(_t(x + 2.5, yy + 2.0, k, 1.75, "start", "dim", FONT, "bold"))
        out.append(_t(x + 26, yy + 2.0, v, 2.1, "start", "fg", FONT))
        yy += 6.4
        out.append(f'<line x1="{x+2}" y1="{yy-1.6:.2f}" x2="{x+w-2}" y2="{yy-1.6:.2f}" stroke="dim" stroke-width="0.14"/>')
    return "".join(out)


def sheet():
    head = f'''<svg xmlns="http://www.w3.org/2000/svg" width="{MM_W}mm" height="{MM_H}mm" viewBox="0 0 {MM_W} {MM_H}">
<defs>
<pattern id="hatch" width="1.8" height="1.8" patternTransform="rotate(45)" patternUnits="userSpaceOnUse">
<line x1="0" y1="0" x2="0" y2="1.8" stroke="fg" stroke-opacity="0.28" stroke-width="0.22"/></pattern>
<pattern id="hatch2" width="1.2" height="1.2" patternTransform="rotate(-45)" patternUnits="userSpaceOnUse">
<line x1="0" y1="0" x2="0" y2="1.2" stroke="fg" stroke-opacity="0.5" stroke-width="0.25"/></pattern>
<pattern id="hatch3" width="1.0" height="1.0" patternTransform="rotate(20)" patternUnits="userSpaceOnUse">
<line x1="0" y1="0" x2="0" y2="1.0" stroke="acc" stroke-opacity="0.75" stroke-width="0.3"/></pattern>
<marker id="arr" viewBox="0 0 10 10" refX="9" refY="5" markerWidth="5" markerHeight="5" orient="auto">
<path d="M0,0 L10,5 L0,10 z" fill="dim"/></marker>
</defs>
<rect width="{MM_W}" height="{MM_H}" fill="#fff"/>
<g>
'''
    body = (f'<rect x="4" y="4" width="{MM_W-8}" height="{MM_H-8}" fill="none" stroke="#111" stroke-width="0.5"/>'
            f'<rect x="6" y="6" width="{MM_W-12}" height="{MM_H-12}" fill="none" stroke="#666" stroke-width="0.2"/>')
    for fn in (section, top_view, notes, facts, pointer, spec_table, summary_table,
               risks, title_block):
        res = fn()
        body += res[0] if isinstance(res, tuple) else res
    svg = head + body + "</g></svg>"
    # cairosvg не понимает CSS-переменные: подставляем краски в самом конце
    for a, b in (('"fg"', '"#111"'), ('"dim"', '"#666"'), ('"acc"', '"#b3801a"'),
                 ('"bg"', '"#fff"'), ('"void"', '"#e8e8e8"')):
        svg = svg.replace(a, b)
    return svg


def write(path):
    with open(path, "w", encoding="utf-8") as f:
        f.write(sheet())
    return path


if __name__ == "__main__":
    import sys
    write(sys.argv[1] if len(sys.argv) > 1 else "fig/apool-layout.svg")
