"""Четвёртый лист: кривые варианта 4.1 — эксцентриковый груз на диске.

Итерация 05: лист считается для ОСНОВНОГО артикула (Ø68, две оси) и отвечает
на вопросы, где одна строка таблицы врёт:

1. Множество направлений тяги зависит от позы. Один диск при горизонтальной
   оси (δ=90°) даёт ЛИНИЮ: |a| ходит от 0 до a; при горизонтальном диске
   (δ=0°) — круг; при 45° — эллипс с минимумом a·cos45. Не «любой азимут».
2. Время переворота 180° против напряжения шины — С ОСТАНОВКОЙ в цели
   (фаза торможения), а не время прохода угла.
3. Ток удержания выноса горизонтально против скорости; stall — при шине
   3.7 В = 0.48 А, а не 0.78 при 6 В.
4. v_min против остаточного выноса e: e — это |U|/M, а не допуск/M.

Все точки — из `apool.mass`; лист пересобирается `make fig`, расхождение
ловится `make verify`.
"""

import math

from . import params as P
from . import mass
from .draw import MM_W, MM_H, FONT, MONO, _t
from .sheet2 import plot, HEAD_Y, PW, PH, COL, ROW

N = 240          # точек на кривую


def _p1():
    """Множество направлений тяги одной оси при трёх позах диска."""
    spec = P.ACTIVE
    a = mass.accel_axis_mps2(spec)
    xs = [i * 360.0 / (N - 1.0) for i in range(N)]
    series = []
    for delta, lab, col in ((90.0, "δ=90°: линия", "fg"),
                            (45.0, "δ=45°: эллипс", "acc"),
                            (0.0, "δ=0°: круг", "fg2")):
        pts = [(x, math.hypot(*mass.thrust_vector(spec, x, delta))) for x in xs]
        series.append((lab, pts, col))
    return plot(COL[0], ROW[0], PW, PH,
                "1. НАПРАВЛЕНИЯ ТЯГИ: ЛИНИЯ, ЭЛЛИПС, КРУГ ПО ПОЗЕ ДИСКА",
                "угол груза в плоскости диска, °", "|a|, м/с²",
                series, (0.0, 360.0), (0.0, max(0.5, a * 1.2)),
                hlines=[(a, "a = %.2f м/с² (полный вынос)" % a)],
                dots=[(90.0, 0.0, "линия: провал в 0")],
                legend="tr")


def _p2():
    """Время переворота 180° с торможением от напряжения шины."""
    spec = P.ACTIVE
    vs = [3.0 + i * 3.0 / 59.0 for i in range(60)]
    cur = [(v, mass.flip_kinematics(spec, v, 180.0)[0] * 1000.0) for v in vs]
    t37 = mass.flip_kinematics(spec, P.MS_BATT_V, 180.0)[0] * 1000.0
    return plot(COL[1], ROW[0], PW, PH,
                "2. ПЕРЕВОРОТ 180° С ОСТАНОВКОЙ: НА 1S МЕДЛЕННЕЕ ПАСПОРТА",
                "напряжение шины, В", "время остановки в 180°, мс",
                [("с торможением", cur, "fg")],
                (3.0, 6.0), (0.0, 300.0),
                hlines=[(mass.flip_gate_ms(), "гейт %.0f мс" % mass.flip_gate_ms())],
                dots=[(P.MS_BATT_V, t37, "%.0f мс на %.1f В" % (t37, P.MS_BATT_V))],
                legend="tr")


def _p3():
    """Ток удержания выноса; stall — на 3.7 В, не 0.78 А."""
    spec = P.ACTIVE
    vs = [i * 1.8 / (N - 1.0) for i in range(N)]
    cur = [(v, mass.hold_current_a(spec, v) * 1000.0) for v in vs]
    stall37 = mass.motor_stall_current_a(P.MS_BATT_V) * 1000.0
    lim = mass.hold_limit_mps(spec)
    return plot(COL[0], ROW[1], PW, PH,
                "3. ДЕРЖАТЬ ВЫНОС: ТОК ПРОТИВ СКОРОСТИ, STALL НА 3.7 В",
                "скорость качения, м/с", "ток мотора, мА",
                [("I = (V − K·ω)/R", cur, "acc")],
                (0.0, 1.8), (0.0, 800.0),
                hlines=[(stall37, "stall 3.7 В = %.0f мА" % stall37)],
                dots=[(1.0, mass.hold_current_a(spec, 1.0) * 1000.0,
                       "%.0f мА на 1 м/с" % (mass.hold_current_a(spec, 1.0) * 1000.0)),
                      (lim, mass.hold_current_a(spec, lim) * 1000.0,
                       "предел %.2f м/с" % lim)],
                legend="tl")


def _p4():
    """v_min против остаточного выноса e; красная линия 0.2 мм."""
    spec = P.ACTIVE
    e_max = mass.com_offset_with_load_mm(spec) * 1.05
    es = [i * e_max / (N - 1.0) for i in range(N)]
    cur = [(e, mass.v_min_for_e_mm(e, spec) * 1000.0) for e in es]
    e = mass.com_offset_mm(spec)
    # четыре состояния выноса: втянут, половина, полный, застрял (ревью it5, находка 2)
    # «застрял» численно равен полному выносу (отличие — нельзя снять), поэтому
    # на графике это одна точка с двойной подписью, а не две в одном месте
    marks = {"груз в центре": "втянут", "на половине": "половина",
             "полный вынос": "полный=застрял"}
    # втянутый груз — это и есть остаточный e, поэтому одна точка, а не две
    dots = [(e, mass.v_min_mps(spec) * 1000.0,
             "втянут: e=%.3f, %.0f мм/с" % (e, mass.v_min_mps(spec) * 1000.0))]
    for lab, e_i, v_i in mass.com_offset_states(spec):
        if lab in marks and e_i > 0.05:
            dots.append((e_i, v_i * 1000.0, "%s %.0f" % (marks[lab], v_i * 1000.0)))
    return plot(COL[1], ROW[1], PW, PH,
                "4. v_min ОТ ВЫНОСА ЦМ: ГРУЗ ВТЯНУТ, ПОЛОВИНА, ПОЛНЫЙ, ЗАСТРЯЛ",
                "вынос ЦМ e, мм", "v_min, мм/с",
                [("sqrt(4·g·e/(1+c))", cur, "fg")],
                (0.0, e_max), (0.0, 360.0),
                hlines=[(mass.v_min_for_e_mm(0.2, spec) * 1000.0, "e = 0.2 мм")],
                dots=dots,
                legend="tl")


def header():
    out = [_t(8.0, HEAD_Y, "APOOL — ВАРИАНТ 4.1: ГРУЗ НА ДИСКЕ, %s" % P.ACTIVE.label.upper(),
              3.0, "start", "fg", FONT, "bold"),
           _t(MM_W - 8.0, HEAD_Y, f"лист 4/4   ·   ревизия {P.REV}   ·   {P.DATE}   ·   "
                                  f"модель: mass.py", 1.9, "end", "dim", MONO),
           f'<line x1="8" y1="15" x2="{MM_W-8}" y2="15" stroke="fg" stroke-width="0.4"/>']
    return "".join(out)


def notes():
    s = P.ACTIVE
    a = mass.accel_axis_mps2(s)
    t90 = mass.flip_kinematics(s, P.MS_BATT_V, 90.0)[0] * 1000.0
    lines = [
        (f"{s.label}: груз-сектор {s.load_g:.0f} г на ось, {mass.load_r1_mm(s):.1f}.."
         f"{mass.load_r2_mm(s):.1f} мм, вынос {mass.max_offset_mm(s):.1f} мм, габарит "
         f"{mass.load_envelope_mm(s):.2f} мм при R_in {mass.inner_r_mm(s):.2f}, момент "
         f"{mass.torque_nm(s)*1000:.2f} мН·м, разгон {a:.2f} м/с²: ось ОДНА, "
         f"кольцо балласта {mass.ring_g(s):.1f} г на r = {mass.ring_r_mm(s):.1f} мм."),
        ("Направления: один диск при горизонтальной оси — линия (δ=90°, в одном "
         "направлении тяга 0); круг только при горизонтальном диске; при 45° "
         f"минимум {math.cos(math.radians(45))*100:.0f}%. Поперёк оси — только "
         "переворотом выноса: двухосная сборка Ø68 не собирается (9452 мм³)."),
        (f"Переворот 180° на {P.MS_BATT_V:.1f} В — "
         f"{mass.flip_kinematics(s, P.MS_BATT_V, 180.0)[0]*1000:.0f} мс С ОСТАНОВКОЙ "
         f"в цели; правка 90°+90° — {2*t90:.0f} мс. Гейт {mass.flip_gate_ms():.0f} мс."),
        (f"Мотор на 1S: stall {mass.motor_stall_current_a(P.MS_BATT_V):.2f} А (не 0.78 при "
         f"6 В), {mass.motor_rpm(P.MS_BATT_V):.0f} холостых об/мин. Втянутый груз: "
         f"e = {mass.com_offset_mm(s):.3f} мм, v_min = {mass.v_min_mps(s):.3f} м/с; "
         f"выдвинутый: e = {mass.com_offset_with_load_mm(s):.2f} мм, "
         f"v_min = {mass.v_min_for_e_mm(mass.com_offset_with_load_mm(s), s):.3f} м/с."),
    ]
    out = []
    for i, l in enumerate(lines):
        out.append(_t(8.0, 193.0 + i * 3.4, l, 1.8, "start", "fg", FONT))
    return "".join(out)


def sheet():
    head = f'''<svg xmlns="http://www.w3.org/2000/svg" width="{MM_W}mm" height="{MM_H}mm" viewBox="0 0 {MM_W} {MM_H}">
<rect width="{MM_W}" height="{MM_H}" fill="#fff"/>
<rect x="4" y="4" width="{MM_W-8}" height="{MM_H-8}" fill="none" stroke="fg" stroke-width="0.5"/>
<rect x="6" y="6" width="{MM_W-12}" height="{MM_H-12}" fill="none" stroke="dim" stroke-width="0.2"/>
'''
    body = header()
    for fn in (_p1, _p2, _p3, _p4):
        body += fn()
    body += notes()
    svg = head + body + "</svg>"
    for a, b in (('"fg"', '"#111"'), ('"dim"', '"#666"'), ('"acc"', '"#b3801a"'),
                 ('"fg2"', '"#555"'), ('"fg3"', '"#999"'),
                 ('"bg"', '"#fff"'), ('"void"', '"#e8e8e8"'), ('"grid"', '"#dcdcdc"')):
        svg = svg.replace(a, b)
    return svg


def write(path):
    with open(path, "w", encoding="utf-8") as f:
        f.write(sheet())
    return path


if __name__ == "__main__":
    import sys
    write(sys.argv[1] if len(sys.argv) > 1 else "fig/apool-mass.svg")
