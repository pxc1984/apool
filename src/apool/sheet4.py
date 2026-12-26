"""Четвёртый лист: кривые варианта 4 — перемещаемая масса.

Лист отвечает на те вопросы, где одна строка таблицы врёт:

1. разгон против выноса груза для 10–60 г: видно, что 25 мм не влезают в
   сферу, а реальный ход 16.1 мм даёт 0.88 м/с², ниже потолка сцепления;
2. поправка на метр пути против скорости: полный ход даёт десятки мм/м,
   одна ось в среднем вдвое меньше, две — π/4;
3. время хода 16.1 мм против требуемого ускорения: 90 мс — это 10.6 м/с²,
   быстрее можно, но мотор N20 упирается в 1000 об/мин;
4. фазовая память оси в плоскости кату: на 1 м/с за ход шар поворачивается
   на 180°, и вращающаяся компонента оси усредняется почти в ноль.

Все точки — из `apool.mass`; лист пересобирается `make fig`, расхождение
ловится `make verify`.
"""

import math

from . import params as P
from . import mass
from .draw import MM_W, MM_H, FONT, MONO, _t
from .sheet2 import plot, HEAD_Y, PW, PH, COL, ROW


def _p1():
    """Разгон от выноса для 10..60 г; 25 мм — заявка, 16.1 — геометрия."""
    xs = [i * 25.0 / 219.0 for i in range(220)]
    series = []
    for ms_g, style in ((10.0, "fg3"), (20.0, "fg2"), (30.0, "fg"),
                        (40.0, "acc"), (60.0, "fg-dash")):
        series.append((f"{ms_g:.0f} г",
                       [(x, mass.accel_mps2(ms_g, x, "perp")) for x in xs], style))
    dmax = mass.max_offset_mm()
    return plot(COL[0], ROW[0], PW, PH,
                "1. РАЗГОН ОТ ВЫНОСА: 25 мм НЕ ВЛЕЗАЮТ, РЕАЛЬНЫЙ ХОД 16.1 мм",
                "вынос груза d, мм", "разгон шара, м/с²",
                series, (0.0, 25.0), (0.0, 2.2),
                hlines=[(mass.slip_ceiling(), "потолок μ·g = 1.96")],
                dots=[(dmax, mass.accel_mps2(), f"40 г: {mass.accel_mps2():.2f}")],
                legend="bl")


def _p2():
    """Поправка полным ходом на метр пути: обратно пропорциональна скорости."""
    vs = [0.1 + i * 1.4 / 219.0 for i in range(220)]
    series = [
        ("ось поперёк кату", [(v, mass.correction_mm_per_m(v)) for v in vs], "fg3"),
        ("одна ось, среднее", [(v, mass.correction_mm_per_m(v, axis_factor=0.5)) for v in vs], "fg"),
        ("две оси, среднее", [(v, mass.correction_mm_per_m(v, axis_factor=math.pi / 4.0))
                              for v in vs], "acc"),
    ]
    return plot(COL[1], ROW[0], PW, PH,
                "2. ПОПРАВКА ПОЛНЫМ ХОДОМ: 82 мм/м НА 1 м/с, 410 — НА 0.1 м/с",
                "скорость качения, м/с", "поправка, мм на метр пути",
                series, (0.1, 1.5), (0.0, 900.0),
                dots=[(1.0, mass.correction_mm_per_m(1.0, axis_factor=0.5),
                       f"{mass.correction_mm_per_m(1.0, axis_factor=0.5):.0f}")],
                legend="tr")


def _p3():
    """Время хода 16.1 мм, если разгонять груз с ускорением a (без учёта об/мин)."""
    d = mass.max_offset_mm() / 1000.0
    accs = [2.0 + i * 58.0 / 219.0 for i in range(220)]
    cur = [(a, 2.0 * math.sqrt(d / a) * 1000.0) for a in accs]
    kin = mass.stroke_kinematics()
    return plot(COL[0], ROW[1], PW, PH,
                "3. ВРЕМЯ ХОДА 16.1 мм ОТ ТРЕБУЕМОГО УСКОРЕНИЯ",
                "ускорение груза, м/с²", "время хода, мс",
                [("2·sqrt(d/a)", cur, "fg")],
                (0.0, 60.0), (0.0, 250.0),
                hlines=[(90.0, "принято 90 мс")],
                dots=[(kin["a_peak"], 2.0 * math.sqrt(d / kin["a_peak"]) * 1000.0,
                       f"{kin['a_peak']:.1f} м/с², {2*math.sqrt(d/kin['a_peak'])*1000:.0f} мс")])


def _p4():
    """Фазовая память вращающейся компоненты оси: sinc(v·t/(2R))."""
    vs = [i * 1.5 / 219.0 for i in range(220)]
    cur = [(v, mass.phase_factor(v)) for v in vs]
    return plot(COL[1], ROW[1], PW, PH,
                "4. ФАЗА ОСИ В ПЛОСКОСТИ КАТУ: НА 1 м/с ОСТАЁТСЯ 0.63",
                "скорость качения, м/с", "доля импульса",
                [("sin(θ/2)/(θ/2)", cur, "acc")],
                (0.0, 1.5), (0.0, 1.1),
                hlines=[(0.5, "половина")],
                dots=[(1.0, mass.phase_factor(1.0), f"{mass.phase_factor(1.0):.2f}")],
                legend="tl")


def header():
    out = [_t(8.0, HEAD_Y, "APOOL — ВАРИАНТ 4: ПЕРЕМЕЩАЕМАЯ МАССА", 3.0, "start", "fg", FONT, "bold"),
           _t(MM_W - 8.0, HEAD_Y, f"лист 4/4   ·   ревизия {P.REV}   ·   {P.DATE}   ·   "
                                  f"модель: mass.py", 1.9, "end", "dim", MONO),
           f'<line x1="8" y1="15" x2="{MM_W-8}" y2="15" stroke="fg" stroke-width="0.4"/>']
    return "".join(out)


def notes():
    lines = [
        ("Заявка 25 мм не проходит геометрию: для 40 г стали и стенки 4 мм максимум "
         "sqrt(R_in²−r²)−h/2 = 16.1 мм; 25 мм не влезают даже для 10 г."),
        ("Полный ход — 82 мм/с поперечной скорости; на метр пути это 82/v мм/м. "
         "Одна случайная ось даёт в среднем 0.5 от этого, две ортогональные — π/4."),
        ("Время хода 90 мс требует 10.6 м/с² и 759 об/мин; N20 1000 об/мин проходит "
         "с запасом 24%. Актуатор L12-50-100-6 (12 мм/с) на 16.1 мм идёт 1.34 с."),
        ("Кривая 3 не учитывает предел об/мин: быстрее 10.6 м/с² мотор раскрутить "
         "груз не успеет, поэтому реальная точка — не левее 10.6."),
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
