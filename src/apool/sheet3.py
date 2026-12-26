"""Третий лист: версия 0 (party trick) — три ответа графиками.

Лист существует, чтобы спор «сколько массы отдать ротору» решался картинкой,
а не на словах. Две верхние панели показывают главное: при фиксированной
скорости ката масса ротора не меняет импульс вообще, а только обороты и
запас энергии. Третья — где масса работает по-настоящему. Четвёртая — что
ось важнее массы.
"""

import math

from . import params as P
from . import control, v0
from .draw import MM_W, MM_H, FONT, MONO, _t
from .sheet2 import plot, PW, PH, COL, ROW, HEAD_Y


def _p1():
    """Импульс от доли ротора — плоская линия. Это и есть доказательство."""
    rows = v0.invariant_curve(25)
    cur = [(r[0], r[1]) for r in rows]
    return plot(COL[0], ROW[0], PW, PH,
                "1. ДОЛЯ РОТОРА НЕ МЕНЯЕТ ИМПУЛЬС: 40 мм/с при любой массе",
                "доля ротора в массе шара, %", "Δv за сброс, мм/с",
                [("Δv за один сброс", cur, "acc")],
                (8.0, 72.0), (0.0, 60.0))


def _p2():
    """Обороты — падают как 1/I. Вот за что платят массой ротора."""
    rows = v0.invariant_curve(25)
    cur = [(r[0], r[2]) for r in rows]
    return plot(COL[1], ROW[0], PW, PH,
                "2. МАССА ПОКУПАЕТ ОБОРОТЫ: 395 → 44 об/мин за тот же импульс",
                "доля ротора в массе шара, %", "обороты для того же импульса",
                [("об/мин", cur, "fg")],
                (8.0, 72.0), (0.0, 420.0))


def _p3():
    """Со стоянки масса решает всё: гироскопического потолка ещё нет."""
    rows = v0.launch_curve(25)
    cur = [(r[0], r[1]) for r in rows]
    return plot(COL[0], ROW[1], PW, PH,
                "3. СО СТОЯНКИ РЕШАЕТ: разгон в 1.6 м/с одним сбросом",
                "доля ротора в массе шара, %", "скорость со стоянки, мм/с",
                [("разгон с места", cur, "acc")],
                (8.0, 72.0), (0.0, 2000.0))


def _p4():
    """Ось важнее массы: вертикальная упирается в гироскопию, горизонтальная нет."""
    rows = v0.axis_curve(25)
    vert = [(r[0], r[1]) for r in rows]
    hor = [(r[0], r[2]) for r in rows]
    return plot(COL[1], ROW[1], PW, PH,
                "4. ОСЬ ВАЖНЕЕ МАССЫ: вертикальная тонет, горизонтальная ровная",
                "скорость ката, м/с", "предельное ускорение, м/с²",
                [("ось вдоль Z (сейчас)", vert, "fg"),
                 ("ось вдоль ката", hor, "acc")],
                (0.1, 1.6), (0.0, 2.2), legend="tr")


def header():
    out = [_t(8.0, HEAD_Y, "APOOL — ВЕРСИЯ 0: ПРОЗРАЧНЫЕ ПОЛУЛУНЫ И ТЯЖЁЛЫЙ РОТОР",
              3.0, "start", "fg", FONT, "bold"),
           _t(MM_W - 8.0, HEAD_Y, f"лист 3/3   ·   ревизия {P.REV}   ·   {P.DATE}   ·   "
                                  f"модель: v0.py", 1.9, "end", "dim", MONO),
           f'<line x1="8" y1="15" x2="{MM_W-8}" y2="15" stroke="fg" stroke-width="0.4"/>']
    return "".join(out)


def notes():
    shrink = v0.rotor_share()
    lines = [
        (f"Оболочка 1.5 мм поликарбоната весит {v0.shell_mass()*1000:.0f} г "
         f"({v0.shell_mass()*1e5/v0.P.BALL_M:.0f}% массы), привод {v0.DRIVE_G:.0f} г "
         f"({v0.DRIVE_G*100/v0.P.BALL_M:.0f}%): на ротор остаётся {shrink*100:.0f}%, а не 90%."),
        ("Инвариант панели 1: предел задан не ротором, а трением о сукно — Δv = μ·g·r/(1.4·v). "
         "Инерция ротора в эту формулу не входит вовсе, поэтому линия плоская."),
        (f"Битком он быть не может: I/(m·r²) = {v0.inertia_ratio():.2f} вместо 0.40 (спина меньше на "
         f"{v0.spin_loss()*100:.0f}%), а под кием оболочка прогибается на "
         f"{v0.shell_deflection(v0.cue_force())*1000:.1f} мм против {v0.solid_deflection(v0.cue_force())*1000:.2f} мм у сплошного шара."),
    ]
    out = []
    for i, l in enumerate(lines):
        out.append(_t(8.0, 194.0 + i * 3.4, l, 1.8, "start", "fg", FONT))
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
                 ('"bg"', '"#fff"'), ('"void"', '"#e8e8e8"'), ('"grid"', '"#dcdcdc"')):
        svg = svg.replace(a, b)
    return svg


def write(path):
    with open(path, "w", encoding="utf-8") as f:
        f.write(sheet())
    return path


if __name__ == "__main__":
    import sys
    write(sys.argv[1] if len(sys.argv) > 1 else "fig/apool-v0.svg")
