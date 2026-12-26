"""Третий лист: версия 0 (прозрачные полулуны) — геометрия и упругость.

После ревизии на листе остались только выводимые величины: масса оболочки,
доля ротора, прогиб оболочки под кием и пятно контакта. «Инвариант массы»
первой редакции (Δv не зависит от ротора) опирался на гироскопический потолок,
которого на правильной оси нет; он отозван — см. docs/design.md §8 и
docs/decision.md.
"""

from . import params as P
from . import v0
from .draw import MM_W, MM_H, FONT, MONO, _t
from .sheet2 import plot, PW, PH, COL, ROW, HEAD_Y


def _p1():
    """Масса оболочки по толщине стенки: 1.5 мм уже 21 г."""
    rows = v0.share_curve(40)
    cur = [(r[0], r[1]) for r in rows]
    return plot(COL[0], ROW[0], PW, PH,
                "1. ОБОЛОЧКА СЪЕДАЕТ МАССУ: 21 г при стенке 1.5 мм",
                "толщина стенки, мм", "масса двух полулун, г",
                [("масса оболочки", cur, "fg")],
                (0.8, 3.0), (0, 45.0),
                dots=[(v0.SHELL_T_MM, v0.shell_mass() * 1000.0,
                       f"{v0.shell_mass()*1000:.0f} г")])


def _p2():
    """Доля ротора по толщине стенки: 90% недостижимы ни при какой."""
    rows = v0.share_curve(40)
    cur = [(r[0], r[2]) for r in rows]
    return plot(COL[1], ROW[0], PW, PH,
                "2. ПОТОЛОК ДОЛИ РОТОРА: 64% при 1.5 мм, 90% недостижимы",
                "толщина стенки, мм", "доля ротора, %",
                [("доля ротора", cur, "fg")],
                (0.8, 3.0), (0, 100.0),
                hlines=[(90.0, "цель 90%")])


def _p3():
    """Прогиб оболочки против сплошного битка при той же силе кия."""
    rows = v0.deflection_curve(40)
    shell = [(r[0], r[1]) for r in rows]
    solid = [(r[0], r[2]) for r in rows]
    return plot(COL[0], ROW[1], PW, PH,
                "3. БАРАБАН НАД ВОЗДУХОМ: прогиб в 100+ раз больше сплошного",
                "сила кия, Н", "прогиб, мм",
                [("оболочка 1.5 мм", shell, "fg"), ("сплошной биток", solid, "fg-dash")],
                (20.0, 400.0), (0, 10.0), legend="tl")


def _p4():
    """Пятно контакта шар-шар в долях стенки: >1 — стенка уже не полупространство."""
    rows = v0.patch_curve(3.0, 40)
    cur = [(r[0], r[1]) for r in rows]
    return plot(COL[1], ROW[1], PW, PH,
                "4. ПЯТНО БОЛЬШЕ СТЕНКИ УЖЕ НА МЕДЛЕННОМ УДАРЕ",
                "скорость удара, м/с", "пятно / стенка",
                [("2a / 1.5 мм", cur, "fg")],
                (0.2, 3.0), (0, 4.0),
                hlines=[(1.0, "пятно = стенка")])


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
         f"({v0.shell_mass()*1e2/v0.P.BALL_M:.0f}% массы), привод {v0.DRIVE_G:.0f} г: "
         f"на ротор остаётся {shrink*100:.0f}%, а не 90%."),
        (f"Битком он быть не может: I/(m·r²) = {v0.inertia_ratio():.2f} вместо 0.40 "
         f"(спина меньше на {v0.spin_loss()*100:.0f}%), а под кием оболочка прогибается на "
         f"{v0.shell_deflection(v0.cue_force())*1000:.1f} мм против "
         f"{v0.solid_deflection(v0.cue_force())*1000:.2f} мм у сплошного шара."),
        ("Инвариант «Δv не зависит от массы ротора» отозван: он выведен из гироскопического "
         "потолка вертикальной оси, которого на правильной оси (поперёк кату) нет. "
         "Скорость в режиме удержания пропорциональна моменту ротора."),
    ]
    out = []
    for i, l in enumerate(lines):
        out.append(_t(8.0, 192.0 + i * 3.6, l, 1.8, "start", "fg", FONT))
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
