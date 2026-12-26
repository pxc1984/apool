"""Второй лист: расчётные характеристики графиками.

Таблицы, где одна величина меняется, а остальные пропорционально тянутся
за ней, ничего не сообщают. Поэтому зависимости рисуются кривыми по 100+
точкам из той же модели, что и чертёж: меняется параметр — меняется кривая.

Координаты листа — миллиметры, A4 landscape.
"""

import math

from . import params as P
from . import control
from .draw import MM_W, MM_H, FONT, MONO, _t

# поля листа
HEAD_Y = 12.0
PW, PH = 126.0, 68.0
COL = (20.0, 160.0)
ROW = (24.0, 110.0)


def _ticks(lo, hi, n=6):
    """Круглые деления: 1, 2, 2.5, 5, 10 от порядка шага."""
    raw = (hi - lo) / n
    mag = 10.0 ** math.floor(math.log10(raw))
    step = mag * 10.0
    for m in (1.0, 2.0, 5.0, 10.0):
        if raw <= m * mag:
            step = m * mag
            break
    out = []
    v = math.ceil(lo / step - 1e-9) * step
    while v <= hi + 1e-9:
        out.append(round(v, 9))
        v += step
    return out


def _fmt(v):
    if abs(v) < 1e-9:
        return "0"
    if abs(v - round(v)) < 1e-9:
        return f"{v:.0f}"
    s = f"{v:.2f}".rstrip("0").rstrip(".")
    return s if len(s.replace("-", "").replace(".", "")) > 1 else f"{v:.1f}"


def plot(x0, y0, w, h, title, xlab, ylab, series, xlim, ylim,
         hlines=(), dots=(), legend="tr"):
    """График в прямоугольнике (x0,y0,w,h). series = [(подпись, точки, стиль)]."""
    out = []
    dx, dy = xlim[1] - xlim[0], ylim[1] - ylim[0]

    def X(v):
        return x0 + (v - xlim[0]) / dx * w

    def Y(v):
        return y0 + h - (v - ylim[0]) / dy * h

    out.append(_t(x0, y0 - 2.8, title, 2.2, "start", "acc", FONT, "bold"))
    # сетка
    for v in _ticks(ylim[0], ylim[1]):
        out.append(f'<line x1="{x0}" y1="{Y(v):.2f}" x2="{x0+w:.2f}" y2="{Y(v):.2f}" '
                   f'stroke="grid" stroke-width="0.18"/>')
        out.append(_t(x0 - 1.6, Y(v) + 0.65, _fmt(v), 1.75, "end", "dim", MONO))
    for v in _ticks(xlim[0], xlim[1]):
        out.append(f'<line x1="{X(v):.2f}" y1="{y0}" x2="{X(v):.2f}" y2="{y0+h:.2f}" '
                   f'stroke="grid" stroke-width="0.18"/>')
        out.append(_t(X(v), y0 + h + 3.4, _fmt(v), 1.75, "middle", "dim", MONO))
    # рамка
    out.append(f'<rect x="{x0}" y="{y0}" width="{w}" height="{h}" fill="none" '
               f'stroke="dim" stroke-width="0.3"/>')
    # подписи осей
    out.append(_t(x0 + w / 2, y0 + h + 8.4, xlab, 1.9, "middle", "fg", FONT))
    out.append(f'<text x="{x0-9.6:.2f}" y="{y0+h/2:.2f}" font-size="1.9" font-family="{FONT}" '
               f'fill="fg" text-anchor="middle" transform="rotate(-90 {x0-9.6:.2f} {y0+h/2:.2f})">'
               f'{ylab}</text>')
    # горизонтальные опорные линии
    for v, lab in hlines:
        out.append(f'<line x1="{x0}" y1="{Y(v):.2f}" x2="{x0+w:.2f}" y2="{Y(v):.2f}" '
                   f'stroke="acc" stroke-width="0.32" stroke-dasharray="2.2 1.2"/>')
        out.append(_t(x0 + w - 1.0, Y(v) - 1.0, lab, 1.7, "end", "acc", FONT))
    # кривые
    for lab, pts, style in series:
        d = " ".join(f"{'M' if i == 0 else 'L'} {X(px):.2f} {Y(py):.2f}"
                     for i, (px, py) in enumerate(pts))
        dash = ' stroke-dasharray="2.4 1.3"' if style.endswith("dash") else ""
        col = "acc" if style.startswith("acc") else "fg"
        out.append(f'<path d="{d}" fill="none" stroke="{col}" stroke-width="0.55" '
                   f'stroke-linejoin="round"{dash}/>')
    # точки-маркеры
    for px, py, lab in dots:
        out.append(f'<circle cx="{X(px):.2f}" cy="{Y(py):.2f}" r="1.1" fill="fg"/>')
        if lab:
            out.append(_t(X(px) + 2.4, Y(py) - 1.6, lab, 1.75, "start", "fg", MONO, "bold"))
    # легенда сверху справа внутри поля: на подложке, чтобы кривые не читались сквозь
    lw = max(6.2 + len(lab) * 0.95 for lab, _, _ in series)
    lx = (x0 + w - 2.2 - lw) if legend == "tr" else (x0 + 2.6)
    out.append(f'<rect x="{lx-1.6:.2f}" y="{y0+1.2:.2f}" width="{lw+2.6:.2f}" '
               f'height="{3.4*len(series)+1.2:.2f}" fill="bg" fill-opacity="0.92" stroke="none"/>')
    ly = y0 + 3.0
    for lab, pts, style in series:
        dash = ' stroke-dasharray="2.4 1.3"' if style.endswith("dash") else ""
        col = "acc" if style.startswith("acc") else "fg"
        out.append(f'<line x1="{lx:.2f}" y1="{ly-0.6:.2f}" x2="{lx+5:.2f}" y2="{ly-0.6:.2f}" '
                   f'stroke="{col}" stroke-width="0.6"{dash}/>')
        out.append(_t(lx + 6.2, ly, lab, 1.7, "start", "fg", FONT))
        ly += 3.4
    return "".join(out)


def _p1():
    """Поправка курса: сколько сантиметров промаха снимает один импульс."""
    xs = [0.3 + i * (1.3 / 129.0) for i in range(130)]
    s10 = [(x, control.lateral_capacity(x, 1.0) * 100.0) for x in xs]
    s15 = [(x, control.lateral_capacity(x, 1.5) * 100.0) for x in xs]
    dots = [(P.NOMINAL_ROLL, control.lateral_capacity(P.NOMINAL_ROLL, 1.0) * 100.0,
             f"{control.lateral_capacity(P.NOMINAL_ROLL, 1.0)*100:.0f} см")]
    return plot(COL[0], ROW[0], PW, PH,
                "1. ПОПРАВКА КУРСА: сколько сантиметров промаха снимает импульс",
                "скорость ката, м/с", "поправка, см",
                [("осталось 1.0 м", s10, "fg"), ("осталось 1.5 м", s15, "fg-dash")],
                (0.3, 1.6), (0, 75), dots=dots)


def _p2():
    """Доступное Δv: до 1 м/с ограничено маховиком, выше — гироскопией."""
    xs = [0.3 + i * (1.7 / 129.0) for i in range(130)]
    cur = [(x, control.dv_friction_limited(x) * 100.0) for x in xs]
    return plot(COL[1], ROW[0], PW, PH,
                "2. ЧЕМ БЫСТРЕЕ КАТИТСЯ, ТЕМ ХУЖЕ СЛУШАЕТСЯ",
                "скорость ката, м/с", "Δv за импульс, см/с",
                [("предел сцепления", cur, "fg")],
                (0.3, 2.0), (0, 16),
                hlines=[(control.max_delta_v() * 100.0, "бюджет маховика")])


def _p3():
    """Радиус поворота: рулится только на малой скорости."""
    xs = [0.10 + i * (0.70 / 99.0) for i in range(100)]
    two = [(x, min(control.turn_radius(x, 2), 1.2)) for x in xs]
    one = [(x, min(control.turn_radius(x, 1), 1.2)) for x in xs]
    return plot(COL[0], ROW[1], PW, PH,
                "3. РУЛЬ: радиус поворота, шар на клавишах",
                "скорость ката, м/с", "радиус, м",
                [("две оси", two, "fg"), ("одна ось", one, "fg-dash")],
                (0.1, 0.8), (0, 1.2), legend="tl")


def _p4():
    """Удар по другому шару: сколько проедет поражённый."""
    xs = [0.1 + i * (1.1 / 109.0) for i in range(110)]
    cur = [(x, control.struck_travel(x)) for x in xs]
    return plot(COL[1], ROW[1], PW, PH,
                "4. ШАР ДОЕХАЛ И УДАРИЛ: насколько уедет поражённый шар",
                "скорость ведущего шара, м/с", "проедет, м",
                [("поражённый шар", cur, "fg")],
                (0.1, 1.2), (0, 5.0),
                hlines=[(2.54, "длина стола 2.54 м")])


def header():
    out = [_t(8.0, HEAD_Y, "APOOL — РАСЧЁТНЫЕ ХАРАКТЕРИСТИКИ", 3.0, "start", "fg", FONT, "bold"),
           _t(MM_W - 8.0, HEAD_Y, f"лист 2/2   ·   ревизия {P.REV}   ·   {P.DATE}   ·   "
                                  f"модель: params.py", 1.9, "end", "dim", MONO),
           f'<line x1="8" y1="15" x2="{MM_W-8}" y2="15" stroke="fg" stroke-width="0.4"/>']
    return "".join(out)


def notes():
    lines = [
        ("Модельная оценка, стенд не проверял: сцепление с сукном (μ = %.2f) и замедление качения "
         "%.2f м/с² — измеряются на первом прототипе, дальше модель калибруется по IMU."
         % (P.MU_CLOTH, P.ROLL_DECEL)),
        ("Внутренняя механика не толкает шар: центр масс не сдвинуть. Работает только момент → "
         "трение о сукно → кат, поэтому все кривые выходят из одного бюджета момента."),
        ("Все точки считаются из тех же параметров, что и чертёж: make fig пересобирает лист "
         "при любом изменении в params.py, расхождение ловится make verify."),
    ]
    out = []
    for i, l in enumerate(lines):
        out.append(_t(8.0, 196.0 + i * 3.4, l, 1.8, "start", "fg", FONT))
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
    write(sys.argv[1] if len(sys.argv) > 1 else "fig/apool-charts.svg")
