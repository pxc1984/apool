"""Второй лист: расчётные характеристики графиками.

Таблицы, где одна величина меняется, а остальные пропорционально тянутся
за ней, ничего не сообщают. Поэтому зависимости рисуются кривыми по 100+
точкам из той же модели, что и чертёж: меняется параметр — меняется кривая.

На этом листе только то, что выводится без допущений о тяге: удар по другому
шару, пятно контакта, порог сцепления и скорость в режиме удержания (последняя
помечена как гипотетическая горизонтальная ось).
"""

import math

from . import params as P
from . import control, impact
from .draw import MM_W, MM_H, FONT, MONO, _t

# поля листа
HEAD_Y = 12.0
PW, PH = 126.0, 50.0
COL = (20.0, 160.0)
ROW = (24.0, 92.0)


def _ticks(lo, hi, n=6):
    """Круглые деления: 1, 2, 5, 10 от порядка шага."""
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


def _col(style):
    """Цвет линии: fg, fg2, fg3 — три оттенка, acc — акцент."""
    if style.startswith("acc"):
        return "acc"
    return {"fg2": "fg2", "fg3": "fg3"}.get(style, "fg")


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
    for v in _ticks(ylim[0], ylim[1]):
        out.append(f'<line x1="{x0}" y1="{Y(v):.2f}" x2="{x0+w:.2f}" y2="{Y(v):.2f}" '
                   f'stroke="grid" stroke-width="0.18"/>')
        out.append(_t(x0 - 1.6, Y(v) + 0.65, _fmt(v), 1.75, "end", "dim", MONO))
    for v in _ticks(xlim[0], xlim[1]):
        out.append(f'<line x1="{X(v):.2f}" y1="{y0}" x2="{X(v):.2f}" y2="{y0+h:.2f}" '
                   f'stroke="grid" stroke-width="0.18"/>')
        out.append(_t(X(v), y0 + h + 3.4, _fmt(v), 1.75, "middle", "dim", MONO))
    out.append(f'<rect x="{x0}" y="{y0}" width="{w}" height="{h}" fill="none" '
               f'stroke="dim" stroke-width="0.3"/>')
    out.append(_t(x0 + w / 2, y0 + h + 8.4, xlab, 1.9, "middle", "fg", FONT))
    out.append(f'<text x="{x0-9.6:.2f}" y="{y0+h/2:.2f}" font-size="1.9" font-family="{FONT}" '
               f'fill="fg" text-anchor="middle" transform="rotate(-90 {x0-9.6:.2f} {y0+h/2:.2f})">'
               f'{ylab}</text>')
    for v, lab in hlines:
        out.append(f'<line x1="{x0}" y1="{Y(v):.2f}" x2="{x0+w:.2f}" y2="{Y(v):.2f}" '
                   f'stroke="acc" stroke-width="0.32" stroke-dasharray="2.2 1.2"/>')
        out.append(_t(x0 + w - 1.0, Y(v) - 1.0, lab, 1.7, "end", "acc", FONT))
    for lab, pts, style in series:
        d = " ".join(f"{'M' if i == 0 else 'L'} {X(px):.2f} {Y(py):.2f}"
                     for i, (px, py) in enumerate(pts))
        dash = ' stroke-dasharray="2.4 1.3"' if style.endswith("dash") else ""
        col = _col(style)
        out.append(f'<path d="{d}" fill="none" stroke="{col}" stroke-width="0.55" '
                   f'stroke-linejoin="round"{dash}/>')
    for px, py, lab in dots:
        out.append(f'<circle cx="{X(px):.2f}" cy="{Y(py):.2f}" r="1.1" fill="fg"/>')
        if lab:
            out.append(_t(X(px) + 2.4, Y(py) - 1.6, lab, 1.75, "start", "fg", MONO, "bold"))
    lw = max(6.2 + len(lab) * 0.95 for lab, _, _ in series)
    if legend == "tr":
        lx, ly = x0 + w - 2.2 - lw, y0 + 3.0
    elif legend == "bl":
        lx, ly = x0 + 2.6, y0 + h - 3.4 * len(series) + 1.0
    else:
        lx, ly = x0 + 2.6, y0 + 3.0
    out.append(f'<rect x="{lx-1.6:.2f}" y="{ly-2.0:.2f}" width="{lw+2.6:.2f}" '
               f'height="{3.4*len(series)+1.2:.2f}" fill="bg" fill-opacity="0.92" stroke="none"/>')
    ly = ly + 0.8
    for lab, pts, style in series:
        dash = ' stroke-dasharray="2.4 1.3"' if style.endswith("dash") else ""
        col = _col(style)
        out.append(f'<line x1="{lx:.2f}" y1="{ly-0.6:.2f}" x2="{lx+5:.2f}" y2="{ly-0.6:.2f}" '
                   f'stroke="{col}" stroke-width="0.6"{dash}/>')
        out.append(_t(lx + 6.2, ly, lab, 1.7, "start", "fg", FONT))
        ly += 3.4
    return "".join(out)


def _p1():
    """Удар по другому шару: сколько проедет поражённый. COR 0.78 [дано]."""
    xs = [0.1 + i * (1.1 / 109.0) for i in range(110)]
    cur = [(x, control.struck_travel(x)) for x in xs]
    return plot(COL[0], ROW[0], PW, PH,
                "1. ШАР ДОЕХАЛ И УДАРИЛ: путь поражённого при COR 0.78",
                "скорость ведущего шара, м/с", "проедет, м",
                [("поражённый шар", cur, "fg")],
                (0.1, 1.2), (0, 5.0),
                hlines=[(2.54, "длина стола 2.54 м")])


def _p2():
    """Пятно контакта шар-шар по пиковой силе: на разбое оно со стенкой."""
    xs = [0.5 + i * (7.5 / 149.0) for i in range(150)]
    cur = [(x, 2.0 * impact.hertz(x, impact.contact_time(x))[1] * 1000.0) for x in xs]
    return plot(COL[1], ROW[0], PW, PH,
                "2. ПЯТНО КОНТАКТА НА УДАРЕ (пик Герца): растёт как v^0.4",
                "скорость удара, м/с", "диаметр пятна, мм",
                [("шар-шар, 2a", cur, "fg")],
                (0.5, 8.0), (0, 9.0),
                hlines=[(P.WALL, "стенка 7.5 мм")])


def _p3():
    """Режим удержания: скорость шара от оборотов маховика (гипотетическая ось Y)."""
    xs = [i * 1500.0 / 149.0 for i in range(150)]
    cur = [(x, abs(control.hold_roll_speed(x)) * 1000.0) for x in xs]
    return plot(COL[0], ROW[1], PW, PH,
                "3. РЕЖИМ УДЕРЖАНИЯ (ось поперёк кату): v линейно по оборотам",
                "обороты маховика, об/мин", "скорость шара, мм/с",
                [("v при удержании", cur, "fg")],
                (0, 1500), (0, 105.0),
                dots=[(P.OMEGA_CLEAN_RPM, abs(control.hold_roll_speed()) * 1000.0,
                       f"{abs(control.hold_roll_speed())*1000:.1f} мм/с")])


def _p4():
    """Порог сцепления против момента трения: порог выше в (I+m r²)/(m r²) раз."""
    mus = [0.05 + i * (0.35 / 149.0) for i in range(150)]
    slip = [(m, m * P.G * (control.ball_inertia() + (P.BALL_M / 1000.0) * control.outer_r() ** 2)
             / control.outer_r() * 1000.0) for m in mus]
    fric = [(m, m * (P.BALL_M / 1000.0) * P.G * control.outer_r() * 1000.0) for m in mus]
    return plot(COL[1], ROW[1], PW, PH,
                "4. ДВА РАЗНЫХ ПОРОГА: срыв в скольжение выше трения в 1/(1−КПД) раз",
                "коэффициент трения μ", "момент, мН·м",
                [("срыв (I+m·r²)/r", slip, "fg"), ("трение μ·m·g·r", fric, "fg-dash")],
                (0.05, 0.40), (0, 30.0), legend="tl")


def _p5():
    """Гиромомент на оси Z при кате: доля сцепления μ·m·g по скорости."""
    xs = [i * 2.0 / 149.0 for i in range(150)]
    cur = [(x, control.gyro_slip_fraction(x) * 100.0) for x in xs if x > 1e-6]
    v_hold = abs(control.hold_roll_speed())
    return plot(20.0, 158.0, 266.0, 22.0,
                "5. ГИРОМОМЕНТ НА ОСИ Z ПРИ КАТЕ: 99% СЦЕПЛЕНИЯ УЖЕ НА 1 м/с",
                "скорость качения, м/с", "доля μ·m·g, %",
                [("|Ω×L| / (μ·m·g·R)", cur, "fg")],
                (0.0, 2.0), (0, 200.0),
                hlines=[(100.0, "предел чистого качения")],
                dots=[(1.0, control.gyro_slip_fraction(1.0) * 100.0,
                       f"{control.gyro_slip_fraction(1.0)*100:.0f}% на 1 м/с"),
                      (v_hold, control.gyro_slip_fraction(v_hold) * 100.0,
                       f"{control.gyro_slip_fraction(v_hold)*100:.1f}% удержание")],
                legend="tl")


def header():
    out = [_t(8.0, HEAD_Y, "APOOL — РАСЧЁТНЫЕ ХАРАКТЕРИСТИКИ", 3.0, "start", "fg", FONT, "bold"),
           _t(MM_W - 8.0, HEAD_Y, f"лист 2/3   ·   ревизия {P.REV}   ·   {P.DATE}   ·   "
                                  f"модель: params.py", 1.9, "end", "dim", MONO),
           f'<line x1="8" y1="15" x2="{MM_W-8}" y2="15" stroke="fg" stroke-width="0.4"/>']
    return "".join(out)


def notes():
    lines = [
        ("Модельная оценка, стенд не проверял: μ = %.2f и замедление качения %.2f м/с² — "
         "измеряются на первом прототипе, дальше модель калибруется по IMU."
         % (P.MU_CLOTH, P.ROLL_DECEL)),
        ("Панели 3 и 5 — про разные оси: 3 — гипотетическая горизонтальная ось (тяга есть), "
         "5 — нынешняя Z, где статической тяги нет, но при кате ось наклоняется и гиромомент "
         "съедает сцепление уже на 1 м/с."),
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
    for fn in (_p1, _p2, _p3, _p4, _p5):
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
