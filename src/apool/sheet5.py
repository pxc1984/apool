"""Пятый лист: радиальный ход груза (артикул pyr68_radial, итерация 12).

Четыре панели отвечают на вопросы, которые нельзя закрыть одной строкой:

1. Тяга по направлениям — 181 точка: доля |cos φ| и порог b/202.91 = 0.201.
   Мёртвая зона ±11.6° вокруг поперечного направления, покрытие 87.1%.
2. Время хода 0→12.05 мм против напряжения шины: 62 мс на 1S, 27 мс на 2S;
   окно дозы 15…96 мс — горизонтальными линиями, и отдельной линией полный
   цикл 62 + 45 = 106 мс, который в это окно НЕ влезает (лечение — сменный
   привод: перекидная пружина 58 мс, кулачок 57 мс).
3. Ток при ходе: пик stall 0.48 А в начале, спад по мере роста скорости.
4. v_min против выноса: парковка 0.032 мм (ниже 0.2 мм), полный ход 2.788 мм.

Все точки — из `apool.mass` и `apool.radial`; лист пересобирается `make fig`,
расхождение ловится `make verify`.
"""

import math

from . import params as P
from . import mass, radial
from .draw import MM_W, MM_H, FONT, MONO, _t
from .sheet2 import plot, HEAD_Y, PW, PH, COL, ROW

N = 181


def _p1():
    """Доля тяги по направлению 0…180° (181 точка) и мёртвая зона."""
    s = P.PYR68_RADIAL
    need = mass.thrust_gain_required(s)
    pts = [(i * 180.0 / (N - 1.0), mass.thrust_gain_by_angle(s, i * 180.0 / (N - 1.0)))
           for i in range(N)]
    dead = mass.dead_zone_deg(s)
    return plot(COL[0], ROW[0], PW, PH,
                "1. ТЯГА ПО НАПРАВЛЕНИЮ: |cos φ|, 181 ТОЧКА",
                "угол к направляющей φ, °", "доля полной тяги",
                [("|cos φ|", pts, "acc")],
                (0.0, 180.0), (0.0, 1.05),
                hlines=[(need, "нужно %.3f (b / 202.91)" % need)],
                dots=[(90.0 - dead, need, "мёртвая зона ±%.1f°" % dead),
                      (90.0 + dead, need, "")],
                legend="bl")


def _p2():
    """Время хода против напряжения шины; окно дозы 15…96 мс."""
    s = P.PYR68_RADIAL
    vs = [3.0 + i * 4.4 / 59.0 for i in range(60)]
    cur = [(v, radial.stroke_time_s(s, v) * 1000.0) for v in vs]
    t37 = radial.stroke_time_s(s, P.MS_BATT_V) * 1000.0
    cyc = radial.cycle_time_ms(s)
    return plot(COL[1], ROW[0], PW, PH,
                "2. ХОД 12.05 мм: ВРЕМЯ ПРОТИВ ШИНЫ, ОКНО 15…96 мс",
                "напряжение шины, В", "время хода, мс",
                [("рейка m0.5 z18", cur, "fg")],
                (3.0, 7.4), (0.0, 120.0),
                hlines=[(96.0, "верх окна 96 мс"), (15.0, "низ окна 15 мс"),
                        (cyc, "цикл %.0f мс — за окном дозы" % cyc)],
                dots=[(P.MS_BATT_V, t37, "%.0f мс на 1S" % t37)],
                legend="tr")


def _p3():
    """Ток при ходе: пик stall и спад."""
    s = P.PYR68_RADIAL
    curve = radial.stroke_curve(s)
    step = max(1, len(curve) // 400)
    pts = [(t * 1000.0, i * 1000.0) for t, x, v, i in curve[::step]]
    peak = radial.peak_current_a(s) * 1000.0
    return plot(COL[0], ROW[1], PW, PH,
                "3. ТОК ПРИ ХОДЕ: ПИК STALL, СПАД ПО СКОРОСТИ",
                "время, мс", "ток мотора, мА",
                [("I = (V − K·ω)/R", pts, "acc")],
                (0.0, max(20.0, pts[-1][0])), (0.0, 550.0),
                hlines=[(peak, "stall %.0f мА при 3.7 В" % peak)],
                legend="br")


def _p4():
    """v_min против выноса; достижимые состояния радиального хода."""
    s = P.PYR68_RADIAL
    e_max = s.stroke_mm * 1.1
    es = [i * e_max / (N - 1.0) for i in range(N)]
    cur = [(e, mass.v_min_for_e_mm(e, s) * 1000.0) for e in es]
    st = mass.com_offset_states(s)
    dots = [(st[0][1], st[0][2] * 1000.0, "парковка %.0f мм/с" % (st[0][2] * 1000.0)),
            (st[2][1], st[2][2] * 1000.0, "полный ход %.0f мм/с" % (st[2][2] * 1000.0))]
    return plot(COL[1], ROW[1], PW, PH,
                "4. v_min ПРОТИВ ВЫНОСА: ПАРКОВКА НИЖЕ 0.2 мм",
                "вынос ЦМ e, мм", "v_min, мм/с",
                [("sqrt(4·g·e/(1+c))", cur, "fg")],
                (0.0, e_max), (0.0, 360.0),
                hlines=[(mass.v_min_for_e_mm(0.2, s) * 1000.0, "e = 0.2 мм")],
                dots=dots, legend="tl")


def header():
    out = [_t(8.0, HEAD_Y, "APOOL — РАДИАЛЬНЫЙ ХОД ГРУЗА: Ø68, 281 г",
              3.0, "start", "fg", FONT, "bold"),
           _t(MM_W - 8.0, HEAD_Y, f"лист 5/5   ·   ревизия {P.REV}   ·   {P.DATE}   ·   "
                                  f"модель: mass.py + radial.py", 1.9, "end", "dim", MONO),
           f'<line x1="8" y1="15" x2="{MM_W-8}" y2="15" stroke="fg" stroke-width="0.4"/>']
    return "".join(out)


def notes():
    s = P.PYR68_RADIAL
    t = radial.stroke_time_s(s) * 1000.0
    tr = radial.return_time_s(s) * 1000.0
    e_park = mass.com_offset_mm(s)
    e_full = mass.com_offset_states(s)[2][1]
    lo, hi = P.RADIAL_D_BAND_MM
    lines = [
        (f"{s.label}: ползун Ø{s.load_d_mm:.1f}×{s.load_len_mm:.2f} мм, {s.load_g:.0f} г, "
         f"ход {s.stroke_mm:.2f} мм, привод «{s.drive}»."),
        (f"Парковка e = {e_park:.3f} мм без тока (кольцо {mass.ring_g(s):.1f} г), полный ход "
         f"e = {e_full:.3f} мм, v_min = {mass.v_min_for_e_mm(e_full, s):.3f} м/с; "
         f"рабочая полоса выноса d = {lo:.1f}…{hi:.1f} мм (наш {s.stroke_mm:.2f} — в полосе)."),
        (f"Ход {t:.1f} мс на {P.MS_BATT_V:.1f} В и "
         f"{radial.stroke_time_s(s, 2*P.MS_BATT_V)*1000:.1f} мс на 2S, возврат пружиной "
         f"{tr:.1f} мс без тока; полный цикл {radial.cycle_time_ms(s):.1f} мс — за окном "
         f"{P.RADIAL_CYCLE_LIMIT_MS:.0f} мс, лечение: перекидная пружина 58 мс / кулачок 57 мс."),
        (f"Пик {radial.peak_current_a(s):.2f} А / {radial.peak_power_w(s):.2f} Вт, "
         f"удержание выноса {radial.hold_current_a(s)*1000:.0f} мА (в парковке 0), "
         f"энергия хода {radial.energy_per_cycle_j(s)*1000:.0f} мДж."),
        (f"Мёртвая зона ±{mass.dead_zone_deg(s):.1f}° вокруг поперечного направления "
         f"(покрытие {mass.pose_coverage(s)*100:.1f}%), предел по тяге "
         f"{mass.speed_ceiling_mps(s):.2f} м/с, рабочая оценка "
         f"{mass.speed_estimate_mps(s):.2f} м/с. Слепой толчок 0/36 — ограничение фазы."),
    ]
    out = []
    for i, l in enumerate(lines):
        out.append(_t(8.0, 160.0 + i * 5.0, l, 1.8, "start", "fg", FONT))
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
    write(sys.argv[1] if len(sys.argv) > 1 else "fig/apool-radial.svg")
