"""Четвёртый лист: кривые варианта 4.1 — эксцентриковый груз на диске.

Лист отвечает на те вопросы, где одна строка таблицы врёт:

1. тяга против азимута привода: у диска она одна во всех направлениях, у
   рейки падает до нуля, когда ось рейки смотрит вдоль кату;
2. время переворота выноса на 180° против напряжения шины: на 1S 3.7 В мотор
   раскручивается не на паспортные 1000 об/мин, а на 561, и время растёт;
3. ток удержания выноса горизонтально против скорости ката: поперечная тяга
   бесплатна по скорости, продольная упирается в линию мотор-скорость;
4. минимальная скорость, при которой шар перекатывается через свою тяжёлую
   сторону, против остаточного выноса ЦМ: красная линия проекта — 0.2 мм.

Все точки — из `apool.mass`; лист пересобирается `make fig`, расхождение
ловится `make verify`.
"""

import math

from . import params as P
from . import mass
from .draw import MM_W, MM_H, FONT, MONO, _t
from .sheet2 import plot, HEAD_Y, PW, PH, COL, ROW

N = 220          # точек на кривую: пропорциональная таблица ничего не сообщает


def _p1():
    """Тяга от угла между осью привода и осью кату: диск против рейки."""
    rows = {r["name"]: r for r in mass.mechanism_rows()}
    a_disc = rows["диск с грузом (4.1)"]["accel_mps2"]
    a_rack = rows["рейка m0.5 z12 (4.0)"]["accel_mps2"]
    xs = [i * 90.0 / (N - 1.0) for i in range(N)]
    series = [
        ("диск: любой азимут", [(x, a_disc) for x in xs], "acc"),
        ("рейка: |cos φ|", [(x, a_rack * mass.azimuth_fraction_rack(x)) for x in xs], "fg"),
    ]
    return plot(COL[0], ROW[0], PW, PH,
                "1. ТЯГА ОТ ОРИЕНТАЦИИ: У ДИСКА РОВНО, У РЕЙКИ НУЛЬ",
                "угол между осью привода и осью кату, °", "разгон шара, м/с²",
                series, (0.0, 90.0), (0.0, 2.0),
                hlines=[(mass.slip_ceiling(), f"потолок μ·g = {mass.slip_ceiling():.2f}")],
                dots=[(0.0, a_disc, f"диск {a_disc:.2f}"),
                      (90.0, 0.0, "рейка: 0")],
                legend="tr")


def _p2():
    """Время переворота 180° от напряжения шины: паспорт не переносится на 1S."""
    vs = [3.0 + i * 3.0 / 59.0 for i in range(60)]
    cur = [(v, mass.flip_time_s(v) * 1000.0) for v in vs]
    t37 = mass.flip_time_s(P.MS_BATT_V) * 1000.0
    return plot(COL[1], ROW[0], PW, PH,
                "2. ПЕРЕВОРОТ 180°: НА 1S 3.7 В МЕДЛЕННЕЕ ПАСПОРТА",
                "напряжение шины, В", "время переворота, мс",
                [("180° с грузом 40 г", cur, "fg")],
                (3.0, 6.0), (0.0, 300.0),
                hlines=[(100.0, "принято 100 мс")],
                dots=[(P.MS_BATT_V, t37, f"{t37:.0f} мс на 3.7 В")],
                legend="tr")


def _p3():
    """Ток удержания выноса горизонтально: где кончается продольная тяга."""
    vs = [i * 1.7 / (N - 1.0) for i in range(N)]
    cur = [(v, mass.hold_current_a(v) * 1000.0) for v in vs]
    return plot(COL[0], ROW[1], PW, PH,
                "3. ДЕРЖАТЬ ВЫНОС ГОРИЗОНТАЛЬНО: ТОК ПРОТИВ СКОРОСТИ",
                "скорость качения, м/с", "ток мотора, мА",
                [("I = (V − K·ω)/R", cur, "acc")],
                (0.0, 1.7), (0.0, 800.0),
                hlines=[(mass.motor_stall_current_a() * 1000.0,
                         f"stall {mass.motor_stall_current_a()*1000:.0f} мА")],
                dots=[(1.0, mass.hold_current_a(1.0) * 1000.0,
                       f"{mass.hold_current_a(1.0)*1000:.0f} мА на 1 м/с"),
                      (mass.hold_limit_mps(), mass.motor_stall_current_a() * 1000.0,
                       f"предел {mass.hold_limit_mps():.2f} м/с")],
                legend="tl")


def _p4():
    """v_min против остаточного выноса: где кончается «биток»."""
    es = [i * 0.30 / (N - 1.0) for i in range(N)]
    cur = [(e, mass.v_min_for_e_mm(e) * 1000.0) for e in es]
    return plot(COL[1], ROW[1], PW, PH,
                "4. v_min ОТ ОСТАТОЧНОГО ВЫНОСА ЦМ: КРАСНАЯ ЛИНИЯ 0.2 мм",
                "остаточный вынос e, мм", "v_min, мм/с",
                [("sqrt(4·g·e/(1+i))", cur, "fg")],
                (0.0, 0.30), (0.0, 100.0),
                hlines=[(mass.v_min_for_e_mm(0.2) * 1000.0, "e = 0.2 мм: красная линия")],
                dots=[(mass.com_offset_mm(), mass.v_min_mps() * 1000.0,
                       f"{mass.v_min_mps()*1000:.0f} мм/с при e={mass.com_offset_mm():.3f}")],
                legend="tl")


def header():
    out = [_t(8.0, HEAD_Y, "APOOL — ВАРИАНТ 4.1: ГРУЗ НА ДИСКЕ", 3.0, "start", "fg", FONT, "bold"),
           _t(MM_W - 8.0, HEAD_Y, f"лист 4/4   ·   ревизия {P.REV}   ·   {P.DATE}   ·   "
                                  f"модель: mass.py", 1.9, "end", "dim", MONO),
           f'<line x1="8" y1="15" x2="{MM_W-8}" y2="15" stroke="fg" stroke-width="0.4"/>']
    return "".join(out)


def notes():
    lines = [
        (f"Груз — сектор кольца 40 г, {P.MS_LOAD_R1_MM:.0f}..{P.MS_LOAD_R2_MM:.1f} мм, "
         f"{P.MS_LOAD_ANGLE_DEG:.1f}°, {P.MS_LOAD_T_MM:.0f} мм по оси: габарит "
         f"{mass.load_envelope_mm():.2f} мм при радиусе полости {mass.inner_r_mm():.2f} мм, "
         f"вынос ЦМ {mass.max_offset_mm():.1f} мм, момент {mass.torque_nm()*1000:.2f} мН·м, "
         f"разгон {mass.accel_mps2():.2f} м/с² в ЛЮБОМ азимуте, знак любой. У рейки тот же "
         "момент давал 0.87 м/с², но на одной прямой, и в 30% ориентаций — ноль."),
        ("Переворот 180° на 1S 3.7 В — 91 мс при 561 холостых об/мин против нужных "
         "300. Паспортные 1000 об/мин относятся к 6 В; на 3.7 В их нет, и в модели "
         "они больше не подставляются."),
        ("Держать вынос горизонтально — значит крутить мотор против рамы со "
         f"скоростью v/r. На 1 м/с это {mass.hold_current_a(1.0)*1000:.0f} мА; "
         f"выше {mass.hold_limit_mps():.2f} м/с момента не хватает — продольная "
         "тяга кончается. Поперечная не требует вращения вовсе."),
        ("Остаточный вынос e = 0.006 мм после подгонки шайбами (без подгонки "
         "0.03 мм) — ниже красной линии 0.2 мм. v_min = 0.013 м/с: медленнее шар "
         "может встать тяжёлой стороной вниз, но сукно останавливает его раньше."),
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
