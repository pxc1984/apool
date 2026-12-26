"""Как именно получается момент: магнитная цепь -> ток -> провод -> батарея.

Здесь то, чего не было в первой редакции записки: 60 мН·м на бумаге ничего не
значит, пока не сказано, каким током они берутся, каким проводом, от какого
напряжения и что за это придётся заплатить просадкой и нагревом.

Все формулы — аналитические, без FEM. Числа помечены в docs/chain.md как
[дано] (взято типовым и проверяется на макете) или [выведено].
"""

import math

from . import params as P
from . import control
from .ball import rotor_inertia


def active_sides():
    """Сколько проводников реально работает в зазоре: две стороны на катушку."""
    return 2 * P.COILS_PER_PHASE * P.PHASES


def torque_const(turns=None):
    """Постоянная момента, Н·м/А: k_t = N·B·l·r_ср.

    Сила на проводник F = B·I·l, момент F·r. Двенадцать пар полюсов (24 магнита)
    дают двенадцать катушек, в зазоре работают обе стороны каждой.
    """
    n = P.COIL_TURNS if turns is None else turns
    return (active_sides() * P.MAG_B_GAP * (P.MAG_BAND_MM / 1000.0)
            * (P.MAG_R_MEAN_MM / 1000.0) * n)


def phase_current(tau=None, turns=None):
    """Ток, нужный для момента tau. Это и главное ограничение схемы."""
    tau = P.TAU_DUMP if tau is None else tau
    return tau / torque_const(turns)


def wire_res_per_m(d_mm=None):
    d = (P.WIRE_D_MM if d_mm is None else d_mm) / 1000.0
    return P.RHO_CU / (math.pi * (d / 2.0) ** 2)


def phase_resistance(turns=None):
    """Активное сопротивление фазы: 4 катушки последовательно."""
    n = P.COIL_TURNS if turns is None else turns
    return wire_res_per_m() * n * P.COILS_PER_PHASE * (P.MEAN_TURN_MM / 1000.0)


def bemf(rpm=None, turns=None):
    """Противо-ЭДС на оборотах: k_e = k_t в системе СИ."""
    rpm = P.OMEGA_CLEAN_RPM if rpm is None else rpm
    return torque_const(turns) * rpm * 2.0 * math.pi / 60.0


def bus_min(turns=None, rpm=None):
    """Минимальное напряжение шины в момент сброса.

    six-step: в любой момент ток идёт через две фазы последовательно, поэтому
    падение на меди — 2·I·R_фазы (линейное, а не фазное), плюс BEMF и запас.
    """
    i = phase_current(turns=turns)
    return P.CONDUCTING_PHASES * i * phase_resistance(turns) + bemf(rpm, turns) + P.BUS_MARGIN


def pack_esr():
    return P.PACK_S * P.ESR_CELL


def pack_nominal():
    return P.PACK_S * 3.7


def sag(current=None):
    """Просадка на внутреннем сопротивлении сборки при импульсе."""
    i = phase_current() if current is None else current
    return i * pack_esr()


def dump_time():
    """Длительность сброса при моменте TAU_DUMP, если тормозить моментом пары."""
    return control.max_delta_v() * control.effective_arm() / P.TAU_DUMP


def cap_for(ripple=0.4):
    """Ёмкость, которая держит импульс: C = I·t/ΔU.

    Без неё сборка 40 мА·ч просаживается на вольты и сброс не добирает момент.
    """
    return phase_current() * dump_time() / ripple


def copper_loss():
    """Джоулево тепло на один сброс: I²·R на проводящих фазах за время t.

    six-step: в любой момент проводят две фазы последовательно — P = 2·I²·R_ф.
    Масса меди при этом считается по всем трём фазам (она вся в обмотке),
    поэтому нагрев = 2·I²·R·t / (m_Cu·c).
    """
    return P.CONDUCTING_PHASES * phase_current() ** 2 * phase_resistance() * dump_time()


def copper_mass():
    """Масса меди обмотки — она же тепловая инерция импульса."""
    length = P.COIL_TURNS * P.PHASES * P.COILS_PER_PHASE * (P.MEAN_TURN_MM / 1000.0)
    area = math.pi * (P.WIRE_D_MM / 1000.0 / 2.0) ** 2
    return length * area * 8960.0


def temperature_rise(cycles=1):
    """Нагрев меди за cycles сбросов без отвода тепла, К."""
    return cycles * copper_loss() / (copper_mass() * 385.0)


def chain():
    """Строки для отчёта: (что, значение, откуда)."""
    i = phase_current()
    return [
        ("1. Магнитный зазор", f"{P.MAG_B_GAP:.2f} Тл", "дано: N42 6.5x2x2, зазор 0.6 мм"),
        ("2. Постоянная момента", f"{torque_const()*1000:.1f} мН·м/А",
         f"24 проводника × B × {P.MAG_BAND_MM:.0f} мм × r{P.MAG_R_MEAN_MM:.1f} × {P.COIL_TURNS} витков"),
        ("3. Ток сброса", f"{i:.1f} А", f"{P.TAU_DUMP*1000:.0f} мН·м / k_t"),
        ("4. Провод", f"{P.WIRE_D_MM:.2f} мм, {wire_res_per_m():.3f} Ом/м",
         f"плотность тока {i / (math.pi*(P.WIRE_D_MM/2000.0)**2)/1e6:.0f} А/мм² (импульс 4 мс)"),
        ("5. Фаза", f"{phase_resistance():.2f} Ом",
         f"{P.COILS_PER_PHASE} катушки × {P.COIL_TURNS} витков × {P.MEAN_TURN_MM:.0f} мм"),
        ("6. Падение на меди", f"{P.CONDUCTING_PHASES*i*phase_resistance():.2f} В", "2·I·R (six-step)"),
        ("7. Противо-ЭДС", f"{bemf():.2f} В", f"k_e·ω, {P.OMEGA_CLEAN_RPM} об/мин"),
        ("8. Шина", f"{bus_min():.2f} В минимум", "2·I·R + BEMF + запас"),
        ("9. Сборка", f"{P.PACK_S}S, {pack_nominal():.1f} В, {P.CELL_AH*1000:.0f} мА·ч",
         f"ESR {pack_esr():.2f} Ом -> просадка {sag():.2f} В"),
        ("10. Буферная ёмкость", f"{cap_for()*1e3:.0f} мФ", "I·t/ΔU при ΔU 0.4 В"),
        ("11. Сброс", f"{dump_time()*1000:.1f} мс",
         f"ΔL/τ; шар за это время повернётся на "
         f"{math.degrees(control.rolling_spin(1.0)*dump_time()):.1f}° при 1 м/с"),
        ("12. Нагрев меди", f"{copper_loss()*1000:.0f} мДж за сброс",
         f"+{temperature_rise():.2f} К, медь {copper_mass()*1000:.1f} г"),
    ]


def table(turns=(12, 16, 20, 24, 30, 40)):
    """Как выбор числа витков разменивает ток на сопротивление и шину.

    Строки не пропорциональны: k_t линейно по виткам, сопротивление — по
    квадрату, поэтому I·R постоянно, а шина растёт только за счёт BEMF.
    Развилка — ток и масса меди, а не «упор в 7.4 В»: до напряжения сборки
    не доходит ни одна строка (максимум ~3.8 В при 40 витках).
    """
    out = []
    for n in turns:
        out.append((n, phase_current(turns=n), phase_resistance(turns=n), bus_min(turns=n)))
    return out
