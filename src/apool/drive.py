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
from .ball import ballast_hub_mass, rotor_inertia


def active_sides():
    """Сколько сторон катушек реально работает в зазоре.

    Две стороны на катушку, но в любой момент six-step проводит только две из
    трёх фаз, поэтому сторон 2·4·2 = 16, а не 2·4·3 = 24. Три фазы работали бы
    только при синусоидальном управлении, и тогда падение на меди было бы 3·I·R.
    """
    return 2 * P.COILS_PER_PHASE * P.CONDUCTING_PHASES


def torque_const(turns=None):
    """Постоянная момента, Н·м/А: k_t = N_акт·B·l·r_ср·n.

    Сила на проводник F = B·I·l, момент F·r. Двенадцать пар полюсов (24 магнита)
    дают двенадцать катушек, но ток идёт через две фазы из трёх.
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


def copper_mass(turns=None):
    """Масса меди обмотки — она же тепловая инерция импульса.

    Считается в params.winding_copper_mass(): одно число для бюджета масс и
    для нагрева, чтобы 6.756 г меди нигде не расходились с 6.76 г.
    """
    return P.winding_copper_mass(turns)


def cell_current_limit():
    """Импульсный предел сборки, А: [дано] 107C от 40 мА·ч = 4.28 А."""
    return P.CELL_PULSE_C * P.CELL_AH


def c_rate(turns=None):
    """Скорость разряда, которой требует ток сброса, в C."""
    return phase_current(turns=turns) / P.CELL_AH


def torque_cap_for_pack(turns=None):
    """Максимальный момент, который сборка отдаёт по C-rate, Н·м."""
    return torque_const(turns) * cell_current_limit()


def feasibility(turns=None):
    """Проверка цепочки: проходит ли требование TAU_DUMP по току и шине.

    Возвращает словарь с числами и причинами отказа. Развилка честная: при
    20 витках 60 мН·м требует 162C против предела 107C — не обеспечено; при
    40 витках ток 3.2 А проходит (81C), но это 13.5 г меди и 5.26 В шины, а
    окно обмотки в модели не посчитано. Витки — не «подобрать красиво», а
    обмен тока на медь и напряжение.
    """
    n = P.COIL_TURNS if turns is None else turns
    i = phase_current(turns=n)
    copper_g = copper_mass(n) * 1000.0
    extra_g = copper_g - copper_mass() * 1000.0
    hub_left_g = ballast_hub_mass() * 1000.0 - max(0.0, extra_g)
    reasons = []
    if i > cell_current_limit():
        reasons.append(f"ток {i:.2f} А = {c_rate(n):.0f}C > {P.CELL_PULSE_C:.0f}C "
                       f"({cell_current_limit():.2f} А)")
    if bus_min(turns=n) > pack_nominal():
        reasons.append(f"шина {bus_min(turns=n):.2f} В > сборки {pack_nominal():.1f} В")
    if hub_left_g < 0.0:
        reasons.append(f"лишняя медь {extra_g:.2f} г не вычитается из балласта ступицы")
    return {
        "turns": n,
        "current": i,
        "c_rate": c_rate(n),
        "copper_g": copper_g,
        "hub_ballast_g": hub_left_g,
        "torque_cap": torque_cap_for_pack(n),
        "bus": bus_min(turns=n),
        "feasible": not reasons,
        "reasons": reasons,
        # окно обмотки не смоделировано: Ø30×1.2 и 12 катушек без паза
        "notes": ["окно обмотки не посчитано; медь добирается из балласта ступицы"],
    }


def temperature_rise(cycles=1):
    """Нагрев меди за cycles сбросов без отвода тепла, К."""
    return cycles * copper_loss() / (copper_mass() * 385.0)


def chain():
    """Строки для отчёта: (что, значение, откуда)."""
    i = phase_current()
    return [
        ("1. Магнитный зазор", f"{P.MAG_B_GAP:.2f} Тл", "дано: N42 6.5x2x2, зазор 0.6 мм"),
        ("2. Постоянная момента", f"{torque_const()*1000:.2f} мН·м/А",
         f"{active_sides()} проводников × B × {P.MAG_BAND_MM:.0f} мм × r{P.MAG_R_MEAN_MM:.1f} × {P.COIL_TURNS} витков"),
        ("3. Ток сброса", f"{i:.1f} А", f"{P.TAU_DUMP*1000:.0f} мН·м / k_t"),
        ("4. Провод", f"{P.WIRE_D_MM:.2f} мм, {wire_res_per_m():.3f} Ом/м",
         f"плотность тока {i / (math.pi*(P.WIRE_D_MM/2000.0)**2)/1e6:.0f} А/мм² (импульс 4 мс)"),
        ("5. Фаза", f"{phase_resistance():.2f} Ом",
         f"{P.COILS_PER_PHASE} катушки × {P.COIL_TURNS} витков × {P.MEAN_TURN_MM:.0f} мм"),
        ("6. Падение на меди", f"{P.CONDUCTING_PHASES*i*phase_resistance():.2f} В", "2·I·R (six-step)"),
        ("7. Противо-ЭДС", f"{bemf():.2f} В", f"k_e·ω, {P.OMEGA_CLEAN_RPM} об/мин"),
        ("8. Шина", f"{bus_min():.2f} В минимум", "2·I·R + BEMF + запас"),
        ("9. Сборка", f"{P.PACK_S}S, {pack_nominal():.1f} В, {P.CELL_AH*1000:.0f} мА·ч",
         f"ESR {pack_esr():.2f} Ом -> просадка {sag():.2f} В, C-rate {c_rate():.0f}C при пределе {P.CELL_PULSE_C:.0f}C"),
        ("10. Буферная ёмкость", f"{cap_for()*1e3:.0f} мФ", "I·t/ΔU при ΔU 0.4 В"),
        ("11. Сброс", f"{dump_time()*1000:.1f} мс",
         f"ΔL/τ; шар за это время повернётся на "
         f"{math.degrees(control.rolling_spin(1.0)*dump_time()):.1f}° при 1 м/с"),
        ("12. Нагрев меди", f"{copper_loss()*1000:.0f} мДж за сброс",
         f"+{temperature_rise():.2f} К, медь {copper_mass()*1000:.2f} г"),
    ]


def table(turns=(12, 16, 20, 24, 30, 40)):
    """Как выбор числа витков разменивает ток на сопротивление, шину и медь.

    Строки не пропорциональны: k_t линейно по виткам, сопротивление — по
    квадрату, поэтому I·R постоянно, а шина растёт только за счёт BEMF.
    Развилка — ток (C-rate) и масса меди, а не «упор в 7.4 В»: максимум
    таблицы 5.26 В при 40 витках. При 20 витках 60 мН·м требуют 162C и не
    проходят; при 40 витках ток 3.23 А (81C) проходит, но цена — 13.5 г меди
    и 5.26 В шины. Окно обмотки в модели не посчитано.
    """
    out = []
    for n in turns:
        out.append((n, phase_current(turns=n), phase_resistance(turns=n), bus_min(turns=n)))
    return out
