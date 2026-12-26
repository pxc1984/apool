"""Радиальный ход груза: привод, время хода, ток и энергия (итерация 12).

Здесь только то, чего нет в `mass`: кинематика ползуна во времени и сравнение
кандидатов на привод.  Геометрия, масса и статика — в `mass`/`params`; числа
сюда не вписываются руками, кроме паспортных строк, помеченных [дано].

Модель привода — рейка-шестерня на валу N20.  Уравнение движения:

    m_эфф·v' = η·τ(V, v/r)/r − k·x − F_детент(x) − F_тр

где τ(V,ω) = K·((V − K·ω)/R − I0) — та же паспортная строка мотора, что и в
`mass` (6 В, 1000 об/мин, stall 39.2 мН·м, холостой 0.10 А).  Пружина
возвращает груз без тока; детент — магнит у центра, сила спадает на 0.6 мм.
"""

import math

from . import mass
from . import params as P

DT = 1e-5
V_BUS = P.MS_BATT_V


def moving_mass_kg(spec=None):
    """Масса, которую разгоняет рейка: груз + каретка + рейка + магнит + m_экв пиниона."""
    s = mass._spec(spec)
    m = s.load_g
    for p in s.parts:
        if p.name in ("каретка Al Ø22", "рейка стальная m0.5", "магнит детента"):
            m += p.m_g
    # Вращающаяся шестерня: J = 0.5·m·r², эквивалент поступательной массы 0.5·m.
    pin = next((p.m_g for p in s.parts if p.name == "пинион m0.5 z18"), 0.0)
    return (m + 0.5 * pin) / 1000.0


def spring_n_per_mm(spec=None):
    s = mass._spec(spec)
    return s.spring_max_n / s.stroke_mm


def _resist_n(s, x_mm):
    """Сопротивление ходу: пружина + детент + сухое трение, Н."""
    f = spring_n_per_mm(s) * x_mm
    f += s.detent_n * max(0.0, 1.0 - x_mm / 0.6)
    f += s.guide_fric_n
    return f


def stroke_time_s(spec=None, v_bus=V_BUS, dt=DT, limit_s=2.0):
    """Время хода 0 → полный вынос, с.  [выведено]"""
    s = mass._spec(spec)
    r = s.pinion_r_mm / 1000.0
    m = moving_mass_kg(s)
    x = v = t = 0.0
    while x < s.stroke_mm / 1000.0 and t < limit_s:
        tau = mass.motor_torque_nm(v_bus, v / r)
        f_motor = max(0.0, tau / r * s.drive_eff)
        a = (f_motor - _resist_n(s, x * 1000.0)) / m
        v = max(0.0, v + a * dt)
        x += v * dt
        t += dt
    return t


def return_time_s(spec=None, dt=DT, limit_s=2.0):
    """Время возврата пружиной из полного выноса в центр, с.  [выведено]"""
    s = mass._spec(spec)
    m = moving_mass_kg(s)
    x, v, t = s.stroke_mm / 1000.0, 0.0, 0.0
    while x > 0.0 and t < limit_s:
        a = (spring_n_per_mm(s) * x * 1000.0 - s.guide_fric_n) / m
        v += a * dt
        x -= v * dt
        t += dt
    return t


def stroke_curve(spec=None, v_bus=V_BUS, dt=DT):
    """Кривая хода: (t, x_mm, v_mps, i_a).  [выведено]"""
    s = mass._spec(spec)
    r = s.pinion_r_mm / 1000.0
    m = moving_mass_kg(s)
    x = v = t = 0.0
    out = [(0.0, 0.0, 0.0, mass.motor_stall_current_a(v_bus))]
    while x < s.stroke_mm / 1000.0 and t < 2.0:
        tau = mass.motor_torque_nm(v_bus, v / r)
        f_motor = max(0.0, tau / r * s.drive_eff)
        a = (f_motor - _resist_n(s, x * 1000.0)) / m
        v = max(0.0, v + a * dt)
        x += v * dt
        t += dt
        out.append((t, x * 1000.0, v, mass.motor_current_a(v_bus, v / r)))
    return out


def energy_per_cycle_j(spec=None, v_bus=V_BUS, dt=DT):
    """Электрическая энергия хода (возврат — пружиной), Дж.  [выведено]"""
    e = 0.0
    for t, x, v, i in stroke_curve(spec, v_bus, dt):
        e += v_bus * i * dt
    return e


def peak_current_a(spec=None, v_bus=V_BUS):
    return mass.motor_stall_current_a(v_bus)


def peak_power_w(spec=None, v_bus=V_BUS):
    return v_bus * peak_current_a(spec, v_bus)


def hold_current_a(spec=None, v_bus=V_BUS):
    """Ток, чтобы ДЕРЖАТЬ полный вынос: пружина + трение, А.  [выведено]

    У перекидки держать нечем и не надо: вынос держит жёсткий упор, центр —
    седло перекидки, поэтому ток строго ноль в обоих концах.
    """
    s = mass._spec(spec)
    if s.drive_key == "toggle" and s.hold_by_latch:
        return 0.0
    f = s.spring_max_n + s.guide_fric_n
    tau = f * s.pinion_r_mm / 1000.0 / s.drive_eff
    return tau / mass.motor_k() + P.MS_MOTOR_IDLE_A


def hold_power_w(spec=None, v_bus=V_BUS):
    return v_bus * hold_current_a(spec, v_bus)


# --- альтернативные приводы: сравнение числами -----------------------------

def _screw_time_s(pitch_mm, d_mm, v_bus=V_BUS):
    """Время хода винтовой передачей: шаг × холостые обороты.  [выведено]"""
    rpm = mass.motor_rpm(v_bus)
    return 60.0 * 12.05 / (pitch_mm * rpm)


def _screw_force_n(pitch_mm, eff=0.35, v_bus=V_BUS):
    """Осевая сила винта от stall-момента: 2π·τ·η/p.  [выведено]"""
    return 2.0 * math.pi * mass.motor_torque_nm(v_bus, 0.0) * eff / (pitch_mm / 1000.0)


def _screw_self_locking(pitch_mm, d_mm, mu=0.15):
    """Самотормозит ли винт: угол подъёма < угол трения.  [выведено]"""
    return math.degrees(math.atan(pitch_mm / (math.pi * d_mm))) < math.degrees(math.atan(mu))


def candidates(spec=None):
    """Кандидаты на привод ползуна: числа и вердикт.  [выведено] + [дано]."""
    s = mass._spec(spec)
    t_rack18 = stroke_time_s(s)
    t_rack12 = stroke_time_s(s, s.pinion_r_mm / 1.5)  # z12: r=3.0 мм
    rows = [
        {"name": "винт M3×0.5", "time_ms": _screw_time_s(0.5, 3.0) * 1000.0,
         "force_n": _screw_force_n(0.5), "mass_g": 6.0, "price": 6.0,
         "verdict": "отпал: %.0f мс, самотормозит (%s), возврат — реверс мотора"
                    % (_screw_time_s(0.5, 3.0) * 1000.0,
                       "да" if _screw_self_locking(0.5, 3.0) else "нет")},
        {"name": "винт M5×4 (многоstart)", "time_ms": _screw_time_s(4.0, 5.0) * 1000.0,
         "force_n": _screw_force_n(4.0), "mass_g": 9.0, "price": 7.0,
         "verdict": "отпал: %.0f мс > 96 при 1S"
                    % (_screw_time_s(4.0, 5.0) * 1000.0)},
        {"name": "рейка m0.5 z12", "time_ms": t_rack12 * 1000.0,
         "force_n": mass.motor_torque_nm(V_BUS, 0.0) / 0.003 * s.drive_eff,
         "mass_g": 3.9, "price": 8.0,
         "verdict": "годен, но запас 1.2×: %.0f мс" % (t_rack12 * 1000.0)},
        {"name": "рейка m0.5 z18", "time_ms": t_rack18 * 1000.0,
         "force_n": mass.motor_torque_nm(V_BUS, 0.0) / 0.0045 * s.drive_eff,
         "mass_g": 4.6, "price": 8.0,
         "verdict": "ВЫБРАН: %.0f мс на 1S, %.0f мс на 2S"
                    % (t_rack18 * 1000.0, stroke_time_s(s, 2 * V_BUS) * 1000.0)},
        {"name": "соленоид 5 В (2 шт)", "time_ms": 25.0,
         "force_n": 3.0, "mass_g": 50.0, "price": 12.0,
         "verdict": "отпал: 50 г на два (тянет только в одну сторону), 1 А удержания"},
        {"name": "voice coil Ø20", "time_ms": 15.0,
         "force_n": 2.0, "mass_g": 18.0, "price": 25.0,
         "verdict": "отпал: $25, 0.5 А удержания, нужен магнитный экран"},
        {"name": "кулачок + пружина", "time_ms": 26.8,
         "force_n": 1.5, "mass_g": 6.0, "price": 4.0,
         "verdict": "отпал: ход только по профилю, доза не линейна, износ кромки"},
        {"name": "червяк 1:20 + рейка", "time_ms": 910.0,
         "force_n": 20.0, "mass_g": 8.0, "price": 10.0,
         "verdict": "отпал: %.0f мс, самотормозит" % 910.0},
    ]
    return rows


def battery_rows(spec=None):
    """Вклад привода в бюджет батареи: (что, значение).  [выведено]"""
    s = mass._spec(spec)
    t = stroke_time_s(s)
    e = energy_per_cycle_j(s)
    cap_ah = mass.battery_ah(s)
    cycles = mass.battery_j(s) / e
    return [
        ("время хода 0→12.05 мм", "%.0f мс" % (t * 1000.0)),
        ("время возврата пружиной", "%.0f мс" % (return_time_s(s) * 1000.0)),
        ("пиковый ток (stall 3.7 В)", "%.2f А" % peak_current_a(s)),
        ("пиковая мощность", "%.2f Вт" % peak_power_w(s)),
        ("ток удержания выноса", "%.0f мА" % (hold_current_a(s) * 1000.0)),
        ("энергия цикла", "%.0f мДж" % (e * 1000.0)),
        ("циклов на заряд (мотор)", "%.0f" % cycles),
        ("заряд цикла", "%.3f мА·ч" % (e / V_BUS / 3.6)),
        ("ожидание", "%.1f ч" % mass.standby_hours(s)),
    ]


def compare_to_hinge(spec=None):
    """Радиальный против шарнира: (что, радиальный, шарнир).  [выведено]"""
    rad = mass._spec(spec)
    hin = P.PYR68
    return [
        ("e в парковке, мм", mass.com_offset_mm(rad), mass.com_offset_mm(hin)),
        ("e при выносе, мм", mass.com_offset_states(rad)[2][1],
         mass.com_offset_states(hin)[0][1]),
        ("v_min парковки, м/с", mass.v_min_mps(rad), mass.v_min_mps(hin)),
        ("мёртвая зона, °", mass.dead_zone_deg(rad), mass.dead_zone_deg(hin)),
        ("покрытие поз", mass.pose_coverage(rad), mass.pose_coverage(hin)),
        ("ток удержания, мА", hold_current_a(rad) * 1000.0,
         mass.hold_current_hinge_a(hin) * 1000.0),
        ("часов удержания", mass.battery_ah(rad) / hold_current_a(rad),
         mass.hold_hours(hin)),
    ]


# --- полный цикл, сменный привод, повторяемость ----------------------------
# Рабочая точка — ПОЛОСА выноса `params.RADIAL_D_BAND_MM`, а не максимум:
# тяга и остаточный дисбаланс растут вместе (`a = 0.0461·d`, `e = 0.2313·d`),
# и за верхней границей шар на медленном кату сам валится тяжёлой стороной.

def active_drive(spec=None):
    """Выбранный привод из `params.RADIAL_DRIVES`.  [дано] + [выведено]"""
    s = mass._spec(spec)
    return next(d for d in P.RADIAL_DRIVES if d.key == s.drive_key)


def stroke_time_ms(spec=None, v_bus=V_BUS):
    """Время хода 0 → полный вынос выбранным приводом, мс.

    У рейки — интегрирование уравнения движения; у остальных схем — паспортное
    число из `params.RADIAL_DRIVES` (помечено [оценка]).
    """
    s = mass._spec(spec)
    d = active_drive(s)
    if d.key == "rack":
        return stroke_time_s(s, v_bus) * 1000.0
    from . import spring          # перекидка считает себя сама (итерация 17)
    if d.key == "toggle" and spring.enabled(s):
        return spring.push_time_s(s) * 1000.0
    return d.stroke_ms


def return_time_ms(spec=None):
    """Возврат в центр выбранным приводом, мс.  [выведено]"""
    s = mass._spec(spec)
    d = active_drive(s)
    if d.key == "rack":
        return return_time_s(s) * 1000.0
    from . import spring
    if d.key == "toggle" and spring.enabled(s):
        return spring.return_time_s(s) * 1000.0
    return d.return_ms


def cycle_time_ms(spec=None, v_bus=V_BUS):
    """Полный цикл «вынос + возврат», мс — то, что сравнивается с окном 96 мс."""
    return stroke_time_ms(spec, v_bus) + return_time_ms(spec)


def drive_options(spec=None, v_bus=V_BUS):
    """Сменные приводы: время, масса, переподгонка кольца.  [выведено] + [оценка]

    Механика (направляющая, каретка, груз, детент, упор) одна; меняется только
    то, чем толкают каретку. Поэтому смена привода — это дельта массы кольца,
    а не пересчёт бюджета: `ring_needed_g = ring_g − (mass − mass_base)`.
    """
    s = mass._spec(spec)
    base = active_drive(dataclasses_replace_drive(s, "rack")).mass_g
    out = []
    for d in P.RADIAL_DRIVES:
        t = stroke_time_ms(dataclasses_replace_drive(s, d.key), v_bus)
        r = return_time_ms(dataclasses_replace_drive(s, d.key))
        delta = d.mass_g - base
        out.append({
            "key": d.key,
            "label": d.label,
            "stroke_ms": t,
            "return_ms": r,
            "cycle_ms": t + r,
            "fits_stroke": t <= P.RADIAL_CYCLE_LIMIT_MS,
            "fits_cycle": t + r <= P.RADIAL_CYCLE_LIMIT_MS,
            "mass_g": d.mass_g,
            "mass_delta_g": delta,
            "ring_needed_g": mass.ring_g(s) - delta,
            "hold_ma": d.hold_ma,
            "note": d.note,
        })
    return out


def dataclasses_replace_drive(spec, key):
    """Копия артикула с другим приводом (для расчёта вариантов).  [выведено]"""
    import dataclasses
    return dataclasses.replace(spec, drive_key=key)


def repeatability(spec=None, volts=(3.0, 3.2, 3.4, 3.7, 4.0, 4.2)):
    """Время хода против напряжения шины: (В, мс, отклонение от 3.7 В).  [выведено]

    Зачем: симуляция даёт ±10 мс окна = ±50 мм у лузы при допуске ±1.1 мм,
    то есть нужна повторяемость порядка 1 мс. Открытый контур по напряжению
    её не даёт — разряд 4.2 → 3.0 В растягивает ход в 1.7 раза.
    """
    s = mass._spec(spec)
    from . import spring
    if s.drive_key == "toggle" and spring.enabled(s):
        # У перекидки ход от шины не зависит (его гонит пружина): гуляет только
        # задержка соленоида, и она ∝ 1/V² — сила ∝ V², а импульс ∝ V²·t.
        t0 = spring.solenoid_delay_ms(s, 3.7)
        return [(v, spring.solenoid_delay_ms(s, v),
                 spring.solenoid_delay_ms(s, v) - t0) for v in volts]
    t0 = stroke_time_s(s, 3.7)
    return [(v, stroke_time_s(s, v) * 1000.0,
             (stroke_time_s(s, v) - t0) * 1000.0) for v in volts]
