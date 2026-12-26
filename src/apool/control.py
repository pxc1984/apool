"""Привод: сколько момента нужно, сколько оборотов, как долго сбрасывать.

Ключевая мысль, из-за которой вся конструкция и держится:
внутренняя механика не может толкать шар — центр масс не сдвинется.
Работает только раскрутка: трение о сукно превращает спин в кат.
Значит шар управляется моментом, а не силой, и жить он будет на спине.
"""

import math

from . import params as P
from .ball import ball_inertia, rotor_inertia, outer_r


def rolling_speed(distance_m):
    """Скорость качения, которая нужна, чтобы проехать distance_m с замедлением сукна."""
    return math.sqrt(2.0 * P.ROLL_DECEL * distance_m)


def rolling_spin(v):
    """Угловая скорость катящегося шара: v = omega * r (без проскальзывания)."""
    return v / outer_r()


def momentum_for(distance_m):
    """Момент импульса, который надо передать шару. ΔL = I·Δomega."""
    return ball_inertia() * rolling_spin(rolling_speed(distance_m))


def wheel_spin_for(distance_m):
    """Раскрутка маховика, эквивалентная нужному ΔL (рад/с и об/мин)."""
    omega = momentum_for(distance_m) / rotor_inertia()
    return omega, omega * 60.0 / (2.0 * math.pi)


def friction_torque():
    """Порог трения: пока момент на корпусе ниже этого, шар стоит на месте."""
    return P.MU_CLOTH * (P.BALL_M / 1000.0) * P.G * outer_r()


def windup_time(rpm):
    """Разгон маховика до rpm моментом чуть ниже порога трения — шар не шелохнётся."""
    alpha = 0.95 * friction_torque() / rotor_inertia()
    return (rpm * 2.0 * math.pi / 60.0) / alpha


def dump_time(distance_m, tau=None):
    """Сброс момента. Короткий импульс обязателен: за длинный ось маховика успевает
    уехать вместе с катящимся шаром и импульс размазывается в дугу."""
    return momentum_for(distance_m) / (P.TAU_DUMP if tau is None else tau)


def phase_drift_deg(distance_m, v_roll=None, tau=None):
    """Насколько провернётся шар за время импульса (актуально при кате, не при разгоне)."""
    v = P.NOMINAL_ROLL if v_roll is None else v_roll
    return math.degrees(rolling_spin(v) * dump_time(distance_m, tau))


def revolution_period(v):
    """Период оборота катящегося шара — сетка, на которой можно выбирать фазу импульса."""
    return 2.0 * math.pi / rolling_spin(v)


def gyro_parasite(v):
    """Паразитный гиромомент от раскрученного маховика: omega_шара × L_маховика.

    Пока он ниже порога трения, шар катится ровно. Выше — начинает «гулять».
    """
    l_wheel = rotor_inertia() * wheel_spin_for(0.03)[0]
    return rolling_spin(v) * l_wheel


def pulse_energy_j(distance_m):
    """Механическая энергия одного импульса (только на шаре)."""
    w = rolling_spin(rolling_speed(distance_m))
    return 0.5 * ball_inertia() * w ** 2


def table():
    """Строки для печати/отчёта: (цель см, v, ΔL, об/мин, сброс мс, дрейф °)."""
    out = []
    for cm in P.TARGETS_CM:
        d = cm / 100.0
        _, rpm = wheel_spin_for(d)
        out.append((cm, rolling_speed(d), momentum_for(d), rpm,
                    dump_time(d) * 1000.0, phase_drift_deg(d)))
    return out
