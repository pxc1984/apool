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


def omega_clean():
    """Раскрутка, при которой шар ещё катится ровно."""
    return P.OMEGA_CLEAN_RPM * 2.0 * math.pi / 60.0


def omega_burst():
    """Предел по подшипникам: момент есть, но шар начинает «гулять»."""
    return P.OMEGA_BURST_RPM * 2.0 * math.pi / 60.0


def max_delta_v(omega=None):
    """Предельное изменение скорости шара за один сброс.

    Ограничение не в моторе, а в гироскопии: если маховик крутится сильно
    быстрее нужного, его собственный момент начинает двигать шар в сторону
    сильнее, чем мы им управляем.
    """
    l_wheel = rotor_inertia() * (omega_clean() if omega is None else omega)
    return l_wheel * outer_r() / ball_inertia()


def lateral_capacity(v=None, span=None):
    """Какую боковую ошибку шар может исправить на остатке пути.

    Ключевая формула, которой не было в первой редакции модели:
    поправка d получается из бокового приращения скорости как d = s·Δv⊥/v.
    Чем медленнее катится шар и чем дальше цель — тем больше рычаг.
    """
    v = P.NOMINAL_ROLL if v is None else v
    span = P.TARGET_SPAN_M if span is None else span
    return max_delta_v() * span / v


def lateral_table(v=None, span=None):
    """Строки отчёта: (поправка см, нужное Δv⊥, ΔL, об/мин, импульс мс)."""
    v = P.NOMINAL_ROLL if v is None else v
    span = P.TARGET_SPAN_M if span is None else span
    out = []
    for cm in P.TARGETS_CM:
        d = cm / 100.0
        dv = d * v / span
        l = ball_inertia() * dv / outer_r()
        out.append((cm, dv, l, l / rotor_inertia() * 60.0 / (2.0 * math.pi),
                    l / P.TAU_DUMP * 1000.0))
    return out


def range_change(v, dv):
    """Как сдвинется точка остановки битка от приращения скорости.

    Сопротивление качению мало, поэтому даже 0.05 м/с стоят десятки сантиметров
    дальности — на этом и держится игра по позиции.
    """
    return ((v + dv) ** 2 - v ** 2) / (2.0 * P.ROLL_DECEL)


def stop_speed():
    """До какой скорости шар может погасить себя полностью одним сбросом."""
    return max_delta_v()


def table():
    """Строки для печати/отчёта: (цель см, v, ΔL, об/мин, сброс мс, дрейф °)."""
    out = []
    for cm in P.TARGETS_CM:
        d = cm / 100.0
        _, rpm = wheel_spin_for(d)
        out.append((cm, rolling_speed(d), momentum_for(d), rpm,
                    dump_time(d) * 1000.0, phase_drift_deg(d)))
    return out


# ---------------------------------------------------------------------------
# Версия 0: шар, который катается по нажатию клавиш.
#
# Это не отдельная конструкция, а тот же привод без камеры: человек вместо
# предсказания траектории сам говорит шару «вперёд». Проверяет ровно то, что
# нельзя проверить расчётом, — держит ли сцепление, слушается ли радио,
# управляется ли направление.
# ---------------------------------------------------------------------------

def dv_friction_limited(v):
    """Сколько Δv можно дать на скорости v, не сорвав шар в «гуляние».

    Паразитный гиромомент Ω×L не должен превышать порог трения, поэтому
    допустимый ΔL падает как 1/v: быстрый шар почти не слушается.
    """
    if v <= 1e-9:
        return max_delta_v()
    return min(max_delta_v(), friction_torque() * outer_r() ** 2 / (v * ball_inertia()))


def cycle_time(v, axes=2):
    """Время между импульсами: раскрутка + окно фазы (1/axes оборота).

    Одна ось даёт окно раз в оборот, вторая — вдвое чаще.
    """
    return windup_time(P.OMEGA_CLEAN_RPM) + revolution_period(max(v, 1e-6)) / axes


def turn_radius(v, axes=2):
    """Радиус поворота: боковое ускорение = весь Δv за цикл.

    Поворот возможен только пока набранная скорость сравнима с боковым
    приращением — то есть на малой скорости шар рулится как машинка,
    на большой летит по прямой.
    """
    a_lat = dv_friction_limited(v) / cycle_time(v, axes)
    return v * v / a_lat if a_lat > 0 else float("inf")


# ---------------------------------------------------------------------------
# Что шар делает с другим шаром, когда до него доехал.
# ---------------------------------------------------------------------------

def struck_speed(v, e=None):
    """Скорость покоящегося шара после лобового удара равных масс."""
    e = P.RESTITUTION if e is None else e
    return (1.0 + e) / 2.0 * v


def struck_travel(v, e=None):
    """Насколько уедет поражённый шар. Это и есть «толкнуть другой шар»."""
    u = struck_speed(v, e)
    return u * u / (2.0 * P.ROLL_DECEL)
