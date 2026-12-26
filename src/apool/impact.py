"""Удар. Главный ограничитель ресурса всей конструкции.

Полый шар обязан вести себя как сплошной: если пятно контакта мало по
сравнению со стенкой, под ним работает полупространство материала — и шар
держит разбой. Если пятно сопоставимо со стенкой, стенка проминается.
"""

import math

from . import params as P
from .ball import outer_r


def contact_force(v, contact_s):
    """Средняя сила за время контакта: F = m·Δv/t. Контакт фенола ~150-200 мкс."""
    return (P.BALL_M / 1000.0) * v / contact_s


def hertz(v, contact_s, e_mod=5.0e9, nu=0.35):
    """Герц для двух одинаковых сфер: радиус пятна и пиковое давление."""
    p = contact_force(v, contact_s)
    e_star = 1.0 / (2.0 * (1.0 - nu ** 2) / e_mod)
    a = (3.0 * p * (outer_r() / 2.0) / (4.0 * e_star)) ** (1.0 / 3.0)
    return p, a, 3.0 * p / (2.0 * math.pi * a ** 2)


def g_load(v, contact_s):
    return v / contact_s / P.G


def bearing_load(v, contact_s, part_g):
    """Что почувствует подшипник/клей: масса узла × перегрузка."""
    return (part_g / 1000.0) * (v / contact_s)


def table():
    """Строки отчёта: (v, F, пятно мм, p0 МПа, g, нагрузка на ротор Н)."""
    from .ball import rotor_mass, magnet_mass
    out = []
    for v, dt in ((8.0, 1.5e-4), (5.0, 1.8e-4), (3.0, 2.0e-4)):
        p, a, p0 = hertz(v, dt)
        out.append((v, p, a * 1000.0, p0 / 1e6, g_load(v, dt),
                    bearing_load(v, dt, (rotor_mass() + magnet_mass()) * 1000.0)))
    return out
