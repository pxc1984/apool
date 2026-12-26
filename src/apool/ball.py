"""Геометрия, масса и инерция шара.

Момент инерции — не педантизм: у полого шара I/m сильно больше, чем у
сплошного, и если просто выгрызть полость, шар начнёт «звенеть» на подкрутке
и вести себя не как бильярдный. Поэтому I добирается балластом у экватора.
"""

import math

from . import params as P


def outer_r():
    return P.BALL_D / 2.0 / 1000.0


def inner_r():
    return outer_r() - P.WALL / 1000.0


def shell_mass():
    """Масса стенки: разность объёмов двух сфер."""
    ro, ri = outer_r(), inner_r()
    return P.SHELL_RHO * 4.0 / 3.0 * math.pi * (ro ** 3 - ri ** 3)


def shell_inertia(mass=None):
    """I полой сферы: (2/5)·m·(ro^5-ri^5)/(ro^3-ri^3)."""
    ro, ri = outer_r(), inner_r()
    m = shell_mass() if mass is None else mass
    return 0.4 * m * (ro ** 5 - ri ** 5) / (ro ** 3 - ri ** 3)


def solid_ball_inertia():
    """I настоящего сплошного шара той же массы — эталон для сверки."""
    return 0.4 * (P.BALL_M / 1000.0) * outer_r() ** 2


def void_volume_cm3():
    return 4.0 / 3.0 * math.pi * inner_r() ** 3 * 1e6


def tube_mass():
    ro, ri = P.TUBE_OD / 2000.0, P.TUBE_ID / 2000.0
    return P.TUBE_RHO * math.pi * (ro ** 2 - ri ** 2) * P.TUBE_LEN / 1000.0


def rotor_mass():
    """Два стальных диска-кольца."""
    ro, ri = P.ROTOR_OD / 2000.0, P.ROTOR_ID / 2000.0
    one = P.ROTOR_RHO * math.pi * (ro ** 2 - ri ** 2) * P.ROTOR_T / 1000.0
    return 2.0 * one


def magnet_mass():
    v = P.MAG_DX * P.MAG_DY * P.MAG_DZ / 1e9  # м3
    return P.MAG_N * v * P.MAG_RHO


def rotor_inertia():
    """I маховика: два кольца + магниты на среднем радиусе."""
    ro, ri = P.ROTOR_OD / 2000.0, P.ROTOR_ID / 2000.0
    m_one = rotor_mass() / 2.0
    i_plates = 2.0 * 0.5 * m_one * (ro ** 2 + ri ** 2)
    r_mag = (P.ROTOR_OD + P.ROTOR_ID) / 4000.0
    i_mag = magnet_mass() * r_mag ** 2
    return i_plates + i_mag


def ballast_rim_mass():
    """Балласт у экватора считается ОТ целевого момента инерции, а не на глаз.

    Полый шар «звенит» на подкрутке, если I/m не тот: докидываем массу на r=26 мм,
    пока I не дойдёт до целевой доли от сплошного шара.
    """
    deficit = P.INERTIA_TARGET * solid_ball_inertia() - shell_inertia()
    return max(0.0, deficit) / (P.BALLAST_R_RIM / 1000.0) ** 2


def extras_mass():
    """Электроника и прочее из таблицы MASS_EXTRA, кг."""
    return sum(P.MASS_EXTRA.values()) / 1000.0


def fixed_mass():
    """Всё, что не балласт в ступице: оболочка, шов, скелет, привод, электроника, клей."""
    return (shell_mass() + P.SEAM_M / 1000.0 + tube_mass() + rotor_mass() + magnet_mass()
            + extras_mass() + ballast_rim_mass() + P.GLUE_MISC / 1000.0)


def ballast_hub_mass():
    """Замыкающая позиция бюджета: добирает сборку ровно до массы регламентного шара."""
    return P.BALL_M / 1000.0 - fixed_mass()


def mass_budget():
    """Спецификация: (номер, узел, масса г). Ни одно число не вписано руками."""
    rows = [
        (1, "корпус: литой компаунд, стенка %.1f мм" % P.WALL, shell_mass() * 1000),
        (2, "шов по экватору: лап + эпоксид", P.SEAM_M),
        (3, "тоннель Ti Ø%.0f/Ø%.0f (стенка %.1f мм, полый)" % (
            P.TUBE_OD, P.TUBE_ID, (P.TUBE_OD - P.TUBE_ID) / 2.0), tube_mass() * 1000),
        (4, "ротор: 2 диска Ø%.0f/Ø%.0f" % (P.ROTOR_OD, P.ROTOR_ID), rotor_mass() * 1000),
        (5, "магниты NdFeB, %d шт" % P.MAG_N, magnet_mass() * 1000),
        (6, "статор: PCB-панкейк Ø%.0f" % P.STATOR_OD, P.MASS_EXTRA["stator"]),
        (7, "плата полюса A: SoC, IMU, антенна", P.MASS_EXTRA["pcb_a"]),
        (8, "плата полюса B: драйвер, защита", P.MASS_EXTRA["pcb_b"]),
        (9, "2× LiPo %.0f мА·ч" % P.CELL_MAH, P.MASS_EXTRA["cells"]),
        (10, "Qi-приёмник + феррит", P.MASS_EXTRA["qi"]),
        (11, "балласт W у экватора (r=%.0f), он же фланец шва" % P.BALLAST_R_RIM,
         ballast_rim_mass() * 1000),
        (12, "балласт W в ступице (r=%.0f)" % P.BALLAST_R_HUB, ballast_hub_mass() * 1000),
        (13, "клей, припой, лак, винты", P.GLUE_MISC),
    ]
    return rows


def _close_masses():
    """Массы позиций 11 и 12, приведённые к параметрам (балласт — замыкающая позиция)."""
    return ballast_rim_mass(), ballast_hub_mass()


def ball_inertia():
    """I собранной сборки: стенка + балласт у экватора + балласт в ступице."""
    rim, hub = _close_masses()
    return (shell_inertia()
            + rim * (P.BALLAST_R_RIM / 1000.0) ** 2
            + hub * (P.BALLAST_R_HUB / 1000.0) ** 2)


def inertia_ratio():
    return ball_inertia() / solid_ball_inertia()


def closure_error():
    """Неувязка массового бюджета, г. Должна быть ноль до последнего бита."""
    return sum(r[2] for r in mass_budget()) - P.BALL_M


if __name__ == "__main__":
    print(f"R={outer_r()*1000:.3f} мм, полость Ø{2*inner_r()*1000:.1f} мм, "
          f"{void_volume_cm3():.1f} см3")
    print(f"I шара {ball_inertia():.3e} vs сплошного {solid_ball_inertia():.3e} "
          f"-> {inertia_ratio()*100:.0f}%")
    print(f"неувязка бюджета: {closure_error():+.3f} г")
