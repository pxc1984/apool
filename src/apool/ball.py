"""Геометрия, масса и инерция шара.

Момент инерции — не педантизм: у полого шара I/m сильно больше, чем у
сплошного, и если просто выгрызть полость, шар начнёт «звенеть» на подкрутке
и вести себя не как бильярдный.

Поэтому считается тензор, а не одно число. Для качения важен момент
относительно **горизонтальной** оси через центр (обозначен здесь "roll"),
для маховика и закрутки вокруг вертикали — относительно Z. Раньше функция
`ball_inertia()` складывала только оболочку, обод и ступицу и возвращала I_z:
47.36 г внутренностей (28% массы) в момент не входили, а обод считался как
`m·r²`, то есть как тонкое кольцо в горизонтальной плоскости, хотя он фланец
на экваторе. Теперь каждая позиция массового бюджета даёт свой вклад в оба
момента, и сумма масс в тензоре равна 170 г до последнего бита.
"""

import math

from . import params as P


def outer_r():
    return P.BALL_D / 2.0 / 1000.0


def inner_r():
    return outer_r() - P.WALL / 1000.0


def shell_mass(wall_mm=None):
    """Масса стенки: разность объёмов двух сфер."""
    ro = outer_r()
    ri = ro - (P.WALL if wall_mm is None else wall_mm) / 1000.0
    return P.SHELL_RHO * 4.0 / 3.0 * math.pi * (ro ** 3 - ri ** 3)


def shell_inertia(mass=None):
    """I полой сферы: (2/5)·m·(ro^5-ri^5)/(ro^3-ri^3). Одинаков для любой оси."""
    ro, ri = outer_r(), inner_r()
    m = shell_mass() if mass is None else mass
    return 0.4 * m * (ro ** 5 - ri ** 5) / (ro ** 3 - ri ** 3)


def shell_inertia_wall(wall_mm):
    """(I, масса) оболочки заданной толщины — для таблицы «стенка → доля»."""
    ro = outer_r()
    ri = ro - wall_mm / 1000.0
    m = P.SHELL_RHO * 4.0 / 3.0 * math.pi * (ro ** 3 - ri ** 3)
    return 0.4 * m * (ro ** 5 - ri ** 5) / (ro ** 3 - ri ** 3), m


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
    """I маховика вокруг оси Z: два кольца + магниты на среднем радиусе."""
    ro, ri = P.ROTOR_OD / 2000.0, P.ROTOR_ID / 2000.0
    m_one = rotor_mass() / 2.0
    i_plates = 2.0 * 0.5 * m_one * (ro ** 2 + ri ** 2)
    r_mag = (P.ROTOR_OD + P.ROTOR_ID) / 4000.0
    i_mag = magnet_mass() * r_mag ** 2
    return i_plates + i_mag


# ---------------------------------------------------------------------------
# Моменты инерции узлов по осям.
#
# "roll" — горизонтальная ось через центр (ось качения);
# "z"    — вертикаль, ось маховика.
#
# Формулы [выведено] из геометрии узла:
#   сфера/сферическая оболочка          I = (2/5)·m·(...)       любая ось
#   тонкое кольцо радиуса r             I_z = m·r², I_roll = m·r²/2
#   плоский аннулус ro, ri              I_z = m(ro²+ri²)/2,
#                                       I_roll = m(ro²+ri²)/4
#   полый цилиндр вдоль z, длина L      I_z = m(ro²+ri²)/2,
#                                       I_roll = m(L²/12 + (ro²+ri²)/4)
#   тонкий диск радиуса r на оси z=zc   I_z = m·r²/2,
#                                       I_roll = m(r²/4 + zc²)
#   кольцевой цилиндр ro, ri, h, zc     I_roll = m((ro²+ri²)/4 + h²/12 + zc²)
#
# Допущения о распределении электроники — [дано]: платы полюсов считаются
# дисками Ø30 на z=±15.5, ячейки — кольцами 5..14 мм высотой 3.5 мм с центром
# z=9.75, Qi — кольцом r=22 мм на z=23, клей — сферической оболочкой 0.8R.
# Эти допущения меняют I на единицы процентов, но не убирают 47 г из суммы.

def _axis_key(axis):
    a = axis.lower()
    if a in ("roll", "y", "x", "r"):
        return "roll"
    if a in ("z", "spin", "yaw"):
        return "z"
    raise ValueError(f"неизвестная ось: {axis}")


def _annulus(mass, r_out, r_in, axis, height=0.0, zc=0.0):
    """Момент кольца/диска с учётом толщины и осевого смещения."""
    ro2, ri2 = r_out ** 2, r_in ** 2
    if _axis_key(axis) == "z":
        return 0.5 * mass * (ro2 + ri2)
    return mass * ((ro2 + ri2) / 4.0 + height ** 2 / 12.0 + zc ** 2)


def _base_components():
    """Узлы, кроме балласта: (ключ, масса кг, I_roll, I_z)."""
    ro = outer_r()
    i_shell = shell_inertia()

    # шов по экватору — тонкое кольцо на радиусе шара
    m_seam = P.SEAM_M / 1000.0
    i_seam_roll, i_seam_z = m_seam * ro ** 2 / 2.0, m_seam * ro ** 2

    # титановый тоннель полюс-полюс — полый цилиндр вдоль Z
    m_tube = tube_mass()
    tro, tri = P.TUBE_OD / 2000.0, P.TUBE_ID / 2000.0
    tube_rad = (tro ** 2 + tri ** 2) / 4.0
    i_tube_roll = m_tube * (P.TUBE_LEN / 1000.0) ** 2 / 12.0 + m_tube * tube_rad
    i_tube_z = m_tube * (tro ** 2 + tri ** 2) / 2.0

    # ротор: два кольца в горизонтальной плоскости
    m_rot = rotor_mass()
    rro, rri = P.ROTOR_OD / 2000.0, P.ROTOR_ID / 2000.0
    i_rot_roll = m_rot * (rro ** 2 + rri ** 2) / 4.0
    i_rot_z = m_rot * (rro ** 2 + rri ** 2) / 2.0

    # магниты: тонкое кольцо на среднем радиусе
    m_mag = magnet_mass()
    r_mag = (P.ROTOR_OD + P.ROTOR_ID) / 4000.0
    i_mag_roll, i_mag_z = m_mag * r_mag ** 2 / 2.0, m_mag * r_mag ** 2

    # статор: PCB-панкейк (кольцо Ø30 с отверстием под тоннель) + медь обмотки
    m_stat = P.MASS_EXTRA["stator_pcb"] / 1000.0 + P.winding_copper_mass()
    sro, sri = P.STATOR_OD / 2000.0, P.TUBE_OD / 2000.0
    i_stat_roll = m_stat * ((sro ** 2 + sri ** 2) / 4.0 + (P.STATOR_T / 1000.0) ** 2 / 12.0)
    i_stat_z = m_stat * (sro ** 2 + sri ** 2) / 2.0

    # платы полюсов: два тонких диска на z = ±PCB_POLE_Z
    m_pcb = (P.MASS_EXTRA["pcb_a"] + P.MASS_EXTRA["pcb_b"]) / 1000.0
    r_pcb, z_pcb = P.PCB_POLE_R_MM / 1000.0, P.PCB_POLE_Z / 1000.0
    i_pcb_roll = m_pcb * (r_pcb ** 2 / 4.0 + z_pcb ** 2)
    i_pcb_z = m_pcb * r_pcb ** 2 / 2.0

    # ячейки: два кольцевых цилиндра, центр на z = cell_z0 + h/2
    m_cells = P.MASS_EXTRA["cells"] / 1000.0
    z_cell = (P.LAYOUT["cell_z0"] + P.LAYOUT["cell_h"] / 2.0) / 1000.0
    i_cells_roll = _annulus(m_cells, P.CELL_R1 / 1000.0, P.CELL_R0 / 1000.0, "roll",
                            height=P.LAYOUT["cell_h"] / 1000.0, zc=z_cell)
    i_cells_z = _annulus(m_cells, P.CELL_R1 / 1000.0, P.CELL_R0 / 1000.0, "z")

    # Qi: кольцо в стенке на z = qi_z
    m_qi = P.MASS_EXTRA["qi"] / 1000.0
    r_qi, z_qi = P.QI_R_MM / 1000.0, P.LAYOUT["qi_z"] / 1000.0
    i_qi_roll = m_qi * (r_qi ** 2 / 2.0 + z_qi ** 2)
    i_qi_z = m_qi * r_qi ** 2

    # клей и припой: изотропно по сфере 0.8R
    m_glue = P.GLUE_MISC / 1000.0
    r_glue = P.GLUE_R_FRAC * ro
    i_glue_roll = i_glue_z = 2.0 / 3.0 * m_glue * r_glue ** 2

    return [
        ("оболочка", shell_mass(), i_shell, i_shell),
        ("шов", m_seam, i_seam_roll, i_seam_z),
        ("тоннель", m_tube, i_tube_roll, i_tube_z),
        ("ротор", m_rot, i_rot_roll, i_rot_z),
        ("магниты", m_mag, i_mag_roll, i_mag_z),
        ("статор", m_stat, i_stat_roll, i_stat_z),
        ("платы полюсов", m_pcb, i_pcb_roll, i_pcb_z),
        ("ячейки", m_cells, i_cells_roll, i_cells_z),
        ("Qi", m_qi, i_qi_roll, i_qi_z),
        ("клей", m_glue, i_glue_roll, i_glue_z),
    ]


def _rim_factor():
    """Коэффициент I/m плоского аннулуса 25..27 мм относительно диаметра."""
    ri = P.LAYOUT["ballast_r_in"] / 1000.0
    ro = P.LAYOUT["ballast_r_out"] / 1000.0
    return (ro ** 2 + ri ** 2) / 4.0


def _hub_factor():
    """Коэффициент I/m тонкого кольца ступицы относительно диаметра."""
    return (P.BALLAST_R_HUB / 1000.0) ** 2 / 2.0


def extras_mass():
    """Электроника и прочее из таблицы MASS_EXTRA, кг (включая медь обмотки)."""
    return sum(P.MASS_EXTRA.values()) / 1000.0 + P.winding_copper_mass()


def ballast_rim_mass():
    """Балласт у экватора: добирает I качения до целевой доли сплошного шара.

    Решается совместно с замыкающей ступицей: обе массы неизвестны, обод
    задаёт момент, ступица замыкает массу 170 г. Раньше обод считался от
    одной оболочки, а 47 г внутренностей в цели не участвовали — отсюда
    «16.3 г на r=26» при почти готовом моменте; на деле обод 1.34
    г, а 16.6 г лежат в ступице на r=8.
    """
    target = P.INERTIA_TARGET * solid_ball_inertia()
    base = _base_components()
    i_base = sum(c[2] for c in base)
    m_base = sum(c[1] for c in base)
    m_rest = P.BALL_M / 1000.0 - m_base          # обод + ступица
    rim = (target - i_base - m_rest * _hub_factor()) / (_rim_factor() - _hub_factor())
    return max(0.0, rim)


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
        (6, "статор: PCB Ø%.0f + медь %d витков" % (P.STATOR_OD, P.COIL_TURNS),
         (P.MASS_EXTRA["stator_pcb"] / 1000.0 + P.winding_copper_mass()) * 1000),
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


def inertia_components():
    """Все позиции бюджета с вкладом в оба момента: (ключ, масса кг, I_roll, I_z)."""
    m_rim = ballast_rim_mass()
    m_hub = ballast_hub_mass()
    rim_ri, rim_ro = P.LAYOUT["ballast_r_in"] / 1000.0, P.LAYOUT["ballast_r_out"] / 1000.0
    rim = ("обод-балласт", m_rim,
           _annulus(m_rim, rim_ro, rim_ri, "roll"), _annulus(m_rim, rim_ro, rim_ri, "z"))
    hub = ("ступица-балласт", m_hub,
           m_hub * _hub_factor(), m_hub * (P.BALLAST_R_HUB / 1000.0) ** 2)
    return _base_components() + [rim, hub]


def ball_inertia_axis(axis="roll"):
    """Момент инерции собранного шара относительно оси: "roll" или "z"."""
    idx = 2 if _axis_key(axis) == "roll" else 3
    return sum(c[idx] for c in inertia_components())


def ball_inertia():
    """Момент качения: горизонтальная ось через центр. Это то, что входит в L_P."""
    return ball_inertia_axis("roll")


def ball_inertia_z():
    """Момент вокруг вертикали — ось маховика и закрутки (yaw)."""
    return ball_inertia_axis("z")


def inertia_ratio():
    return ball_inertia() / solid_ball_inertia()


def inertia_ratio_z():
    return ball_inertia_z() / solid_ball_inertia()


def closure_error():
    """Неувязка массового бюджета, г. Должна быть ноль до последнего бита."""
    return sum(r[2] for r in mass_budget()) - P.BALL_M


def inertia_mass_error():
    """Неувязка масс в тензоре, г: все ли 170 г учтены в моментах."""
    return sum(c[1] for c in inertia_components()) * 1000.0 - P.BALL_M


if __name__ == "__main__":
    print(f"R={outer_r()*1000:.3f} мм, полость Ø{2*inner_r()*1000:.1f} мм, "
          f"{void_volume_cm3():.1f} см3")
    print(f"I качения {ball_inertia():.3e} vs сплошного {solid_ball_inertia():.3e} "
          f"-> {inertia_ratio()*100:.2f}%")
    print(f"I_z {ball_inertia_z():.3e} -> {inertia_ratio_z()*100:.2f}%")
    print(f"неувязка бюджета: {closure_error():+.6f} г, тензора: {inertia_mass_error():+.6f} г")
