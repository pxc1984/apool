"""Версия 0: party trick. Прозрачная оболочка из двух полулун и тяжёлый ротор.

Идея пользователя: отказаться от литого корпуса, взять готовые прозрачные
полусферы, вкрутить их друг в друга, а внутрь поставить ротор на 90% массы.
Проверка оставляет от идеи только геометрию и упругость: доля ротора не
достигает 90%, а «инвариант массы» первой редакции опирался на гироскопический
потолок, которого на правильной оси (поперечной кату) нет. Подробности — в
docs/decision.md и docs/design.md §8.

Каждое число помечено [дано] (допущение, проверяется на стенде) или
[выведено] (следует арифметикой из других чисел этого модуля).
"""

import math

from . import params as P
from . import control
from .ball import outer_r, ball_inertia

# ---------------------------------------------------------------------------
# Оболочка

SHELL_T_MM = 1.5          # [дано] стенка полусферы: тоньше — не держит форму
SHELL_RHO = 1200.0        # [дано] поликарбонат, кг/м³
DRIVE_G = 40.0            # [дано] мотор, батарея, плата, крепёж, винты
RING_R_MM = 22.0          # [дано] средний радиус кольцевого ротора в полости
RPM_MAX = 2000.0          # [дано] предел подшипника 5×8×2.5 на ресурс
P_ALLOW_PA = 60.0e6       # [дано] PC под местной нагрузкой, с запасом на изгиб
SHELL_MODULUS = 2.4e9     # [дано] модуль упругости поликарбоната, Па
DRIVE_R_MM = 12.0         # [дано] средний радиус, на котором сидит привод


def shell_mass(t_mm=None, rho=SHELL_RHO):
    """Масса двух полулун: 4πr²·t·ρ. Замок и винты учтены запасом 15%."""
    t = (SHELL_T_MM if t_mm is None else t_mm) / 1000.0
    v = 4.0 * math.pi * outer_r() ** 2 * t
    return v * rho * 1.15


def free_mass_g(t_mm=None):
    """Сколько граммов остаётся на ротор после оболочки и привода."""
    return P.BALL_M - shell_mass(t_mm) * 1000.0 - DRIVE_G


def rotor_share(t_mm=None):
    """Предельная доля ротора в массе шара. 90% недостижимы ни при какой стенке."""
    return free_mass_g(t_mm) / P.BALL_M


def rotor_inertia_ring(mass_g, r_mm=RING_R_MM):
    """Ротор-кольцо: вся масса на среднем радиусе. [выведено] I = m·r²."""
    return (mass_g / 1000.0) * (r_mm / 1000.0) ** 2


def rotor_inertia_disk(mass_g, r_mm=RING_R_MM):
    """Ротор-диск: [выведено] I = m·r²/2 — вдвое хуже того же веса."""
    return 0.5 * (mass_g / 1000.0) * (r_mm / 1000.0) ** 2


def ball_inertia_v0():
    """Собственный момент качения версии 0: I/(m·r²) из её же распределения масс.

    Не ball_inertia() основного шара: у v0 другая оболочка, другой ротор и
    привод. Раньше hold_speed брал чужой момент (5.47e-5 вместо 6.65e-5) и
    завышал скорость на 6%.
    """
    m = P.BALL_M / 1000.0
    return inertia_ratio() * m * outer_r() ** 2


def hold_speed(mass_g, rpm=RPM_MAX, r_mm=RING_R_MM):
    """Скорость шара, пока кольцевой ротор держит rpm (ось поперёк кату). [выведено]

    Из сохранения L_P: v = I_м·ω·r/(I + m·r²). Знак противоположен вращению
    ротора. Это не «разгон одним сбросом»: сброс в ноль даёт торможение, а
    чтобы ехать, обороты надо держать и питать мотор непрерывно.
    """
    ir = rotor_inertia_ring(mass_g, r_mm)
    return ir * rpm * 2.0 * math.pi / 60.0 * outer_r() / (
        ball_inertia_v0() + (P.BALL_M / 1000.0) * outer_r() ** 2)


def spinup_time(mass_g, rpm=RPM_MAX, r_mm=RING_R_MM, tau=None):
    """Время выхода на hold_speed: раскрутка ротора И разгон шара. [выведено]

    Два ограничения, и работает медленное. Ротор крутится I_м·ω/τ. Шар при
    этом разгоняется силой трения, а она не больше μ·m·g, поэтому второй
    предел — v/(μ·g). Если τ выше порога сцепления (60 мН·м против 13.3),
    ротор успевает раскрутиться раньше, а шар ползёт с a = μ·g и буксует;
    итоговая скорость от этого не меняется — её задаёт L_P = 0.
    """
    tau = P.TAU_DUMP if tau is None else tau
    w = rpm * 2.0 * math.pi / 60.0
    t_wheel = rotor_inertia_ring(mass_g, r_mm) * w / tau
    v = hold_speed(mass_g, rpm, r_mm)
    a_motor = tau * outer_r() / (ball_inertia_v0() + (P.BALL_M / 1000.0) * outer_r() ** 2)
    return max(t_wheel, v / min(a_motor, accel_horizontal()))


def hold_energy_j(mass_g, rpm=RPM_MAX, r_mm=RING_R_MM):
    """Энергия, которую надо вложить в ротор, чтобы держать hold_speed. [выведено]"""
    w = rpm * 2.0 * math.pi / 60.0
    return 0.5 * rotor_inertia_ring(mass_g, r_mm) * w * w


# ---------------------------------------------------------------------------
# Ось и тяга

def accel_horizontal():
    """Предельное ускорение катящегося шара без проскальзывания: a = μ·g. [выведено]

    Сила трения f ≤ μ·m·g, а a = f/m, поэтому a ≤ μ·g. Это потолок для любой
    оси и любого привода: быстрее сукно не отдаст.
    """
    return P.MU_CLOTH * P.G


def spin_friction():
    """Торсионное трение пятна контакта: мешает крутить шар вокруг вертикали.

    [выведено] τ = (2/3)·μ·N·a, радиус пятна a — по Герцу от веса шара.
    Это в сотни раз меньше момента трения о кат, поэтому закрутка дешёвая.
    """
    n = (P.BALL_M / 1000.0) * P.G
    e_star = 1.0 / (2.0 * (1.0 - 0.35 ** 2) / 5.0e9)
    a = (3.0 * n * (outer_r() / 2.0) / (4.0 * e_star)) ** (1.0 / 3.0)
    return (2.0 / 3.0) * P.MU_CLOTH * n * a


def steer_spin(radius_m, v=0.3):
    """Какая закрутка вокруг вертикали даёт поворот радиусом radius_m.

    [выведено] Ω_z = v/R. Траектория — окружность, потому что ось привода
    поворачивается вместе с шаром: это ровно «english» бильярдного шара.
    """
    return v / radius_m


def steer_torque(radius_m, v=0.3, t_s=0.3):
    """Момент, чтобы закрутить шар до этой Ω_z. [выведено] τ = I·Ω/t."""
    return ball_inertia_v0() * steer_spin(radius_m, v) / t_s


def spin_decay(radius_m, v=0.3):
    """Сколько живёт закрутка до затухания о сукно. [выведено] t = L/τ."""
    return ball_inertia_v0() * steer_spin(radius_m, v) / spin_friction()


# ---------------------------------------------------------------------------
# Оболочка и удар

def shell_force_allow(t_mm=None, sigma=P_ALLOW_PA):
    """Сила, которую тонкая стенка держит на изгибе. [оценка, отозвана как спецификация]

    Пластина под точечной нагрузкой у центра: σ ≈ 0.66·F/t² при ν = 0.38,
    откуда F = σ·t²/0.66. Краевое условие произвольное, поэтому это порядок
    величины, а не предел: как спецификация число не годится (design.md §8.5).
    """
    t = (SHELL_T_MM if t_mm is None else t_mm) / 1000.0
    return sigma * t * t / 0.66


# ---------------------------------------------------------------------------
# Годится ли это в биток

def inertia_ratio():
    """I/(m·r²). У сплошного шара ровно 0.4 — из этого числа и растёт биток.

    [выведено, оценка] Оболочка 2/3·m·r², кольцевой ротор m·r², привод как диск.
    Доля ротора поднимает это отношение: 0.4 у битка против ~0.48 у нас.
    """
    r = outer_r()
    i_shell = 2.0 / 3.0 * shell_mass() * r ** 2
    i_rotor = rotor_inertia_ring(free_mass_g())
    i_drive = 0.4 * (DRIVE_G / 1000.0) * (DRIVE_R_MM / 1000.0) ** 2
    return (i_shell + i_rotor + i_drive) / (P.BALL_M / 1000.0 * r * r)


def natural_height():
    """Высота удара, при которой шар сразу переходит в кат без скольжения.

    [выведено] h = I/(m·r), в долях радиуса это ровно inertia_ratio().
    У битка 0.40 r: бьёшь выше — верхний винт, ниже — оттяжка.
    """
    return inertia_ratio()


def spin_ratio(h_ratio, ratio=None):
    """Спин/кат от удара на высоте h_ratio·r. 1.0 — чистый кат."""
    return h_ratio / (inertia_ratio() if ratio is None else ratio)


def spin_loss():
    """Насколько меньше спина даёт тот же удар по сравнению с битком.

    Отношение спин/кат пропорционально h и обратно пропорционально I/(m·r²),
    поэтому потеря одна и та же при любой высоте удара: 1 − 0.4/ratio.
    """
    return 1.0 - 0.4 / inertia_ratio()


def shell_gap_mm():
    """Сколько воздуха между оболочкой и ротором в точке удара."""
    return (outer_r() - SHELL_T_MM / 1000.0) * 1000.0 - RING_R_MM


def shell_deflection(f_n, span_mm=None):
    """Прогиб оболочки под точечной нагрузкой: плита на пролёте span.

    [выведено, оценка] w = F·a²/(16πD), D = E·t³/(12(1−ν²)) — защемлённая
    круглая пластина с центральной нагрузкой. Пролёт — силуэт ротора.
    """
    a = (2.0 * RING_R_MM if span_mm is None else span_mm) / 1000.0
    d = SHELL_MODULUS * (SHELL_T_MM / 1000.0) ** 3 / (12.0 * (1.0 - 0.38 ** 2))
    return f_n * a * a / (16.0 * math.pi * d)


def solid_deflection(f_n):
    """Прогиб сплошного фенолового битка в той же точке. [выведено] Герц."""
    e_star = 1.0 / (2.0 * (1.0 - 0.35 ** 2) / 5.0e9)
    return (9.0 * f_n ** 2 / (16.0 * outer_r() * e_star ** 2)) ** (1.0 / 3.0)


def cue_force(v=2.0, t_s=2.0e-3):
    """Сила кия: импульс m·v за время контакта. [дано] t = 2 мс."""
    return P.BALL_M / 1000.0 * v / t_s


def patch_ratio(v):
    """Пятно контакта шар-шар в долях стенки. > 1 — стенка уже не полупространство."""
    from .impact import hertz
    _, a, _ = hertz(v, 1.5e-4 * (v / 8.0) ** -0.2)
    return 2.0 * a * 1000.0 / SHELL_T_MM


# ---------------------------------------------------------------------------
# Данные для листа и отчёта

def share_curve(n=25):
    """Масса оболочки и доля ротора по толщине стенки 0.8..3.0 мм."""
    out = []
    for i in range(n):
        t = 0.8 + (3.0 - 0.8) * i / (n - 1.0)
        out.append((t, shell_mass(t) * 1000.0, rotor_share(t) * 100.0))
    return out


def inertia_curve(n=25):
    """I/(m·r²) по доле ротора 8..72% — чем дальше масса от центра, тем хуже спин."""
    out = []
    for i in range(n):
        share = 0.08 + (0.72 - 0.08) * i / (n - 1.0)
        r = outer_r()
        i_shell = 2.0 / 3.0 * shell_mass() * r ** 2
        i_rotor = rotor_inertia_ring(share * P.BALL_M)
        i_drive = 0.4 * (DRIVE_G / 1000.0) * (DRIVE_R_MM / 1000.0) ** 2
        out.append((share * 100.0, (i_shell + i_rotor + i_drive) / (
            P.BALL_M / 1000.0 * r * r)))
    return out


def deflection_curve(n=25):
    """Прогиб оболочки и сплошного шара по силе кия 20..400 Н."""
    out = []
    for i in range(n):
        f = 20.0 + (400.0 - 20.0) * i / (n - 1.0)
        out.append((f, shell_deflection(f) * 1000.0, solid_deflection(f) * 1000.0))
    return out


def patch_curve(vmax=3.0, n=25):
    """Пятно контакта шар-шар в долях стенки по скорости 0.2..vmax."""
    out = []
    for i in range(n):
        v = 0.2 + (vmax - 0.2) * i / (n - 1.0)
        out.append((v, patch_ratio(v)))
    return out


def summary():
    """Сводка версии 0 в числах — для отчёта (только выводимые величины)."""
    share = rotor_share()
    return {
        "shell_g": shell_mass() * 1000.0,
        "share": share,
        "ir": rotor_inertia_ring(share * P.BALL_M),
        "hold_mms": hold_speed(share * P.BALL_M) * 1000.0,
        "a_horiz": accel_horizontal(),
        "steer_tau": steer_torque(0.35) * 1000.0,
        "steer_life": spin_decay(0.35),
        "spin_tau": spin_friction() * 1000.0,
        "shell_f": shell_force_allow(),
    }
