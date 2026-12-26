"""Вариант 4.1: эксцентриковый груз на диске внутри шара.

Это независимая модель, а не правка маховика. Маховик остаётся на месте
(`ball.py`, `drive.py`, `control.py`) и продолжает считаться; здесь только
новая конструкция.

Что считается и почему именно так
---------------------------------
1. Груз — стальной сектор кольца 40 г, сидящий на диске. Диск вращается
   мотором вокруг оси, проходящей через центр шара, поэтому вектор выноса
   можно повернуть в любую сторону. Момент относительно пятна контакта тот же,
   что у рейки: `τ = m_s·g·d·sin θ`, где θ — угол между выносом и вертикалью;
   `a = τ·r/(I + M·r²)`. Разница с рейкой не в формуле, а в том, что у рейки
   вынос лежит на фиксированной прямой, а у диска — в плоскости и вращается.
2. Направление тяги. Ось диска горизонтальна и перпендикулярна оси кату, поэтому
   плоскость диска содержит ось кату. Отсюда разложение выноса на компоненту
   вдоль оси кату (поперечная: она же боковая, она же та, которой рулят) и
   компоненту в плоскости кату. Поперечная при кате не меняется — вектор вдоль
   оси вращения инвариантен, — и мотор её не ведёт. Компоненту в плоскости кату
   рама уносит со скоростью `ω = v/r`, и чтобы она осталась горизонтальной,
   мотор должен крутиться против рамы; на это тратится ток. Поэтому обещание
   честное: боковая тяга — всегда и бесплатно по скорости, продольная — до
   скорости, где линии мотор-скорость хватает момента. Проверка масштаба: за
   полную правку (90° и обратно, 112 мс) на 1 м/с рама поворачивается на 224°
   (а переворот на 180° занимает 91 мс и 183° рамы), то есть у рейки
   направление тяги за одну правку переворачивается, а у диска его ведут.
3. Геометрия. Груз — сектор кольца `r1..r2`, толщина `t` по оси диска; его
   габарит в сфере `sqrt(r2² + (t/2)²)` должен быть меньше `R_in`. Это
   единственное ограничение хода: у диска нет «конца рейки», вынос постоянный,
   а мотор на оси не отнимает места у груза (он за плоскостью диска).
4. Статический баланс — отдельный узел. Мотор стоит на оси и в баланс не
   входит; остальные узлы расставлены по азимутам, их векторная сумма даёт
   `U` в г·мм. Балласт снимает `U`, остаток — повторяемость сборки
   `MS_BALANCE_TOL_GMM`. Из остатка выводится `e` и минимальная скорость, при
   которой шар перекатывается через свою тяжёлую сторону.
5. Энергия. Считается по одной паспортной строке мотора: `K` и `R` выводятся
   из 6 В / 1000 об/мин / 0.10 А / 39.2 мН·м, ток в каждой точке траектории —
   `I = (V − K·ω)/R`. Ток холостого хода входит в модель через трение
   `τ_тр = K·I_0`, поэтому «20 мДж на правку» без тока мотора больше не
   получается: цифра выходит из интегрирования мощности.

Все числа с метками [дано]/[выведено] — в docs/design.md §11 и docs/chain.md.
"""

import functools
import math

from . import params as P

# ---------------------------------------------------------------------------
# Оболочка и полость

def outer_r():
    return P.BALL_D / 2.0 / 1000.0


def inner_r():
    return outer_r() - P.MS_WALL_MM / 1000.0


def inner_r_mm():
    return inner_r() * 1000.0


def shell_mass():
    """Масса оболочки Al 6061, кг.  [выведено]"""
    ro, ri = outer_r(), inner_r()
    return P.AL_RHO * 4.0 / 3.0 * math.pi * (ro ** 3 - ri ** 3)


def shell_c():
    """I/(m·R²) сферической оболочки: 0.4·(ro⁵−ri⁵)/((ro³−ri³)·R²).  [выведено]"""
    ro, ri, r = outer_r(), inner_r(), outer_r()
    return 0.4 * (ro ** 5 - ri ** 5) / (ro ** 3 - ri ** 3) / r ** 2


# ---------------------------------------------------------------------------
# Груз: сектор кольца r1..r2, дуга 2α, толщина t по оси диска.

def load_phi_rad():
    """Угол сектора, рад.  [дано] MS_LOAD_ANGLE_DEG."""
    return math.radians(P.MS_LOAD_ANGLE_DEG)


def load_area_mm2():
    """Площадь сектора кольца: α·(r2²−r1²) при полном угле 2α.  [выведено]"""
    return 0.5 * load_phi_rad() * (P.MS_LOAD_R2_MM ** 2 - P.MS_LOAD_R1_MM ** 2)


def load_mass_g():
    """Масса груза из его геометрии, г. Должна совпасть с MS_M_G.  [выведено]"""
    return load_area_mm2() * P.MS_LOAD_T_MM * P.MS_MASS_RHO * 1e-6


def load_cm_mm():
    """Радиус центра масс сектора кольца, мм.  [выведено]

    r_c = (2·sin α)/(3α) · (r2³−r1³)/(r2²−r1²).
    """
    a = load_phi_rad() / 2.0
    r1, r2 = P.MS_LOAD_R1_MM, P.MS_LOAD_R2_MM
    return (2.0 * math.sin(a) / (3.0 * a)) * (r2 ** 3 - r1 ** 3) / (r2 ** 2 - r1 ** 2)


def load_envelope_mm():
    """Габарит груза в сфере: sqrt(r2² + (t/2)²), мм.  [выведено]"""
    return math.hypot(P.MS_LOAD_R2_MM, P.MS_LOAD_T_MM / 2.0)


def load_inertia():
    """Моменты груза, кг·м²: (I оси диска, I оси качения через ЦМ, k² мм²).

    Ось качения перпендикулярна выносу и лежит в плоскости диска — это ось y.
    I_y(центр) = ρt·(r2⁴−r1⁴)/4·(α + sin2α/2); о ЦМ — минус m·r_c².
    [выведено]
    """
    a = load_phi_rad() / 2.0
    r1, r2 = P.MS_LOAD_R1_MM, P.MS_LOAD_R2_MM
    k = P.MS_MASS_RHO / 1e9 * P.MS_LOAD_T_MM * (r2 ** 4 - r1 ** 4) / 4.0 * 1e-6
    m = load_mass_g() / 1000.0
    i_axis = k * load_phi_rad()
    i_y_center = k * (a + math.sin(2 * a) / 2.0)
    i_roll = i_y_center - m * (load_cm_mm() / 1000.0) ** 2
    return i_axis, i_roll, i_roll / m * 1e6


def max_offset_mm():
    """Вынос центра масс груза, мм — постоянный, не «ход».  [выведено]"""
    return load_cm_mm()


# ---------------------------------------------------------------------------
# Бюджет масс: сверху вниз, балласт — вход.

def fixed_mass_g():
    """Неподвижная начинка без груза и балласта, г.  [дано]"""
    return math.fsum(m for _, m, _, _, _ in P.MS_PARTS)


def shell_mass_g():
    return shell_mass() * 1000.0


def ballast_g():
    """Балласт, г. ВХОД, а не остаток: шайбы ставятся на весах.

    В итерации 03 балласт считался как `170 − всё остальное`, из-за чего
    `closure_error()` было тождественным нулём. Здесь это константа
    `MS_BALLAST_G`; недобор или перебор виден в `closure_error()`.  [дано]
    """
    return P.MS_BALLAST_G


def mass_budget():
    """Спецификация: (номер, узел, масса г). Сумма — сверху вниз, не 170.  [выведено]"""
    rows = [
        (1, "оболочка Al 6061, стенка %.1f мм" % P.MS_WALL_MM, shell_mass_g()),
        (2, "шов по экватору", P.MS_SEAM_G),
    ]
    n = 3
    for name, m_g, _, _, _ in P.MS_PARTS:
        rows.append((n, name, m_g))
        n += 1
    rows.append((n, "груз-сектор сталь %.0f г" % P.MS_M_G, load_mass_g()))
    rows.append((n + 1, "балансировочные шайбы Pb", ballast_g()))
    return rows


def closure_error():
    """Неувязка бюджета, г: сумма деталей минус 170.  [выведено]

    Не тождественный ноль: любая правка массы узла видна здесь. Тест
    `test_budget_breaks_when_a_part_grows` вбрасывает +10 г и требует, чтобы
    число разошлось.
    """
    return sum(r[2] for r in mass_budget()) - P.BALL_M


def mass_slack_g():
    """Сколько осталось до 170 г (минус — перебор).  [выведено]"""
    return -closure_error()


# ---------------------------------------------------------------------------
# Момент инерции: по узлам, с их радиусами, без подгоночного коэффициента.

def inertia_parts():
    """(узел, масса кг, c = I/(m·R²)) по узлам.  [выведено]

    c = (r² + k²)/R², где r — радиус ЦМ узла, k — его радиус инерции вокруг
    своей оси. Для шара и шва c берётся из их собственных формул.
    """
    r_out = outer_r()
    _, _, k2_load = load_inertia()
    parts = [("оболочка", shell_mass(), shell_c()),
             ("шов", P.MS_SEAM_G / 1000.0, 2.0 / 3.0)]
    for name, m_g, r_mm, _, k2 in P.MS_PARTS:
        c = (r_mm ** 2 + k2) / (r_out * 1000.0) ** 2
        parts.append((name, m_g / 1000.0, c))
    parts.append(("груз-сектор", load_mass_g() / 1000.0,
                  (load_cm_mm() ** 2 + k2_load) / (r_out * 1000.0) ** 2))
    parts.append(("балансировочные шайбы", ballast_g() / 1000.0,
                  (P.MS_BALLAST_R_MM ** 2) / (r_out * 1000.0) ** 2))
    return parts


def inertia_ratio(axis="iso"):
    """I/(M·R²). axis: "iso" — средний по осям, "roll" — ось качения.

    У диска ось качения лежит в плоскости диска и перпендикулярна выносу,
    поэтому для неё `c` груза = (d² + k²)/R²; для изотропной оценки то же
    значение годится как среднее.  [выведено]
    """
    total = math.fsum(m for _, m, _ in inertia_parts())
    weighted = math.fsum(m * c for _, m, c in inertia_parts())
    if abs(total * 1000.0 - P.BALL_M) > 0.1:
        raise ValueError("инерция считается по сборке не в 170 г: "
                         "%.2f г" % (total * 1000.0))
    return weighted / total


# ---------------------------------------------------------------------------
# Момент, ускорение, потолок сцепления

def torque_nm(theta_deg=90.0):
    """Момент от выноса: m_s·g·d·sin θ, Н·м. Максимум при θ=90°.  [выведено]"""
    return (P.MS_M_G / 1000.0 * P.G * max_offset_mm() / 1000.0
            * math.sin(math.radians(theta_deg)))


def accel_mps2(theta_deg=90.0):
    """Ускорение шара: τ·R/(I + M·R²), м/с².  [выведено]"""
    m = P.BALL_M / 1000.0
    r = outer_r()
    i = inertia_ratio("roll") * m * r ** 2
    return torque_nm(theta_deg) * r / (i + m * r ** 2)


def thrust_vector(azimuth_deg, theta_deg=90.0):
    """Вектор тяги в земной системе при выносе на азимут, м/с².  [выведено]

    Тяга направлена В СТОРОНУ выноса (груз тянет шар за собой). Знак тяги
    равен знаку проекции выноса — это и проверяет тест на знак.
    """
    a = accel_mps2(theta_deg)
    az = math.radians(azimuth_deg)
    return a * math.cos(az), a * math.sin(az)


def slip_ceiling():
    """Потолок ускорения по сцеплению: μ·g.  [выведено]"""
    return P.MU_CLOTH * P.G


def slip_fraction(theta_deg=90.0):
    return accel_mps2(theta_deg) / slip_ceiling()


def curvature_m(a=None, v=1.0):
    """Радиус кривизны пути при постоянной боковой тяге: v²/a, м.  [выведено]"""
    a = accel_mps2() if a is None else a
    return v * v / a


def correction_mm_per_m(v, a=None):
    """Боковое смещение за метр пути при постоянной тяге, мм/м.  [выведено]

    Δy = a·t²/2 при t = 1/v: поправка = a/(2v²) м на метр = 500·a/v² мм/м.
    Величина ограничена геометрией пути, поэтому в README она даётся вместе
    с радиусом кривизны, а не как обещание.
    """
    if v <= 0.0:
        raise ValueError("скорость должна быть положительной")
    a = accel_mps2() if a is None else a
    return 500.0 * a / (v * v)


def azimuth_fraction_rack(angle_deg):
    """Доля тяги рейки в зависимости от угла между осью рейки и осью кату.

    φ — угол между осью рейки и осью кату (осью качения). Поперечная (боковая)
    компонента выноса = `|cos φ|`; знак задан сборкой, а в положении φ=90° её
    нет вовсе — рейка толкает только вдоль кату. У диска, плоскость которого
    содержит ось кату, эта доля равна единице в любом φ: вынос поворачивается.
    [выведено]
    """
    return abs(math.cos(math.radians(angle_deg)))


# ---------------------------------------------------------------------------
# Мотор: одна паспортная строка, остальное выводится.

def motor_k():
    """K = K_e = K_t, Н·м/А = В·с/рад.  [выведено] из паспортной строки.

    Условия: холостой ход `K·I_0 = (V_r − K·ω_0)/R` (момент трения
    уравновешен), stall `K·I_s = τ_s`, `I_s = V_r/R`. Отсюда
    `K = (V_r − I_0·V_r/I_s)/ω_0`, а `I_s` находится из `K = τ_s/I_s`.
    """
    v_r = P.MS_MOTOR_V_RATED
    w0 = P.MS_MOTOR_RPM_RATED * 2.0 * math.pi / 60.0
    tau_s = P.MS_MOTOR_STALL_NM
    i0 = P.MS_MOTOR_IDLE_A
    # τ_s/I_s = (V_r − I_0·V_r/I_s)/ω_0  ->  I_s = (V_r + ... ) решается точно:
    # τ_s·ω_0/I_s = V_r − V_r·I_0/I_s  ->  τ_s·ω_0 = V_r·I_s − V_r·I_0
    i_s = (tau_s * w0 / v_r) + i0
    return tau_s / i_s


def motor_r_ohm():
    """Сопротивление обмотки: R = V_r/I_s.  [выведено]"""
    i_s = P.MS_MOTOR_STALL_NM / motor_k()
    return P.MS_MOTOR_V_RATED / i_s


def motor_stall_current_a():
    """Ток stall: τ_s/K.  [выведено] — 0.78 А, а не 0.16 А из чужой строки."""
    return P.MS_MOTOR_STALL_NM / motor_k()


def motor_omega0(v_bus):
    """Холостая скорость на шине v_bus, рад/с: (V − I_0·R)/K.  [выведено]"""
    return (v_bus - P.MS_MOTOR_IDLE_A * motor_r_ohm()) / motor_k()


def motor_rpm(v_bus):
    """Холостые обороты на шине v_bus.  [выведено]"""
    return motor_omega0(v_bus) * 60.0 / (2.0 * math.pi)


def motor_current_a(v_bus, omega):
    """Ток мотора в рабочей точке: I = (V − K·ω)/R, не меньше нуля.  [выведено]"""
    return max(0.0, (v_bus - motor_k() * omega) / motor_r_ohm())


def motor_torque_nm(v_bus, omega):
    """Момент на валу: K·I − K·I_0 (трение холостого хода).  [выведено]"""
    return motor_k() * (motor_current_a(v_bus, omega) - P.MS_MOTOR_IDLE_A)


def required_rpm(flip_s=None):
    """Обороты вала, чтобы перевернуть вынос на 180° за flip_s: 0.5 об/с.  [выведено]"""
    flip_s = P.MS_FLIP_S if flip_s is None else flip_s
    return 0.5 / flip_s * 60.0


def load_inertia_total():
    """Инерция груза с носителем относительно оси диска, кг·м².  [выведено]"""
    i_axis, _, _ = load_inertia()
    j_carrier = 0.0
    for name, m_g, r_mm, _, k2 in P.MS_PARTS:
        if "диск" in name:
            j_carrier = m_g / 1000.0 * (r_mm ** 2 + k2) / 1e6
    return i_axis + j_carrier


def flip_kinematics(v_bus=None, angle_deg=180.0, steps=8000):
    """Поворот выноса на angle_deg: (время с, ω_max рад/с, энергия Дж).  [выведено]

    Численное интегрирование θ'' = (τ_мотора(ω) − m_s·g·d·sin θ)/J с линией
    мотор-скорость из паспорта; энергия — интеграл V·I по времени.
    """
    v_bus = P.MS_BATT_V if v_bus is None else v_bus
    j = load_inertia_total()
    tau_g = P.MS_M_G / 1000.0 * P.G * max_offset_mm() / 1000.0
    dt = 5e-5
    th_target = math.radians(angle_deg)
    th = w = t = e = 0.0
    w_max = 0.0
    for _ in range(steps):
        tq = motor_torque_nm(v_bus, w) - tau_g * math.sin(th)
        if tq <= 0.0 and w <= 0.0:
            break
        w += tq / j * dt
        w = max(0.0, w)
        w_max = max(w_max, w)
        th += w * dt
        e += v_bus * motor_current_a(v_bus, w) * dt
        t += dt
        if th >= th_target:
            break
    return t, w_max, e


def flip_time_s(v_bus=None):
    return flip_kinematics(v_bus)[0]


def hold_current_a(v_roll=0.0):
    """Ток, чтобы компонента выноса в плоскости кату не ушла вниз, А.  [выведено]

    Рама уносит её со скоростью `ω = v/r`; чтобы она осталась горизонтальной,
    мотор должен крутиться против рамы с той же скоростью. Поперечная
    компонента (вдоль оси кату) вращением рамы не меняется и тока не стоит.
    """
    omega = v_roll / outer_r()
    return motor_current_a(P.MS_BATT_V, omega)


def hold_limit_mps():
    """Скорость, выше которой момента не хватает держать вынос горизонтально."""
    tau_needed = P.MS_M_G / 1000.0 * P.G * max_offset_mm() / 1000.0
    k, r = motor_k(), motor_r_ohm()
    # K·((V − K·ω)/R − I0) = τ  ->  ω = (V − R(τ/K + I0))/K
    omega = (P.MS_BATT_V - r * (tau_needed / k + P.MS_MOTOR_IDLE_A)) / k
    return max(0.0, omega) * outer_r()


# ---------------------------------------------------------------------------
# Статический баланс и минимальная скорость

def pendulum_omega_rad_s():
    """Собственная частота груза как маятника на оси, рад/с.  [выведено]

    Груз не закреплён на корпусе: без питания он висит вниз и качается.
    Момент инерции — относительно оси качения через его ЦМ:
    `I = I_цм + m·d²`, возвращающий момент `m·g·d·sin θ`.
    """
    m_kg = load_mass_g() / 1000.0
    d_m = max_offset_mm() / 1000.0
    j = load_inertia()[1] + m_kg * d_m * d_m
    return math.sqrt(m_kg * P.G * d_m / j)


def hang_free_speed_mps():
    """Скорость ката, выше которой груз уже не висит сам, м/с.  [выведено]

    Рама поворачивается с `ω = v/r`; когда это быстрее собственной частоты
    маятника, груз отстаёт, и его приходится вести мотором (см.
    `hold_current_a`). Ниже этой скорости мотор не нужен вовсе.
    """
    return outer_r() * pendulum_omega_rad_s()


def unbalance_gmm():
    """Несбалансированный момент сборки без подгонки: |Σ m·r·e^{iφ}|, г·мм.

    Мотор на оси в сумму не входит (r=0) — это и есть главное отличие от
    рейки, где мотор сидел сбоку от оси хода.  [выведено]
    """
    ux = uy = 0.0
    for name, m_g, r_mm, az, _ in P.MS_PARTS:
        ux += m_g * r_mm * math.cos(math.radians(az))
        uy += m_g * r_mm * math.sin(math.radians(az))
    return math.hypot(ux, uy)


def unbalance_azimuth_deg():
    """Азимут, противоположный несбалансированному моменту, °.  [выведено]"""
    ux = uy = 0.0
    for name, m_g, r_mm, az, _ in P.MS_PARTS:
        ux += m_g * r_mm * math.cos(math.radians(az))
        uy += m_g * r_mm * math.sin(math.radians(az))
    return math.degrees(math.atan2(-uy, -ux)) % 360.0


def trim_mass_g():
    """Сколько балласта надо сдвинуть на азимут подгонки, г.  [выведено]"""
    return unbalance_gmm() / P.MS_BALLAST_R_MM


def residual_unbalance_gmm():
    """Остаток после подгонки: повторяемость сборки, г·мм.  [дано]"""
    return P.MS_BALANCE_TOL_GMM


def com_offset_mm():
    """Остаточное смещение центра масс сборки e, мм.  [выведено]"""
    return residual_unbalance_gmm() / P.BALL_M


def barrier_j():
    """Потенциальный барьер тяжёлой стороны: M·g·2e, Дж.  [выведено]"""
    return P.BALL_M / 1000.0 * P.G * 2.0 * com_offset_mm() / 1000.0


def v_min_mps():
    """Минимальная скорость, при которой шар перекатывается через барьер.  [выведено]

    Кинетика качения ½·M·(1+I/(M·R²))·v² = M·g·2e  ->  v_min = sqrt(4·g·e/(1+i)).
    """
    return math.sqrt(2.0 * barrier_j()
                     / (P.BALL_M / 1000.0 * (1.0 + inertia_ratio("roll"))))


def v_min_for_e_mm(e_mm):
    """То же для произвольного e — для кривой на листе.  [выведено]"""
    return math.sqrt(4.0 * P.G * e_mm / 1000.0 / (1.0 + inertia_ratio("roll")))


# ---------------------------------------------------------------------------
# Энергия и батарея

def battery_j():
    """Энергия 1S 100 мА·ч, Дж.  [дано]"""
    return P.MS_BATT_V * P.MS_BATT_AH * 3600.0


def energy_per_correction_j():
    """Электрика полной правки: вынос на 90° и возврат, интеграл V·I.  [выведено]

    Покой — груз висит вниз; полная тяга — вынос горизонтален (90°). Обратно
    тоже 90°, поэтому два плеча. Переворот на 180° (смена знака тяги) дороже
    и в «правку» не входит — он в листе как худший случай.
    """
    _, _, e = flip_kinematics(P.MS_BATT_V, 90.0)
    return 2.0 * e


def corrections_per_charge():
    """Правок на заряд при нулевом ожидании (только мотор).  [выведено]"""
    return battery_j() / energy_per_correction_j()


def standby_hours():
    """Часов работы в ожидании при измеренном токе ESP32-C3.  [выведено]"""
    return P.MS_BATT_AH * 1000.0 / P.MS_STANDBY_MA


def light_sleep_hours():
    """Часов хранения в light sleep (радио и IMU выключены).  [выведено]"""
    return P.MS_BATT_AH * 1000.0 / P.MS_LIGHTSLEEP_MA


def motor_avg_current_a(rate_hz=1.0):
    """Средний ток мотора при rate_hz правок в секунду, А.  [выведено]"""
    return energy_per_correction_j() / P.MS_BATT_V * rate_hz


def play_hours(rate_hz=1.0):
    """Часов игры при rate_hz правок в секунду и BLE-connected.  [выведено]"""
    i = P.MS_STANDBY_MA / 1000.0 + motor_avg_current_a(rate_hz)
    return P.MS_BATT_AH / i


def corrections_in_play(rate_hz=1.0):
    """Правок за один заряд при rate_hz правок в секунду.  [выведено]"""
    return play_hours(rate_hz) * 3600.0 * rate_hz


# ---------------------------------------------------------------------------
# Механизм: диск против рейки (история 4.0)

def rack_radial_stack_mm():
    """Радиальный стек рейки: груз + рейка + шестерня + полмотора, мм.  [выведено]

    При грузе r=11 стек 23.5 мм влезает в R_in=24.575, и ход падает до 15.27 мм;
    при прежнем r=13.5 стек 26.0 мм не влезает. Это и был довод итерации 03.
    """
    r_load = P.MS_RACK_LOAD_R_MM
    return r_load + 3.0 + 3.5 + P.MS_MOTOR_GEAR * 0.0 + 6.0


def mechanism_rows():
    """Сравнение: диск 4.1 (действующий) и рейка 4.0.  [выведено] + [дано] цены.

    Mass_g и price — механизм без груза и без оболочки: то, что добавляется к
    шару ради привода. Диск: носитель 3.0 + ось и подшипники 1.5 + энкодер 1.5.
    Рейка: рейка с шестернёй 3.72 + направляющие 5.77 + подшипники 2.0.
    """
    t_flip, w_max, _ = flip_kinematics(P.MS_BATT_V)
    d = max_offset_mm() / 1000.0
    a_rack = (P.MS_M_G / 1000.0 * P.G * P.MS_RACK_STROKE_MM / 1000.0
              * outer_r() / ((P.BALL_M / 1000.0) * (1.0 + inertia_ratio("roll"))
                             * outer_r() ** 2))
    rows = [
        {
            "name": "диск с грузом (4.1)",
            "active": True,
            "directions": "плоскость: любой азимут, любой знак",
            "accel_mps2": accel_mps2(),
            "stroke": "вынос %.1f мм, переворот 180°" % (d * 1000.0),
            "time_s": t_flip,
            "mass_g": 3.0 + 1.5 + 1.5,
            "price": 2.0 + 2.0,
            "backlash": "0.09° по энкодеру на выходе",
            "holding": "висит вниз, момент 0",
        },
        {
            "name": "рейка m0.5 z12 (4.0)",
            "active": False,
            "directions": "линия: поперечная компонента, знак задан сборкой",
            "accel_mps2": a_rack,
            "stroke": "ход %.2f мм (при r=11)" % P.MS_RACK_STROKE_MM,
            "time_s": P.MS_RACK_STROKE_S,
            "mass_g": P.MS_RACK_FIXED_G,
            "price": P.MS_RACK_PRICE,
            "backlash": "50 мкм рейки + люфт редуктора",
            "holding": "нужен детент: рейка не самотормозящая",
        },
    ]
    return rows


def mechanism_better():
    """Почему выбран диск: (лучше по направлениям, масса, цена, что хуже)."""
    rows = {r["name"]: r for r in mechanism_rows()}
    disc = rows["диск с грузом (4.1)"]
    rack = rows["рейка m0.5 z12 (4.0)"]
    return {
        "directions": True,
        "mass_delta_g": disc["mass_g"] - rack["mass_g"],
        "price_delta": disc["price"] - rack["price"],
        "accel_ratio": disc["accel_mps2"] / rack["accel_mps2"],
    }


# ---------------------------------------------------------------------------
# Контракт битка: застрявший вынос

def com_offset_stuck_mm(theta_deg=90.0):
    """Вынос ЦМ, если груз застрял горизонтально: m_s·d·sinθ/M, мм.  [выведено]"""
    return (P.MS_M_G * max_offset_mm() * math.sin(math.radians(theta_deg))
            / P.BALL_M)


def bob_mm_per_rev(theta_deg=90.0):
    """Размах вертикального биения ЦМ за оборот: 2·e, мм.  [выведено]"""
    return 2.0 * com_offset_stuck_mm(theta_deg)


def stuck_contract(theta_deg=90.0):
    """Что будет, если мотор заклинил с выносом горизонтально."""
    a = accel_mps2(theta_deg)
    out = {
        "theta_deg": theta_deg,
        "accel": a,
        "slip_frac": a / slip_ceiling(),
        "com_mm": com_offset_stuck_mm(theta_deg),
        "bob_mm": bob_mm_per_rev(theta_deg),
    }
    for v in (0.1, 0.3, 1.0):
        out["turn_radius_%.1f" % v] = v * v / a
    return out


# ---------------------------------------------------------------------------
# Фаза

def gyro_phase_error(v):
    """Ошибка фазы, рад: дрейф гироскопа плюс дрожание тайминга.  [выведено]"""
    bias = math.radians(P.MS_GYRO_BIAS_DPS) * P.MS_GYRO_AGE_S
    return bias + (v / outer_r()) * P.MS_TIMING_JITTER_S


def encoder_phase_error_deg():
    """Ошибка положения выноса по энкодеру AS5600, °.  [дано]"""
    return P.MS_ENCODER_RES_DEG


def phase_cost_mm_per_m(v, correction_mm=None):
    """Сколько теряется из-за ошибки фазы, мм/м.  [выведено]"""
    corr = correction_mm_per_m(v) if correction_mm is None else correction_mm
    return corr * math.sin(gyro_phase_error(v))


def revolution_path_m():
    """Путь шара за один оборот: 2πR, м."""
    return 2.0 * math.pi * outer_r()


def rotation_time_s(v):
    """Время одного оборота рамы на скорости v, с.  [выведено]"""
    return revolution_path_m() / v


# ---------------------------------------------------------------------------
# Сводка для отчёта

def summary():
    """Ключевые числа одной таблицей: (что, значение).  [выведено]"""
    t_flip, w_max, _ = flip_kinematics(P.MS_BATT_V)
    rows = [
        ("масса / диаметр", f"{P.BALL_M:.0f} г / {P.BALL_D:.2f} мм"),
        ("оболочка", f"Al {P.MS_WALL_MM:.1f} мм, {shell_mass_g():.1f} г"),
        ("груз", f"сектор {P.MS_LOAD_R1_MM:.0f}..{P.MS_LOAD_R2_MM:.1f} мм, "
                 f"{P.MS_LOAD_ANGLE_DEG:.1f}°, {load_mass_g():.1f} г"),
        ("вынос ЦМ груза", f"{max_offset_mm():.2f} мм"),
        ("момент максимум", f"{torque_nm()*1000:.2f} мН·м"),
        ("разгон максимум", f"{accel_mps2():.3f} м/с² ({slip_fraction()*100:.0f}% μ·g)"),
        ("направление тяги", "любой азимут, любой знак"),
        ("I/(m·r²)", f"{inertia_ratio('iso'):.3f}"),
        ("переворот 180°", f"{t_flip*1000:.0f} мс, ω_max {w_max:.0f} рад/с"),
        ("обороты", f"{motor_rpm(P.MS_BATT_V):.0f} холостых, нужно "
                    f"{required_rpm():.0f}"),
        ("продольная тяга до", f"{hold_limit_mps():.2f} м/с"),
        ("энергия правки", f"{energy_per_correction_j()*1000:.0f} мДж"),
        ("правок на заряд", f"{corrections_per_charge():.0f} (мотор)"),
        ("ожидание", f"{standby_hours():.1f} ч, игра {play_hours(1.0):.1f} ч"),
        ("неувязка масс", f"{closure_error():+.2f} г"),
        ("балласт", f"{ballast_g():.1f} г (вход)"),
        ("несбалансированный момент", f"{unbalance_gmm():.1f} г·мм -> e "
                                     f"{unbalance_gmm()/P.BALL_M:.2f} мм"),
        ("e после подгонки", f"{com_offset_mm():.3f} мм"),
        ("маятник груза", f"{pendulum_omega_rad_s():.0f} рад/с, висит до "
                          f"{hang_free_speed_mps():.2f} м/с"),
        ("v_min", f"{v_min_mps():.3f} м/с"),
    ]
    return rows


if __name__ == "__main__":
    for k, v in summary():
        print(f"{k:26s} {v}")
