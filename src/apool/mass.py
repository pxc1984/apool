"""Вариант 4: перемещаемая масса на рейке внутри шара.

Это независимая модель, а не правка маховика. Маховик остаётся на месте
(`ball.py`, `drive.py`, `control.py`) и продолжает считаться; здесь только
новая конструкция.

Что считается и почему именно так
---------------------------------
1. Груз массы m_s на плече d даёт момент относительно пятна контакта
   `τ = m_s·g·d` и разгоняет шар `a = τ·r/(I + M·r²)`. Здесь I — честный
   момент качения сборки: оболочка, неподвижная начинка, балласт и сам груз;
   у груза, вынесенного на d, появляется слагаемое `m_s·d²` относительно осей,
   перпендикулярных его оси. При d=0 груз стоит в центре, и по конструкции
   `I/(M·r²) = 0.40`, как у бильярдного шара.
2. Ход груза ограничен сферой полости, а не заданием. Для цилиндра массы m_s
   вдоль оси хода максимум выноса центра — `d_max = sqrt(R_in² − r²) − h/2`
   при объёме `π·r²·h = m_s/ρ`. Для 40 г стали и стенки 4 мм это 16.1 мм, а не
   заявленные 25 мм; 25 мм не влезает в шар Ø57.15 мм ни при какой форме.
3. Ориентация. Груз толкает шар вдоль горизонтальной проекции своей оси.
   При кате прямо ось, перпендикулярная кату (совпадающая с осью качения),
   остаётся горизонтальной и поперечной всё время; её поперечная компонента
   `u_y` не зависит от фазы. Компонента в плоскости качения вращается с фазой
   `θ = s/R` и за ход усредняется с коэффициентом `sinc(v·t/(2R))`. Поэтому
   одна ось даёт поперечную правку в среднем `E|u_y| = 0.5` от максимума
   (для случайной ориентации), а в ~30% положений — меньше 0.3 от максимума.
   Две ортогональные оси дают любую горизонтальную пару и `E[sinα] = π/4`.
4. Фаза от гироскопа: остаточный дрейф 0.5°/с за 1 с и дрожание 0.5 мс дают
   ошибку фазы 0.6–1.5° на 0.1–1.0 м/с; цена — доли миллиметра на метр при
   правке 5 мм/м. Убивает не гироскоп, а ориентация оси.
5. Энергия: один полный ход туда-обратно — единицы мДж механики и ~20 мДж
   электрики с учётом КПД и подъёма; батарея 1S 100 мА·ч — десятки тысяч
   полных ходов, на практике заряд ограничен standby.

Все числа с метками [дано]/[выведено] — в docs/design.md §11 и docs/chain.md.
"""

import functools
import math

from . import params as P

# ---------------------------------------------------------------------------
# Геометрия и масса

def outer_r():
    return P.BALL_D / 2.0 / 1000.0


def inner_r():
    return outer_r() - P.MS_WALL_MM / 1000.0


def shell_mass(ms_g=None):
    """Масса оболочки Al 6061, кг."""
    ro, ri = outer_r(), inner_r()
    return P.AL_RHO * 4.0 / 3.0 * math.pi * (ro ** 3 - ri ** 3)


def shell_c():
    """I/(m·R²) сферической оболочки: 0.4·(ro⁵−ri⁵)/((ro³−ri³)·R²).  [выведено]"""
    ro, ri, r = outer_r(), inner_r(), outer_r()
    return 0.4 * (ro ** 5 - ri ** 5) / (ro ** 3 - ri ** 3) / r ** 2


def fixed_mass_g():
    """Неподвижная начинка, г (без подвижного груза и балласта).  [дано]"""
    return math.fsum(P.MS_FIXED_G.values())


def _mass_volume_mm3(ms_g):
    return ms_g / 1000.0 / P.MS_MASS_RHO * 1e9


def _offset_for_radius(r_mm, ms_g):
    """Вынос центра цилиндра радиуса r, мм, при касании сферы полости."""
    v = _mass_volume_mm3(ms_g)
    h = v / (math.pi * r_mm * r_mm)
    rin = inner_r() * 1000.0
    return math.sqrt(max(0.0, rin * rin - r_mm * r_mm)) - h / 2.0


@functools.lru_cache(maxsize=32)
def moving_geometry(ms_g=None):
    """(r, h, d_max), мм: оптимальный цилиндр груза и его максимальный вынос.

    Максимум `sqrt(R_in²−r²) − V/(2πr²)` ищется золотым сечением на (0, R_in):
    у функции один максимум.  [выведено] из объёма и сферы полости.
    """
    ms_g = P.MS_M_G if ms_g is None else ms_g
    rin = inner_r() * 1000.0
    lo, hi = 1e-3, rin * 0.999999
    phi = (math.sqrt(5.0) - 1.0) / 2.0
    c, d = hi - phi * (hi - lo), lo + phi * (hi - lo)
    fc, fd = _offset_for_radius(c, ms_g), _offset_for_radius(d, ms_g)
    for _ in range(80):
        if fc < fd:
            lo, c, fc = c, d, fd
            d = lo + phi * (hi - lo)
            fd = _offset_for_radius(d, ms_g)
        else:
            hi, d, fd = d, c, fc
            c = hi - phi * (hi - lo)
            fc = _offset_for_radius(c, ms_g)
    r = (lo + hi) / 2.0
    return r, _mass_volume_mm3(ms_g) / (math.pi * r * r), _offset_for_radius(r, ms_g)


def max_offset_mm(ms_g=None):
    """Максимальный вынос центра груза из центра шара, мм.  [выведено]"""
    return moving_geometry(ms_g)[2]


def ballast_g(ms_g=None):
    """Замыкающий балласт у экватора: добирает сборку до 170 г.  [выведено]"""
    ms_g = P.MS_M_G if ms_g is None else ms_g
    return (P.BALL_M - shell_mass() * 1000.0 - P.MS_SEAM_G
            - fixed_mass_g() - ms_g)


def mass_budget(ms_g=None):
    """Спецификация: (номер, узел, масса г). Сумма — ровно 170 г."""
    ms_g = P.MS_M_G if ms_g is None else ms_g
    r, h, dmax = moving_geometry(ms_g)
    rows = [
        (1, "оболочка Al 6061, стенка %.1f мм" % P.MS_WALL_MM, shell_mass() * 1000.0),
        (2, "шов по экватору", P.MS_SEAM_G),
    ]
    n = 3
    for name, g in P.MS_FIXED_G.items():
        rows.append((n, name, g))
        n += 1
    rows.append((9, "груз сталь Ø%.1f×%.1f мм (ход до %.1f мм)" % (2 * r, h, dmax), ms_g))
    rows.append((10, "балласт сталь у экватора", ballast_g(ms_g)))
    return rows


def closure_error(ms_g=None):
    """Неувязка массового бюджета, г. Должна быть ноль."""
    return sum(r[2] for r in mass_budget(ms_g)) - P.BALL_M


# ---------------------------------------------------------------------------
# Момент инерции. Ось x — ось хода груза ("screw"), y/z — перпендикулярны.

def inertia_components(ms_g=None, d_mm=0.0):
    """(ключ, масса кг, I_x, I_y) по узлам. I_y = I_z.  [выведено]"""
    ms_g = P.MS_M_G if ms_g is None else ms_g
    r_out = outer_r()
    m_shell = shell_mass()
    i_shell = m_shell * shell_c() * r_out ** 2
    m_seam = P.MS_SEAM_G / 1000.0
    i_seam = m_seam * (2.0 / 3.0) * r_out ** 2
    m_fixed = fixed_mass_g() / 1000.0
    i_fixed = m_fixed * P.MS_FIXED_C * r_out ** 2
    m_bal = ballast_g(ms_g) / 1000.0
    r_bal = (inner_r() * 1000.0 - P.MS_RIM_GAP_MM) / 1000.0
    i_bal = m_bal * 0.5 * (r_bal / r_out) ** 2 * r_out ** 2
    r_m, h_m, _ = moving_geometry(ms_g)
    r_m, h_m = r_m / 1000.0, h_m / 1000.0
    m_mov = ms_g / 1000.0
    d = d_mm / 1000.0
    i_mov_x = 0.5 * m_mov * r_m ** 2
    i_mov_y = m_mov * (h_m ** 2 / 12.0 + r_m ** 2 / 4.0 + d ** 2)
    return [
        ("оболочка", m_shell, i_shell, i_shell),
        ("шов", m_seam, i_seam, i_seam),
        ("начинка", m_fixed, i_fixed, i_fixed),
        ("балласт", m_bal, i_bal, i_bal),
        ("груз", m_mov, i_mov_x, i_mov_y),
    ]


def inertia_ratio(ms_g=None, d_mm=0.0, axis="perp"):
    """I/(M·R²) при грузе на d. axis: "screw" | "perp" | "iso".  [выведено]"""
    comps = inertia_components(ms_g, d_mm)
    ix = math.fsum(c[2] for c in comps)
    iy = math.fsum(c[3] for c in comps)
    i = ix if axis == "screw" else (iy if axis == "perp" else (2.0 * iy + ix) / 3.0)
    return i / ((P.BALL_M / 1000.0) * outer_r() ** 2)


def inertia_ratio_delta(ms_g=None, d_mm=0.0):
    """Насколько вынос груза поднимает I/(M·R²) относительно покоя.  [выведено]"""
    return inertia_ratio(ms_g, d_mm, "perp") - inertia_ratio(ms_g, 0.0, "perp")


# ---------------------------------------------------------------------------
# Момент, ускорение, потолок сцепления

def torque_nm(ms_g=None, d_mm=None):
    """Момент от смещённого груза: m_s·g·d.  [выведено]"""
    ms_g = P.MS_M_G if ms_g is None else ms_g
    d_mm = max_offset_mm(ms_g) if d_mm is None else d_mm
    return ms_g / 1000.0 * P.G * d_mm / 1000.0


def accel_mps2(ms_g=None, d_mm=None, axis="perp"):
    """Ускорение шара: τ·R/(I + M·R²).  [выведено]

    I берётся для сборки с тем же грузом и его выносом d. axis="perp" — ось
    качения перпендикулярна оси хода (груз добавляет m_s·d²), "screw" — ось
    качения совпадает с осью хода (слагаемого нет).
    """
    ms_g = P.MS_M_G if ms_g is None else ms_g
    d_mm = max_offset_mm(ms_g) if d_mm is None else d_mm
    m = P.BALL_M / 1000.0
    r = outer_r()
    i = inertia_ratio(ms_g, d_mm, axis) * m * r ** 2
    return torque_nm(ms_g, d_mm) * r / (i + m * r ** 2)


def slip_ceiling():
    """Потолок ускорения по сцеплению: μ·g.  [выведено]"""
    return P.MU_CLOTH * P.G


def slip_fraction(ms_g=None, d_mm=None, axis="perp"):
    """Какую долю μ·g занимает разгон при данном выносе."""
    return accel_mps2(ms_g, d_mm, axis) / slip_ceiling()


def geometry_table():
    """Строки по массам 10..60 г: заявленный d=25 и реальный d_max.  [выведено]"""
    out = []
    for ms_g in (10.0, 20.0, 30.0, 40.0, 60.0):
        dmax = max_offset_mm(ms_g)
        out.append({
            "m_g": ms_g,
            "d_claim": P.MS_D_CLAIM_MM,
            "tau_claim_mNm": torque_nm(ms_g, P.MS_D_CLAIM_MM) * 1000.0,
            "a_claim": accel_mps2(ms_g, P.MS_D_CLAIM_MM, "perp"),
            "d_max": dmax,
            "tau_real_mNm": torque_nm(ms_g, dmax) * 1000.0,
            "a_real": accel_mps2(ms_g, dmax, "perp"),
            "a_real_screw": accel_mps2(ms_g, dmax, "screw"),
            "slip_frac": slip_fraction(ms_g, dmax, "perp"),
        })
    return out


# ---------------------------------------------------------------------------
# Механизм хода: рейка, ремень, винт, готовый актуатор

def pinion_pitch_mm():
    """Подача рейки за оборот шестерни: π·m·z, мм."""
    return math.pi * P.MS_PINION_MODULE * P.MS_PINION_TEETH


def stroke_kinematics(d_mm=None, t_s=None):
    """Трапеция: разгон долю t_a, затем равномерный ход.

    Возвращает требуемые v_peak, a_peak, силу, момент на шестерне, пиковую
    механическую мощность и обороты мотора.  [выведено]
    """
    d_mm = max_offset_mm() if d_mm is None else d_mm
    t_s = P.MS_STROKE_S if t_s is None else t_s
    t_a = t_s * P.MS_ACC_FRAC
    v_peak = (d_mm / 1000.0) / (t_s - t_a)
    a_peak = v_peak / t_a
    force = P.MS_M_G / 1000.0 * a_peak
    r_pin = P.MS_PINION_RADIUS_MM / 1000.0
    torque = force * r_pin / 0.8
    return {
        "t_s": t_s,
        "v_peak": v_peak,
        "a_peak": a_peak,
        "force_n": force,
        "torque_nm": torque,
        "power_w": force * v_peak,
        "rpm": v_peak / (pinion_pitch_mm() / 1000.0) * 60.0,
    }


def critical_rpm_screw(d_mm, l_mm):
    """Первая критическая частота стального вала, об/мин.  [выведено]

    n_cr = 1.1893e8·d/L² (d и L в мм, сталь, шарнирные опоры) — из
    ω = π²/L²·sqrt(EI/(ρA)) = π²/L²·sqrt(E/16ρ)·d.
    """
    return 1.1893e8 * d_mm / (l_mm ** 2)


def _time_for_rpm(d_mm, rpm, groove_mm_per_rev):
    """Время хода d при ограничении оборотами, с (без разгона)."""
    return (d_mm / groove_mm_per_rev) / (rpm / 60.0)


def mechanism_rows(d_mm=None):
    """Сравнение механизмов хода. Числа — [дано] из паспортов/цен + расчёт.

    Подача на оборот у винта — шаг, у ремня — 20 мм (GT2 10 зубьев), у рейки —
    π·0.5·12. Готовый актуатор L12-50-100-6 имеет 12 мм/с и в 0.09 с не
    укладывается.  [дано] масса и цена — оценка декабря 2026.
    """
    d = max_offset_mm() if d_mm is None else d_mm
    kin = stroke_kinematics(d)
    F, P_mech, t = kin["force_n"], kin["power_w"], P.MS_STROKE_S
    eff = P.MS_DRIVE_ETA
    rows = []

    # винт T8, шаг 8 мм, d=8, L=60
    lead = 8.0
    r_screw = lead / (2.0 * math.pi)
    tq_screw = F * (r_screw / 1000.0) / 0.40
    m_screw = 7850.0 * math.pi * (0.004 ** 2) * 0.060 + 0.003
    rows.append({
        "name": "винт T8, шаг 8 мм",
        "feed_mm_rev": lead,
        "rpm": kin["v_peak"] / (lead / 1000.0) * 60.0,
        "torque_mNm": tq_screw * 1000.0,
        "motor_torque_mNm": 5.0,          # [дано] N20 2000 об/мин, типовой
        "power_mW": P_mech * 1000.0,
        "mass_g": m_screw * 1000.0 + P.MS_FIXED_G["мотор N20 6V 1000 об/мин"],
        "price": 4.0 + 2.0 + P.MS_MOTOR_PRICE,
        "time_s": max(t, _time_for_rpm(d, 2000.0, lead)),
        "critical_rpm": critical_rpm_screw(8.0, 60.0),
        "backlash_um": 80.0,
        "screw_inertia": 0.5 * m_screw * 0.004 ** 2,
    })

    # ремень GT2 6 мм, 10 зубьев -> 20 мм/об
    feed_belt = 20.0
    r_pul = feed_belt / (2.0 * math.pi)
    tq_belt = F * (r_pul / 1000.0) / 0.8
    rows.append({
        "name": "ремень GT2 6 мм, 10 зубьев",
        "feed_mm_rev": feed_belt,
        "rpm": kin["v_peak"] / (feed_belt / 1000.0) * 60.0,
        "torque_mNm": tq_belt * 1000.0,
        "motor_torque_mNm": 10.0,
        "power_mW": P_mech * 1000.0,
        "mass_g": 3.0 + P.MS_FIXED_G["мотор N20 6V 1000 об/мин"],
        "price": 3.0 + 6.0 + P.MS_MOTOR_PRICE,
        "time_s": t,
        "critical_rpm": None,
        "backlash_um": 30.0,
        "screw_inertia": None,
    })

    # рейка m0.5 z12 -> 18.85 мм/об
    feed_rack = pinion_pitch_mm()
    r_pin = P.MS_PINION_RADIUS_MM / 1000.0
    tq_rack = F * r_pin / 0.8
    rows.append({
        "name": "рейка m0.5, z12",
        "feed_mm_rev": feed_rack,
        "rpm": kin["rpm"],
        "torque_mNm": tq_rack * 1000.0,
        "motor_torque_mNm": 10.0,
        "power_mW": P_mech * 1000.0,
        "mass_g": P.MS_FIXED_G["рейка и шестерня m0.5 z12"]
                  + P.MS_FIXED_G["мотор N20 6V 1000 об/мин"],
        "price": 4.0 + P.MS_MOTOR_PRICE,
        "time_s": t,
        "critical_rpm": None,
        "backlash_um": 50.0,
        "screw_inertia": None,
    })

    # готовый актуатор Actuonix L12-50-100-6: 12 мм/с, 50 мм ход, $70
    speed_act = 12.0
    rows.append({
        "name": "актуатор L12-50-100-6",
        "feed_mm_rev": None,
        "rpm": None,
        "torque_mNm": None,
        "motor_torque_mNm": None,
        "power_mW": F * speed_act / 1000.0 * 1000.0,
        "mass_g": 28.0,
        "price": 70.0,
        "time_s": d / speed_act,
        "critical_rpm": None,
        "backlash_um": 100.0,
        "screw_inertia": None,
    })
    return rows


# ---------------------------------------------------------------------------
# Ориентация и фаза

def phase_factor(v, t_s=None):
    """Усреднение вращающейся компоненты оси за ход: sinc(v·t/(2R)).  [выведено]

    Угол поворота шара за плечо хода θ = v·t/R. Среднее cos(θ) по ходу —
    sin(θ/2)/(θ/2). На 0.1 м/с это 0.996, на 1 м/с — 0.635: ось в плоскости
    качения за один ход успевает повернуться на 3.15 рад и толчок размазывается.
    """
    t_s = P.MS_STROKE_S if t_s is None else t_s
    x = v * t_s / (2.0 * outer_r())
    return 1.0 if abs(x) < 1e-12 else math.sin(x) / x


def axis_factor_single():
    """Средняя поперечная компонента одной случайной оси: E|u_y| = 0.5.  [выведено]"""
    return 0.5


def axis_factor_two():
    """Средняя поперечная компонента пары ортогональных осей: E[sinα] = π/4."""
    return math.pi / 4.0


def stroke_impulse(ms_g=None, d_mm=None, t_s=None, axis_factor=1.0, n=400):
    """Поперечный импульс за полный ход (туда и обратно), м/с.  [выведено]

    Численно: на каждом шаге a = m_s·g·d·R/(I(d)+M·R²). Для оси, совпадающей
    с осью качения (поперечная), фаза не входит; axis_factor — доля от неё.
    """
    ms_g = P.MS_M_G if ms_g is None else ms_g
    d_mm = max_offset_mm(ms_g) if d_mm is None else d_mm
    t_s = P.MS_STROKE_S if t_s is None else t_s
    dt = t_s / n
    total = 0.0
    for leg in (0, 1):
        for i in range(n):
            f = (i + 0.5) / n
            d = d_mm * f if leg == 0 else d_mm * (1.0 - f)
            total += accel_mps2(ms_g, d, "perp") * dt
    return total * axis_factor


def correction_mm_per_m(v, ms_g=None, axis_factor=1.0):
    """Поправка в мм на метр пути при полном ходе, мм/м.  [выведено]

    Δv_попер / v: за оставшийся метр шар пройдёт его за 1/v и уедет вбок на
    Δv·(1/v). На 0.1 м/с это формальная величина: шар при замедлении сукна
    0.15 м/с² останавливается уже через 33 мм пути.
    """
    if v <= 0.0:
        raise ValueError("скорость должна быть положительной")
    return stroke_impulse(ms_g, axis_factor=axis_factor) / v * 1000.0


def gyro_phase_error(v):
    """Ошибка фазы, рад: дрейф гироскопа + дрожание тайминга.  [выведено]

    Δθ = bias·t_возраст + (v/R)·t_jitter. При 0.5°/с и 0.5 мс это 0.6° на
    0.1 м/с и 1.5° на 1 м/с.
    """
    bias = math.radians(P.MS_GYRO_BIAS_DPS) * P.MS_GYRO_AGE_S
    return bias + (v / outer_r()) * P.MS_TIMING_JITTER_S


def phase_cost_mm_per_m(v, correction_mm=None):
    """Сколько теряется из-за ошибки фазы, мм/м.  [выведено]

    correction_mm — планируемая правка, мм/м (по умолчанию полный ход);
    ошибка направления ≈ correction·sin(Δθ).
    """
    corr = correction_mm_per_m(v) if correction_mm is None else correction_mm
    return corr * math.sin(gyro_phase_error(v))


def revolution_path_m():
    """Путь шара за один оборот: 2πR, м."""
    return 2.0 * math.pi * outer_r()


# ---------------------------------------------------------------------------
# Контракт битка: остаточный дисбаланс

def _accel_residual(d_mm):
    return accel_mps2(P.MS_M_G, d_mm, "perp")


def residual_limit_d_mm():
    """Максимальный остаточный вынос, при котором разгон ≤ 1% μ·g.  [выведено]"""
    limit = P.MS_RESID_ACCEL_FRAC * slip_ceiling()
    lo, hi = 0.0, P.MS_D_CLAIM_MM
    if _accel_residual(hi) <= limit:
        return hi
    for _ in range(80):
        mid = (lo + hi) / 2.0
        if _accel_residual(mid) < limit:
            lo = mid
        else:
            hi = mid
    return lo


def com_offset_mm(d_mm, ms_g=None):
    """Смещение центра масс сборки от центра шара, мм.  [выведено]"""
    ms_g = P.MS_M_G if ms_g is None else ms_g
    return d_mm * ms_g / P.BALL_M


def bob_mm_per_rev(d_mm, ms_g=None):
    """Размах вертикального биения ЦМ за оборот: 2·e, мм.  [выведено]"""
    return 2.0 * com_offset_mm(d_mm, ms_g)


def stuck_contract(d_mm=None):
    """Что будет, если груз застрял на d: разгон, доля μ·g, биение, радиус."""
    d = max_offset_mm() if d_mm is None else d_mm
    a = _accel_residual(d)
    out = {
        "d_mm": d,
        "accel": a,
        "slip_frac": a / slip_ceiling(),
        "com_mm": com_offset_mm(d),
        "bob_mm": bob_mm_per_rev(d),
    }
    for v in (0.1, 0.3, 1.0):
        out[f"turn_radius_{v}"] = v * v / a
    return out


# ---------------------------------------------------------------------------
# Энергия и батарея

def _kinematics_energy():
    kin = stroke_kinematics()
    d = max_offset_mm() / 1000.0
    force = kin["force_n"]
    friction = P.MS_FRICTION_FRAC * force * d
    ke = 0.5 * (P.MS_M_G / 1000.0) * kin["v_peak"] ** 2
    mech_leg = friction + ke
    mech_cycle = 2.0 * mech_leg
    return {
        "friction_j": friction,
        "ke_j": ke,
        "mech_leg_j": mech_leg,
        "mech_cycle_j": mech_cycle,
        "elec_cycle_j": mech_cycle / P.MS_DRIVE_ETA,
    }


def gravity_work_max_j():
    """Подъём груза на полный вынос при вертикальной оси хода: m_s·g·d."""
    return P.MS_M_G / 1000.0 * P.G * max_offset_mm() / 1000.0


def energy_per_correction_j():
    """Электрика полного хода туда-обратно + половина подъёма / КПД.  [выведено]"""
    e = _kinematics_energy()
    return e["elec_cycle_j"] + 0.5 * gravity_work_max_j() / P.MS_DRIVE_ETA


def return_time_s():
    """Время возврата груза в центр: то же плечо хода, что и уход."""
    return P.MS_STROKE_S


def return_energy_j():
    """Энергия обратного плеча с половиной подъёма.  [выведено]"""
    e = _kinematics_energy()
    return e["mech_leg_j"] / P.MS_DRIVE_ETA + 0.5 * gravity_work_max_j() / P.MS_DRIVE_ETA


def battery_j():
    """Энергия 1S 100 мА·ч, Дж.  [дано]"""
    return P.MS_BATT_V * P.MS_BATT_AH * 3600.0


def corrections_per_charge():
    return battery_j() / energy_per_correction_j()


def standby_hours():
    return battery_j() / (P.MS_STANDBY_MW / 1000.0) / 3600.0


def holding_torque_nm():
    """Момент удержания груза на рейке при вертикальной оси: m_s·g·r_шестр."""
    return P.MS_M_G / 1000.0 * P.G * P.MS_PINION_RADIUS_MM / 1000.0


def holding_current_a():
    """Ток удержания: доля stall-тока по доле stall-момента.  [выведено]"""
    return holding_torque_nm() / P.MS_STALL_TORQUE * P.MS_STALL_CURRENT


def holding_power_w():
    return holding_current_a() * P.MS_BATT_V


def holding_energy_j(t_s=None):
    t_s = P.MS_STROKE_S if t_s is None else t_s
    return holding_power_w() * t_s


# ---------------------------------------------------------------------------
# Сводка для отчёта

def summary():
    """Ключевые числа одной таблицей: (что, значение).  [выведено]"""
    r_m, h_m, dmax = moving_geometry()
    kin = stroke_kinematics()
    return [
        ("масса / диаметр", f"{P.BALL_M:.0f} г / {P.BALL_D:.2f} мм"),
        ("оболочка", f"Al {P.MS_WALL_MM:.1f} мм, {shell_mass()*1000:.1f} г"),
        ("I/(m·r²) в покое", f"{inertia_ratio(axis='iso'):.3f}"),
        ("I/(m·r²) при d_max", f"{inertia_ratio(d_mm=dmax, axis='perp'):.3f}"),
        ("ход груза d_max", f"{dmax:.1f} мм (заявлено {P.MS_D_CLAIM_MM:.0f})"),
        ("момент при d_max", f"{torque_nm()*1000:.2f} мН·м"),
        ("разгон при d_max", f"{accel_mps2():.2f} м/с² ({slip_fraction()*100:.0f}% μ·g)"),
        ("потолок сцепления", f"{slip_ceiling():.2f} м/с²"),
        ("время хода", f"{kin['t_s']*1000:.0f} мс, {kin['rpm']:.0f} об/мин"),
        ("импульс полного хода", f"{stroke_impulse()*1000:.0f} мм/с"),
        ("правка на 1 м/с", f"{correction_mm_per_m(1.0):.0f} мм/м (ось поперёк)"),
        ("одна ось, среднее", f"{correction_mm_per_m(1.0, axis_factor=axis_factor_single()):.0f} мм/м"),
        ("две оси, среднее", f"{correction_mm_per_m(1.0, axis_factor=axis_factor_two()):.0f} мм/м"),
        ("ошибка фазы на 1 м/с", f"{math.degrees(gyro_phase_error(1.0)):.1f}°"),
        ("энергия правки", f"{energy_per_correction_j()*1000:.0f} мДж"),
        ("правок на заряд", f"{corrections_per_charge():.0f}"),
        ("остаточный вынос", f"{residual_limit_d_mm():.2f} мм"),
    ]


if __name__ == "__main__":
    for k, v in summary():
        print(f"{k:28s} {v}")
