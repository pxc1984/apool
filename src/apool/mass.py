"""Вариант 4.1 (итерация 05): эксцентриковый груз на диске, ДВА артикула.

Модель параметризована артикулом (`params.BallSpec`): R и M — входы, а не
константы. Считаются оба шара:

* `pool57` — регулярный пул Ø57.15 / 170 г, одна ось, оболочка Al 4 мм;
* `pyr68`  — русский бильярд Ø68 / 281 г, ДВЕ оси, оболочка фенопласт 1.5 мм
  + Al 2.5 мм. Это основной артикул с итерации 05.

Что исправлено против итерации 04 (ревью it4)
---------------------------------------------
1. Баланс — 3D. У каждой детали есть (x, y, z); несбалансированный момент
   `U = Σ mᵢ·rᵢ` — вектор в трёх осях, а `e` — это `|U_ост| / M`, а не
   `допуск / M`. Подгонка шайбами — фиксированный вектор на азимуте; сдвинь
   любую деталь на 3 мм — `e` изменится (тест `test_e_moves_when_a_part_shifts`).
2. Направление тяги — не «любой азимут», а множество, зависящее от позы.
   Один диск: проекция круга выноса на горизонталь — эллипс с полуосями
   `a` и `a·|cos δ|`, где δ — наклон нормали диска от вертикали
   (`thrust_envelope`). При горизонтальной оси диска (δ=90°) это ЛИНИЯ:
   одна поперечная компонента, вдоль оси кату тяги нет. Круг — только при
   горизонтальном диске (δ=0). Две перпендикулярные оси дают две
   перпендикулярные линии, и любое направление достижимо (тест
   `test_two_axes_cover_plane_where_one_does_not`).
3. Мотор считается на шине 3.7 В: stall = V/R = 0.48 А, а не 0.78 А при 6 В.
   Переворот — с фазой торможения (остановка в цели), время больше, чем
   время пересечения угла.
4. Шар не «170 г навсегда»: бюджет, инерция, тяга, баланс — для обоих.

Единицы: мм/г на входе, СИ внутри. Метки [дано]/[выведено] — docs/design.md.
"""

import functools
import math

from . import geom
from . import params as P

# ---------------------------------------------------------------------------
# Артикул

def _spec(spec):
    return P.ACTIVE if spec is None else spec


def ball_specs():
    """Оба артикула для сравнения: (spec, ...)."""
    return (P.POOL57, P.PYR68)


def ball_mass_g(spec=None):
    """Номинальная масса шара, г.  [дано]"""
    return _spec(spec).M_g


def ball_d_mm(spec=None):
    return _spec(spec).D_mm


# ---------------------------------------------------------------------------
# Оболочка (слоистая) и полость

_RHO = {"Al": P.AL_RHO, "PHEN": P.PHEN_RHO}


def material_rho(mat):
    """Плотность материала слоя, кг/м3 — единственный источник для 3D-модели."""
    return _RHO[mat]


def layer_masses_g(spec=None):
    """Массы слоёв оболочки по порядку, г.  [выведено] из объёма и плотности."""
    s = _spec(spec)
    ro = s.D_mm / 2.0
    out = []
    for mat, t in s.layers:
        ri = ro - t
        out.append(_RHO[mat] * 4.0 / 3.0 * math.pi * (ro ** 3 - ri ** 3) * 1e-9 * 1000.0)
        ro = ri
    return tuple(out)


def outer_r(spec=None):
    return _spec(spec).D_mm / 2.0 / 1000.0


def layer_count(spec=None):
    return len(_spec(spec).layers)


def inner_r_mm(spec=None):
    """Радиус полости, мм: R минус суммарная толщина слоёв.  [выведено]"""
    s = _spec(spec)
    return s.D_mm / 2.0 - sum(t for _, t in s.layers)


def inner_r(spec=None):
    return inner_r_mm(spec) / 1000.0


def shell_mass_g(spec=None):
    """Масса слоистой оболочки, г: сумма слоёв.  [выведено]"""
    return math.fsum(layer_masses_g(spec))


def shell_mass(spec=None):
    return shell_mass_g(spec) / 1000.0


def shell_c(spec=None):
    """I/(m·R²) слоистой оболочки, средневзвешенное по слоям.  [выведено]"""
    s = _spec(spec)
    R = s.D_mm / 2.0
    mc = mt = 0.0
    ro = R
    for mat, t in s.layers:
        ri = ro - t
        m = _RHO[mat] * 4.0 / 3.0 * math.pi * (ro ** 3 - ri ** 3) * 1e-9 * 1000.0
        c = 0.4 * (ro ** 5 - ri ** 5) / (ro ** 3 - ri ** 3) / R ** 2
        mc += m * c
        mt += m
        ro = ri
    return mc / mt


def seam_g(spec=None):
    """Шов по экватору, г: масштаб R².  [дано] MS_SEAM_G для Ø57.15."""
    R = _spec(spec).D_mm / 2.0
    return P.MS_SEAM_G * (R / 28.575) ** 2


# ---------------------------------------------------------------------------
# Груз: сектор кольца r1..r2, дуга 2α, толщина выводится из массы на ось.

def load_phi_rad(spec=None):
    return math.radians(_spec(spec).load_angle_deg)


def load_r1_mm(spec=None):
    s = _spec(spec)
    return s.load_r1_frac * inner_r_mm(s)


def load_r2_mm(spec=None):
    s = _spec(spec)
    return s.load_r2_frac * inner_r_mm(s)


def load_area_mm2(spec=None):
    """Площадь сектора кольца: 0.5·φ·(r2²−r1²).  [выведено]"""
    phi = load_phi_rad(spec)
    return 0.5 * phi * (load_r2_mm(spec) ** 2 - load_r1_mm(spec) ** 2)


def load_mass_g(spec=None):
    """Масса груза на ось, г.  [дано] из спецификации артикула."""
    return _spec(spec).load_g


def load_t_mm(spec=None):
    """Толщина сектора по оси диска, мм, выведена из массы.  [выведено]"""
    return load_mass_g(spec) / (load_area_mm2(spec) * P.MS_MASS_RHO * 1e-6)


def load_cm_mm(spec=None):
    """Радиус ЦМ сектора кольца, мм.  [выведено]"""
    a = load_phi_rad(spec) / 2.0
    r1, r2 = load_r1_mm(spec), load_r2_mm(spec)
    return (2.0 * math.sin(a) / (3.0 * a)) * (r2 ** 3 - r1 ** 3) / (r2 ** 2 - r1 ** 2)


def load_envelope_mm(spec=None):
    """Габарит груза в сфере: sqrt(r2² + (t/2)²), мм.  [выведено]"""
    return math.hypot(load_r2_mm(spec), load_t_mm(spec) / 2.0)


def load_inertia(spec=None):
    """Моменты одного груза, кг·м²: (I оси диска, I качения, k² мм²).  [выведено]"""
    a = load_phi_rad(spec) / 2.0
    r1, r2 = load_r1_mm(spec), load_r2_mm(spec)
    m = load_mass_g(spec) / 1000.0
    iz_per_m = 0.5 * (r1 ** 2 + r2 ** 2)          # мм²
    iy_per_m = 0.25 * (r1 ** 2 + r2 ** 2) * (1.0 + math.sin(2 * a) / (2 * a))
    k2 = iy_per_m - load_cm_mm(spec) ** 2
    i_axis = m * iz_per_m * 1e-6
    i_roll = m * k2 * 1e-6
    return i_axis, i_roll, k2


def max_offset_mm(spec=None):
    """Вынос ЦМ груза, мм — постоянный.  [выведено]"""
    return load_cm_mm(spec)


# ---------------------------------------------------------------------------
# Бюджет масс: сверху вниз, кольцо и шайбы — вход.

def fixed_mass_g(spec=None):
    """Неподвижная начинка без грузов, кольца и шайб, г.  [дано]"""
    return math.fsum(p.m_g for p in _spec(spec).parts)


def ring_g(spec=None):
    """Кольцо Pb на экваторе, г — ВХОД (номинал + c≈0.400).  [дано]"""
    return _spec(spec).ring_g


# Зазор кольца к стенке полости и к грузу — норма модели, та же, что
# `layout(clearance_mm=0.25)` и `geom.check_layout`.  [дано]
RING_CLEARANCE_MM = 0.25
# Постель шва по экватору: полная высота полосы, которую занимает стык
# полусфер.  [дано] конструктивно; шов в бюджете (2.83 г) есть, а в геометрии
# его не было — поэтому кольцо стояло ровно на плоскости шва.
SEAM_BED_MM = 1.0


def ring_inner_r_mm(spec=None):
    """Внутренний радиус кольца: r2 груза + зазор, мм.  [выведено]

    Груз заметает полный аннуль r1..r2 при любом угле диска, поэтому кольцо
    (тело `stator`) не может подойти к r2 ближе зазора.
    """
    return load_r2_mm(spec) + RING_CLEARANCE_MM


def ring_outer_r_mm(spec=None):
    """Наружный радиус кольца НА ЭКВАТОРЕ: R_in − зазор, мм.  [выведено]"""
    return inner_r_mm(spec) - RING_CLEARANCE_MM


def ring_r_mm(spec=None):
    """Середина пояса кольца (плечо для I/(m·r²)), мм.  [выведено]

    Кольцо живёт в СВОБОДНОМ экваториальном поясе между наружным радиусом
    груза и стенкой полости. Итерация 05 ставила его на 0.86·R_in = 25.8 —
    ровно на кромку грузового аннуля, т.е. внутри заметаемого объёма груза
    (ревью it5, находка 3).
    """
    return 0.5 * (ring_inner_r_mm(spec) + ring_outer_r_mm(spec))


def ring_band_volume_mm3(spec=None, half_h_mm=None):
    """Объём сферического пояса кольца, мм³.  [выведено]

    Кольцо залито в сферическую полость: наружная поверхность — сфера радиуса
    `ring_outer_r_mm`, внутренняя — цилиндр `ring_inner_r_mm`. Прямой цилиндр
    той же массы упирался бы в стенку углом: у прямоугольного аннуля
    r 26.35..29.45 при полувысоте 5.18 угол даёт 29.902 при R_in = 30.00, то
    есть зазор 0.098 мм — меньше суммы допусков полости и кольца. Сферический
    пояс держит зазор 0.25 мм ПО ВСЕЙ поверхности по построению.

    Шов занимает |z| < SEAM_BED/2, поэтому пояс считается от s = SEAM_BED/2:

        V = 2π·[(R² − r²)·(h − s) − (h³ − s³)/3],  h ≥ s
    """
    s = _spec(spec)
    r_in = ring_inner_r_mm(s)
    R = ring_outer_r_mm(s)
    h = ring_half_height_mm(s) if half_h_mm is None else half_h_mm
    bed = SEAM_BED_MM / 2.0
    h_lim = math.sqrt(max(0.0, R * R - r_in * r_in))
    h = min(h, h_lim)
    if h <= bed:
        return 0.0
    return 2.0 * math.pi * ((R * R - r_in * r_in) * (h - bed)
                            - (h ** 3 - bed ** 3) / 3.0)


def ring_half_height_mm(spec=None):
    """Полувысота кольца из его массы, мм.  [выведено]

    Решается `ring_band_volume_mm3(h) = ring_g/ρ` делением пополам: объём
    монотонен по h. Прямоугольный аннуль давал 5.18 мм — это была ПОЛОВИНА
    высоты при полной 10.36 (ревью it7, находка 14); здесь то же самое число
    называется полувысотой и выводится из сферической геометрии.
    """
    s = _spec(spec)
    target = ring_g(s) * 1e6 / P.PB_RHO          # мм³
    r_in, R = ring_inner_r_mm(s), ring_outer_r_mm(s)
    lo, hi = SEAM_BED_MM / 2.0, math.sqrt(max(0.0, R * R - r_in * r_in))
    for _ in range(200):
        mid = 0.5 * (lo + hi)
        if ring_band_volume_mm3(s, mid) < target:
            lo = mid
        else:
            hi = mid
    return 0.5 * (lo + hi)


def ring_capacity_g(spec=None):
    """Сколько Pb влезает в пояс при зазоре 0.25 мм, г.  [выведено]

    Предел — не масса, а ГЕОМЕТРИЯ: пояс закрывается на полувысоте
    sqrt(R_out² − r_in²). Сравнение с `ring_g` и есть проверка «кольцо влезает»;
    она не тавтологична, потому что h_max не зависит от массы.
    """
    s = _spec(spec)
    r_in, R = ring_inner_r_mm(s), ring_outer_r_mm(s)
    h_max = math.sqrt(max(0.0, R * R - r_in * r_in))
    return ring_band_volume_mm3(s, h_max) * P.PB_RHO * 1e-6


def ring_clearance_mm(spec=None):
    """Минимальный зазор кольца к стенке полости, мм.  [выведено]

    У сферического пояса он постоянен и равен норме модели: наружная
    поверхность — сфера R_in − зазор.
    """
    return RING_CLEARANCE_MM


def ballast_r_mm(spec=None):
    """Прежнее имя радиуса кольца (совместимость)."""
    return ring_r_mm(spec)


def trim_g(spec=None):
    """Подгоночные шайбы, г — ВХОД.  [дано]"""
    return _spec(spec).trim_g


def ballast_g(spec=None):
    return ring_g(spec) + trim_g(spec)


def mass_budget(spec=None):
    """Спецификация: (номер, узел, масса г). Сумма — сверху вниз.  [выведено]"""
    s = _spec(spec)
    lay = " + ".join("%s %.1f" % (mat, t) for mat, t in s.layers)
    rows = [(1, "оболочка %s" % lay, shell_mass_g(s)),
            (2, "шов по экватору", seam_g(s))]
    n = 3
    for p in s.parts:
        rows.append((n, p.name, p.m_g))
        n += 1
    for i in range(s.axes):
        rows.append((n, "груз-сектор #%d %.0f г" % (i + 1, load_mass_g(s)), load_mass_g(s)))
        n += 1
    rows.append((n, "кольцо Pb на экваторе", ring_g(s)))
    if trim_g(s) > 0.0:
        rows.append((n + 1, "подгоночные шайбы Pb", trim_g(s)))
    return rows


def closure_error(spec=None):
    """Неувязка бюджета, г: сумма деталей минус номинал M.  [выведено]

    Не тождественный ноль: кольцо — константа, поэтому рост любого узла виден.
    """
    return sum(r[2] for r in mass_budget(spec)) - _spec(spec).M_g


def mass_slack_g(spec=None):
    return -closure_error(spec)


# ---------------------------------------------------------------------------
# Суммарный бюджет обоих артикулов (для сравнения и README)

def article_row(spec=None):
    """Строка сравнения артикулов: (подпись, M, D, ...).  [выведено]"""
    s = _spec(spec)
    t_flip, w_max, w_final, _ = flip_kinematics(s, P.MS_BATT_V, 180.0)
    return {
        "key": s.key,
        "label": s.label,
        "D": s.D_mm,
        "M": s.M_g,
        "shell_g": shell_mass_g(s),
        "shell_c": shell_c(s),
        "axes": s.axes,
        "load_g": load_mass_g(s),
        "offset_mm": max_offset_mm(s),
        "c": inertia_ratio(s, "roll"),
        "accel_axis": accel_axis_mps2(s),
        "accel_sum": accel_mps2(s),
        "slip_frac": accel_mps2(s) / slip_ceiling(),
        "flip_ms": t_flip * 1000.0,
        "e_mm": com_offset_mm(s),
        "v_min": v_min_mps(s),
        "ring_g": ring_g(s),
        "closure_g": closure_error(s),
        "density": density_g_cm3(s),
    }


def density_g_cm3(spec=None):
    """Плотность шара, г/см³: M / (4/3·π·R³).  [выведено]"""
    R_cm = _spec(spec).D_mm / 2.0 / 10.0
    return _spec(spec).M_g / (4.0 / 3.0 * math.pi * R_cm ** 3)


# ---------------------------------------------------------------------------
# Момент инерции: по узлам, с их радиусами, без подгоночного коэффициента.

def inertia_parts(spec=None):
    """(узел, масса кг, c = I/(m·R²)) по узлам.  [выведено]"""
    s = _spec(spec)
    R = s.D_mm / 2.0
    _, _, k2_load = load_inertia(s)
    parts = [("оболочка", shell_mass(s), shell_c(s)),
             ("шов", seam_g(s) / 1000.0, 2.0 / 3.0)]
    for p in s.parts:
        parts.append((p.name, p.m_g / 1000.0,
                      (math.hypot(p.x_mm, p.y_mm) ** 2 + p.k2_mm2) / R ** 2))
    for i in range(s.axes):
        parts.append(("груз-сектор #%d" % (i + 1), load_mass_g(s) / 1000.0,
                      (load_cm_mm(s) ** 2 + k2_load) / R ** 2))
    parts.append(("кольцо Pb", ring_g(s) / 1000.0, (ring_r_mm(s) / R) ** 2))
    if trim_g(s) > 0.0:
        parts.append(("подгоночные шайбы", trim_g(s) / 1000.0, (ring_r_mm(s) / R) ** 2))
    return parts


def inertia_ratio(spec=None, axis="iso"):
    """I/(M·R²) по узлам.  [выведено] — не подгоняется под 0.400."""
    s = _spec(spec)
    total = math.fsum(m for _, m, _ in inertia_parts(s))
    weighted = math.fsum(m * c for _, m, c in inertia_parts(s))
    if abs(total * 1000.0 - s.M_g) > 0.5:
        raise ValueError("инерция по сборке %.2f г ≠ номинал %.1f г"
                         % (total * 1000.0, s.M_g))
    return weighted / total


# ---------------------------------------------------------------------------
# Момент, ускорение, потолок сцепления

def torque_nm(spec=None, theta_deg=90.0):
    """Момент ОДНОГО груза: m_s·g·d·sin θ, Н·м.  [выведено]"""
    return (load_mass_g(spec) / 1000.0 * P.G * max_offset_mm(spec) / 1000.0
            * math.sin(math.radians(theta_deg)))


def accel_axis_mps2(spec=None, theta_deg=90.0):
    """Ускорение от одной оси: τ/(M·R·(1+c)), м/с².  [выведено]"""
    s = _spec(spec)
    m = s.M_g / 1000.0
    r = outer_r(s)
    i = inertia_ratio(s, "roll") * m * r ** 2
    return torque_nm(s, theta_deg) * r / (i + m * r ** 2)


def accel_mps2(spec=None, theta_deg=90.0, mode=None):
    """Максимальное ускорение сборки, м/с².

    Одна ось — как есть. Две оси: `ortho` (грузы под 90°, тяга в любом
    направлении без поворота рамы, √2×) или `aligned` (соосно, 2×).
    [выведено]
    """
    s = _spec(spec)
    a = accel_axis_mps2(s, theta_deg)
    if s.axes == 1:
        return a
    mode = "ortho" if mode is None else mode
    return a * (2.0 if mode == "aligned" else math.sqrt(2.0))


def slip_ceiling():
    """Потолок ускорения по сцеплению: μ·g.  [выведено]"""
    return P.MU_CLOTH * P.G


def slip_fraction(spec=None, theta_deg=90.0):
    return accel_mps2(spec, theta_deg) / slip_ceiling()


def curvature_m(spec=None, a=None, v=1.0):
    """Радиус кривизны при постоянной тяге: v²/a, м.  [выведено]"""
    a = accel_mps2(spec) if a is None else a
    return v * v / a


def correction_mm_per_m(spec=None, v=1.0, a=None):
    """Нетто-смещение за метр пути: 500·a/v², мм/м.  [выведено]"""
    if v <= 0.0:
        raise ValueError("скорость должна быть положительной")
    a = accel_mps2(spec) if a is None else a
    return 500.0 * a / (v * v)


def azimuth_fraction_rack(angle_deg):
    """Доля тяги рейки: |cos φ|, φ — угол оси рейки с осью кату.  [выведено]"""
    return abs(math.cos(math.radians(angle_deg)))


# ---------------------------------------------------------------------------
# МНОЖЕСТВО НАПРАВЛЕНИЙ ТЯГИ (исправление it4-3)
#
# Вынос груза — круг радиуса d в плоскости диска. Тяга направлена вдоль
# ГОРИЗОНТАЛЬНОЙ проекции выноса. Если нормаль диска отклонена от вертикали
# на δ, проекция круга на горизонталь — эллипс с полуосями d и d·|cos δ|,
# повёрнутый на азимут плоскости. Значит:
#   δ=0   (диск горизонтален, ось вертикальна) — круг: все направления, |a| = a;
#   δ=90  (ось диска горизонтальна, диск вертикален) — ЛИНИЯ: поперёк оси,
#          вдоль оси кату тяги нет;
#   0<δ<90 — эллипс, минимум a·|cos δ|, максимум a.

# δ — СВОБОДНЫЙ параметр позы, а не свойство сборки: ни одна функция не
# связывает наклон диска с катом или с позой шара. Прежняя `_delta()` была
# заглушкой (`load_angle_deg * 0.0`), из-за которой читатель думал, что поза
# где-то считается (ревью it7, находка 11). Удалена.

def thrust_envelope(spec=None, delta_deg=90.0):
    """Полуоси эллипса тяги ОДНОЙ оси: (a_max, a_min), м/с².  [выведено]

    delta_deg — наклон нормали диска от вертикали: 0 — диск горизонтален,
    90 — ось диска горизонтальна (заявленная поза), 180 — как 0.
    """
    a = accel_axis_mps2(spec)
    c = abs(math.cos(math.radians(delta_deg)))
    if c < 1e-12:
        c = 0.0
    return a * c, a


# Увод при трубе ВДОЛЬ оси качения — 202.91 мм на 0.75 м пути (sim/results.md,
# «Почему труба именно вдоль оси качения»).  [дано]
SIM_ALONG_AXIS_MM = 202.91


def dead_zone_deg(spec=None):
    """Полуширина мёртвой зоны вокруг поперечного направления, °.  [выведено]

    Тяга поперёк оси падает как |cos α|, где α — угол трубы с осью качения.
    Нужно `b_треб` из `SIM_ALONG_AXIS_MM`, то есть |cos α| ≥ b/202.91; при
    b = 40.8 это 0.201, α ≤ 78.4°, и мёртвая зона — ±11.6° вокруг
    перпендикуляра. Угол ИНВАРИАНТЕН к кату (шар крутится вокруг самой трубы) и
    к рысканию (труба и ось поворачиваются вместе), поэтому довернуть его нечем:
    ни фаза груза, ни мотор его не меняют (ревью it7, находка 1).
    """
    ratio = min(1.0, far_offset_mm(spec) / SIM_ALONG_AXIS_MM)
    return 90.0 - math.degrees(math.acos(ratio))


def pose_coverage(spec=None):
    """Доля ориентаций трубы, где поперечной тяги хватает, 0..1.  [выведено]

    Одна ось отказывает не «в одном направлении», а в полосе ±`dead_zone_deg`
    вокруг перпендикуляра: 2·11.6° = 23.2° из 180°, то есть 12.9% поз.
    """
    return 1.0 - 2.0 * dead_zone_deg(spec) / 180.0


def thrust_vector(spec=None, load_angle_deg=0.0, delta_deg=90.0, plane_az_deg=0.0):
    """Вектор тяги одной оси, м/с², в земной (горизонтальной) плоскости.

    load_angle_deg — угол груза в плоскости диска (0 — вдоль оси наклона
    плоскости), delta_deg — наклон нормали от вертикали, plane_az_deg —
    азимут плоскости. [выведено]
    """
    a = accel_axis_mps2(spec)
    c = abs(math.cos(math.radians(delta_deg)))
    t = math.radians(load_angle_deg)
    x = a * math.cos(t) * c
    y = a * math.sin(t)
    wa = math.radians(plane_az_deg)
    return (x * math.cos(wa) - y * math.sin(wa),
            x * math.sin(wa) + y * math.cos(wa))


def min_accel_any_direction(spec=None, delta_deg=90.0):
    """Худшее достижимое ускорение по ЛЮБОМУ направлению, м/с².  [выведено]

    Одна ось — минорная полуось эллипса a·|cos δ| (0 в линии). Две
    перпендикулярные оси — две перпендикулярные линии/эллипса; худшее
    направление диагональное, минимум a·sqrt((1+cos²δ)/2) > 0.
    """
    s = _spec(spec)
    a = accel_axis_mps2(s)
    c = abs(math.cos(math.radians(delta_deg)))
    if c < 1e-12:
        c = 0.0
    if s.axes == 1:
        return a * c
    return a * math.sqrt((1.0 + c * c) / 2.0)


def two_axes_cover_plane(spec=None, delta_deg=90.0):
    """True, если артикул достаёт до любого направления даже в линии.  [выведено]"""
    return _spec(spec).axes >= 2 and min_accel_any_direction(spec, delta_deg) > 0.0


# ---------------------------------------------------------------------------
# Мотор: одна паспортная строка, остальное выводится; stall — при шине.

def motor_k():
    """K = K_e = K_t, Н·м/А.  [выведено] из паспортной строки (6 В)."""
    v_r = P.MS_MOTOR_V_RATED
    w0 = P.MS_MOTOR_RPM_RATED * 2.0 * math.pi / 60.0
    tau_s = P.MS_MOTOR_STALL_NM
    i0 = P.MS_MOTOR_IDLE_A
    i_s = (tau_s * w0 / v_r) + i0
    return tau_s / i_s


def motor_r_ohm():
    """Сопротивление обмотки: R = V_r / I_s.  [выведено]"""
    i_s = P.MS_MOTOR_STALL_NM / motor_k()
    return P.MS_MOTOR_V_RATED / i_s


def motor_stall_current_a(v_bus=None):
    """Ток stall при шине v_bus: V/R. На 3.7 В — 0.48 А, не 0.78.  [выведено]

    Итерация 04 отдавала τ_s/K = 0.78 А — это ток при 6 В паспорта, а не при
    батарее 1S.
    """
    v_bus = P.MS_BATT_V if v_bus is None else v_bus
    return v_bus / motor_r_ohm()


def motor_omega0(v_bus):
    """Холостая скорость на шине v_bus, рад/с: (V − I_0·R)/K.  [выведено]"""
    return (v_bus - P.MS_MOTOR_IDLE_A * motor_r_ohm()) / motor_k()


def motor_rpm(v_bus):
    return motor_omega0(v_bus) * 60.0 / (2.0 * math.pi)


def motor_current_a(v_bus, omega):
    """Ток в рабочей точке: (V − K·ω)/R, не меньше нуля.  [выведено]"""
    return max(0.0, (v_bus - motor_k() * omega) / motor_r_ohm())


def motor_torque_nm(v_bus, omega):
    """Момент на валу: K·(I − I_0).  [выведено]"""
    return motor_k() * (motor_current_a(v_bus, omega) - P.MS_MOTOR_IDLE_A)


def required_rpm(flip_s=None):
    """Обороты вала, чтобы перевернуть вынос на 180° за flip_s.  [выведено]"""
    flip_s = P.MS_FLIP_S if flip_s is None else flip_s
    return 0.5 / flip_s * 60.0


def flip_inertia(spec=None):
    """Инерция груза с носителем вокруг оси диска, кг·м².  [выведено]

    Носитель берётся из сборки АРТИКУЛА (`s.parts`), а не из глобальной
    `P.MS_PARTS` (сборка пула): иначе правка `PYR68.parts` не меняет время
    переворота (ревью it5, находка 11).
    """
    s = _spec(spec)
    i_axis, _, _ = load_inertia(s)
    j_carrier = 0.0
    for p in s.parts:
        if "диск" in p.name:
            j_carrier = p.m_g / 1000.0 * (p.k2_mm2 + load_r2_mm(s) ** 2) / 1e6
    return i_axis + j_carrier


def flip_profile(spec=None, v_bus=None, angle_deg=180.0, braking=True, dt=2e-5):
    """Интегрирование переворота с записью траектории (для теста и графика).

    Возвращает dict: t, w_max, w_fin, e, th_fin (рад), samples [(t, th°, ω)].
    `th_fin` — где вынос реально остановился: если больше цели, это перелёт.
    """
    s = _spec(spec)
    v_bus = P.MS_BATT_V if v_bus is None else v_bus
    j = flip_inertia(s)
    tau_g = load_mass_g(s) / 1000.0 * P.G * max_offset_mm(s) / 1000.0
    max_steps = 400000
    th_target = math.radians(angle_deg)
    th = w = t = e = 0.0
    w_max = 0.0
    tau_brake = motor_k() * (v_bus / motor_r_ohm())     # реверс: тормоз ≈ K·V/R
    samples = []
    for i in range(max_steps):
        grav = tau_g * math.sin(th)
        if braking and w > 0.0:
            # тормозной путь с учётом того, что гравитация ПОМОГАЕТ тормозить
            tau_stop = tau_brake + grav
            brake_dist = w * w * j / (2.0 * max(1e-9, tau_stop))
            net = -tau_stop if th_target - th <= brake_dist else motor_torque_nm(v_bus, w) - grav
        elif w <= 0.0 and th < th_target:
            net = motor_torque_nm(v_bus, w) - grav           # доводка: мотор снова тянет
        elif w <= 0.0:
            break                                            # стоим в цели
        else:
            net = motor_torque_nm(v_bus, w) - grav
        w = max(0.0, w + net / j * dt)
        w_max = max(w_max, w)
        th += w * dt
        e += v_bus * motor_current_a(v_bus, w) * dt
        t += dt
        if i % 25 == 0:
            samples.append((t, math.degrees(th), w))
        if not braking and th >= th_target:
            break
    samples.append((t, math.degrees(th), w))
    return {"t": t, "w_max": w_max, "w_fin": w, "e": e,
            "th_fin": math.degrees(th), "samples": samples}


def flip_kinematics(spec=None, v_bus=None, angle_deg=180.0, steps=None, braking=True):
    """Поворот выноса на angle_deg С ОСТАНОВКОЙ в цели.

    Возвращает (t, ω_max, ω_конечная, E): `ω_конечная` — скорость на цели, и
    именно она доказывает остановку (ревью it5, находка 9: раньше возвращался
    ω_max, и «остановка» не проверялась). [выведено]
    """
    r = flip_profile(spec, v_bus, angle_deg, braking)
    return r["t"], r["w_max"], r["w_fin"], r["e"]


def flip_time_s(spec=None, v_bus=None):
    return flip_kinematics(spec, v_bus, 180.0)[0]


def flip_gate_ms():
    """Гейт плана: переворот 180° не дольше этого, мс.  [дано]"""
    return 120.0


def hold_current_a(spec=None, v_roll=0.0):
    """Ток, чтобы вынос в плоскости кату не ушёл вниз, А.  [выведено]"""
    omega = v_roll / outer_r(spec)
    return motor_current_a(P.MS_BATT_V, omega)


def hold_limit_mps(spec=None):
    """Скорость, выше которой момента не хватает держать вынос.  [выведено]"""
    s = _spec(spec)
    tau_needed = load_mass_g(s) / 1000.0 * P.G * max_offset_mm(s) / 1000.0
    k, r = motor_k(), motor_r_ohm()
    omega = (P.MS_BATT_V - r * (tau_needed / k + P.MS_MOTOR_IDLE_A)) / k
    return max(0.0, omega) * outer_r(s)


# ---------------------------------------------------------------------------
# Статический баланс 3D и минимальная скорость

def pendulum_omega_rad_s(spec=None):
    """Частота груза как маятника на оси, рад/с.  [выведено]"""
    m_kg = load_mass_g(spec) / 1000.0
    d_m = max_offset_mm(spec) / 1000.0
    j = load_inertia(spec)[1] + m_kg * d_m * d_m
    return math.sqrt(m_kg * P.G * d_m / j)


def hang_free_speed_mps(spec=None):
    """Скорость ката, выше которой груз не висит сам, м/с.  [выведено]"""
    return outer_r(spec) * pendulum_omega_rad_s(spec)


def unbalance_vector_gmm(spec=None):
    """Вектор несбалансированного момента деталей, г·мм (3D).  [выведено]

    Возвращает (Ux, Uy, Uz) = Σ mᵢ·(xᵢ,yᵢ,zᵢ) по всем деталям. Кольцо
    симметрично (его ЦМ на оси) и в сумму не входит.
    """
    s = _spec(spec)
    ux = math.fsum(p.m_g * p.x_mm for p in s.parts)
    uy = math.fsum(p.m_g * p.y_mm for p in s.parts)
    uz = math.fsum(p.m_g * p.z_mm for p in s.parts)
    return ux, uy, uz


def unbalance_gmm(spec=None):
    """|U| деталей до подгонки, г·мм.  [выведено]"""
    return math.sqrt(sum(c * c for c in unbalance_vector_gmm(spec)))


def unbalance_azimuth_deg(spec=None):
    """Азимут, противоположный in-plane моменту, °.  [выведено]"""
    ux, uy, _ = unbalance_vector_gmm(spec)
    return math.degrees(math.atan2(-uy, -ux)) % 360.0


def trim_vector_gmm(spec=None):
    """Вектор подгоночных шайб, г·мм (в плоскости диска, z=0).  [выведено]"""
    s = _spec(spec)
    if trim_g(s) <= 0.0:
        return 0.0, 0.0, 0.0
    r = ballast_r_mm(s)
    az = math.radians(s.trim_az_deg)
    m = trim_g(s)
    return m * r * math.cos(az), m * r * math.sin(az), 0.0


def residual_unbalance_vector_gmm(spec=None):
    """Остаточный вектор несбалансированного момента после шайб, г·мм."""
    u = unbalance_vector_gmm(spec)
    t = trim_vector_gmm(spec)
    return u[0] + t[0], u[1] + t[1], u[2] + t[2]


def residual_unbalance_gmm(spec=None):
    """|U_ост| после подгонки, г·мм — настоящая величина, а не допуск.  [выведено]"""
    return math.sqrt(sum(c * c for c in residual_unbalance_vector_gmm(spec)))


def com_offset_mm(spec=None):
    """Остаточное смещение ЦМ сборки, мм: |U_ост|/M.  [выведено]

    Это НЕ `допуск/M`. Зависит от того, где стоят детали: сдвинь любую —
    изменится (см. `test_e_moves_when_a_part_shifts`).
    """
    return residual_unbalance_gmm(spec) / _spec(spec).M_g


def trim_mass_g(spec=None):
    """Масса шайб, нужная чтобы погасить in-plane момент, г.  [выведено]"""
    ux, uy, _ = unbalance_vector_gmm(spec)
    return math.hypot(ux, uy) / ballast_r_mm(spec)


def barrier_j(spec=None):
    """Барьер тяжёлой стороны: M·g·2e, Дж.  [выведено]"""
    return _spec(spec).M_g / 1000.0 * P.G * 2.0 * com_offset_mm(spec) / 1000.0


def v_min_mps(spec=None):
    """v_min = sqrt(4·g·e/(1+c)), м/с.  [выведено]"""
    return math.sqrt(2.0 * barrier_j(spec)
                     / (_spec(spec).M_g / 1000.0 * (1.0 + inertia_ratio(spec, "roll"))))


def v_min_for_e_mm(e_mm, spec=None):
    """То же для произвольного e — для кривой на листе.  [выведено]"""
    return math.sqrt(4.0 * P.G * e_mm / 1000.0 / (1.0 + inertia_ratio(spec, "roll")))


def balance_sensitivity_mm(part="load", dr_mm=0.1, spec=None):
    """Прирост e при радиальной ошибке посадки детали на `dr_mm`, мм.  [выведено]

    Деталь массы m, сдвинутая на dr от номинала, добавляет к |U| момент m·dr,
    то есть к e — m·dr/M. Знак не важен: ошибки складываются в худшем случае.
    `part` — "load" (груз 65 г) или "ring" (кольцо 63.8 г).
    """
    s = _spec(spec)
    m = load_mass_g(s) if part == "load" else ring_g(s)
    return m * dr_mm / s.M_g


def com_offset_range_mm(spec=None, dr_mm=0.1):
    """e как диапазон: (номинал идеальной посадки, худший случай), мм.  [выведено]

    `e = 0.030 мм` — остаток при ТОЧНОЙ установке деталей. Ошибка посадки груза
    всего 0.1 мм даёт +0.023 мм, кольца 0.1 мм — ещё +0.023 мм, то есть
    номинал удваивается с половиной. Вычетного трима нет (`trim_g = 0`), и
    распространения ошибок в модели не было ни в одной функции (ревью it7,
    находка 7).
    """
    e0 = com_offset_mm(spec)
    de = (balance_sensitivity_mm("load", dr_mm, spec)
          + balance_sensitivity_mm("ring", dr_mm, spec))
    return (e0, e0 + de)


def v_min_range_mps(spec=None, dr_mm=0.1):
    """v_min как диапазон: (номинал, худший случай при ошибках dr_mm), м/с.  [выведено]

    v_min ∝ sqrt(e), поэтому ошибка посадки 0.1 мм даёт 0.029 → 0.045 м/с, а не
    0.075: линейное масштабирование v_min по e завышает результат в sqrt(2.5)
    раза. Красная линия e = 0.2 мм соответствует 0.074 м/с.
    """
    e0, e1 = com_offset_range_mm(spec, dr_mm)
    return (v_min_for_e_mm(e0, spec), v_min_for_e_mm(e1, spec))


# ---------------------------------------------------------------------------
# e С ГРУЗОМ: три состояния выноса и «груз застрял» (ревью it5, находка 2)
#
# e деталей — это НЕ e сборки. Груз m на плече d даёт собственный момент
# m·d; при полном выносе он у пула в 13 раз больше остатка деталей, у Ø68 —
# в 46 раз. Порог ката считается по СУММЕ, а не по остатку неподвижных деталей.

def com_offset_with_load_mm(spec=None, standoff_mm=None):
    """e сборки при выносе груза `standoff_mm`, мм.  [выведено]

    Вынос — расстояние ЦМ груза от центра шара. Плечо m·d складывается с
    остатком деталей векторно: в худшем случае (груз в плоскости остатка)
    это модуль суммы.
    """
    s = _spec(spec)
    d = max_offset_mm(s) if standoff_mm is None else standoff_mm
    n = s.axes
    u_parts = residual_unbalance_gmm(s)              # г·мм, остаток деталей
    u_load = n * load_mass_g(s) * d                  # г·мм, плечо грузов
    return math.hypot(u_parts, u_load) / s.M_g


def com_offset_states(spec=None):
    """Достижимые состояния плеча конкретного груза: [(подпись, e, v_min)].

    `load_motion="radial"` означает ползун, способный пройти от центра до
    `max_offset_mm`: выдаются центр, половина хода и полный ход. Для кольца,
    сектора на диске без радиального хода и шарнирной массы (`fixed`) плечо
    всегда равно `max_offset_mm`, независимо от угла или питания; недостижимое
    состояние «груз в центре» не создаётся. «Застрял» указывает тот же вынос,
    который останется при отказе привода.
    """
    s = _spec(spec)
    d = max_offset_mm(s)
    if s.load_motion == "radial":
        distances = (("груз втянут к центру", 0.0),
                     ("половина радиального хода", d / 2.0),
                     ("полный радиальный ход", d),
                     ("застрял на полном ходе", d))
    elif s.load_motion == "fixed":
        distances = (("фиксированное плечо", d),
                     ("застрял на фиксированном плече", d))
    else:
        raise ValueError("неизвестная степень свободы груза: %r" % s.load_motion)
    return [(label,
             (e := com_offset_with_load_mm(s, distance)),
             v_min_for_e_mm(e, s))
            for label, distance in distances]


def v_min_states(spec=None):
    """Кортеж e для достижимых состояний из `com_offset_states`."""
    return tuple(row[1] for row in com_offset_states(spec))


# ---------------------------------------------------------------------------
# ГЕОМЕТРИЯ СБОРКИ: габариты и пересечения (ревью it5, находка 1)
#
# Бюджет масс сходился при деталях, которые физически стоят друг в друге.
# Здесь сборка описывается габаритами, и пересечение РАЗНЫХ тел (два диска,
# статор и вращающийся диск) считается объёмом.

_ROT_PARTS = {
    # имя детали -> (номер оси, ось вращения)
    "диск-носитель Al 1.0 мм": (1, "z"),
    "диск #1 Al 1.0 мм": (1, "z"),
    "ось и 2 подшипника MR63": (1, "z"),
    "ось #1 и подшипники": (1, "z"),
    "диск #2 Al 1.0 мм": (2, "x"),
    "ось #2 и подшипники": (2, "x"),
}


def shapes(spec=None):
    """Габариты сборки артикула: tuple[geom.Prism].  [выведено]

    Вращающиеся детали задаются ГАБАРИТОМ ЗАМЕТАНИЯ: груз обязан пройти 180°,
    диск — полный оборот, поэтому у груза кольцо полное (сектор 176.6° + 180°
    = 356.6°), у носителя — полный диск. Масса сверяется долей заполнения.
    """
    s = _spec(spec)
    t = load_t_mm(s)
    r1, r2 = load_r1_mm(s), load_r2_mm(s)
    out = []
    for i in range(s.axes):
        axis = "z" if i == 0 else "x"
        body = "rot%d" % (i + 1)
        # заметание 180° превращает сектор в ПОЛНОЕ кольцо той же толщины:
        # объём габарита вдвое больше самой детали, и масса в нём — двойная
        out.append(geom.Prism("груз-сектор #%d (заметание)" % (i + 1), body, axis,
                              -t / 2.0, t / 2.0, "annulus", r1=r1, r2=r2,
                              fill=1.0, m_g=2.0 * load_mass_g(s), rho=P.MS_MASS_RHO))
    for p in s.parts:
        if p.name in _ROT_PARTS:
            num, axis = _ROT_PARTS[p.name]
            body = "rot%d" % num
            if "диск" in p.name:
                # Носитель — сплошной круг толщиной 1 мм; его габарит заметания
                # совпадает с кругом, а не является половинным сектором.
                # Габарит — ПОЛНЫЙ диск 1 мм: 5.65 г у Ø68 и 3.77 г у Ø57.15.
                # Деталь 3.0 г — это 53% и 80% габарита (облегчающие окна), и
                # сверка массы идёт по 1.02 от полного диска, а не от «полдиска»
                # fill=0.5, из-за которого 3.0 г выглядели перевесом 6.3%
                # (ревью it7, находка 4).
                out.append(geom.Prism("диск #%d (заметание)" % num, body, axis,
                                      -0.5, 0.5, "annulus", r1=0.0, r2=r2,
                                      fill=1.0, m_g=p.m_g, rho=P.AL_RHO,
                                      src=p.name))
            else:
                out.append(geom.Prism("ось #%d" % num, body, axis,
                                      -inner_r_mm(s) + 1.5, 3.0,
                                      "annulus", r1=0.0, r2=3.0, fill=0.42,
                                      m_g=p.m_g, rho=P.TUBE_RHO, src=p.name,
                                      slack=1.15))
            continue
        desc = (P.SHAPE_OVERRIDES.get(s.key, {}).get(p.name)
                or P.PART_SHAPES.get(p.name))
        if desc is None:
            raise KeyError("у детали %r нет габарита в P.PART_SHAPES" % p.name)
        body, axis, lo, hi, section, fill, rho = desc
        # Детали из PART_SHAPES — [дано]: масса из паспорта, габарит оценочный,
        # поэтому сверка массы идёт с допуском 1.15. Детали, чья масса ВЫВЕДЕНА
        # из геометрии (диск, груз, кольцо), проверяются по 1.02.
        if section[0] == "rect":
            out.append(geom.Prism(p.name, body, axis, lo, hi, "rect",
                                  a0=section[1], a1=section[2],
                                  b0=section[3], b1=section[4],
                                  fill=fill, m_g=p.m_g, rho=rho, src=p.name,
                                  slack=1.15))
        else:
            out.append(geom.Prism(p.name, body, axis, lo, hi, "annulus",
                                  r1=section[1], r2=section[2],
                                  fill=fill, m_g=p.m_g, rho=rho, src=p.name,
                                  slack=1.15))
    # кольцо балласта: сферический пояс между r2 груза и стенкой полости,
    # зазор 0.25 мм с ОБЕИХ сторон по норме модели. Шов 1 мм вычтен, поэтому
    # кольцо не стоит на плоскости z=0, а начинается на ±0.5 мм от неё.
    ring_h = ring_half_height_mm(s)
    bed = SEAM_BED_MM / 2.0
    for lo, hi, tag in ((-ring_h, -bed, "низ"), (bed, ring_h, "верх")):
        out.append(geom.Prism("кольцо Pb (%s)" % tag, "stator", "z", lo, hi,
                              "band", r1=ring_inner_r_mm(s),
                              r2=ring_outer_r_mm(s), fill=1.0,
                              m_g=ring_g(s) / 2.0, rho=P.PB_RHO))
    if trim_g(s) > 0.0:
        # шайбы — узкая дуга на том же поясе, прижатая к кольцу снаружи по оси.
        # Азимут (главное для баланса) в габарит не входит: для ВЛЕЗАНИЯ шайбы
        # важны радиус и толщина, поэтому моделируется полное кольцо той же массы.
        vol = trim_g(s) * 1e6 / P.PB_RHO
        area = math.pi * (ring_outer_r_mm(s) ** 2 - ring_inner_r_mm(s) ** 2)
        z0 = ring_h + 0.6
        h = vol / area
        out.append(geom.Prism("подгоночные шайбы", "stator", "z", z0, z0 + h,
                              "annulus", r1=ring_inner_r_mm(s),
                              r2=ring_outer_r_mm(s),
                              fill=1.0, m_g=trim_g(s), rho=P.PB_RHO))
    return tuple(out)


def mates(spec=None):
    """Объявленные посадки: пары габаритов, которым стоять друг в друге можно."""
    s = _spec(spec)
    out = []
    for i in range(s.axes):
        num = i + 1
        out.append(("груз-сектор #%d (заметание)" % num, "диск #%d (заметание)" % num))
        out.append(("ось #%d" % num, "диск #%d (заметание)" % num))
        out.append(("ось #%d" % num, "мотор N20" if s.axes == 1 else "мотор #%d N20" % num))
    return tuple(out)


def layout(spec=None, clearance_mm=0.25):
    """Проверка компоновки артикула: пересечения разных тел, габарит, массы."""
    return geom.check_layout(shapes(spec), inner_r_mm(spec), mates(spec),
                             mass_slack=1.02, clearance=clearance_mm)


def layout_ok(spec=None, clearance_mm=0.25):
    """True, если сборка собирается (для теста и отчёта)."""
    return layout(spec, clearance_mm).assembles


# ---------------------------------------------------------------------------
# ГЕОМЕТРИЯ ПОПРАВКИ И ПРЕДЕЛ СКОРОСТИ — одно место
#
# Геометрия удара в дальний угол: линия центров AIM_DIR = (4/5, 3/5), путь
# битка L/3, требуемый вынос b = 2R·y(e=0) = 2R·(3/5). Рот угловой лузы — круг радиуса a;
# линия центров, проходящая в a от центра рта, даёт |3u.x − 4u.y| ≤ 12a/L = c.
# Из x²+y²=1 и 3x−4y=e следует y = (−4e + 3√(25−e²))/25, значит полоса
# b = 2R·y при |e| ≤ c; границы округляются наружу до 0.01 мм.
# Всё это арифметика модели, а не константы из внешнего доказательства.

def path_to_contact_m(spec=None):
    """Путь битка до точки контакта s = L/3, м.  [выведено]"""
    return _spec(spec).table_L_mm / 3.0 / 1000.0


# Линия центров удара в дальний угол — 3-4-5: направление (4/5, 3/5) [дано] из
# геометрии удара (биток на линии центра, шар у дальнего угла). Оно же задаёт
# полосу |3x − 4y| ≤ 12a/L, из которой выходят И требуемый вынос b, И границы
# допуска: b = 2R·y(e=0), допуск = 2R·y(±c). Прежде b было вписано руками
# (`1.2 * D/2`), и тест повторял ту же 1.2 — утверждение, а не вывод
# (ревью it7, находка 9).
AIM_DIR = (4.0 / 5.0, 3.0 / 5.0)


def far_offset_mm(spec=None):
    """Требуемый вынос в дальний угол b = 2R·y при e = 0, мм.  [выведено]

    y берётся из той же полосы |3x − 4y| ≤ 12a/L, что и допуск: при e = 0
    y = 3/5, то есть b = 2R·(3/5) = 6R/5 = 40.80 мм у Ø68. Число 6/5 —
    СЛЕДСТВИЕ формулы, а не вход; вход — направление `AIM_DIR`.
    """
    return _offset_from_e(0.0, _spec(spec).D_mm / 2.0)


def _offset_from_e(e, r_mm):
    """Вынос b = 2R·y при 3x−4y = e, x²+y²=1 (положительная ветвь).  [выведено]"""
    y = (-4.0 * e + 3.0 * math.sqrt(25.0 - e * e)) / 25.0
    return 2.0 * r_mm * y


def offset_tolerance_mm(spec=None, strict_window=False):
    """Полоса допуска выноса по рту угловой лузы, мм.  [выведено]

    Рот как круг радиуса a = рот/2; строгая модель «шар в створе» берёт
    a = рот/2 − R. Границы округляются наружу до 0.01 мм.
    """
    s = _spec(spec)
    a_mm = s.corner_mouth_mm / 2.0 - (s.D_mm / 2.0 if strict_window else 0.0)
    c = 12.0 * a_mm / s.table_L_mm
    r_mm = s.D_mm / 2.0
    lo = _offset_from_e(c, r_mm)
    hi = _offset_from_e(-c, r_mm)
    return (math.floor(lo * 100.0) / 100.0, math.ceil(hi * 100.0) / 100.0)


def speed_limit_geometry(spec=None):
    """(s пути до цели, b_треб) для артикула: L/3 и 2R·y(e=0).  [выведено]"""
    return path_to_contact_m(spec), far_offset_mm(spec)


# Отношение «симуляция / закон 1/v²» при v ≥ 2 м/с: sim/results.md, таблица C
# (2.0 м/с: 99.9/149.4 = 0.668; 2.5 м/с: 63.0/95.6 = 0.659).  [дано]
# Закон 1/v² считает увод при постоянном выносе d на всём подходе; в симуляции
# d_эфф падает (таблица B: 14.9 мм при v=2.0), окно ограничено 0.6 м, а рама
# поворачивается вместе с шаром. Поэтому потолок по тяге надо умножить на
# sqrt(0.664) = 0.815, чтобы получить рабочую оценку.
SIM_OFFSET_RATIO = 0.664


def speed_ceiling_mps(spec=None):
    """ПОТОЛОК по тяге: b ≤ 500·a·s²/v² при 100% тяги на всём подходе, м/с.  [выведено]

    v = sqrt(500·a·s²/b), где a — accel_mps2 артикула, s — путь L/3,
    b — требуемый вынос (b в мм даёт множитель 1000 от смещения в м).

    Это НЕ рабочая точка и НЕ «предел шара»: выше него не поможет никакая тяга,
    но чтобы дойти до него, нужна 100% тяга с точностью 2.7% всё время подхода.
    Рабочая оценка — `speed_estimate_mps`.
    """
    s_m, b_mm = speed_limit_geometry(spec)
    return math.sqrt(500.0 * accel_mps2(spec) * s_m * s_m / b_mm)


def speed_estimate_mps(spec=None):
    """Рабочая оценка предела по симуляции: потолок · sqrt(0.664), м/с.  [выведено]

    Поправка `SIM_OFFSET_RATIO` — из таблицы C `sim/results.md`: симуляция даёт
    0.66 от закона 1/v² при v ≥ 2 м/с (d_эфф, окно 0.6 м, поворот рамы).
    Ø68: 3.040 → 2.48 м/с; шар симуляции 3.827 → 3.12 против окна на 2.5 и его
    отсутствия на 3.0 — сходится.
    """
    return speed_ceiling_mps(spec) * math.sqrt(SIM_OFFSET_RATIO)


def correction_at_speed_mm(spec=None, v=1.0):
    """Нетто-смещение за путь до цели s = L/3 при скорости v, мм.  [выведено]"""
    s_m, _ = speed_limit_geometry(spec)
    return 500.0 * accel_mps2(spec) * s_m ** 2 / (v * v)


def path_to_required_m(spec=None, v=1.0):
    """Путь, на котором смещение равно b_треб, м.  [выведено]"""
    _, b_mm = speed_limit_geometry(spec)
    return math.sqrt(b_mm * v * v / (500.0 * accel_mps2(spec)))


# ---------------------------------------------------------------------------
# Энергия и батарея

def battery_j(spec=None):
    """Энергия батареи артикула, Дж.  [дано]"""
    s = _spec(spec)
    ah = 0.200 if s.key.startswith("pyr") else 0.100
    return P.MS_BATT_V * ah * 3600.0


def battery_ah(spec=None):
    return 0.200 if _spec(spec).key.startswith("pyr") else 0.100


def energy_per_correction_j(spec=None):
    """Электрика полной правки: вынос 90° и возврат, интеграл V·I.  [выведено]"""
    _, _, _, e = flip_kinematics(spec, P.MS_BATT_V, 90.0)
    return 2.0 * e


def corrections_per_charge(spec=None):
    """Правок на заряд (только мотор).  [выведено]"""
    return battery_j(spec) / energy_per_correction_j(spec)


def standby_hours(spec=None):
    """Часов в ожидании при измеренном токе ESP32-C3.  [выведено]"""
    return battery_ah(spec) * 1000.0 / P.MS_STANDBY_MA


def light_sleep_hours(spec=None):
    return battery_ah(spec) * 1000.0 / P.MS_LIGHTSLEEP_MA


def motor_avg_current_a(spec=None, rate_hz=1.0):
    return energy_per_correction_j(spec) / P.MS_BATT_V * rate_hz


def play_hours(spec=None, rate_hz=1.0):
    i = P.MS_STANDBY_MA / 1000.0 + motor_avg_current_a(spec, rate_hz)
    return battery_ah(spec) / i


def corrections_in_play(spec=None, rate_hz=1.0):
    return play_hours(spec, rate_hz) * 3600.0 * rate_hz


# ---------------------------------------------------------------------------
# Механизм: диск против рейки (история 4.0)

def rack_radial_stack_mm():
    r_load = P.MS_RACK_LOAD_R_MM
    return r_load + 3.0 + 3.5 + P.MS_MOTOR_GEAR * 0.0 + 6.0


def mechanism_rows(spec=None):
    """Сравнение: диск (действующий) и рейка 4.0.  [выведено] + [дано] цены."""
    s = _spec(spec)
    t_flip, _, _, _ = flip_kinematics(s, P.MS_BATT_V, 180.0)
    d = max_offset_mm(s) / 1000.0
    a_rack = (P.MS_M_G / 1000.0 * P.G * P.MS_RACK_STROKE_MM / 1000.0
              * outer_r(s) / ((s.M_g / 1000.0) * (1.0 + inertia_ratio(s, "roll"))
                              * outer_r(s) ** 2))
    a_disk = accel_axis_mps2(s)
    rows = [
        {"name": "диск с грузом (4.1)", "active": True,
         "directions": ("две оси: любое направление" if s.axes >= 2
                        else "линия/эллипс по позе"),
         "accel_mps2": a_disk,
         "stroke": "вынос %.1f мм, переворот 180°" % (d * 1000.0),
         "time_s": t_flip, "mass_g": 3.0 + 1.5 + 1.5, "price": 2.0 + 2.0,
         "backlash": "0.09° по энкодеру на выходе", "holding": "висит вниз, момент 0"},
        {"name": "рейка m0.5 z12 (4.0)", "active": False,
         "directions": "линия: поперечная компонента, знак задан сборкой",
         "accel_mps2": a_rack,
         "stroke": "ход %.2f мм (при r=11)" % P.MS_RACK_STROKE_MM,
         "time_s": P.MS_RACK_STROKE_S, "mass_g": P.MS_RACK_FIXED_G,
         "price": P.MS_RACK_PRICE, "backlash": "50 мкм рейки + люфт редуктора",
         "holding": "нужен детент: рейка не самотормозящая"},
    ]
    return rows


def mechanism_better(spec=None):
    rows = {r["name"]: r for r in mechanism_rows(spec)}
    disc = rows["диск с грузом (4.1)"]
    rack = rows["рейка m0.5 z12 (4.0)"]
    return {"directions": True,
            "mass_delta_g": disc["mass_g"] - rack["mass_g"],
            "price_delta": disc["price"] - rack["price"],
            "accel_ratio": disc["accel_mps2"] / rack["accel_mps2"]}


# ---------------------------------------------------------------------------
# Контракт битка: застрявший вынос

def com_offset_stuck_mm(spec=None, theta_deg=90.0):
    """Вынос ЦМ, если груз застрял горизонтально: m_s·d·sinθ/M, мм.  [выведено]"""
    s = _spec(spec)
    n = s.axes
    return (n * load_mass_g(s) * max_offset_mm(s) * math.sin(math.radians(theta_deg))
            / s.M_g)


def bob_mm_per_rev(spec=None, theta_deg=90.0):
    return 2.0 * com_offset_stuck_mm(spec, theta_deg)


def stuck_contract(spec=None, theta_deg=90.0):
    a = accel_mps2(spec, theta_deg)
    out = {"theta_deg": theta_deg, "accel": a, "slip_frac": a / slip_ceiling(),
           "com_mm": com_offset_stuck_mm(spec, theta_deg),
           "bob_mm": bob_mm_per_rev(spec, theta_deg)}
    for v in (0.1, 0.3, 1.0):
        out["turn_radius_%.1f" % v] = v * v / a
    return out


# ---------------------------------------------------------------------------
# Фаза

def gyro_phase_error(v):
    bias = math.radians(P.MS_GYRO_BIAS_DPS) * P.MS_GYRO_AGE_S
    return bias + (v / outer_r(P.ACTIVE)) * P.MS_TIMING_JITTER_S


def encoder_phase_error_deg():
    return P.MS_ENCODER_RES_DEG


def phase_cost_mm_per_m(v, correction_mm=None, spec=None):
    corr = correction_mm_per_m(spec, v) if correction_mm is None else correction_mm
    return corr * math.sin(gyro_phase_error(v))


def revolution_path_m(spec=None):
    return 2.0 * math.pi * outer_r(spec)


def rotation_time_s(v, spec=None):
    return revolution_path_m(spec) / v


# ---------------------------------------------------------------------------
# Сводка для отчёта

def summary(spec=None):
    """Ключевые числа одной таблицей: (что, значение).  [выведено]"""
    s = _spec(spec)
    t_flip, w_max, w_final, e_flip = flip_kinematics(s, P.MS_BATT_V, 180.0)
    t90, _, _, e90 = flip_kinematics(s, P.MS_BATT_V, 90.0)
    rows = [
        ("артикул", s.label),
        ("масса / диаметр", "%.0f г / %.2f мм" % (s.M_g, s.D_mm)),
        ("оболочка", "%s, %.1f г, c=%.3f"
         % (" + ".join("%s %.1f" % (m, t) for m, t in s.layers), shell_mass_g(s), shell_c(s))),
        ("груз на ось", "сектор %.0f..%.1f мм, %.1f°, %.1f г, t %.2f мм"
         % (load_r1_mm(s), load_r2_mm(s), s.load_angle_deg, load_mass_g(s), load_t_mm(s))),
        ("вынос ЦМ груза", "%.2f мм" % max_offset_mm(s)),
        ("момент на ось", "%.2f мН·м" % (torque_nm(s) * 1000)),
        ("разгон на ось", "%.3f м/с² (%.0f%% μ·g)" % (accel_axis_mps2(s), slip_fraction(s) / math.sqrt(s.axes) * 100)),
        ("разгон сборки", "%.3f м/с²" % accel_mps2(s)),
        ("направления", ("две оси: любое направление" if s.axes >= 2
                         else "эллипс по позе; в линии — одна ось")),
        ("I/(m·r²)", "%.3f" % inertia_ratio(s, "roll")),
        ("переворот 180°", "%.0f мс (с торможением), ω_max %.0f рад/с" % (t_flip * 1000, w_max)),
        ("правка 90°+90°", "%.0f мс, %.0f мДж" % (2 * t90 * 1000, energy_per_correction_j(s) * 1000)),
        ("обороты", "%.0f холостых, нужно %.0f" % (motor_rpm(P.MS_BATT_V), required_rpm())),
        ("продольная тяга до", "%.2f м/с" % hold_limit_mps(s)),
        ("правок на заряд", "%.0f (мотор)" % corrections_per_charge(s)),
        ("ожидание / игра", "%.1f / %.2f ч" % (standby_hours(s), play_hours(s, 1.0))),
        ("неувязка масс", "%+.3f г" % closure_error(s)),
        ("кольцо Pb / шайбы", "%.2f / %.2f г (вход)" % (ring_g(s), trim_g(s))),
        ("U до подгонки", "%.1f г·мм" % unbalance_gmm(s)),
        ("e после подгонки", "%.3f мм" % com_offset_mm(s)),
        ("v_min", "%.3f м/с" % v_min_mps(s)),
        ("плотность", "%.2f г/см³" % density_g_cm3(s)),
        ("мотор stall 3.7 В", "%.2f А" % motor_stall_current_a(P.MS_BATT_V)),
    ]
    return rows


if __name__ == "__main__":
    for key in ("pyr68", "pool57"):
        s = P.ARTICLES[key]
        print("=" * 60)
        for k, v in summary(s):
            print(f"{k:22s} {v}")
