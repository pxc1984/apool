"""Перекидная пружина с жёстким упором: спуск, бюджет времени, джиттер (итерация 17).

Зачем отдельный модуль
---------------------
У рейки (итерация 12) дозу задаёт мотор: время хода считается интегрированием
`radial.stroke_time_s`, а разброс дозы наследует разброс мотора.  У перекидки
дозу задаёт ЖЁЛЕЗО: амплитуду держит жёсткий упор, оба конца держит перекидка
(ток удержания = 0), а мотор только взводит пружину.  Поэтому здесь своя
кинематика и своя честная арифметика ошибки: не «мотор гуляет на 3%», а
«спуск срабатывает на 1.5 мс позже — и шар уже ушёл».

Механика (что именно выведено, а что [дано])
--------------------------------------------
Одна пружина, два седла, мёртвая точка между ними — это и есть «перекидка».
Эффективная сила на каретке в обе стороны зеркальна:

    F(x) = F_мин + k·x,   F_мин = toggle_preload_n,  k = toggle_k_n_per_mm

у центра 1.55 Н, у упора 2.45 Н (F_мин + k·S = 1.55 + 0.0747·12.05).  Работа
пружины 24.1 мДж — это ОДИН ход; столько же даёт возврат, и столько же мотор
должен вернуть на взводе (отсюда `recock_time_s`).

Что НЕ учтено и почему это записано, а не спрятано:

* гаситель упора (12 Н/мм, 2 мм) съедает часть хода перед металлом: модель
  считает время до КАСАНИЯ гасителя, а дозу — по металлу, как заявлено в
  протоколе («ход гасителя до металла» — `stop_elastomer_mm`);
* трение честное только сухое (`guide_fric_n`); вязкое и гистерезис пружины
  не заданы и в бюджет не входят;
* джиттер соленоида 1σ; в бюджет это одна сигма, а не 3σ.
"""

import math

from . import mass
from . import params as P

DT = 1e-5
V_BUS = P.MS_BATT_V
RATIO_MM_PER_MM = 34.0     # [дано] 1 мм выноса = 34 мм у лузы (бэклог T2)
CRANK_R_MM = 3.0           # [дано] рычаг взвода на валу N20 (итерация 13)
WASHER_RHO = 7850.0        # кг/м³, сталь шайб


def enabled(spec=None):
    """Артикул вообще про перекидку?  (поля `[дано]` заполнены)"""
    s = mass._spec(spec)
    return s.drive_key == "toggle" and s.toggle_preload_n > 0.0


def moving_mass_kg(spec=None):
    """Масса, которую гонит пружина: груз + каретка + половина пружин."""
    s = mass._spec(spec)
    m = s.load_g
    for p in s.parts:
        if p.name == "каретка Al Ø22":
            m += p.m_g
        elif p.name == "пружина перекидная (2 шт)":
            m += 0.5 * p.m_g
    return m / 1000.0


def push_force_n(spec=None, x_mm=0.0):
    """Сила пружины на каретке при выносе x (Н).  [выведено]"""
    s = mass._spec(spec)
    return s.toggle_preload_n + s.toggle_k_n_per_mm * x_mm


def return_force_n(spec=None, x_mm=0.0):
    """Обратная сила от упора к центру при выносе x (Н), зеркальная.  [выведено]"""
    s = mass._spec(spec)
    return s.toggle_return_preload_n - s.toggle_return_k_n_per_mm * (s.stroke_mm - x_mm)


def _resist_n(s):
    """Сухое трение каретки; пружина и гаситель — отдельными слагаемыми."""
    return s.guide_fric_n


def _run(s, force, x0, x1, limit_s=1.0):
    """Интеграл движения одной силой: (время, скорость в конце, x(t) кривая).

    Внутри всё в мм и мм/с (габариты модели — мм), наружу скорость в м/с.
    """
    m = moving_mass_kg(s)
    x, v, t = x0, 0.0, 0.0
    curve = [(0.0, x)]
    sign = 1.0 if x1 > x0 else -1.0
    while sign * (x1 - x) > 0.0 and t < limit_s:
        f = force(x) - _resist_n(s)        # тяга вдоль движения минус трение
        a = f / m * 1000.0                 # мм/с²
        v = max(0.0, v + a * DT)
        x += sign * v * DT
        t += DT
        curve.append((t, x))
    return t, v / 1000.0, curve


def push_time_s(spec=None, limit_s=1.0):
    """Время спуска от центра до касания гасителя упора, с.  [выведено]"""
    s = mass._spec(spec)
    stop = s.stroke_mm - s.stop_elastomer_mm
    return _run(s, lambda x: push_force_n(s, x), 0.0, stop, limit_s)[0]


def return_time_s(spec=None, limit_s=1.0):
    """Время возврата от упора в центр, с.  [выведено]"""
    s = mass._spec(spec)
    stop = s.stroke_mm - s.stop_elastomer_mm
    return _run(s, lambda x: return_force_n(s, x), stop, 0.0, limit_s)[0]


def impact_speed_mps(spec=None):
    """Скорость груза в момент удара по шару (на жёстком упоре), м/с.  [выведено]"""
    s = mass._spec(spec)
    stop = s.stroke_mm - s.stop_elastomer_mm
    return _run(s, lambda x: push_force_n(s, x), 0.0, stop)[1]


def push_curve(spec=None):
    """Кривая разгона (t, x) до упора — для отчёта и графика.  [выведено]"""
    s = mass._spec(spec)
    stop = s.stroke_mm - s.stop_elastomer_mm
    return _run(s, lambda x: push_force_n(s, x), 0.0, stop)[2]


def spring_energy_j(spec=None):
    """Работа пружины на одном ходе, Дж: ∫F dx.  [выведено]"""
    s = mass._spec(spec)
    return s.toggle_preload_n * s.stroke_mm / 1000.0 \
        + 0.5 * s.toggle_k_n_per_mm * s.stroke_mm ** 2 / 1000.0


def friction_work_j(spec=None):
    """Работа сухого трения на ходе, Дж.  [выведено]"""
    s = mass._spec(spec)
    return _resist_n(s) * s.stroke_mm / 1000.0


# --- ток и батарея ---------------------------------------------------------

def hold_current_a(spec=None):
    """Ток удержания в обоих концах, А: перекидка держит железом — ноль."""
    s = mass._spec(spec)
    return 0.0 if s.hold_by_latch else float("nan")


def pulse_charge_mah(spec=None):
    """Заряд импульса соленоида, мА·ч.  [выведено]"""
    s = mass._spec(spec)
    return s.sol_i_a * s.sol_pulse_ms / 1000.0 / 3600.0 * 1000.0


def shot_energy_j(spec=None):
    """Энергия выстрела: импульс соленоида + взвод пружины через КПД.  [выведено]"""
    s = mass._spec(spec)
    return s.sol_i_a * V_BUS * s.sol_pulse_ms / 1000.0 \
        + spring_energy_j(s) / s.cock_eff


def recock_torque_nm(spec=None, leverage=1.0):
    """Момент на валу N20 при взводе: (F_макс + трение)·r_рычага/редукция.  [выведено]"""
    s = mass._spec(spec)
    f = push_force_n(s, s.stroke_mm) + _resist_n(s)
    return f * CRANK_R_MM / 1000.0 / leverage


def _omega_for_torque(s, tau_need):
    """Обороты вала (рад/с), при которых мотор 1S отдаёт tau_need, или 0."""
    if mass.motor_torque_nm(V_BUS, 0.0) <= tau_need:
        return 0.0
    lo, hi = 0.0, 5000.0
    for _ in range(80):
        mid = 0.5 * (lo + hi)
        if mass.motor_torque_nm(V_BUS, mid) > tau_need:
            lo = mid
        else:
            hi = mid
    return lo


def recock_options(spec=None):
    """Варианты взвода пружины: (передача, время мс, запас по моменту, вердикт)."""
    s = mass._spec(spec)
    out = []
    for label, leverage, pitch in (("рычаг 3 мм, прямой", 1.0, 0.0),
                                   ("рычаг 3 мм + редукция 1:2", 2.0, 0.0),
                                   ("винт M3×0.5", 0.0, 0.5)):
        if pitch:
            # винт: сила от stall-момента 2π·τ·η/p, скорость — холостые обороты
            f_avail = 2.0 * math.pi * mass.motor_torque_nm(V_BUS, 0.0) \
                * s.cock_eff / (pitch / 1000.0)
            margin = f_avail / (push_force_n(s, s.stroke_mm) + _resist_n(s))
            t = 60.0 * s.stroke_mm / (pitch * mass.motor_rpm(V_BUS))
        else:
            tau_need = recock_torque_nm(s, leverage) / s.cock_eff
            margin = (mass.motor_torque_nm(V_BUS, 0.0) / tau_need) if tau_need else 0.0
            omega = _omega_for_torque(s, tau_need)
            t = (s.stroke_mm / 1000.0) / (omega * CRANK_R_MM / 1000.0 / leverage) \
                if omega > 0.0 else float("inf")
        out.append((label, t * 1000.0, margin,
                    "годен" if margin >= 1.2 else
                    ("на пределе" if margin >= 1.0 else "не годен на 1S")))
    return out


def recock_time_s(spec=None):
    """Время взвода: лучший ГОДНЫЙ вариант из `recock_options`, с.  [выведено]"""
    ok = [o for o in recock_options(spec) if o[3] == "годен"]
    if not ok:
        return float("inf")
    return min(o[1] for o in ok) / 1000.0


def battery_rows(spec=None):
    """Вклад механизма в батарею: (что, значение).  [выведено]"""
    s = mass._spec(spec)
    e = shot_energy_j(s)
    return [
        ("ток удержания (оба конца)", "0 мА — держит перекидка"),
        ("импульс соленоида", "%.0f мА × %.0f мс" % (s.sol_i_a * 1000, s.sol_pulse_ms)),
        ("заряд выстрела", "%.2f мкА·ч" % (shot_energy_j(s) / V_BUS / 3.6 * 1e6 / 1e3)),
        ("энергия выстрела", "%.1f мДж" % (e * 1000)),
        ("энергия пружины", "%.1f мДж" % (spring_energy_j(s) * 1000)),
        ("взвод мотором", "%.0f мс" % (recock_time_s(s) * 1000)),
        ("выстрелов на заряд", "%.0f" % (mass.battery_j(s) / e)),
    ]


# --- бюджет постоянного времени и джиттер спуска --------------------------

def cycle_time_ms(spec=None):
    """Полный цикл выстрела: спуск + возврат, мс.  [выведено]"""
    s = mass._spec(spec)
    return (push_time_s(s) + return_time_s(s)) * 1000.0


def solenoid_delay_ms(spec=None, v_bus=None):
    """Задержка от команды до страгивания каретки, мс.

    Паспортная точка — 3.7 В (`sol_pull_ms`, [дано]); на другой шине время
    пересчитывается как 1/V²: сила соленоида ∝ V², а импульс до страгивания
    ∝ V²·t.  Это единственная величина во всём выстреле, которая зависит от
    заряда батареи, — пружина от напряжения не зависит вообще.
    """
    s = mass._spec(spec)
    v = V_BUS if v_bus is None else v_bus
    return s.sol_pull_ms * (V_BUS / v) ** 2


def dose_jitter_mm(spec=None, jitter_ms=None):
    """Разброс дозы в мм выноса при джиттере спуска, мм.  [выведено]

    Доза — это ФАЗА удара: пружина выносит груз за фиксированное время, и если
    спуск сработал на δt позже, удар по шару придётся на δx = v_удара·δt позже
    по фазе полёта.  Амплитуда при этом ровно та же (её держит упор) — гуляет
    не вынос, а МОМЕНТ.  Отсюда честная формула:

        δx[мм] = v_удара[м/с] · δt[мс]
        промах у лузы[мм] = 34 · δx
    """
    s = mass._spec(spec)
    dt_ms = s.sol_jitter_ms if jitter_ms is None else jitter_ms
    return impact_speed_mps(s) * dt_ms


def pocket_error_mm(spec=None, jitter_ms=None):
    """Промах у лузы при джиттере спуска, мм.  [выведено]"""
    return RATIO_MM_PER_MM * dose_jitter_mm(spec, jitter_ms)


def jitter_table(spec=None, sigmas=(0.2, 1.0, 2.0, 3.0)):
    """Таблица «джиттер → доза → промах»: (мс, мм выноса, мм у лузы).  [выведено]"""
    return [(sig, dose_jitter_mm(spec, sig), pocket_error_mm(spec, sig)) for sig in sigmas]


def repeatable_jitter_ms(spec=None, tol_mm=1.1):
    """Какой джиттер влезает в допуск у лузы, мс (=tol/34/v).  [выведено]"""
    return tol_mm / RATIO_MM_PER_MM / impact_speed_mps(spec)


# --- балансировка ---------------------------------------------------------

def residual_unbalance_gmm(spec=None, with_washers=True):
    """Вектор U сборки без груза (г·мм): (Ux, Uy, Uz).  [выведено]"""
    s = mass._spec(spec)
    ux = uy = uz = 0.0
    for p in s.parts:
        if not with_washers and p.name.startswith("шайба балансировочная"):
            continue
        ux += p.m_g * p.x_mm
        uy += p.m_g * p.y_mm
        uz += p.m_g * p.z_mm
    return (ux, uy, uz)


def balance_washer_mass_g(spec=None, pole="rear"):
    """Масса балансировочной шайбы на полюсе из остатка U, г.  [выведено]

    Перекидка несимметрична по построению: соленоид стоит на верхнем полюсе,
    упор с гасителем — на +x.  Шайбы гасят этот момент, и их масса ВЫВОДИТСЯ из
    U, а не подбирается: сдвинул мотор на 1 мм — тест падает.
    """
    s = mass._spec(spec)
    ux, _uy, uz = residual_unbalance_gmm(s, with_washers=False)
    lever = {"rear": 24.19, "bottom": 21.5}[pole]
    return abs(ux if pole == "rear" else uz) / lever


def summary_rows(spec=None):
    """Строки отчёта про перекидку: (что, значение).  [выведено]"""
    s = mass._spec(spec)
    rows = [
        ("пружина (одна, два седла)", "%.2f…%.2f Н, k = %.4f Н/мм, %.1f мДж"
         % (s.toggle_preload_n, push_force_n(s, s.stroke_mm),
            s.toggle_k_n_per_mm, spring_energy_j(s) * 1000)),
        ("спуск до гасителя", "%.1f мс до x = %.2f мм, удар %.3f м/с"
         % (push_time_s(s) * 1000, s.stroke_mm - s.stop_elastomer_mm,
            impact_speed_mps(s))),
        ("возврат в центр", "%.1f мс" % (return_time_s(s) * 1000)),
        ("выстрел (спуск+возврат)", "%.1f мс против окна %.0f мс"
         % (cycle_time_ms(s), P.RADIAL_CYCLE_LIMIT_MS)),
        ("задержка соленоида", "%.0f мс (разброс %.1f мс 1σ)"
         % (s.sol_pull_ms, s.sol_jitter_ms)),
        ("ток удержания", "%.0f мА в обоих концах (держит перекидка)"
         % (hold_current_a(s) * 1000)),
        ("энергия выстрела", "%.1f мДж, %.0f выстрелов на заряд"
         % (shot_energy_j(s) * 1000, mass.battery_j(s) / shot_energy_j(s))),
        ("взвод пружины", "%.0f мс (лучший годный вариант)"
         % (recock_time_s(s) * 1000)),
    ]
    for sig, dx, dp in jitter_table(s):
        rows.append(("джиттер %.1f мс → промах" % sig,
                     "%.3f мм выноса → %.1f мм у лузы" % (dx, dp)))
    rows.append(("допустимый джиттер", "%.3f мс при допуске 1.1 мм у лузы (есть %.1f)"
                 % (repeatable_jitter_ms(s), s.sol_jitter_ms)))
    return rows


def check_balance(spec=None, tol_g=0.01):
    """Сверка бюджетных шайб с выводом из остатка U; список ошибок.  [выведено]

    Ровно то, что обязано падать, если сдвинуть любое тело: масса шайбы на
    полюсе — не константа «на глаз», а `|U_x|/плечо` и `|U_z|/плечо`.
    """
    s = mass._spec(spec)
    errs = []
    for pole, name in (("rear", "шайба балансировочная (задний полюс)"),
                       ("bottom", "шайба балансировочная (нижний полюс)")):
        want = balance_washer_mass_g(s, pole)
        got = next((p.m_g for p in s.parts if p.name == name), None)
        if got is None:
            errs.append("нет шайбы %r на полюсе %s" % (name, pole))
        elif abs(got - want) > tol_g:
            errs.append("%s: в бюджете %.4f г, по U %.4f г" % (name, got, want))
    return errs
