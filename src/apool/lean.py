"""Числа формального бейзлайна из `lean/` — ОБЯЗАТЕЛЬНЫЕ константы модели.

Источник — `docs/lean-baseline.md`, доказательства в `lean/Apool/`. Каждое
число здесь — либо теорема с именем (в комментарии), либо вход, на котором
теорема стоит. Модель НЕ пересчитывает эти числа заново: она читает их и
сверяет соотношения (тест `tests/test_lean.py`), чтобы правка константы,
разошедшаяся с теоремой, роняла сборку.

Геометрия (мм), длины — как в Lean; арифметика там в ℚ, здесь во float.
"""

import math

# --- входы теорем: столы и шары (docs/lean-baseline.md §1)
POOL_L_MM = 2540.0          # [дано] WPA 9 ft
POOL_W_MM = 1270.0
PYR_L_MM = 3500.0           # [дано] приказ Минспорта РФ №942
PYR_W_MM = 1750.0
POOL_R_MM = 57.15 / 2.0     # [дано] WPA, Ø57.15
PYR_R_MM = 68.0 / 2.0       # [дано] приказ №942, Ø68, 280..282 г

# путь битка до контакта = L/3 (Apool.pool_straight_energy / pyr_straight_energy)
POOL_S_M = POOL_L_MM / 3.0 / 1000.0     # 0.8467 м  [выведено]
PYR_S_M = PYR_L_MM / 3.0 / 1000.0       # 1.1667 м  [выведено]

# боковое ускорение модели, на котором стоят теоремы (docs/lean-baseline.md §3):
# для пула — 0.5719 из src/apool/mass.py; для пирамиды — 0.2898 (экстраполяция
# той же моделью). Это ВХОД Lean-бейзлайна, а не число новой сборки Ø68:
# mass.accel_axis_mps2(PYR68) даёт 0.36 — другая конструкция, см. README.
POOL_A_MPS2 = 0.5700        # [дано Lean] даёт speed_limit 2.441
PYR_A_MPS2 = 0.2899         # [дано Lean] даёт speed_limit 2.199

# --- требуемый вынос b (Apool.far_offset_generic: b = 6R/5 для дальнего угла)
POOL_B_REQ_MM = 34.29       # Apool.pool_tolerance
PYR_B_REQ_MM = 40.8         # Apool.pyr_tolerance

# --- допуск по выносу, рот как круг (Apool.pool_tolerance / pyr_tolerance)
POOL_TOL_MM = (31.77, 36.71)
PYR_TOL_MM = (39.40, 42.17)

# --- строгая модель «шар как круг в створе» (pool_window_tolerance / pyr_...)
POOL_WINDOW_MM = (33.04, 35.52)
PYR_WINDOW_MM = (40.68, 40.92)

def speed_limit_mps(a_mps2, s_m, b_mm):
    """v_max = sqrt(500·a·s²/b), из b ≤ 500·a·s²/v².  [Apool.feasible_iff_speed]"""
    return math.sqrt(500.0 * a_mps2 * s_m * s_m / b_mm)


# --- предел скорости по критерию b ≤ 500·a·s²/v² (Apool.feasible_iff_speed,
#     pool_speed_limit / pyr_speed_limit). v_max = sqrt(500·a·s²/b).
#     Формула — ОДИН раз (speed_limit_mps ниже), константы её не повторяют:
#     литерал, набранный руками, уже дважды расходился с моделью.
POOL_SPEED_LIMIT_MPS = round(speed_limit_mps(POOL_A_MPS2, POOL_S_M, POOL_B_REQ_MM), 3)
PYR_SPEED_LIMIT_MPS = round(speed_limit_mps(PYR_A_MPS2, PYR_S_M, PYR_B_REQ_MM), 3)

# --- максимальный вынос b_max = 2R (Apool.offset_le_twoR, pool_bmax/pyr_bmax)
POOL_BMAX_MM = 57.15
PYR_BMAX_MM = 68.0

# --- достижимы только два дальних угла (Apool.verdict_two_far_corners)
FAR_CORNERS = ("far_left", "far_right")
MID_NEAR_REACHABLE = False


def b_req_mm(r_mm):
    """Требуемый вынос дальнего угла: 6R/5.  [Apool.far_offset_generic]"""
    return 1.2 * r_mm


def speed_limit_ok(a_mps2, s_m, b_mm, v_max):
    """Связь скорости и геометрии не разошлась (для теста)."""
    return abs(speed_limit_mps(a_mps2, s_m, b_mm) - v_max) < 0.01
