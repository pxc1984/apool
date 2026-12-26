/-
  Допуск по направлению цели: насколько можно промахнуться линией центров,
  чтобы шар всё ещё прошёл в рот лузы. Здесь же — курс битка и передача
  энергии.
-/
import Apool.Criterion

namespace Apool

open V

/-- Косое произведение единичного `u` на вектор до дальней угловой лузы
    для стола с W = L/2: `(L/12)·(3u.x − 4u.y)`. -/
theorem cross_far (tb : Table) (hW : tb.W = tb.L / 2) (u : V) :
    cross u ((pFarL tb).c - T tb) = tb.L / 12 * (3 * u.x - 4 * u.y) := by
  simp only [cross, pFarL, T, sub_x, sub_y, hW]
  ring

/-- Допуск по направлению: если линия центров проходит не дальше `a` от центра
    рта, то `|3u.x − 4u.y| ≤ 12a/L`. -/
theorem cone_bound (tb : Table) (hL : 0 < tb.L) (hW : tb.W = tb.L / 2)
    (u : V) (a : ℚ) (hadm : |cross u ((pFarL tb).c - T tb)| ≤ a) :
    |3 * u.x - 4 * u.y| ≤ 12 * a / tb.L := by
  rw [cross_far tb hW] at hadm
  have hrs : |tb.L / 12 * (3 * u.x - 4 * u.y)| = tb.L / 12 * |3 * u.x - 4 * u.y| := by
    rw [abs_mul, abs_of_pos (by positivity)]
  rw [hrs] at hadm
  rw [le_div_iff₀ hL]
  nlinarith

/-- Квадратичное ядро допуска: из `3x − 4y = e` и `x² + y² = 1` следует
    `|y − 3/5| ≤ 4c/25 + c²/25` при `|e| ≤ c`. -/
theorem tolerance_core (x y e c : ℚ) (h1 : x ^ 2 + y ^ 2 = 1) (h2 : |e| ≤ c)
    (h3 : 3 * x - 4 * y = e) (h4 : 0 < x) (h5 : 0 < c) (_h6 : c ≤ 1 / 2)
    (h7 : 0 < y) : |y - 3 / 5| ≤ 4 * c / 25 + c ^ 2 / 25 := by
  have e1 : -c ≤ e := (abs_le.mp h2).1
  have e2 : e ≤ c := (abs_le.mp h2).2
  have hq : 25 * y ^ 2 + 8 * e * y + e ^ 2 = 9 := by nlinarith
  rw [abs_le]
  constructor <;> nlinarith [hq, e1, e2, h7]

/-- **Допуск по боковому выносу.** Если линия центров проходит в `a` от центра
    рта дальней угловой лузы, то требуемый вынос `b = 2R·sin φ` отличается от
    `2R·(3/5)` не больше чем на `2R·(4c/25 + c²/25)`, где `c = 12a/L`. -/
theorem tolerance_generic (tb : Table) (b : Ball) (u : V) (a : ℚ)
    (hL : 0 < tb.L) (hW : tb.W = tb.L / 2) (hr : 0 < b.r)
    (hunit : u.normSq = 1) (hux : 0 < u.x) (huy : 0 < u.y)
    (hadm : |cross u ((pFarL tb).c - T tb)| ≤ a) (hc : 0 < 12 * a / tb.L)
    (hc2 : 12 * a / tb.L ≤ 1 / 2) :
    |offsetOf tb (contactPoint tb b u) - 2 * b.r * (3 / 5)|
      ≤ 2 * b.r * (4 * (12 * a / tb.L) / 25 + (12 * a / tb.L) ^ 2 / 25) := by
  have hcone := cone_bound tb hL hW u a hadm
  have hcore := tolerance_core u.x u.y (3 * u.x - 4 * u.y) (12 * a / tb.L)
    hunit hcone rfl hux hc hc2 huy
  rw [offset_contact tb b u hunit (le_of_lt huy) hr]
  have : 2 * b.r * u.y - 2 * b.r * (3 / 5) = 2 * b.r * (u.y - 3 / 5) := by ring
  rw [this, abs_mul, abs_of_pos (by positivity)]
  nlinarith

/-! ### Конкретные числа: пул и пирамида -/

/-- Требуемый вынос в дальний угол не зависит ни от курса, ни от стола:
    он равен `2R·3/5` для любого шара — это и есть инвариант. -/
theorem far_offset_generic (tb : Table) (b : Ball) (hr : 0 < b.r) :
    offsetOf tb (contactPoint tb b ⟨4 / 5, 3 / 5⟩) = 6 * b.r / 5 := by
  rw [offset_contact tb b _ far_dir_unit (by norm_num) hr]
  ring

/-- Пул: требуемый вынос в дальний угол — 34.29 мм. -/
theorem pool_far_offset :
    offsetOf poolTable (contactPoint poolTable poolBall ⟨4 / 5, 3 / 5⟩) = 3429 / 100 := by
  rw [offset_contact poolTable poolBall _ far_dir_unit (by norm_num) (by unfold poolBall; norm_num)]
  norm_num [poolBall]

/-- Пирамида: требуемый вынос в дальний угол — 40.8 мм. -/
theorem pyr_far_offset :
    offsetOf pyrTable (contactPoint pyrTable pyrBall ⟨4 / 5, 3 / 5⟩) = 204 / 5 := by
  rw [offset_contact pyrTable pyrBall _ far_dir_unit (by norm_num) (by unfold pyrBall; norm_num)]
  norm_num [pyrBall]

/-- Пул: требуемая поправка на метр пути — 40.5 мм/м. -/
theorem pool_offset_per_m :
    offsetOf poolTable (contactPoint poolTable poolBall ⟨4 / 5, 3 / 5⟩)
      / (poolTable.L / 3 / 1000) = 81 / 2 := by
  rw [pool_far_offset]; norm_num [poolTable]

/-- Пирамида: требуемая поправка на метр пути — 34.97 мм/м. -/
theorem pyr_offset_per_m :
    offsetOf pyrTable (contactPoint pyrTable pyrBall ⟨4 / 5, 3 / 5⟩)
      / (pyrTable.L / 3 / 1000) = 1224 / 35 := by
  rw [pyr_far_offset]; norm_num [pyrTable]

/-- **Пул: допуск по выносу.** Линия центров, проходящая в рот угловой лузы
    (рот смоделирован кругом радиуса 57.15), даёт `b ∈ [31.77, 36.71]` мм. -/
theorem pool_tolerance (u : V) (hunit : u.normSq = 1) (hux : 0 < u.x)
    (huy : 0 < u.y)
    (hadm : |cross u ((pFarL poolTable).c - T poolTable)| ≤ 1143 / 20) :
    3177 / 100 ≤ offsetOf poolTable (contactPoint poolTable poolBall u) ∧
      offsetOf poolTable (contactPoint poolTable poolBall u) ≤ 3671 / 100 := by
  have hcone := cone_bound poolTable (by norm_num [poolTable]) (by norm_num [poolTable])
    u (1143 / 20) hadm
  have e1 : -(27 / 100 : ℚ) ≤ 3 * u.x - 4 * u.y := by
    have := (abs_le.mp hcone).1; norm_num [poolTable] at this; linarith
  have e2 : (3 * u.x - 4 * u.y : ℚ) ≤ 27 / 100 := by
    have := (abs_le.mp hcone).2; norm_num [poolTable] at this; linarith
  have hunit' : u.x ^ 2 + u.y ^ 2 = 1 := hunit
  rw [offset_contact poolTable poolBall u hunit (le_of_lt huy) (by unfold poolBall; norm_num)]
  constructor <;> norm_num [poolBall] <;>
    nlinarith [hunit', e1, e2, sq_nonneg u.x, sq_nonneg u.y]

/-- **Пирамида: допуск по выносу.** Линия центров в рот (круг радиуса 37)
    даёт `b ∈ [39.41, 42.13]` мм. -/
theorem pyr_tolerance (u : V) (hunit : u.normSq = 1) (hux : 0 < u.x)
    (huy : 0 < u.y)
    (hadm : |cross u ((pFarL pyrTable).c - T pyrTable)| ≤ 37) :
    394 / 10 ≤ offsetOf pyrTable (contactPoint pyrTable pyrBall u) ∧
      offsetOf pyrTable (contactPoint pyrTable pyrBall u) ≤ 4217 / 100 := by
  have hcone := cone_bound pyrTable (by norm_num [pyrTable]) (by norm_num [pyrTable])
    u 37 hadm
  have e1 : -(111 / 875 : ℚ) ≤ 3 * u.x - 4 * u.y := by
    have := (abs_le.mp hcone).1; norm_num [pyrTable] at this; linarith
  have e2 : (3 * u.x - 4 * u.y : ℚ) ≤ 111 / 875 := by
    have := (abs_le.mp hcone).2; norm_num [pyrTable] at this; linarith
  have hunit' : u.x ^ 2 + u.y ^ 2 = 1 := hunit
  rw [offset_contact pyrTable pyrBall u hunit (le_of_lt huy) (by unfold pyrBall; norm_num)]
  constructor <;> norm_num [pyrBall] <;>
    nlinarith [hunit', e1, e2, sq_nonneg u.x, sq_nonneg u.y]

/-! ### Курс битка: только передача энергии -/

/-- Вектор курса битка при прямом ходе из стартовой точки в точку контакта. -/
def straightCourse (tb : Table) (b : Ball) (u : V) : V := contactPoint tb b u - C0 tb

/-- **Пул: доля энергии при прямом ходе.** Рез 39.32°, `cos²β = 85849/143449`. -/
theorem pool_straight_energy :
    energyFraction ⟨4 / 5, 3 / 5⟩ (straightCourse poolTable poolBall ⟨4 / 5, 3 / 5⟩)
      = 85849 / 143449 := by
  norm_num [energyFraction, straightCourse, contactPoint, dot, normSq, V.normSq,
    poolTable, poolBall, C0, T, V.sub_x, V.sub_y, V.smul_x, V.smul_y]

/-- **Пирамида: доля энергии при прямом ходе.** Рез 38.97°, `cos²β = 421201/696826`. -/
theorem pyr_straight_energy :
    energyFraction ⟨4 / 5, 3 / 5⟩ (straightCourse pyrTable pyrBall ⟨4 / 5, 3 / 5⟩)
      = 421201 / 696826 := by
  norm_num [energyFraction, straightCourse, contactPoint, dot, normSq, V.normSq,
    pyrTable, pyrBall, C0, T, V.sub_x, V.sub_y, V.smul_x, V.smul_y]

/-! ### Строгая модель рта: шар как круг в створе

  Рот угловой лузы пула 114.3 мм при шаре 57.15 мм оставляет центру цели
  просвет `57.15 − 28.575 = 28.575` мм; у пирамиды 74 − 68 = 6 мм, то есть
  ±3 мм. Это второй, более строгий допуск — он получается той же теоремой
  `tolerance_generic` с `a = hc − r`. -/

/-- **Пул, шар в створе:** `b ∈ [33.04, 35.51]` мм. -/
theorem pool_window_tolerance (u : V) (hunit : u.normSq = 1) (hux : 0 < u.x)
    (huy : 0 < u.y)
    (hadm : |cross u ((pFarL poolTable).c - T poolTable)| ≤ 1143 / 40) :
    3304 / 100 ≤ offsetOf poolTable (contactPoint poolTable poolBall u) ∧
      offsetOf poolTable (contactPoint poolTable poolBall u) ≤ 3552 / 100 := by
  have hcone := cone_bound poolTable (by norm_num [poolTable]) (by norm_num [poolTable])
    u (1143 / 40) hadm
  have e1 : -(27 / 200 : ℚ) ≤ 3 * u.x - 4 * u.y := by
    have := (abs_le.mp hcone).1; norm_num [poolTable] at this; linarith
  have e2 : (3 * u.x - 4 * u.y : ℚ) ≤ 27 / 200 := by
    have := (abs_le.mp hcone).2; norm_num [poolTable] at this; linarith
  have hunit' : u.x ^ 2 + u.y ^ 2 = 1 := hunit
  rw [offset_contact poolTable poolBall u hunit (le_of_lt huy) (by unfold poolBall; norm_num)]
  constructor <;> norm_num [poolBall] <;>
    nlinarith [hunit', e1, e2, sq_nonneg u.x, sq_nonneg u.y]

/-- **Пирамида, шар в створе:** `b ∈ [40.68, 40.92]` мм — допуск ±0.11 мм. -/
theorem pyr_window_tolerance (u : V) (hunit : u.normSq = 1) (hux : 0 < u.x)
    (huy : 0 < u.y)
    (hadm : |cross u ((pFarL pyrTable).c - T pyrTable)| ≤ 3) :
    4068 / 100 ≤ offsetOf pyrTable (contactPoint pyrTable pyrBall u) ∧
      offsetOf pyrTable (contactPoint pyrTable pyrBall u) ≤ 4092 / 100 := by
  have hcone := cone_bound pyrTable (by norm_num [pyrTable]) (by norm_num [pyrTable])
    u 3 hadm
  have e1 : -(9 / 875 : ℚ) ≤ 3 * u.x - 4 * u.y := by
    have := (abs_le.mp hcone).1; norm_num [pyrTable] at this; linarith
  have e2 : (3 * u.x - 4 * u.y : ℚ) ≤ 9 / 875 := by
    have := (abs_le.mp hcone).2; norm_num [pyrTable] at this; linarith
  have hunit' : u.x ^ 2 + u.y ^ 2 = 1 := hunit
  rw [offset_contact pyrTable pyrBall u hunit (le_of_lt huy) (by unfold pyrBall; norm_num)]
  constructor <;> norm_num [pyrBall] <;>
    nlinarith [hunit', e1, e2, sq_nonneg u.x, sq_nonneg u.y]

end Apool
