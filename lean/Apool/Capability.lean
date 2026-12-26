/-
  Сопоставление требуемого выноса с возможностями шара: сколько бокового
  смещения центр битка успевает набрать за путь до цели.

  Модель [выведено] src/apool/mass.py: постоянная боковая тяга `a`, путь `s`,
  скорость `v`; смещение `Δy = a·t²/2`, `t = s/v`, то есть `500·a·s²/v²` мм.
  Это НЕТТО-смещение к моменту контакта (S-образная траектория: увести и
  вернуть), а не постоянная боковая скорость.
-/
import Apool.Tolerance

namespace Apool

open V

/-- Нижняя оценка бокового ускорения шара пула, м/с².
    [выведено] `mass.accel_mps2()` = 0.571886; здесь округлено вниз до 0.57,
    чтобы оценка была заведомо консервативной. -/
def accel0 : ℚ := 57 / 100

/-- Модель ускорения: `τ` (Н·м), `m` (кг), `r` (м); `I = 2/5·m·r²` по
    `I/(m·r²) = 0.400`. [выведено] `a = τ·r/(I + m·r²) = τ/(7/5·m·r)`. -/
def accelModel (tau m r : ℚ) : ℚ := tau / (7 / 5 * m * r)

/-- При том же моменте ускорение обратно пропорционально `m·r`. -/
theorem accel_scales (tau m₁ r₁ m₂ r₂ : ℚ) (h : tau ≠ 0) (hm₁ : m₁ ≠ 0) (hr₁ : r₁ ≠ 0)
    (hm₂ : m₂ ≠ 0) (hr₂ : r₂ ≠ 0) :
    accelModel tau m₂ r₂ = accelModel tau m₁ r₁ * (m₁ * r₁) / (m₂ * r₂) := by
  simp only [accelModel]
  field_simp

/-- Момент, соответствующий `accel0` для шара пула 170 г. -/
def tau0 : ℚ := accel0 * (7 / 5) * (170 / 1000) * (5715 / 200000)

theorem tau0_spec : accelModel tau0 (170 / 1000) (5715 / 200000) = accel0 := by
  simp only [accelModel, tau0, accel0]; norm_num

/-- 255 г при том же радиусе: ускорение падает в 170/255 = 2/3 раза. -/
theorem accel_255 : accelModel tau0 (255 / 1000) (5715 / 200000) = 38 / 100 := by
  simp only [accelModel, tau0, accel0]; norm_num

/-- Шар пирамиды 281 г, R = 34 мм: ускорение падает ещё и по радиусу. -/
theorem accel_pyr : accelModel tau0 (281 / 1000) (34 / 1000) = 65151 / 224800 := by
  simp only [accelModel, tau0, accel0]; norm_num

/-- Нетто-боковое смещение за путь `s` (м) при скорости `v` (м/с), мм. -/
def cap (a s v : ℚ) : ℚ := 500 * a * s ^ 2 / v ^ 2

/-- Критерий осуществимости: `b ≤ cap` тогда и только тогда, когда квадрат
    скорости не выше предела. Здесь нет arcsin — только возведение в квадрат
    неотрицательных величин. -/
theorem feasible_iff_speed (a s v b : ℚ) (_ha : 0 < a) (_hs : 0 < s) (hv : 0 < v)
    (hb : 0 < b) :
    b ≤ cap a s v ↔ v ^ 2 ≤ 500 * a * s ^ 2 / b := by
  have hv2 : 0 < v ^ 2 := by positivity
  simp only [cap]
  constructor
  · intro h
    rw [le_div_iff₀ hb]
    rw [le_div_iff₀ hv2] at h
    linarith
  · intro h
    rw [le_div_iff₀ hb] at h
    rw [le_div_iff₀ hv2]
    linarith

/-! ### Пул: 170 г и 255 г -/

/-- Пул, 170 г, 1 м/с: запас смещения 205 мм — втрое больше диаметра. -/
theorem pool_cap_at_one : cap accel0 (127 / 150) 1 = 306451 / 1500 := by
  norm_num [cap, accel0]

theorem pool_feasible : 3429 / 100 ≤ cap accel0 (127 / 150) 1 := by
  rw [pool_cap_at_one]; norm_num

/-- Предел скорости: выше 2.445 м/с поправки на 34.29 мм уже не хватает. -/
theorem pool_speed_limit (v : ℚ) (hv : 0 < v) :
    3429 / 100 ≤ cap accel0 (127 / 150) v ↔ v ^ 2 ≤ 2413 / 405 := by
  rw [feasible_iff_speed _ _ _ _ (by norm_num [accel0]) (by norm_num) hv (by norm_num)]
  norm_num [accel0]

/-- Пул, 255 г, 1 м/с: 136.6 мм — всё ещё больше диаметра 57.15. -/
theorem pool_255_cap_at_one : cap (38 / 100) (127 / 150) 1 = 306451 / 2250 := by
  norm_num [cap]

theorem pool_255_feasible : 3429 / 100 ≤ cap (38 / 100) (127 / 150) 1 := by
  rw [pool_255_cap_at_one]; norm_num

/-! ### Пирамида: 281 г, R = 34 мм -/

/-- Пирамида, 1 м/с: 197 мм нетто-смещения при потребных 40.8. -/
theorem pyr_cap_at_one : cap (65151 / 224800) (7 / 6) 1 = 1773555 / 8992 := by
  norm_num [cap]

theorem pyr_feasible : 204 / 5 ≤ cap (65151 / 224800) (7 / 6) 1 := by
  rw [pyr_cap_at_one]; norm_num

theorem pyr_speed_limit (v : ℚ) (hv : 0 < v) :
    204 / 5 ≤ cap (65151 / 224800) (7 / 6) v ↔ v ^ 2 ≤ 2955925 / 611456 := by
  rw [feasible_iff_speed _ _ _ _ (by norm_num) (by norm_num) hv (by norm_num)]
  norm_num

/-- Геометрический потолок: вынос не может превысить диаметр шара. -/
theorem offset_le_twoR (tb : Table) (b : Ball) (u : V) (hn : u.normSq = 1)
    (hr : 0 ≤ b.r) :
    offsetOf tb (contactPoint tb b u) ≤ 2 * b.r := by
  have h1 : |u.y| ≤ 1 := by
    have : u.y ^ 2 ≤ 1 := by
      have : u.y ^ 2 ≤ u.x ^ 2 + u.y ^ 2 := by nlinarith [sq_nonneg u.x]
      simpa [normSq] using this.trans_eq hn
    exact abs_le.mpr ⟨by nlinarith, by nlinarith⟩
  simp only [offsetOf, contactPoint, sub_y, smul_y, T, zero_sub]
  rw [show -(2 * b.r * u.y) - 0 = -(2 * b.r * u.y) by ring, abs_neg, abs_mul,
    abs_of_nonneg (by linarith : (0 : ℚ) ≤ 2 * b.r)]
  nlinarith [abs_le.mp h1, hr]

/-! ### Какие лузы достижимы при прямом ударе -/

/-- Дальний угол впереди цели. -/
theorem far_ahead (tb : Table) (hL : 0 < tb.L) : (T tb).x < (pFarL tb).c.x := by
  simp only [T, pFarL]; linarith

/-- Ближний угол позади цели. -/
theorem near_behind (tb : Table) (hL : 0 < tb.L) : (pNearL tb).c.x < (T tb).x := by
  simp only [T, pNearL]; linarith

/-- Средняя луза позади цели. -/
theorem side_behind (tb : Table) (hL : 0 < tb.L) : (pSideL tb).c.x < (T tb).x := by
  simp only [T, pSideL]; linarith

/-- Дальний угол: направление цели имеет `u.x > 0`, биток подходит сзади. -/
theorem far_reachable (tb : Table) (hL : 0 < tb.L) (u : V)
    (hu : isDir u ((pFarL tb).c - T tb)) : 0 < u.x := by
  apply (isDir_x_iff hu).2
  simp only [sub_x]
  linarith [far_ahead tb hL]

/-- Средняя луза: `u.x < 0` — цель должна катиться назад, это невозможно. -/
theorem side_unreachable (tb : Table) (hL : 0 < tb.L) (u : V)
    (hu : isDir u ((pSideL tb).c - T tb)) : u.x < 0 := by
  apply isDir_x_neg hu
  simp only [pSideL, T, sub_x]; linarith

/-- Ближний угол: `u.x < 0` — тоже назад. -/
theorem near_unreachable (tb : Table) (hL : 0 < tb.L) (u : V)
    (hu : isDir u ((pNearL tb).c - T tb)) : u.x < 0 := by
  apply isDir_x_neg hu
  simp only [pNearL, T, sub_x]; linarith

/-- При `u.x < 0` центр битка оказался бы впереди цели: контакт невозможен. -/
theorem contact_behind_not_ahead (tb : Table) (b : Ball) (u : V)
    (hux : u.x < 0) (hr : 0 < b.r) : (T tb).x < (contactPoint tb b u).x := by
  simp only [contactPoint, sub_x, smul_x, T]
  nlinarith

/-! ### Итог по лузам -/

/-- При прямом ударе из (L/3, 0) достижимы только две дальние угловые лузы:
    у них `u.x > 0`; у средних и ближних `u.x < 0`, то есть цель должна была
    бы катиться назад, чего центральный удар сделать не может. -/
theorem verdict_two_far_corners (tb : Table) (hL : 0 < tb.L) :
    (∀ u : V, isDir u ((pFarL tb).c - T tb) → 0 < u.x) ∧
    (∀ u : V, isDir u ((pFarR tb).c - T tb) → 0 < u.x) ∧
    (∀ u : V, isDir u ((pSideL tb).c - T tb) → u.x < 0) ∧
    (∀ u : V, isDir u ((pSideR tb).c - T tb) → u.x < 0) ∧
    (∀ u : V, isDir u ((pNearL tb).c - T tb) → u.x < 0) ∧
    (∀ u : V, isDir u ((pNearR tb).c - T tb) → u.x < 0) := by
  refine ⟨?_, ?_, ?_, ?_, ?_, ?_⟩ <;>
    (intro u hu
     first
     | (apply isDir_x_pos hu; simp only [pFarL, pFarR, T, sub_x]; linarith)
     | (apply isDir_x_neg hu; simp only [pSideL, pSideR, pNearL, pNearR, T, sub_x]; linarith))

/-- Пул: `b_max` геометрически — диаметр, 57.15 мм. -/
theorem pool_bmax (u : V) (hn : u.normSq = 1) :
    offsetOf poolTable (contactPoint poolTable poolBall u) ≤ 5715 / 100 := by
  have h := offset_le_twoR poolTable poolBall u hn (by norm_num [poolBall])
  norm_num [poolBall] at h ⊢
  exact h

/-- Пирамида: `b_max` — диаметр 68 мм. -/
theorem pyr_bmax (u : V) (hn : u.normSq = 1) :
    offsetOf pyrTable (contactPoint pyrTable pyrBall u) ≤ 68 := by
  have h := offset_le_twoR pyrTable pyrBall u hn (by norm_num [pyrBall])
  norm_num [pyrBall] at h ⊢
  exact h

/-- Пул: потребные 34.29 мм укладываются в `b_max = 57.15` мм. -/
theorem pool_required_le_bmax : 3429 / 100 ≤ 2 * poolBall.r := by
  norm_num [poolBall]

/-- Пирамида: потребные 40.8 мм укладываются в 68 мм. -/
theorem pyr_required_le_bmax : 204 / 5 ≤ 2 * pyrBall.r := by
  norm_num [pyrBall]

end Apool
