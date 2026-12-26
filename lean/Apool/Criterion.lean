/-
  Критерий осуществимости: что задаёт направление цели и какое боковое
  смещение центра битка требуется, чтобы попасть в лузу.

  Физическая модель удара [дано]: равные массы, центральный удар, без трения
  между шарами. Тогда скорость цели направлена по линии центров в момент
  контакта, а скорость битка задаёт только проекцию на эту линию.
-/
import Apool.Basic

namespace Apool

open V

/-- Точка, в которой должен оказаться центр битка, чтобы цель пошла в
    направлении единичного вектора `u`: `P = T − 2R·u`. -/
def contactPoint (tb : Table) (b : Ball) (u : V) : V := T tb - (2 * b.r) • u

/-- `u` — положительное кратное `v` (направление без нормировки). -/
def isDir (u v : V) : Prop := ∃ t : ℚ, 0 < t ∧ u = t • v

theorem isDir_x_pos {u v : V} (hu : isDir u v) (h : 0 < v.x) : 0 < u.x := by
  rcases hu with ⟨t, ht, rfl⟩
  simpa using mul_pos ht h

theorem isDir_x_neg {u v : V} (hu : isDir u v) (h : v.x < 0) : u.x < 0 := by
  rcases hu with ⟨t, ht, rfl⟩
  simpa using mul_neg_of_pos_of_neg ht h

theorem isDir_x_iff {u v : V} (hu : isDir u v) : 0 < u.x ↔ 0 < v.x := by
  rcases hu with ⟨t, ht, rfl⟩
  simp only [smul_x]
  constructor <;> intro h <;> nlinarith

/-- **Боковое смещение при контакте** `b = 2R·sin φ`, где `φ` — угол между
    осью x и направлением на лузу: `|P.y − T.y| = 2R·|u.y|`, а для
    единичного `u` это ровно `2R·sin φ`. -/
theorem offset_contact (tb : Table) (b : Ball) (u : V)
    (hn : u.normSq = 1) (hy : 0 ≤ u.y) (hr : 0 < b.r) :
    offsetOf tb (contactPoint tb b u) = 2 * b.r * u.y := by
  have h1 : |u.y| ≤ 1 := by
    have : u.y ^ 2 ≤ 1 := by
      have : u.y ^ 2 ≤ u.x ^ 2 + u.y ^ 2 := by nlinarith [sq_nonneg u.x]
      simpa [normSq] using this.trans_eq hn
    exact abs_le.mpr ⟨by nlinarith, by nlinarith⟩
  simp only [offsetOf, contactPoint, sub_y, smul_y, T, zero_sub]
  have hnn : 0 ≤ 2 * b.r * u.y := by nlinarith
  rw [show -(2 * b.r * u.y) - 0 = -(2 * b.r * u.y) by ring]
  rw [abs_neg]
  exact abs_of_nonneg hnn

/-- Биток подходит сзади: при `u.x > 0` центр битка в момент контакта лежит
    левее цели. -/
theorem contact_ahead (tb : Table) (b : Ball) (u : V)
    (hux : 0 < u.x) (hr : 0 < b.r) :
    (contactPoint tb b u).x < (T tb).x := by
  simp only [contactPoint, sub_x, smul_x, T]
  nlinarith

/-- Центр дальней угловой лузы как вектор от цели: пропорционален (4, 3)
    для любого стола с W = L/2 и целью в 2L/3. -/
theorem far_dir (tb : Table) (hW : tb.W = tb.L / 2) (hL : 0 < tb.L) :
    isDir ⟨4, 3⟩ ((pFarL tb).c - T tb) := by
  refine ⟨12 / tb.L, div_pos (by norm_num) hL, ?_⟩
  ext
  · simp only [pFarL, T, sub_x, smul_x]
    field_simp
    ring
  · simp only [pFarL, T, sub_y, smul_y, hW]
    field_simp
    ring

theorem far_dir_unit : (⟨4 / 5, 3 / 5⟩ : V).normSq = 1 := by
  simp [normSq]; norm_num

/-- Направление (4,3) — то же, что (4/5, 3/5): единичный вектор той же прямой. -/
theorem far_dir_unit_isDir (tb : Table) (hW : tb.W = tb.L / 2) (hL : 0 < tb.L) :
    isDir ⟨4 / 5, 3 / 5⟩ ((pFarL tb).c - T tb) := by
  refine ⟨12 / (5 * tb.L), by positivity, ?_⟩
  ext
  · simp only [pFarL, T, sub_x, smul_x]
    field_simp
    ring
  · simp only [pFarL, T, sub_y, smul_y, hW]
    field_simp
    ring

/-! ### Скорость цели: её направление задаёт только линия центров -/

/-- **[дано]** Упругий центральный удар равных масс без трения: скорость цели
    есть проекция скорости битка на линию центров. -/
def targetVel (tb : Table) (P w : V) : V :=
  ((w.dot (T tb - P)) / ((T tb - P).normSq)) • (T tb - P)

/-- Скорость цели направлена по линии центров при ЛЮБОМ курсе битка. -/
theorem target_vel_isDir (tb : Table) (P w : V)
    (hw : 0 < w.dot (T tb - P)) (hn : 0 < (T tb - P).normSq) :
    isDir (targetVel tb P w) (T tb - P) :=
  ⟨_, div_pos hw hn, rfl⟩

/-- **Направление цели не зависит от курса битка.** Два разных удара,
    пришедшие в одну и ту же точку контакта `P`, дают скорости цели, кратные
    одному и тому же вектору `T − P`. -/
theorem target_dir_independent_of_course (tb : Table) (P w₁ w₂ : V)
    (h₁ : 0 < w₁.dot (T tb - P)) (h₂ : 0 < w₂.dot (T tb - P))
    (hn : 0 < (T tb - P).normSq) :
    ∃ t₁ t₂ : ℚ, 0 < t₁ ∧ 0 < t₂ ∧
      targetVel tb P w₁ = t₁ • (T tb - P) ∧ targetVel tb P w₂ = t₂ • (T tb - P) :=
  ⟨_, _, div_pos h₁ hn, div_pos h₂ hn, rfl, rfl⟩

/-- Доля энергии, переданная цели при единичном направлении линии центров. -/
def energyFraction (u w : V) : ℚ := (u.dot w) ^ 2 / (u.normSq * w.normSq)

/-- Передача энергии не больше полной: это неравенство Коши — Буняковского. -/
theorem energy_fraction_le_one (u w : V) (hn : u.normSq = 1) (hw : 0 < w.normSq) :
    energyFraction u w ≤ 1 := by
  have hcs : (u.dot w) ^ 2 ≤ u.normSq * w.normSq := by
    have h : 0 ≤ (u.x * w.y - u.y * w.x) ^ 2 := sq_nonneg _
    simp only [dot, normSq] at *
    nlinarith [h, hn]
  simp only [energyFraction]
  rw [div_le_one (by positivity)]
  simpa [hn] using hcs

end Apool
