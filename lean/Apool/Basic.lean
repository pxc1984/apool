/-
  Геометрия стола, шара и луз. Все длины — в миллиметрах, тип `ℚ`.

  Источники чисел (см. docs/lean-baseline.md):
  * пул, 9 ft: игровая площадь 100 (+1/8) × 50 (+1/8) дюйма = 2540 × 1270 мм;
    рот угловой лузы 4.5 дюйма = 114.3 мм, средней 5 дюймов = 127 мм [дано, WPA]
  * пирамида, 12 ft: игровое поле 3500 × 1750 мм; рот угловой лузы 74 ± 0.5 мм,
    средней 83 ± 0.5 мм; шар Ø68 мм, 280–282 г [дано, приказ Минспорта №942]
  * шар пула: Ø57.15 мм, R = 28.575 мм [дано, регламент WPA]
  * биток в (L/3, 0), цель в (2L/3, 0) [дано, постановка владельца]
-/
import Mathlib

namespace Apool

/-- Точка/вектор на плоскости стола, мм. -/
structure V where
  x : ℚ
  y : ℚ
  deriving Repr, DecidableEq

namespace V

@[ext] theorem ext {a b : V} (hx : a.x = b.x) (hy : a.y = b.y) : a = b := by
  cases a; cases b; simp_all

instance : Zero V := ⟨⟨0, 0⟩⟩
instance : Add V := ⟨fun a b => ⟨a.x + b.x, a.y + b.y⟩⟩
instance : Neg V := ⟨fun a => ⟨-a.x, -a.y⟩⟩
instance : Sub V := ⟨fun a b => ⟨a.x - b.x, a.y - b.y⟩⟩
instance : SMul ℚ V := ⟨fun t a => ⟨t * a.x, t * a.y⟩⟩

@[simp] theorem zero_x : (0 : V).x = 0 := rfl
@[simp] theorem zero_y : (0 : V).y = 0 := rfl
@[simp] theorem add_x (a b : V) : (a + b).x = a.x + b.x := rfl
@[simp] theorem add_y (a b : V) : (a + b).y = a.y + b.y := rfl
@[simp] theorem sub_x (a b : V) : (a - b).x = a.x - b.x := rfl
@[simp] theorem sub_y (a b : V) : (a - b).y = a.y - b.y := rfl
@[simp] theorem neg_x (a : V) : (-a).x = -a.x := rfl
@[simp] theorem neg_y (a : V) : (-a).y = -a.y := rfl
@[simp] theorem smul_x (t : ℚ) (a : V) : (t • a).x = t * a.x := rfl
@[simp] theorem smul_y (t : ℚ) (a : V) : (t • a).y = t * a.y := rfl

/-- Скалярное произведение. -/
def dot (a b : V) : ℚ := a.x * b.x + a.y * b.y

/-- Косое (2D) произведение: z-компонента a × b. -/
def cross (a b : V) : ℚ := a.x * b.y - a.y * b.x

/-- Квадрат длины. -/
def normSq (a : V) : ℚ := a.x ^ 2 + a.y ^ 2

end V

open V

/-! ### Стол и шар как параметры -/

/-- Стол: игровая площадь и половины ртов угловой и средней луз, мм. -/
structure Table where
  L : ℚ
  W : ℚ
  hc : ℚ
  hs : ℚ

/-- Шар: радиус, мм. -/
structure Ball where
  r : ℚ

/-- Пул 9 ft. [дано, WPA] -/
def poolTable : Table := ⟨2540, 1270, 1143 / 20, 127 / 2⟩
/-- Пирамида 12 ft. [дано, приказ Минспорта №942: 3500×1750, рот 74 и 83 мм] -/
def pyrTable : Table := ⟨3500, 1750, 37, 83 / 2⟩

/-- Шар пула Ø57.15. [дано, WPA] -/
def poolBall : Ball := ⟨5715 / 200⟩
/-- Шар пирамиды Ø68. [дано, приказ Минспорта №942] -/
def pyrBall : Ball := ⟨34⟩

/-- Центр цели: 2/3 длины. [дано] -/
def T (tb : Table) : V := ⟨2 * tb.L / 3, 0⟩
/-- Центр битка в начале: 1/3 длины. [дано] -/
def C0 (tb : Table) : V := ⟨tb.L / 3, 0⟩

/-- Луза: центр рта и половина рта (радиус круга, вписанного в рот). -/
structure Pocket where
  c : V
  half : ℚ

def pFarL (tb : Table) : Pocket := ⟨⟨tb.L, tb.W / 2⟩, tb.hc⟩
def pFarR (tb : Table) : Pocket := ⟨⟨tb.L, -(tb.W / 2)⟩, tb.hc⟩
def pNearL (tb : Table) : Pocket := ⟨⟨0, tb.W / 2⟩, tb.hc⟩
def pNearR (tb : Table) : Pocket := ⟨⟨0, -(tb.W / 2)⟩, tb.hc⟩
def pSideL (tb : Table) : Pocket := ⟨⟨tb.L / 2, tb.W / 2⟩, tb.hs⟩
def pSideR (tb : Table) : Pocket := ⟨⟨tb.L / 2, -(tb.W / 2)⟩, tb.hs⟩

/-- Все шесть луз стола. -/
def pockets (tb : Table) : List Pocket :=
  [pFarL tb, pFarR tb, pNearL tb, pNearR tb, pSideL tb, pSideR tb]

/-- Точка `q` лежит в рту лузы `p` (рот смоделирован кругом радиуса `half`). -/
def inMouth (p : Pocket) (q : V) : Prop :=
  (q.x - p.c.x) ^ 2 + (q.y - p.c.y) ^ 2 ≤ p.half ^ 2

/-- Боковое смещение точки `P` от центральной линии цели. -/
def offsetOf (tb : Table) (P : V) : ℚ := |P.y - (T tb).y|

/-! ### 1. Прямой удар: траектория y = 0 и луз на ней нет -/

/-- Рот любой лузы лежит на |y| = W/2, то есть дальше от оси, чем его радиус. -/
theorem mouth_off_axis (tb : Table)
    (hc : tb.hc ^ 2 < (tb.W / 2) ^ 2) (hs : tb.hs ^ 2 < (tb.W / 2) ^ 2) :
    ∀ p ∈ pockets tb, p.half ^ 2 < p.c.y ^ 2 := by
  intro p hp
  simp only [pockets, List.mem_cons, List.not_mem_nil, or_false] at hp
  rcases hp with rfl | rfl | rfl | rfl | rfl | rfl
  · simpa [pFarL] using hc
  · simpa [pFarR] using hc
  · simpa [pNearL] using hc
  · simpa [pNearR] using hc
  · simpa [pSideL] using hs
  · simpa [pSideR] using hs

/-- **Ни одна точка центральной линии не лежит в лузе.**
    Именно поэтому прямой удар не забивает: цель едет по y = 0. -/
theorem no_pocket_on_centerline (tb : Table)
    (hoff : ∀ p ∈ pockets tb, p.half ^ 2 < p.c.y ^ 2) (x : ℚ) :
    ∀ p ∈ pockets tb, ¬ inMouth p ⟨x, 0⟩ := by
  intro p hp h
  have hoff' := hoff p hp
  simp only [inMouth] at h
  have hsq : (0 : ℚ) ≤ (x - p.c.x) ^ 2 := sq_nonneg _
  nlinarith

/-- Отражение точки от вертикального борта x = c. -/
def reflectV (c : ℚ) (v : V) : V := ⟨2 * c - v.x, v.y⟩

@[simp] theorem reflectV_y (c : ℚ) (v : V) : (reflectV c v).y = v.y := rfl

/-- Любая последовательность отражений от вертикальных бортов сохраняет y. -/
theorem fold_reflect_y (cs : List ℚ) (v : V) :
    (cs.foldl (fun v c => reflectV c v) v).y = v.y := by
  induction cs generalizing v with
  | nil => rfl
  | cons c cs ih => simpa [List.foldl] using ih (reflectV c v)

/-- **Отскоки от бортов не помогают.** Точка, начавшаяся на оси y = 0 и
    отражающаяся от вертикальных бортов, остаётся на оси после любого числа
    отскоков, а на оси луз нет. -/
theorem reflections_never_pocket (tb : Table)
    (hoff : ∀ p ∈ pockets tb, p.half ^ 2 < p.c.y ^ 2) (x0 : ℚ) (cs : List ℚ) :
    ∀ p ∈ pockets tb,
      ¬ inMouth p (cs.foldl (fun v c => reflectV c v) (⟨x0, 0⟩ : V)) := by
  intro p hp
  have hy : (cs.foldl (fun v c => reflectV c v) (⟨x0, 0⟩ : V)).y = 0 := by
    simpa using fold_reflect_y cs (⟨x0, 0⟩ : V)
  have hx : cs.foldl (fun v c => reflectV c v) (⟨x0, 0⟩ : V) =
      ⟨(cs.foldl (fun v c => reflectV c v) (⟨x0, 0⟩ : V)).x, 0⟩ := by
    exact V.ext rfl hy
  intro h
  rw [hx] at h
  exact no_pocket_on_centerline tb hoff _ p hp h

/-! Конкретные таблицы: условия на рты выполняются. -/

theorem mouth_off_axis_pool : ∀ p ∈ pockets poolTable, p.half ^ 2 < p.c.y ^ 2 :=
  mouth_off_axis poolTable (by norm_num [poolTable]) (by norm_num [poolTable])

theorem mouth_off_axis_pyr : ∀ p ∈ pockets pyrTable, p.half ^ 2 < p.c.y ^ 2 :=
  mouth_off_axis pyrTable (by norm_num [pyrTable]) (by norm_num [pyrTable])

/-- Пул: точка (x, 0) не лежит ни в одной лузе. -/
theorem pool_no_pocket_on_floor (x : ℚ) :
    ∀ p ∈ pockets poolTable, ¬ inMouth p ⟨x, 0⟩ :=
  no_pocket_on_centerline poolTable mouth_off_axis_pool x

/-- Пирамида: точка (x, 0) не лежит ни в одной лузе. -/
theorem pyr_no_pocket_on_floor (x : ℚ) :
    ∀ p ∈ pockets pyrTable, ¬ inMouth p ⟨x, 0⟩ :=
  no_pocket_on_centerline pyrTable mouth_off_axis_pyr x

end Apool
