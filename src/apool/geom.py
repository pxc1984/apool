"""Геометрия сборки: габариты деталей и объём их пересечений.

Модель масс считает массу и ЦМ, но НЕ проверяет, влезают ли детали друг в
друга. Итерация 05 на этом и попалась: бюджет 281 г сошёлся, а два грузовых
аннуля в перпендикулярных плоскостях пересекаются по оси Y на сотни мм3.

Здесь у каждой детали габарит — призма вдоль одной из осей шара:

* `annulus` — кольцо `r1..r2` (диск = кольцо с `r1 = 0`), толщина `lo..hi`
  вдоль оси; так выглядят диски-носители, грузы, кольцо балласта, оси;
* `rect` — параллелепипед `[a0,a1] x [b0,b1]` в сечении, `lo..hi` вдоль оси;
  так выглядят моторы, плата, батарея, экран энкодера.

Сечение считается в двух координатах, оставшихся от оси призмы:

    ось x -> (y, z);  ось y -> (x, z);  ось z -> (x, y)

Пересечение считается как ОСЕВОЙ ОБЪЁМ: для двух призм с разными осями
интегрируется длина общего отрезка вдоль третьей оси по сечениям обеих, для
призм с одной осью — длина наложения вдоль оси умножается на площадь
пересечения сечений. Никакой «на глаз» геометрии: число мм3.

Вращающиеся детали задаются ГАБАРИТОМ ЗАМЕТАНИЯ (полное кольцо/диск), потому
что груз обязан переворачиваться на 180°, а носитель — полный оборот. Масса
при этом сверяется с ДОЛЕЙ заполнения `fill` (полдиск = 0.5), чтобы «3.0 г»
не превращались в несуществующую деталь.

Детали разбиты по телам: `rot1`, `rot2` (вращающиеся сборки) и `stator`
(неподвижная рама). Пересечение деталей РАЗНЫХ тел — всегда дефект: именно
оно означает, что сборка не собирается. Внутри тела допустимы только
объявленные посадки (`mates`): груз на диске, ось в подшипнике и т.п.
"""

import math
from dataclasses import dataclass, replace

_AXIS = ("x", "y", "z")
_CROSS = {"x": ("y", "z"), "y": ("x", "z"), "z": ("x", "y")}


@dataclass(frozen=True)
class Prism:
    """Габарит детали: призма вдоль `axis`, сечение `annulus` или `rect`."""

    name: str
    body: str            # "rot1" | "rot2" | "stator"
    axis: str
    lo: float            # мм, границы вдоль оси
    hi: float
    kind: str = "annulus"
    r1: float = 0.0
    r2: float = 0.0
    a0: float = 0.0
    a1: float = 0.0
    b0: float = 0.0
    b1: float = 0.0
    fill: float = 1.0    # доля габарита, занятая материалом (для сверки массы)
    m_g: float = 0.0     # г, масса детали из бюджета
    rho: float = 0.0     # кг/м3, плотность материала детали
    src: str = ""        # имя детали в бюджете масс; пусто — габарит-обобщение
    slack: float = 0.0   # свой допуск сверки массы с габаритом; 0 — общий

    # --- элементарные величины -------------------------------------------------
    def volume_mm3(self):
        """Объём габарита (габарит заметания), мм3.  [выведено]"""
        h = max(0.0, self.hi - self.lo)
        if self.kind == "band":
            # сферический пояс: наружная поверхность — сфера r2, внутренняя —
            # цилиндр r1, вдоль оси lo..hi.  V = π∫(r2² − z² − r1²)dz
            h_lim = math.sqrt(max(0.0, self.r2 ** 2 - self.r1 ** 2))
            lo, hi = max(self.lo, -h_lim), min(self.hi, h_lim)
            if hi <= lo:
                return 0.0
            return math.pi * ((self.r2 ** 2 - self.r1 ** 2) * (hi - lo)
                              - (hi ** 3 - lo ** 3) / 3.0)
        if self.kind == "annulus":
            return math.pi * max(0.0, self.r2 ** 2 - self.r1 ** 2) * h
        return max(0.0, self.a1 - self.a0) * max(0.0, self.b1 - self.b0) * h

    def mass_capacity_g(self):
        """Сколько материала влезает в габарит при `fill` и `rho`, г.  [выведено]

        Объём в мм3 → м3 это 1e-9, `rho` в кг/м3, ответ в граммах:
        `мм3 · кг/м3 · 1e-9 · 1000 = мм3 · кг/м3 · 1e-6`. Множитель `1e-3`
        (было до it8) завышал ёмкость в 1000 раз, и проверка массы в габарите
        не срабатывала никогда.
        """
        return self.volume_mm3() * self.fill * self.rho * 1e-6

    def corner_mm(self):
        """Максимальный радиус точки габарита от центра шара, мм.  [выведено]"""
        if self.kind == "band":
            # любая точка наружной поверхности лежит на сфере радиуса r2
            return self.r2
        if self.kind == "annulus":
            # точка (r = r2, осевая координата = край)
            return math.hypot(self.r2, max(abs(self.lo), abs(self.hi)))
        pts = []
        u, v = _CROSS[self.axis]
        for a in (self.a0, self.a1):
            for b in (self.b0, self.b1):
                for c in (self.lo, self.hi):
                    d = {u: a, v: b, self.axis: c}
                    pts.append(math.sqrt(d["x"] ** 2 + d["y"] ** 2 + d["z"] ** 2))
        return max(pts) if pts else 0.0


def inflate(p, d):
    """Тот же габарит, раздутый на `d` мм в каждую сторону (проверка зазора)."""
    if p.kind == "band":
        # сфера растёт наружу, отверстие внутрь не сужается: пояс не «залезает»
        # в груз из-за раздутия, а только приближается к стенке
        return replace(p, r2=p.r2 + d, lo=p.lo - d, hi=p.hi + d)
    if p.kind == "annulus":
        return replace(p, r1=max(0.0, p.r1 - d), r2=p.r2 + d,
                       lo=p.lo - d, hi=p.hi + d)
    return replace(p, a0=p.a0 - d, a1=p.a1 + d, b0=p.b0 - d, b1=p.b1 + d,
                   lo=p.lo - d, hi=p.hi + d)


def _span(p, fixed, value):
    """Отрезки вдоль второй координаты сечения при `fixed = value`.

    Сечение симметрично относительно обеих координат у кольца и несимметрично
    у прямоугольника, поэтому возвращается список отрезков.
    """
    u, v = _CROSS[p.axis]
    other_lo, other_hi = (p.b0, p.b1) if fixed == u else (p.a0, p.a1)
    if p.kind == "rect":
        lo, hi = (p.a0, p.a1) if fixed == u else (p.b0, p.b1)
        if value < min(lo, hi) or value > max(lo, hi):
            return []
        return [(other_lo, other_hi)]
    # кольцо: value^2 + s^2 = r^2
    r1, r2 = p.r1, p.r2
    if value * value >= r2 * r2:
        return []
    hi = math.sqrt(max(0.0, r2 * r2 - value * value))
    lo = math.sqrt(max(0.0, r1 * r1 - value * value))
    if hi <= 0.0:
        return []
    if lo <= 0.0:
        return [(-hi, hi)]
    return [(-hi, -lo), (lo, hi)]


def _range_of(p, coord):
    """Диапазон координаты сечения `coord` (не вдоль оси), мм."""
    if p.kind == "rect":
        return (p.a0, p.a1) if coord == _CROSS[p.axis][0] else (p.b0, p.b1)
    return (-p.r2, p.r2)


def _len_overlap(la, lb):
    """Суммарная длина пересечения двух списков отрезков."""
    total = 0.0
    for a0, a1 in la:
        for b0, b1 in lb:
            lo, hi = max(a0, b0), min(a1, b1)
            if hi > lo:
                total += hi - lo
    return total


def _area_cross(p, q, step=0.05):
    """Площадь пересечения сечений двух призм ОДНОЙ оси, мм2."""
    u = _CROSS[p.axis][0]
    if p.kind == "annulus" and q.kind == "annulus":
        r1 = max(p.r1, q.r1)
        r2 = min(p.r2, q.r2)
        return math.pi * max(0.0, r2 * r2 - r1 * r1)
    if p.kind == "rect" and q.kind == "rect":
        du = max(0.0, min(p.a1, q.a1) - max(p.a0, q.a0))
        dv = max(0.0, min(p.b1, q.b1) - max(p.b0, q.b0))
        return du * dv
    # смешанное: сетка по прямоугольнику
    rect = p if p.kind == "rect" else q
    ann = q if p.kind == "rect" else p
    du = rect.a1 - rect.a0
    dv = rect.b1 - rect.b0
    if du <= 0 or dv <= 0:
        return 0.0
    n = max(8, int(max(du, dv) / step))
    su, sv = du / n, dv / n
    area = 0.0
    for i in range(n):
        a = rect.a0 + (i + 0.5) * su
        for j in range(n):
            b = rect.b0 + (j + 0.5) * sv
            rr = math.hypot(a, b)
            if ann.r1 <= rr <= ann.r2:
                area += su * sv
    return area


def overlap_mm3(p, q, step=0.08):
    """Объём пересечения габаритов, мм3.  [выведено] осевым интегрированием."""
    if p.axis == q.axis:
        h = max(0.0, min(p.hi, q.hi) - max(p.lo, q.lo))
        if h <= 0.0:
            return 0.0
        return h * _area_cross(p, q, step)
    # разные оси: общая — третья; интегрируем по двум свободным координатам
    shared = (set(_AXIS) - {p.axis, q.axis}).pop()
    pu = _CROSS[p.axis][0]
    p_free = _CROSS[p.axis][1] if pu == shared else pu
    qu = _CROSS[q.axis][0]
    q_free = _CROSS[q.axis][1] if qu == shared else qu
    p_lo, p_hi = _range_of(p, p_free)
    q_lo, q_hi = _range_of(q, q_free)
    # свободная координата одной призмы ограничена и толщиной второй:
    # точка обязана лежать внутри обеих, значит p_free ∈ [q.lo, q.hi]
    p_lo, p_hi = max(p_lo, q.lo), min(p_hi, q.hi)
    q_lo, q_hi = max(q_lo, p.lo), min(q_hi, p.hi)
    span_p, span_q = p_hi - p_lo, q_hi - q_lo
    if span_p <= 0 or span_q <= 0:
        return 0.0
    n = max(6, min(400, int(max(span_p, span_q) / step)))
    sp, sq = span_p / n, span_q / n
    vol = 0.0
    for i in range(n):
        a = p_lo + (i + 0.5) * sp
        ia = _span(p, p_free, a)
        if not ia:
            continue
        for j in range(n):
            b = q_lo + (j + 0.5) * sq
            ib = _span(q, q_free, b)
            if not ib:
                continue
            vol += _len_overlap(ia, ib) * sp * sq
    return vol


@dataclass(frozen=True)
class LayoutReport:
    """Результат проверки компоновки."""

    body_cross: tuple      # ((i, j, мм3), ...) — пересечения РАЗНЫХ тел
    body_inside: tuple     # ((i, j, мм3), ...) — внутри тела, не объявленная посадка
    outside_cavity: tuple  # ((name, radius, R_in), ...)
    thin_shapes: tuple     # ((name, m_g, capacity_g), ...) — масса не влезает в габарит

    @property
    def assembles(self):
        return (not self.body_cross and not self.body_inside
                and not self.outside_cavity and not self.thin_shapes)

    def total_cross_mm3(self):
        return sum(v for _, _, v in self.body_cross)


def check_layout(shapes, r_in_mm, mates=(), mass_slack=1.15, clearance=0.0,
                 step=0.08):
    """Проверить компоновку: пересечения тел, габарит в полости, массу в габарите.

    `mates` — объявленные посадки: пары имён, которым пересекаться можно.
    `mass_slack` — допуск сверки: масса детали не больше `slack` от того, что
    влезает в габарит при её плотности и доле заполнения.
    `clearance` — на сколько раздуть габариты перед проверкой пересечений
    (требуемый зазор между телами, мм).
    """
    mate_set = {frozenset(m) for m in mates}
    n = len(shapes)
    cross, inside = [], []
    for i in range(n):
        for j in range(i + 1, n):
            a, b = shapes[i], shapes[j]
            if frozenset((a.name, b.name)) in mate_set:
                continue          # объявленная посадка: здесь тела обязаны стоять друг в друге
            v = overlap_mm3(inflate(a, clearance), inflate(b, clearance), step)
            if v <= 0.5:
                continue
            if a.body != b.body:
                cross.append((a.name, b.name, v))
            else:
                inside.append((a.name, b.name, v))
    outside = []
    for s in shapes:
        r = s.corner_mm()
        if r > r_in_mm + 1e-9:
            outside.append((s.name, r, r_in_mm))
    thin = []
    for s in shapes:
        if s.m_g <= 0.0 or s.rho <= 0.0:
            continue
        cap = s.mass_capacity_g()
        lim = cap * (s.slack or mass_slack)
        if s.m_g > lim:
            thin.append((s.name, s.m_g, cap))
    return LayoutReport(tuple(cross), tuple(inside), tuple(outside), tuple(thin))


def bodies_overlap(shapes, body_a, body_b, clearance=0.0, step=0.08):
    """Суммарный объём пересечения двух тел, мм3 (для теста и отчёта)."""
    vol = 0.0
    for a in shapes:
        if a.body != body_a:
            continue
        for b in shapes:
            if b.body != body_b:
                continue
            vol += overlap_mm3(inflate(a, clearance), inflate(b, clearance), step)
    return vol
