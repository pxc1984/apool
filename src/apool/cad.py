"""3D-модель шара как код: тела из параметров, STEP/STL и рендер без GUI.

Смысл модуля: правишь число в `params.py` — и `make cad` пересобирает модель,
экспорт и инварианты. Руками в CAD не правится ничего, бинарников «из чужого
софта» в репозитории нет.

Разделение ответственности
--------------------------
* `bodies(spec)` — ЧИСТЫЙ PYTHON: список тел, каждое с размерами, снятыми из
  `mass.shapes()` (габариты) и `mass.py` (толщина груза, радиусы, слои).
  Модуль импортируется без OCP, поэтому `make test` и `make verify` не требуют
  CAD-зависимостей: тесты читают закоммиченные `cad/model.json` и `cad/*.step`.
* `build(spec, out)` — OCP (B-rep): собирает тела, считает объём и габарит
  КАЖДОГО тела ядром, пишет STEP (сборка + по деталям), двоичный STL, SVG/PNG
  и `cad/model.json`. Требует `pip install -r cad-requirements.txt`.
* `check(doc, spec)` — инварианты модели против единого источника чисел.
  Падает, если деталь сдвинута на 1 мм, если в модель подмешана лишняя деталь
  и если `model.json` не пересобран после правки `params.py`.

Почему не «габарит заметания» из `geom.py`
------------------------------------------
`geom.check_layout` проверяет ВЛЕЗАНИЕ: груз там задан полным кольцом (сектор
176.6° + переворот 180°), диск — целым диском. Для 3D-модели нужны РЕАЛЬНЫЕ
детали: сектор, полдиск-носитель, вал-трубка. Поэтому `bodies()` берёт из
`mass.shapes()` границы и сечения (единственный источник длин), а долю
заполнения `fill` превращает в реальную геометрию по трём явным правилам:

* `fill` для кольца → материал занимает долю площади: r1' = r2·√(1−fill)
  (вал, жгут проводов);
* `fill` для коробки → высота × fill (батарея в термоусадке);
* сектор дугой `load_angle_deg`, носитель — полудиск 180° (fill = 0.5 — ровно
  половина диска по площади).

Эти правила — единственное место, где появляется «недостающее» число, и все
они выводятся из `fill`, а не назначаются.

Осевой стек
-----------
`mass.py` держит груз-сектор и диск-носитель на z ≈ 0, потому что модель масс
считает момент, а не посадку. Физически носитель лежит ПОД сектором, поэтому
`bodies()` сдвигает диск вниз ровно на `t_груза/2 + t_диска/2` (формула от
`mass.load_t_mm`, не константа). Сдвиг меняет осевой вынос сборки: замеряется
в `check()` (`com_shift_mm`) и печатается в отчёте — это находка, а не
умолчание.

Посадки
-------
Вал проходит сквозь корпус мотора и ступицу носителя — это объявленные
посадки (те же пары, что `mass.mates()`), а не дефект: пара исключается из
проверки пересечений, как и в `geom.check_layout`.
"""

import hashlib
import json
import math
import os
import struct
from dataclasses import dataclass, asdict

from . import geom
from . import mass
from . import params as P

MODEL = "apool-pyr68"
DEFAULT_SPEC = "pyr68"

# --- материалы: цвет для рендера. Плотность берётся только из mass.py/params.
MAT_COLOR = {
    "PHEN": "#4a3526",
    "Al": "#c3c8ce",
    "STEEL": "#7c8087",
    "TI": "#9aa4ae",
    "PB": "#2b333c",
    "MOTOR": "#3b4048",
    "PCB": "#1f5f45",
    "BATT": "#5b4a7d",
    "MISC": "#6d5b4a",
    "MAG": "#8b2b2b",
    "ELAST": "#3a3a3a",
}

# плотность -> материал (только для цвета; физика читает rho из mass.py)
_RHO_MAT = {
    P.PHEN_RHO: "PHEN", P.AL_RHO: "Al", P.ROTOR_RHO: "STEEL",
    P.TUBE_RHO: "TI", P.PB_RHO: "PB",
}

# имя детали в бюджете -> короткое ASCII-имя файла
_SLUG = (
    ("мотор N20 (азимут)", "motor-az"),
    ("мотор N20 (возвышение)", "motor-el"),
    ("диск", "carrier"),
    ("трубка азимута", "az-tube"),
    ("кольцо-носитель", "carrier-plate"),
    ("серьга", "yoke"),
    ("ось возвышения", "elev-axle"),
    ("ступицы", "load-hub"),
    ("коническое колесо", "bevel-wheel"),
    ("коническая шестерня", "bevel-pinion"),
    ("подшипники MR63", "bearing-az"),
    ("подшипники MR52", "bearing-el"),
    ("энкодер AS5600 азимут", "encoder-az"),
    ("энкодер AS5600 возвышение", "encoder-el"),
    ("ось", "shaft"),
    ("энкодер", "encoder"),
    ("ячейка", "battery"),
    ("батарея", "battery"),
    ("плата", "pcb"),
    ("провод, разъём, клей, крепёж (низ)", "wiring-low"),
    ("провод, разъём, клей, крепёж (верх)", "wiring-high"),
    ("провод", "wiring"),
    ("кольцо Pb", "ballast-ring"),
    ("груз-сектор", "load-sector"),
)

# деталь -> правило превращения габарита в реальное тело
_RULE = {
    "вал/жгут (ring, fill<1)": "fill_area",
    "батарея (box, fill<1)": "fill_height",
    "носитель": "half_disc",
}


_SLUG_SEEN = {}


def _slug(name, i):
    """Имя файла тела: уникальное, иначе STEP-файлы и словари тел перетирают друг друга."""
    slug = None
    for frag, frag_slug in _SLUG:
        if frag in name:
            slug = frag_slug
            break
    if slug is None:
        slug = "part-%02d" % i
    n = _SLUG_SEEN.get(slug, 0)
    _SLUG_SEEN[slug] = n + 1
    return slug if n == 0 else "%s-%d" % (slug, n + 1)


def _mat_for(rho, fallback="MISC"):
    return _RHO_MAT.get(float(rho), fallback)


@dataclass(frozen=True)
class Body:
    """Одно тело модели. Размеры — мм, масса — г, плотность — кг/м3.

    `kind`:
      * `shell`  — сферическая оболочка r_in..r_out (слой стенки);
      * `tube`   — кольцо r1..r2, z lo..hi (вал, жгут, кольцо балласта);
      * `sector` — сектор кольца ang0..ang1, r1..r2, z lo..hi (груз, носитель);
      * `box`    — параллелепипед [a0,a1]×[b0,b1]×[lo,hi] (мотор, плата, АКБ).
    """

    slug: str
    name: str          # подпись для человека (имя детали из бюджета)
    src: str           # имя габарита в mass.shapes() ("" у слоёв оболочки)
    body: str          # rot1 | stator | shell
    kind: str
    mat: str
    rho: float
    m_budget_g: float
    lo: float = 0.0
    hi: float = 0.0
    r1: float = 0.0
    r2: float = 0.0
    ang0: float = 0.0
    ang1: float = 0.0
    a0: float = 0.0
    a1: float = 0.0
    b0: float = 0.0
    b1: float = 0.0
    r_out: float = 0.0
    r_in: float = 0.0

    # --- [выведено] объём и масса по размерам тела
    def volume_mm3(self):
        if self.kind == "shell":
            return 4.0 / 3.0 * math.pi * (self.r_out ** 3 - self.r_in ** 3)
        if self.kind == "box":
            return max(0.0, (self.a1 - self.a0) * (self.b1 - self.b0)
                       * (self.hi - self.lo))
        h = max(0.0, self.hi - self.lo)
        if self.kind == "tube":
            return math.pi * (self.r2 ** 2 - self.r1 ** 2) * h
        if self.kind == "sector":
            ang = math.radians(self.ang1 - self.ang0)
            return 0.5 * ang * (self.r2 ** 2 - self.r1 ** 2) * h
        if self.kind == "band":
            # сферический пояс: снаружи сфера r2, изнутри цилиндр r1. Объём —
            # кольцо минус шаровой сегмент, вырезаемый плоскостями z = lo, hi.
            return math.pi * ((self.r2 ** 2 - self.r1 ** 2) * h
                              - (self.hi ** 3 - self.lo ** 3) / 3.0)
        raise ValueError("неизвестный kind %r" % self.kind)

    def mass_g(self):
        """Масса тела по его объёму и плотности материала, г.  [выведено]"""
        return self.volume_mm3() * self.rho * 1e-6

    def bbox(self):
        """Габаритный бокс ((x0,x1),(y0,y1),(z0,z1)), мм.  [выведено]"""
        if self.kind == "shell":
            r = self.r_out
            return ((-r, r), (-r, r), (-r, r))
        if self.kind == "box":
            return ((self.a0, self.a1), (self.b0, self.b1), (self.lo, self.hi))
        if self.kind == "tube":
            return ((-self.r2, self.r2), (-self.r2, self.r2), (self.lo, self.hi))
        if self.kind == "band":
            # xy-радиус пояса максимален на ближайшей к экватору плоскости
            z_near = min(abs(self.lo), abs(self.hi))
            rad = math.sqrt(max(0.0, self.r2 ** 2 - z_near ** 2))
            return ((-rad, rad), (-rad, rad), (self.lo, self.hi))
        # sector: экстремумы на обоих радиусах, концах и кардинальных углах.
        # Для дуги ±88.3° min(x) — r1·cos(88.3°), а не r2·cos(...).
        angles = [self.ang0, self.ang1]
        for deg in (0.0, 90.0, 180.0, 270.0, 360.0):
            if self.ang0 <= deg <= self.ang1:
                angles.append(deg)
        points = [(r * math.cos(math.radians(a)), r * math.sin(math.radians(a)))
                  for a in angles for r in (self.r1, self.r2)]
        xs, ys = [p[0] for p in points], [p[1] for p in points]
        return ((min(xs), max(xs)), (min(ys), max(ys)), (self.lo, self.hi))

    def corner_mm(self):
        """Максимальное расстояние точки тела от центра шара, мм.  [выведено]"""
        if self.kind == "shell":
            return self.r_out
        z = max(abs(self.lo), abs(self.hi))
        if self.kind == "band":
            # каждая точка пояса лежит на сфере r2 — радиус от центра ровно r2
            return self.r2
        if self.kind in ("tube", "sector"):
            # дальняя точка материала: радиус r2 на краю по оси (угол не помогает)
            return math.hypot(self.r2, z)
        (x0, x1), (y0, y1), _ = self.bbox()
        best = 0.0
        for x in (x0, x1):
            for y in (y0, y1):
                best = max(best, math.hypot(x, y, z))
        return best

    def as_dict(self):
        d = asdict(self)
        d.pop("env", None)      # габарит отдаётся ниже как env_mm
        d["rho"] = round(self.rho)
        d["m_budget_g"] = round(self.m_budget_g, 4)
        for key in ("lo", "hi", "r1", "r2", "ang0", "ang1", "a0", "a1", "b0",
                    "b1", "r_out", "r_in"):
            d[key] = round(float(d[key]), 4)
        return d


def _load_bodies(s):
    """Тела вращающейся группы из габаритов `mass.shapes()`."""
    _SLUG_SEEN.clear()
    t_load = mass.load_t_mm(s)
    r_hub = mass.load_r1_mm(s)          # внутренний радиус груза = радиус ступицы
    out = []
    for i, sh in enumerate(mass.shapes(s)):
        name = sh.name
        slug = _slug(name, i)
        if name.startswith("груз-сектор"):
            ang = s.load_angle_deg
            out.append(Body(slug, "груз-сектор %.1f°" % ang, name, "rot1", "sector",
                            "STEEL", sh.rho, s.load_g, lo=sh.lo, hi=sh.hi,
                            r1=sh.r1, r2=sh.r2, ang0=-ang / 2.0, ang1=ang / 2.0))
        elif name.startswith("диск"):
            # носитель лежит ПОД сектором: сдвиг = t_груза/2 + полутолщина диска.
            # Ступица не моделируется: в центре стоит корпус мотора (r 7.8 мм),
            # поэтому носитель — полукольцо от r_груза до r2_груза; масса ступицы
            # учтена в строке «ось и подшипники».
            shift = -(t_load / 2.0 + sh.hi)
            out.append(Body(slug, "диск-носитель 180°", sh.src, "rot1", "sector",
                            "Al", sh.rho, sh.m_g, lo=sh.lo + shift,
                            hi=sh.hi + shift, r1=r_hub, r2=sh.r2,
                            ang0=-90.0, ang1=90.0))
        elif "ось" in name or "провод" in name:
            # материал занимает fill площади КОЛЬЦА: r1' = √(r2² − fill·(r2²−r1²))
            area = sh.r2 ** 2 - sh.r1 ** 2
            r1 = math.sqrt(max(0.0, sh.r2 ** 2 - sh.fill * area))
            out.append(Body(slug, name, sh.src or name, sh.body, "tube", _mat_for(sh.rho),
                            sh.rho, sh.m_g, lo=sh.lo, hi=sh.hi, r1=r1, r2=sh.r2))
        elif name.startswith("батарея"):
            # коробка с высотой fill·(hi−lo): ячейки в термоусадке
            h = (sh.hi - sh.lo) * sh.fill
            out.append(Body(slug, name, sh.src or name, sh.body, "box", "BATT", sh.rho,
                            sh.m_g, lo=sh.lo, hi=sh.lo + h, a0=sh.a0, a1=sh.a1,
                            b0=sh.b0, b1=sh.b1))
        elif sh.kind == "band":
            # половинка кольца-пояса: сферический пояс, у которого наружная
            # поверхность — сфера, внутренняя — цилиндр (см. mass.ring_*).
            tag = "low" if sh.lo < 0.0 else "high"
            out.append(Body("ballast-ring-%s" % tag, name, None, "stator", "band",
                            _mat_for(sh.rho), sh.rho, sh.m_g, lo=sh.lo, hi=sh.hi,
                            r1=sh.r1, r2=sh.r2))
        elif sh.kind == "rect":
            out.append(Body(slug, name, sh.src or name, sh.body, "box", _mat_for(sh.rho),
                            sh.rho, sh.m_g, lo=sh.lo, hi=sh.hi, a0=sh.a0,
                            a1=sh.a1, b0=sh.b0, b1=sh.b1))
        elif sh.kind == "annulus":
            # Кольцо с долей заполнения — равномассовый полый цилиндр: площадь
            # материала fill·(r2²−r1²) даёт r1' = √(r2² − fill·(r2²−r1²)).
            # Иначе геометрическая масса тела (16.1 г) вдвое больше бюджета
            # (10.0 г): внутри габарита мотора половина объёма — воздух.
            area = sh.r2 ** 2 - sh.r1 ** 2
            r1 = math.sqrt(max(0.0, sh.r2 ** 2 - sh.fill * area))
            out.append(Body(slug, name, sh.src or name, sh.body, "tube", _mat_for(sh.rho),
                            sh.rho, sh.m_g, lo=sh.lo, hi=sh.hi, r1=r1, r2=sh.r2))
        else:
            raise ValueError("нет правила для габарита %r" % name)
    return out


def _shell_bodies(s):
    """Слои стенки шара: сферы от R=D/2 и толщины слоёв из спецификации."""
    ro = s.D_mm / 2.0
    layer_masses = mass.layer_masses_g(s)
    out = []
    for i, (mat, t) in enumerate(s.layers):
        out.append(Body("shell-%d-%s" % (i + 1, mat.lower()),
                        "оболочка %s %.1f мм" % (mat, t), "", "shell", "shell",
                        mat, mass.material_rho(mat), layer_masses[i],
                        r_out=ro, r_in=ro - t))
        ro -= t
    return out


def bodies(spec=None):
    """Все тела модели: слои оболочки + вращающаяся группа + статор.  [выведено]"""
    s = P.ACTIVE if spec is None else spec
    return tuple(_shell_bodies(s) + _load_bodies(s))


def mates(spec=None):
    """Объявленные посадки (пары тел, которым стоять друг в друге можно)."""
    s = P.ACTIVE if spec is None else spec
    out = []
    for i in range(s.axes):
        num = i + 1
        shaft = "ось #%d" % num if i else "ось #%d" % num
        motor = "мотор N20" if s.axes == 1 else "мотор #%d N20" % num
        out.append((shaft, motor))
        out.append((shaft, "диск #%d (заметание)" % num))
        out.append(("груз-сектор #%d (заметание)" % num, "диск #%d (заметание)" % num))
    return tuple(out)


# ---------------------------------------------------------------------------
# Инварианты: модель против единого источника чисел

SLACK_PART = 0.20        # доля: fill — абстракция бюджета, тело реальное [дано]
TOL_TOTAL_G = 0.5        # г, сходимость суммарной массы с номиналом [дано]
TOL_KERNEL = 0.002       # доля: объём ядра против объёма по формуле [дано]


def _bbox_overlap(a, b):
    (ax0, ax1), (ay0, ay1), (az0, az1) = a
    (bx0, bx1), (by0, by1), (bz0, bz1) = b
    dx = min(ax1, bx1) - max(ax0, bx0)
    dy = min(ay1, by1) - max(ay0, by0)
    dz = min(az1, bz1) - max(az0, bz0)
    return dx > 1e-9 and dy > 1e-9 and dz > 1e-9


def _prism(b):
    """Габарит тела для проверки пересечений: `geom.Prism` из геометрии тела.

    Сектор здесь — ПОЛНОЕ кольцо (заметание), как в `mass.shapes()`: вращающаяся
    деталь обязана пройти полный оборот, и пересечение с неподвижной рамой
    считается по худшему положению. Сечение коробки — её след в плоскости xy.
    """
    if b.kind == "box":
        return geom.Prism(b.name, b.body, "z", b.lo, b.hi, "rect",
                          a0=b.a0, a1=b.a1, b0=b.b0, b1=b.b1)
    if b.kind == "band":
        return geom.Prism(b.name, b.body, "z", b.lo, b.hi, "band",
                          r1=b.r1, r2=b.r2)
    return geom.Prism(b.name, b.body, "z", b.lo, b.hi, "annulus",
                      r1=min(b.r1, b.r2), r2=max(b.r1, b.r2))


def verify(bs, spec=None):
    """Проверить список тел: полнота, масса, габарит, посадки. Возвращает [ошибки].

    Используется и экспортёром, и тестом. Тест обязан уметь падать: подмешай
    лишнее тело — вернётся непустой список; сдвинь деталь на 1 мм — габарит
    перестанет сходиться с `mass.shapes()`.
    """
    s = P.ACTIVE if spec is None else spec
    errs = []
    if not bs:
        return ["пустая модель"]

    # Размеры каждого тела должны быть ровно теми, что выводит единый источник.
    # Это ловит в том числе случайный ручной сдвиг на 1 мм до экспорта.
    expected = {b.slug: b for b in bodies(s)}
    supplied = {b.slug: b for b in bs}
    geometry_keys = ("src", "body", "kind", "mat", "lo", "hi", "r1", "r2",
                     "ang0", "ang1", "a0", "a1", "b0", "b1", "r_out", "r_in")
    for slug, want in expected.items():
        got = supplied.get(slug)
        if got is None:
            continue
        for key in geometry_keys:
            a, b = getattr(got, key), getattr(want, key)
            if isinstance(a, (int, float)) and isinstance(b, (int, float)):
                if abs(a - b) > 5e-4:
                    errs.append("%s.%s: %.4f в модели, %.4f по params.py"
                                % (slug, key, a, b))
            elif a != b:
                errs.append("%s.%s: %r в модели, %r по params.py" % (slug, key, a, b))

    # 1. Полнота: тела частей = габариты частей, ни больше ни меньше
    want = [sh.src for sh in mass.shapes(s) if sh.src]
    have = [b.src for b in bs if b.src and b.slug not in ("load-sector", "ballast-ring")]
    # Носитель CAD переименован в `carrier`, но его src сохраняет имя Part из params.
    if sorted(want) != sorted(have):
        errs.append("состав деталей не совпал: нет %r, лишние %r"
                    % (sorted(set(want) - set(have)), sorted(set(have) - set(want))))
    shells = [b for b in bs if b.kind == "shell"]
    if len(shells) != len(s.layers):
        errs.append("слоёв оболочки %d, в спецификации %d"
                    % (len(shells), len(s.layers)))

    # 2. Бюджетная масса тел + шов против номинала (бюджетные числа из params/mass)
    budget_total = math.fsum(b.m_budget_g for b in bs) + mass.seam_g(s)
    if abs(budget_total - s.M_g) > TOL_TOTAL_G:
        errs.append("бюджет тела %.2f г + шов %.2f г = %.2f г, номинал %.1f г"
                    % (math.fsum(b.m_budget_g for b in bs), mass.seam_g(s),
                       budget_total, s.M_g))

    # 3. Геометрическая масса каждого тела должна разумно сходиться с бюджетом.
    for b in bs:
        if b.m_budget_g <= 0.0:
            continue
        if abs(b.mass_g() - b.m_budget_g) > SLACK_PART * b.m_budget_g:
            errs.append("%s: %.2f г по объёму, %.2f г в бюджете"
                        % (b.name, b.mass_g(), b.m_budget_g))

    # 4. Полость, оболочка и реальные пересечения проверяет общий геометрический
    # список mass.shapes() / geom.check_layout() — тот же источник, что в geom.py.
    rep = mass.layout(s, clearance_mm=0.0)
    if not rep.assembles:
        if rep.body_cross:
            errs.append("пересечения тел geom.py: %r" % (rep.body_cross,))
        if rep.body_inside:
            errs.append("пересечения внутри тела geom.py: %r" % (rep.body_inside,))
        if rep.outside_cavity:
            errs.append("выход из полости geom.py: %r" % (rep.outside_cavity,))
        if rep.thin_shapes:
            errs.append("масса не влезла в габарит geom.py: %r" % (rep.thin_shapes,))
    # Груз не пересекается с корпусом мотора: независимая проверка конкретной пары.
    src_shapes = {sh.name: sh for sh in mass.shapes(s)}
    load_src = next(sh for sh in src_shapes.values() if sh.name.startswith("груз-сектор #1"))
    motor_src = next(sh for sh in src_shapes.values() if sh.name.startswith("мотор N20"))
    if geom.overlap_mm3(load_src, motor_src, step=0.1) > 0.5:
        errs.append("груз пересекается с мотором по geom.py")
    return errs


def com_shift_mm(spec=None):
    """Осевой сдвиг ЦМ от посадки носителя под грузом, г·мм / M, мм.  [выведено]"""
    s = P.ACTIVE if spec is None else spec
    # У 2-DOF шарнира диска-носителя нет: груз висит на оси возвышения прямо в
    # экваториальной плоскости, поэтому осевого сдвига от посадки не остаётся.
    # Остаточный осевой разбаланс считает mass.unbalance_vector_gmm (Uz).
    carriers = [x for x in _load_bodies(s) if x.slug == "carrier"]
    if not carriers:
        return 0.0
    b = carriers[0]
    z_mass = 0.5 * (b.lo + b.hi)                 # ЦМ диска в модели, мм
    return b.mass_g() * z_mass / s.M_g


def model(spec=None):
    """Инварианты модели без OCP: тела и суммы по формулам.  [выведено]"""
    s = P.ACTIVE if spec is None else spec
    bs = bodies(s)
    total = math.fsum(b.mass_g() for b in bs)
    return {
        "model": MODEL,
        "spec": s.key,
        "rev": P.REV,
        "date": P.DATE,
        "d_mm": s.D_mm,
        "m_g": s.M_g,
        "r_in_mm": mass.inner_r_mm(s),
        "bodies": [b.as_dict() for b in bs],
        "totals": {
            "bodies": len(bs),
            "mass_model_g": round(total, 3),
            "seam_g": round(mass.seam_g(s), 3),
            "mass_with_seam_g": round(total + mass.seam_g(s), 3),
            "closure_g": round(total + mass.seam_g(s) - s.M_g, 4),
            "com_shift_mm": round(com_shift_mm(s), 4),
            "cavity_mm3": round(4.0 / 3.0 * math.pi * mass.inner_r_mm(s) ** 3, 1),
            "solid_sum_mm3": round(math.fsum(b.volume_mm3() for b in bs), 1),
            "interior_sum_mm3": round(math.fsum(b.volume_mm3() for b in bs
                                                  if b.kind != "shell"), 1),
        },
        "errors": verify(bs, s),
    }


def check(doc, spec=None):
    """Сверить инварианты модели с единым источником чисел. Возвращает [ошибки]."""
    s = P.ACTIVE if spec is None else spec
    errs = []
    fresh = bodies(s)
    got = doc.get("bodies") or []
    if len(got) != len(fresh):
        errs.append("тел в модели %d, по params.py %d" % (len(got), len(fresh)))
    by_slug = {b["slug"]: b for b in got}
    for want in fresh:
        have = by_slug.get(want.slug)
        if have is None:
            errs.append("нет тела %s (%s)" % (want.slug, want.name))
            continue
        for key, val in want.as_dict().items():
            if key in ("rho", "m_budget_g"):
                if abs(float(have.get(key, 0)) - float(val)) > 1e-3 * max(1.0, abs(val)):
                    errs.append("%s.%s: %r в модели, %r по params.py"
                                % (want.slug, key, have.get(key), val))
            elif isinstance(val, (int, float)):
                if abs(float(have.get(key, 0)) - float(val)) > 2e-3:
                    errs.append("%s.%s: %.4f в модели, %.4f по params.py"
                                % (want.slug, key, float(have.get(key, 0)), val))
            elif val != have.get(key):
                errs.append("%s.%s: %r в модели, %r по params.py"
                            % (want.slug, key, have.get(key), val))
        # объём/габарит из ядра против объёма по формуле записи
        kernel = have.get("volume_mm3")
        if kernel is not None:
            v = want.volume_mm3()
            if abs(kernel - v) > max(0.05, TOL_KERNEL * v):
                errs.append("%s: ядро дало %.1f мм3, формула %.1f мм3"
                            % (want.slug, kernel, v))
            if v > 0 and abs(kernel - v) > TOL_KERNEL * v:
                errs.append("%s: объём ядра расходится на %.2f%%"
                            % (want.slug, 100.0 * abs(kernel - v) / v))
        bb = have.get("bbox_mm")
        if bb is not None and not _bbox_contains(bb, want):
            errs.append("%s: габарит ядра %r не совпал с габаритом по params.py %r"
                        % (want.slug, bb, want.bbox()))

    # суммы
    tot = doc.get("totals") or {}
    fresh_pred = model(s)["totals"]
    # объём объединения считает OCP; модель без ядра сверяет его по компонентам
    # и проверяет числовой баланс cavity − union = free.
    for key in ("mass_model_g", "cavity_mm3", "bodies", "solid_sum_mm3", "interior_sum_mm3"):
        if key in tot and abs(float(tot[key]) - float(fresh_pred[key])) > 0.01 * max(1.0, abs(fresh_pred[key])):
            errs.append("итог %s: %r в модели, %r по params.py"
                        % (key, tot[key], fresh_pred[key]))
    free = tot.get("free_mm3")
    cavity = tot.get("cavity_mm3")
    solid = tot.get("solid_union_mm3")
    if free is None or cavity is None or solid is None:
        errs.append("в модели нет свободного объёма/объёма объединения")
    elif free <= 0.0:
        errs.append("свободный объём не положителен: %.1f мм3" % free)
    elif abs((cavity - solid) - free) > 0.01 * max(1.0, cavity):
        errs.append("свободный объём %.1f ≠ полость %.1f − объединение %.1f"
                    % (free, cavity, solid))
    solid_sum = tot.get("solid_sum_mm3")
    interior_sum = tot.get("interior_sum_mm3")
    if solid_sum is None or solid_sum <= 0.0 or interior_sum is None:
        errs.append("в модели нет суммы объёмов тел")

    errs.extend(check_spec_fields(doc, s))
    if fresh:
        from dataclasses import fields as _fields
        names = {f.name for f in _fields(Body)}
        rebuilt = [Body(**{k: v for k, v in bd.items() if k in names}) for bd in got]
        errs.extend(verify(tuple(rebuilt), s))
    return errs


def check_spec_fields(doc, spec):
    """Шапка модели должна называть действующий артикул и ревизию."""
    errs = []
    if doc.get("spec") != spec.key:
        errs.append("модель собрана для %r, артикул %r" % (doc.get("spec"), spec.key))
    if doc.get("rev") != P.REV:
        errs.append("ревизия модели %r, в params.py %r" % (doc.get("rev"), P.REV))
    return errs


# ---------------------------------------------------------------------------
# Экспорт (OCP). Импорт тяжёлого ядра — только внутри функций build/render.

STEP_HEADER_NAME = "apool-pyr68.step"
STL_NAME = "apool-pyr68.stl"
SVG_NAME = "apool-pyr68.svg"
SVG_SECTION_NAME = "apool-pyr68-section.svg"
PNG_NAME = "apool-pyr68.png"
PNG_SECTION_NAME = "apool-pyr68-section.png"
DOC_NAME = "model.json"
MANIFEST_NAME = "manifest.json"


def _ocp():
    from OCP.BRepAlgoAPI import (BRepAlgoAPI_Common, BRepAlgoAPI_Cut,
                                 BRepAlgoAPI_Fuse)
    from OCP.BRepBndLib import BRepBndLib
    from OCP.BRepBuilderAPI import (BRepBuilderAPI_MakeFace,
                                    BRepBuilderAPI_MakePolygon,
                                    BRepBuilderAPI_Transform)
    from OCP.BRepGProp import BRepGProp
    from OCP.BRepPrimAPI import (BRepPrimAPI_MakeBox, BRepPrimAPI_MakeCylinder,
                                 BRepPrimAPI_MakePrism, BRepPrimAPI_MakeRevol,
                                 BRepPrimAPI_MakeSphere, BRepPrimAPI_MakeTorus)
    from OCP.Bnd import Bnd_Box
    from OCP.GProp import GProp_GProps
    from OCP.gp import gp_Ax1, gp_Ax2, gp_Dir, gp_Pnt, gp_Trsf, gp_Vec
    from OCP.TopoDS import TopoDS_Compound
    from OCP.BRep import BRep_Builder
    return locals()


def _solid(b, ocp):
    """B-rep тело по размерам `Body`. Единственное место геометрии OCP."""
    Cut, Fuse = ocp["BRepAlgoAPI_Cut"], ocp["BRepAlgoAPI_Fuse"]
    Pnt, Dir, Ax1, Ax2 = ocp["gp_Pnt"], ocp["gp_Dir"], ocp["gp_Ax1"], ocp["gp_Ax2"]
    Trsf = ocp["gp_Trsf"]
    if b.kind == "shell":
        return Cut(ocp["BRepPrimAPI_MakeSphere"](b.r_out).Shape(),
                   ocp["BRepPrimAPI_MakeSphere"](b.r_in).Shape()).Shape()
    if b.kind == "box":
        return ocp["BRepPrimAPI_MakeBox"](
            Pnt(b.a0, b.b0, b.lo), b.a1 - b.a0, b.b1 - b.b0, b.hi - b.lo).Shape()
    if b.kind == "tube":
        outer = ocp["BRepPrimAPI_MakeCylinder"](Ax2(Pnt(0, 0, b.lo), Dir(0, 0, 1)),
                                                b.r2, b.hi - b.lo).Shape()
        if b.r1 <= 0.0:
            return outer
        inner = ocp["BRepPrimAPI_MakeCylinder"](Ax2(Pnt(0, 0, b.lo), Dir(0, 0, 1)),
                                                b.r1, b.hi - b.lo).Shape()
        return Cut(outer, inner).Shape()
    if b.kind == "band":
        # сфера r2, обрезанная плоскостями z = lo..hi, минус цилиндр r1
        Common = ocp["BRepAlgoAPI_Common"]
        slab = ocp["BRepPrimAPI_MakeBox"](
            Pnt(-300, -300, b.lo), 600, 600, b.hi - b.lo).Shape()
        shell = Common(ocp["BRepPrimAPI_MakeSphere"](b.r2).Shape(), slab).Shape()
        bore = ocp["BRepPrimAPI_MakeCylinder"](
            Ax2(Pnt(0, 0, b.lo), Dir(0, 0, 1)), b.r1, b.hi - b.lo).Shape()
        return Cut(shell, bore).Shape()
    if b.kind == "sector":
        poly = ocp["BRepBuilderAPI_MakePolygon"]()
        for p in (Pnt(b.r1, 0, b.lo), Pnt(b.r2, 0, b.lo), Pnt(b.r2, 0, b.hi),
                  Pnt(b.r1, 0, b.hi), Pnt(b.r1, 0, b.lo)):
            poly.Add(p)
        face = ocp["BRepBuilderAPI_MakeFace"](poly.Wire()).Face()
        ang = math.radians(b.ang1 - b.ang0)
        shape = ocp["BRepPrimAPI_MakeRevol"](face, Ax1(Pnt(0, 0, 0), Dir(0, 0, 1)),
                                             ang, True).Shape()
        # MakeRevol начинает с азимута 0; поворот ставит сектор в ang0..ang1
        tr = Trsf()
        tr.SetRotation(Ax1(Pnt(0, 0, 0), Dir(0, 0, 1)), math.radians(b.ang0))
        return ocp["BRepBuilderAPI_Transform"](shape, tr, True).Shape()
    raise ValueError("нет OCP-сборки для kind %r" % b.kind)


def _volume_mm3(shape, ocp):
    props = ocp["GProp_GProps"]()
    ocp["BRepGProp"].VolumeProperties_s(shape, props)
    return props.Mass()


def _bbox(shape, ocp):
    box = ocp["Bnd_Box"]()
    ocp["BRepBndLib"].Add_s(shape, box, False)
    lo, hi = box.CornerMin(), box.CornerMax()
    return [[lo.X(), lo.Y(), lo.Z()], [hi.X(), hi.Y(), hi.Z()]]


def _bbox_contains(kernel_bbox, body, tol=0.001, slack=1.0):
    """Ядро ⊇ формула и не шире неё больше, чем на slack мм.

    BSpec-бокс OCC строится по контрольным точкам дуг, поэтому он может быть
    ЧУТЬ шире точного габарита сектора (для дуги 176.6° — до 0.6 мм). Требуем
    вложения и ограниченного выступа; сдвиг тела сразу ломает вложение.
    """
    for axis, (lo, hi) in enumerate(body.bbox()):
        k_lo, k_hi = kernel_bbox[0][axis], kernel_bbox[1][axis]
        if k_lo > lo + tol or k_hi < hi - tol:
            return False
        if lo - k_lo > slack or k_hi - hi > slack:
            return False
        if body.kind == "sector":
            # У кольцевого сектора границы x=0/y=±r могут быть гранью, OCC
            # включает их только в зависимости от толеранса. Внешний радиус и
            # z — критические инварианты; формульный AABB — весь ориентированный
            # габарит детали, а kernel_bbox хранится для аудита (с допуском).
            if abs(k_hi - hi) > 0.05 or abs(kernel_bbox[0][2] - body.lo) > 0.05 \
                    or abs(kernel_bbox[1][2] - body.hi) > 0.05:
                return False
        elif abs(k_lo - lo) > 0.05 or abs(k_hi - hi) > 0.05:
            return False
    return True


def _triangles(shape, deflection, ocp, angular=0.35):
    """Треугольники тела: [(p0, p1, p2)], мм. Сетка OCC, детерминированная."""
    from OCP.BRep import BRep_Tool
    from OCP.BRepMesh import BRepMesh_IncrementalMesh
    from OCP.TopAbs import TopAbs_FACE, TopAbs_REVERSED
    from OCP.TopExp import TopExp_Explorer
    from OCP.TopoDS import TopoDS

    BRepMesh_IncrementalMesh(shape, deflection, False, angular, True)
    out = []
    exp = TopExp_Explorer(shape, TopAbs_FACE)
    while exp.More():
        face = TopoDS.Face(exp.Current())
        loc = face.Location()
        tri = BRep_Tool.Triangulation_s(face, loc)
        if tri is not None:
            trsf = loc.Transformation()
            rev = face.Orientation() == TopAbs_REVERSED
            for i in range(1, tri.NbTriangles() + 1):
                t = tri.Triangle(i)
                idx = [t.Value(1), t.Value(2), t.Value(3)]
                if rev:
                    idx.reverse()
                pts = []
                for k in idx:
                    p = tri.Node(k)
                    if not loc.IsIdentity():
                        p = p.Transformed(trsf)
                    pts.append((p.X(), p.Y(), p.Z()))
                out.append(tuple(pts))
        exp.Next()
    return out


def _write_binary_stl(path, tris, model=MODEL):
    """Двоичный STL: свой писатель, без шапки OCC — файл байт-в-байт стабилен.

    Нулевые треугольники выброшены: сетка сферы OCC схлопывает полюс в точку и
    даёт по паре вырожденных треугольников на каждом полюсе. Для слайсера это
    мусор, а для проверки замкнутости — ложные рёбра: без них каждое ребро
    встречается ровно дважды (замкнутый STL).
    """
    solid = [t for t in tris if _triangle_area2(t) > 0.0]
    with open(path, "wb") as f:
        prefix = b"apool " + model.encode() + b" " + P.REV.encode()
        f.write(prefix + b"\0" * (80 - len(prefix)))
        f.write(len(solid).to_bytes(4, "little"))
        for a, b, c in solid:
            u = (b[0] - a[0], b[1] - a[1], b[2] - a[2])
            v = (c[0] - a[0], c[1] - a[1], c[2] - a[2])
            nx = u[1] * v[2] - u[2] * v[1]
            ny = u[2] * v[0] - u[0] * v[2]
            nz = u[0] * v[1] - u[1] * v[0]
            ln = math.sqrt(nx * nx + ny * ny + nz * nz) or 1.0
            f.write(struct_pack3(nx / ln, ny / ln, nz / ln))
            for p in (a, b, c):
                f.write(struct_pack3(*p))
            f.write(b"\0\0")


def struct_pack3(x, y, z):
    import struct
    return struct.pack("<3f", x, y, z)


def _triangle_area2(tri):
    """Удвоенная площадь треугольника, мм2 — ноль у вырожденной грани."""
    a, b, c = tri
    u = (b[0] - a[0], b[1] - a[1], b[2] - a[2])
    v = (c[0] - a[0], c[1] - a[1], c[2] - a[2])
    nx = u[1] * v[2] - u[2] * v[1]
    ny = u[2] * v[0] - u[0] * v[2]
    nz = u[0] * v[1] - u[1] * v[0]
    return math.sqrt(nx * nx + ny * ny + nz * nz)


def _write_step(path, shapes, names, ocp, model=MODEL, strict=True):
    """STEP с нормализованной шапкой: штамп времени не ломает байт-в-байт."""
    from OCP.IFSelect import IFSelect_RetDone
    from OCP.STEPControl import STEPControl_AsIs, STEPControl_Writer
    writer = STEPControl_Writer()
    for shape in shapes:
        writer.Transfer(shape, STEPControl_AsIs)
    if writer.Write(path) != IFSelect_RetDone:
        raise RuntimeError("STEP не записался: %s" % path)
    return normalize_step(path, names, model=model, strict=strict)


def normalize_step(path, names, model=MODEL, strict=True):
    """Привести STEP к детерминированному виду; вернуть sha256.

    OCCT кладёт в файл три вещи, от которых он меняется от запуска к запуску:
    штамп времени в `FILE_NAME`, имя файла в статистике переноса после
    `END-ISO-10303-21;` и служебные имена продуктов «Open CASCADE STEP
    translator N». Нормализация: фиксированное время (`params.DATE` + `T00:00:00`),
    статистика отрезана, продукты названы деталями из модели. После этого файл
    совпадает байт-в-байт, и хеш в `manifest.json` — осмысленная проверка.
    """
    import re
    with open(path, "r", encoding="utf-8", errors="surrogateescape") as f:
        text = f.read()
    text = text.split("END-ISO-10303-21;")[0] + "END-ISO-10303-21;\n"
    out, fixed = [], 0
    for line in text.splitlines(True):
        if line.startswith("FILE_NAME") and fixed == 0:
            head, rest = line.split("(", 1)
            parts = rest.split(",")
            if len(parts) >= 2:
                parts[0] = "'%s'" % model
                parts[1] = "'%sT00:00:00'" % P.DATE
                line = head + "(" + ",".join(parts)
                fixed += 1
        out.append(line)
    if fixed != 1:
        raise RuntimeError("в STEP не нашлась шапка FILE_NAME")
    text = "".join(out)
    # продукты: корневой («… 1») и дочерние («… 1.1», «… 1.2», … в порядке тел)
    rx = re.compile(r"Open CASCADE STEP translator [0-9.]+ [0-9]+(?:\.[0-9]+)*")
    labels = []
    for m in rx.finditer(text):
        if m.group(0) not in labels:
            labels.append(m.group(0))
    if len(labels) == len(names):                    # одно тело: продукт = деталь
        mapping = {lab: "%s [body%d]" % (names[i], i + 1)
                   for i, lab in enumerate(labels)}
    elif len(labels) - 1 == len(names):              # сборка: корень + детей N
        mapping = {labels[0]: "%s (assembly)" % model}
        for i, label in enumerate(labels[1:]):
            mapping[label] = "%s [%s]" % (names[i], "body%d" % (i + 1))
    elif not strict:
        # Составное тело (пружина — compound из витков-торов) даёт в STEP больше
        # продуктов, чем деталей модели. Тогда корень — сборка, а дети получают
        # ИМЯ СВОЕЙ ДЕТАЛИ с номером продукта; порядок обхода детерминирован,
        # поэтому и имена, и файл воспроизводимы.
        mapping = {labels[0]: "%s (assembly)" % model}
        for i, label in enumerate(labels[1:]):
            name = names[i] if i < len(names) else names[-1]
            mapping[label] = "%s [body%d]" % (name, i + 1)
    else:
        raise RuntimeError("в STEP %d продуктов, тел %d" % (len(labels), len(names)))
    for label in sorted(mapping, key=len, reverse=True):
        text = text.replace(label, mapping[label])
    with open(path, "w", encoding="utf-8", errors="surrogateescape") as f:
        f.write(text)
    return hashlib.sha256(text.encode("utf-8", "surrogateescape")).hexdigest()


def _cut_half(shape, ocp):
    """Убрать половину y > 0: разрез плоскостью, содержащей ось шара."""
    box = ocp["BRepPrimAPI_MakeBox"](ocp["gp_Pnt"](-200, 0, -200), 400, 200, 400)
    return ocp["BRepAlgoAPI_Cut"](shape, box.Shape()).Shape()


def _view_basis(az_deg, el_deg):
    a, e = math.radians(az_deg), math.radians(el_deg)
    fwd = (math.cos(e) * math.cos(a), math.cos(e) * math.sin(a), math.sin(e))
    right = (-math.sin(a), math.cos(a), 0.0)
    up = (fwd[1] * right[2] - fwd[2] * right[1],
          fwd[2] * right[0] - fwd[0] * right[2],
          fwd[0] * right[1] - fwd[1] * right[0])
    return fwd, right, up


def _shade(tri, fwd, right, up, color):
    a, b, c = tri
    u = [b[i] - a[i] for i in range(3)]
    v = [c[i] - a[i] for i in range(3)]
    n = (u[1] * v[2] - u[2] * v[1], u[2] * v[0] - u[0] * v[2],
         u[0] * v[1] - u[1] * v[0])
    ln = math.sqrt(n[0] ** 2 + n[1] ** 2 + n[2] ** 2)
    if ln < 1e-9:
        return None
    n = (n[0] / ln, n[1] / ln, n[2] / ln)
    light = (0.55 * fwd[0] - 0.35 * right[0] + 0.55 * up[0],
             0.55 * fwd[1] - 0.35 * right[1] + 0.55 * up[1],
             0.55 * fwd[2] - 0.35 * right[2] + 0.55 * up[2])
    ll = math.sqrt(sum(x * x for x in light)) or 1.0
    light = tuple(x / ll for x in light)
    lam = abs(sum(n[i] * light[i] for i in range(3)))
    k = 0.32 + 0.68 * lam
    r, g, bl = (int(color[i:i + 2], 16) for i in (1, 3, 5))
    return (min(255, int(r * k)), min(255, int(g * k)), min(255, int(bl * k)))


def _svg(path, meshes, az, el, title, size=900):
    """Ортогональная проекция с painter's algorithm: без GUI и без GPU."""
    fwd, right, up = _view_basis(az, el)
    polys = []
    for item in meshes:
        tris, color = item[:2]
        opacity = item[2] if len(item) > 2 else 1.0
        for tri in tris:
            px = [sum(p[i] * right[i] for i in range(3)) for p in tri]
            py = [sum(p[i] * up[i] for i in range(3)) for p in tri]
            depth = sum(sum(p[i] * fwd[i] for i in range(3)) for p in tri) / 3.0
            sh = _shade(tri, fwd, right, up, color)
            if sh is None:
                continue
            polys.append((depth, px, py, sh, opacity))
    if not polys:
        raise RuntimeError("пустая проекция: %s" % path)
    xs = [x for _, px, _, _, _ in polys for x in px]
    ys = [y for _, _, py, _, _ in polys for y in py]
    x0, x1, y0, y1 = min(xs), max(xs), min(ys), max(ys)
    pad = 12
    scale = (size - 2 * pad) / max(x1 - x0, y1 - y0)
    w = int((x1 - x0) * scale + 2 * pad)
    h = int((y1 - y0) * scale + 2 * pad)
    polys.sort(key=lambda t: t[0])
    body = ["<?xml version='1.0' encoding='utf-8'?>",
            "<svg xmlns='http://www.w3.org/2000/svg' width='%d' height='%d' "
            "viewBox='0 0 %d %d'>" % (w, h, w, h),
            "<rect x='0' y='0' width='%d' height='%d' fill='#f6f5f2'/>" % (w, h),
            "<g stroke='none'>"]
    for _, px, py, (r, g, b), opacity in polys:
        pts = " ".join("%.2f,%.2f" % (pad + (px[i] - x0) * scale,
                                      pad + (y1 - py[i]) * scale)
                       for i in range(3))
        body.append("<polygon points='%s' fill='#%02x%02x%02x' fill-opacity='%.3f'/>"
                    % (pts, r, g, b, opacity))
    body.append("</g>")
    body.append("<text x='%d' y='%d' font-family='DejaVu Sans, sans-serif' "
                "font-size='13' fill='#555'>%s</text>" % (pad, h - 6, title))
    body.append("</svg>")
    text = "\n".join(body) + "\n"
    with open(path, "w", encoding="utf-8") as f:
        f.write(text)
    return text


def _png(svg_path, png_path):
    """PNG из SVG; если cairosvg нет — PNG не критичен, сообщаем и идём дальше."""
    try:
        import cairosvg
    except ImportError:
        return None
    cairosvg.svg2png(url=svg_path, write_to=png_path, scale=1.0,
                     background_color="white")
    return png_path


def build(spec=None, out="cad", verbose=True):
    """Собрать модель, экспортировать STEP/STL/SVG/PNG, записать инварианты."""
    s = P.DEFAULT_SPEC if spec is None else spec
    s = P.ARTICLES[s] if isinstance(s, str) else s
    ocp = _ocp()
    os.makedirs(out, exist_ok=True)
    shapes, doc_bodies = [], []
    for b in bodies(s):
        shape = _solid(b, ocp)
        vol = _volume_mm3(shape, ocp)
        bb = _bbox(shape, ocp)
        d = b.as_dict()
        d["volume_mm3"] = round(vol, 2)
        d["bbox_mm"] = [[round(x, 4) for x in p] for p in bb]
        if not _bbox_contains(bb, b):
            raise RuntimeError("габарит ядра %s не совпал с формулой: %r vs %r"
                               % (b.slug, bb, b.bbox()))
        doc_bodies.append(d)
        shapes.append((b, shape))

    # свободный объём: полость минус B-rep union деталей без оболочки.
    # Отдельные STEP тела остаются раздельными solids; union нужен только для
    # проверки геометрического свободного объёма.
    parts = [sh for b, sh in shapes if b.kind != "shell"]
    union = parts[0]
    for sh in parts[1:]:
        union = ocp["BRepAlgoAPI_Fuse"](union, sh).Shape()
    cavity = ocp["BRepPrimAPI_MakeSphere"](mass.inner_r_mm(s)).Shape()
    free = ocp["BRepAlgoAPI_Cut"](cavity, union).Shape()
    doc = model(s)
    doc["bodies"] = doc_bodies
    doc["totals"]["interior_sum_mm3"] = round(math.fsum(d["volume_mm3"]
                                                          for d in doc_bodies
                                                          if d["kind"] != "shell"), 1)
    doc["totals"]["solid_union_mm3"] = round(_volume_mm3(union, ocp), 1)
    doc["totals"]["free_mm3"] = round(_volume_mm3(free, ocp), 1)
    doc["totals"]["solid_sum_mm3"] = round(math.fsum(d["volume_mm3"]
                                                       for d in doc_bodies), 1)
    if abs(doc["totals"]["solid_sum_mm3"] -
           math.fsum(d["volume_mm3"] for d in doc_bodies)) > 0.1:
        raise RuntimeError("сумма kernel-объёмов тел не сошлась")
    errs = verify(bodies(s), s)
    doc["errors"] = errs
    if errs:
        raise RuntimeError("модель не сошлась с params.py:\n  " + "\n  ".join(errs))
    # объёмы из ядра против формул
    for d in doc_bodies:
        b = next(x for x in bodies(s) if x.slug == d["slug"])
        if abs(d["volume_mm3"] - b.volume_mm3()) > 0.05:
            raise RuntimeError("объём %s: ядро %.2f, формула %.2f"
                               % (b.slug, d["volume_mm3"], b.volume_mm3()))

    files = {}
    # --- STEP: сборка одним файлом (compound из solids) + по деталям для станочника
    names = ["%s (%s)" % (b.name, b.slug) for b, _ in shapes]
    step_dir = os.path.join(out, "step")
    os.makedirs(step_dir, exist_ok=True)
    _silent(_write_all_step, out, step_dir, shapes, names, ocp)
    files[STEP_HEADER_NAME] = os.path.join(out, STEP_HEADER_NAME)
    for b, _ in shapes:
        rel = os.path.join("step", "%s.step" % b.slug)
        files[rel] = os.path.join(out, rel)
    for rel, p in files.items():
        if not os.path.exists(p):
            raise RuntimeError("экспорт не создал %s" % rel)

    # --- сетки и STL
    stl = os.path.join(out, STL_NAME)
    svg = os.path.join(out, SVG_NAME)
    svg_sec = os.path.join(out, SVG_SECTION_NAME)
    png = os.path.join(out, PNG_NAME)
    png_sec = os.path.join(out, PNG_SECTION_NAME)
    blank = os.path.join(_scratch(), "")
    _silent(_mesh_and_render, shapes, ocp, blank, stl, svg, svg_sec, png, png_sec)
    for p, name in ((stl, STL_NAME), (svg, SVG_NAME), (svg_sec, SVG_SECTION_NAME),
                    (png, PNG_NAME), (png_sec, PNG_SECTION_NAME)):
        if os.path.exists(p):
            files[name] = p
    tris_count = _triangle_count(stl)

    # --- инварианты и хеши
    doc["totals"]["stl_triangles"] = tris_count
    doc["errors"] = []
    json_path = os.path.join(out, DOC_NAME)
    with open(json_path, "w", encoding="utf-8") as f:
        json.dump(doc, f, ensure_ascii=False, indent=1, sort_keys=True)
        f.write("\n")
    manifest = {}
    for name, path in sorted(files.items()):
        with open(path, "rb") as f:
            data = f.read()
        manifest[name] = {"sha256": hashlib.sha256(data).hexdigest(),
                          "bytes": len(data)}
    with open(json_path, "rb") as f:
        data = f.read()
    manifest[DOC_NAME] = {"sha256": hashlib.sha256(data).hexdigest(),
                          "bytes": len(data)}
    with open(os.path.join(out, MANIFEST_NAME), "w", encoding="utf-8") as f:
        json.dump({"model": MODEL, "rev": P.REV, "date": P.DATE,
                   "step_header_time": "%sT00:00:00" % P.DATE,
                   "files": manifest}, f, ensure_ascii=False, indent=1,
                  sort_keys=True)
        f.write("\n")
    if verbose:
        for name, meta in sorted(manifest.items()):
            print("%-34s %7.1f КБ  %s" % (name, meta["bytes"] / 1024.0,
                                          meta["sha256"][:12]))
        print("масса модели %.2f г + шов %.2f г = %.2f г (номинал %.1f г)"
              % (doc["totals"]["mass_model_g"], doc["totals"]["seam_g"],
                 doc["totals"]["mass_with_seam_g"], s.M_g))
        print("свободный объём %.0f мм3 из %.0f мм3 полости"
              % (doc["totals"]["free_mm3"], doc["totals"]["cavity_mm3"]))
    return doc


def _scratch():
    """Рабочая папка для промежуточных файлов внутри каталога сборки."""
    p = os.path.join(os.environ.get("TMPDIR", "/tmp"))
    os.makedirs(p, exist_ok=True)
    return p


def _triangle_count(stl_path):
    with open(stl_path, "rb") as f:
        f.seek(80)
        return int.from_bytes(f.read(4), "little")


def _rebuild_assembly_step(path, shapes, names, ocp, model=MODEL, strict=True):
    """Сборка как Compound из solids: каждое тело — отдельный solid в STEP."""
    from OCP.BRep import BRep_Builder
    from OCP.IFSelect import IFSelect_RetDone
    from OCP.STEPControl import STEPControl_AsIs, STEPControl_Writer
    from OCP.TopoDS import TopoDS_Compound
    comp = TopoDS_Compound()
    builder = BRep_Builder()
    builder.MakeCompound(comp)
    for _, sh in shapes:
        builder.Add(comp, sh)
    writer = STEPControl_Writer()
    writer.Transfer(comp, STEPControl_AsIs)
    if writer.Write(path) != IFSelect_RetDone:
        raise RuntimeError("STEP-сборка не записалась")
    normalize_step(path, names, model=model, strict=strict)


def _silent(fn, *args, **kw):
    """Выполнить запись в дочернем процессе с заглушённым stdout.

    OCCT пишет статистику переноса в C++ `std::cout`: её не перехватить из
    Python (буфер сбрасывается при завершении процесса, когда dup2 уже
    отменён). Форк с `/dev/null` на fd 1 убирает лог полностью, не пряча
    ошибки: исключение в ребёнке даёт ненулевой статус.
    """
    import traceback
    pid = os.fork()
    if pid == 0:
        try:
            devnull = os.open(os.devnull, os.O_WRONLY)
            os.dup2(devnull, 1)
            fn(*args, **kw)
        except BaseException:
            traceback.print_exc()
            os._exit(1)
        os._exit(0)
    _, status = os.waitpid(pid, 0)
    if status != 0:
        raise RuntimeError("запись в дочернем процессе упала (status %d)" % status)


def _write_all_step(out, step_dir, shapes, names, ocp):
    """Все STEP-файлы за один форк: сборка compound + по деталям."""
    asm = os.path.join(out, STEP_HEADER_NAME)
    _rebuild_assembly_step(asm, shapes, names, ocp)
    for (b, sh), name in zip(shapes, names):
        path = os.path.join(step_dir, "%s.step" % b.slug)
        _write_step(path, [sh], [name], ocp)


def _rgb_scaled(color, factor):
    r, g, b = (int(color[i:i + 2], 16) for i in (1, 3, 5))
    return "#%02x%02x%02x" % (int(r * factor), int(g * factor), int(b * factor))


def _mesh_and_render(shapes, ocp, scratch, stl, svg, svg_sec, png, png_sec):
    """Сетка -> STL и два SVG/PNG. Запускается в дочернем процессе."""
    mesh_by_slug = {}
    cut = []
    shell_mesh = []
    for b, sh in shapes:
        tris = _triangles(sh, 0.35, ocp)
        mesh_by_slug[b.slug] = tris
        cut.append((_triangles(_cut_half(sh, ocp), 0.35, ocp),
                    MAT_COLOR.get(b.mat, "#888888")))
        if b.kind == "shell":
            shell_mesh.extend(tris)
    # STL is the printable outer surface; slicer handles the interior fill.
    _write_binary_stl(stl, mesh_by_slug["shell-1-phen"])
    meshes = []
    for b, _ in shapes:
        color = MAT_COLOR.get(b.mat, "#888888")
        if b.kind == "shell":
            color = _rgb_scaled(color, 0.55)
            meshes.append((mesh_by_slug[b.slug], color, 0.08))
        else:
            meshes.append((mesh_by_slug[b.slug], color, 1.0))
    _svg(svg, meshes, 35.0, 22.0, "apool %s: сборка; оболочка ghosted" % MODEL)
    _svg(svg_sec, cut, 90.0, 0.0,
         "apool %s: разрез по оси (плоскость y=0)" % MODEL)
    _png(svg, png)
    _png(svg_sec, png_sec)
    return _triangle_count(stl)


# ---------------------------------------------------------------------------
# РАДИАЛЬНЫЙ АРТИКУЛ (итерация 13): STEP/STL/SVG/PNG для `pyr68_radial`
#
# Почему отдельный блок, а не общий `bodies()`
# --------------------------------------------
# Шарнир и радиальный ход — разные механизмы с разными телами; общий код
# пришлось бы ветвить в каждом правиле, а `Body`/`as_dict`/`cad/model.json`
# шарнира обязаны остаться байт-в-байт (их проверяет tests/test_cad.py и
# `make cad`). Поэтому здесь свой dataclass и свои функции: шарнир не тронут,
# радиальные файлы лежат в cad/radial/ и не пересекаются с его именами.
#
# Правило «тело по массе»
# -----------------------
# Габариты `mass.shapes()` — призмы с fill = 1.0, и их объём НЕ равен
# бюджетной массе: корпус N20 12x11x24 при 3500 кг/м3 — это 11.09 г, а в
# бюджете 10.0; батарея 34x7x13 при 2200 — 6.81 г против 6.0. Поэтому каждое
# тело строится mass-true одним из четырёх правил, и все они выведены из
# `params.py`, `mass.py` и бюджета, а не назначены:
#
#   box     — сжимается ТОНКОЕ измерение габарита (по центру), два других
#             остаются равны габариту: объём = m/rho;
#   tube    — внутренний радиус из массы: r1 = sqrt(r2^2 - m/(rho*pi*L));
#   gear    — толщина из массы при зубе m0.5 и z18 (`pinion_r_mm`);
#   spring  — радиус провода из массы при `RADIAL_SPRING_TURNS` витках;
#   band    — полувысота пояса уже выведена из массы в `mass.py`.
#
# Отсюда сумма CAD сходится с `mass` в окно 0.5 г, а не «примерно».
#
# Что в чертеже УСЛОВНО (и почему не иначе)
# -----------------------------------------
# * зубья рейки не нарезаны: рейка — брусок по массе (высота 1.48 вместо
#   габаритных 1.6), потому что бюджет 1.6 г — это почти полный брусок;
# * пинион нарисован настоящей шестернёй m0.5 z18 (Ø10 по вершинам), а его
#   габарит в PART_SHAPES — коробка 6x6x3: Ø10 в неё не влезает;
# * вал мотора до шестерни, крепление концов направляющей к стенке, стойки
#   рейки и анкеры пружин в `params.py` не заданы и не нарисованы;
# * шов (2.83 г) — масса, а не тело: у него нет посадочной геометрии;
# * груз нарисован сплошным (65 г = rho*pi*11^2*21.78); канал Ø4 под
#   направляющую снял бы 2.15 г и вывел бы замыкание за окно 0.5 г.


RADIAL_MODEL = "apool-pyr68-radial"
RADIAL_KEY = "pyr68_radial"

RADIAL_STEP_NAME = "apool-pyr68-radial.step"
RADIAL_STL_NAME = "apool-pyr68-radial.stl"
RADIAL_SVG_NAME = "apool-pyr68-radial.svg"
RADIAL_SECTION_SVG_NAME = "apool-pyr68-radial-section.svg"
RADIAL_PNG_NAME = "apool-pyr68-radial.png"
RADIAL_SECTION_PNG_NAME = "apool-pyr68-radial-section.png"

# Перекидка (итерация 17): тот же конвейер, свои имена и своя папка.  Файлы
# `cad/radial/` и `cad/*.step` шарнира при этом не трогаются — имена не
# пересекаются, и `make cad` сверяет их sha256 в манифестах.
SPRING_MODEL = "apool-pyr68-spring"
SPRING_STEP_NAME = "apool-pyr68-spring.step"
SPRING_STL_NAME = "apool-pyr68-spring.stl"
SPRING_SVG_NAME = "apool-pyr68-spring.svg"
SPRING_SECTION_SVG_NAME = "apool-pyr68-spring-section.svg"
SPRING_PNG_NAME = "apool-pyr68-spring.png"
SPRING_SECTION_PNG_NAME = "apool-pyr68-spring-section.png"

ARTEFACTS = {
    RADIAL_KEY: {
        "dir": "radial", "model": RADIAL_MODEL, "step": RADIAL_STEP_NAME,
        "stl": RADIAL_STL_NAME, "svg": RADIAL_SVG_NAME,
        "svg_section": RADIAL_SECTION_SVG_NAME, "png": RADIAL_PNG_NAME,
        "png_section": RADIAL_SECTION_PNG_NAME,
    },
    "pyr68_spring": {
        "dir": "spring", "model": SPRING_MODEL, "step": SPRING_STEP_NAME,
        "stl": SPRING_STL_NAME, "svg": SPRING_SVG_NAME,
        "svg_section": SPRING_SECTION_SVG_NAME, "png": SPRING_PNG_NAME,
        "png_section": SPRING_SECTION_PNG_NAME,
    },
}


def artefacts(spec=None):
    """Имена и папка артефактов для артикула (`cad/radial/` или `cad/spring/`)."""
    s = _radial_spec(spec)
    if s.key not in ARTEFACTS:
        raise KeyError("для артикула %r нет чертежа (есть %s)"
                       % (s.key, ", ".join(sorted(ARTEFACTS))))
    return ARTEFACTS[s.key]

def _radial_spec(spec=None):
    """Артикул радиального хода: ключ, объект или None (по умолчанию он)."""
    if spec is None:
        return P.PYR68_RADIAL
    if isinstance(spec, str):
        return P.ARTICLES[spec]
    return spec


def _xyz(p):
    """Габарит `geom.Prism` -> ((x0,x1),(y0,y1),(z0,z1)), мм."""
    if p.kind == "rect":
        rng = {p.axis: (p.lo, p.hi), geom._CROSS[p.axis][0]: (p.a0, p.a1),
               geom._CROSS[p.axis][1]: (p.b0, p.b1)}
    else:
        rng = {p.axis: (p.lo, p.hi)}
        for ax in geom._CROSS[p.axis]:
            rng[ax] = (-p.r2, p.r2)
    if p.kind == "band":
        rad = math.sqrt(max(0.0, p.r2 ** 2 - min(abs(p.lo), abs(p.hi)) ** 2))
        rng["x"] = (-rad, rad)
        rng["y"] = (-rad, rad)
        rng["z"] = (p.lo, p.hi)
    return (rng["x"], rng["y"], rng["z"])


def _inside(inner, outer, tol=1e-6):
    """Вложен ли xyz-габарит `inner` в `outer` (с допуском)."""
    for a, b in zip(inner, outer):
        if a[0] < b[0] - tol or a[1] > b[1] + tol:
            return False
    return True


@dataclass(frozen=True)
class RadialBody:
    """Тело радиальной модели. Длины — мм, масса бюджета — г, плотность — кг/м3.

    `kind`:
      * `shell_half` — полусфера-слой r_in..r_out (up=+1 верх, -1 низ);
      * `band`       — половинка сферического пояса кольца Pb;
      * `tube`       — кольцо r1..r2 вдоль `axis`, lo..hi;
      * `box`        — параллелепипед [a0,a1]x[b0,b1]x[lo,hi] (x, y, z);
      * `gear`       — шестерня-призма по профилю зубьев, ось z;
      * `rack`       — рейка: боковой профиль (x,z) с трапециевидными зубьями,
                       выдавленный по y на b0..b1; lo..hi — x, a0..a1 — z;
      * `spring`     — compound из витков-торов вдоль оси x.
    """

    slug: str
    name: str
    src: str
    body: str            # "car" (ходит с ползуном) | "stator"
    kind: str
    mat: str
    rho: float
    m_budget_g: float
    axis: str = "x"
    lo: float = 0.0
    hi: float = 0.0
    r1: float = 0.0
    r2: float = 0.0
    a0: float = 0.0      # центр по z у пружины
    a1: float = 0.0
    b0: float = 0.0      # центр по y у пружины
    b1: float = 0.0
    r_out: float = 0.0
    r_in: float = 0.0
    up: int = 0
    rebate: bool = False
    env: tuple = ()      # xyz-габарит из mass.shapes()
    teeth: int = 0
    module: float = 0.0
    coils: int = 0
    r_wire: float = 0.0
    r_mean: float = 0.0
    vol: float = 0.0     # аналитический объём для gear/spring, мм3

    def volume_mm3(self):
        """Объём тела по размерам, мм3.  [выведено]"""
        if self.kind == "shell_half":
            v = 2.0 / 3.0 * math.pi * (self.r_out ** 3 - self.r_in ** 3)
            if self.rebate:
                d = P.SEAM_DEPTH_MM
                v -= math.pi * (self.r_out ** 2 - (self.r_out - d) ** 2) \
                    * (P.SEAM_BED_MM / 2.0)
            return v
        if self.kind == "band":
            h = self.hi - self.lo
            return math.pi * ((self.r2 ** 2 - self.r1 ** 2) * h
                              - (self.hi ** 3 - self.lo ** 3) / 3.0)
        if self.kind == "tube":
            return math.pi * max(0.0, self.r2 ** 2 - self.r1 ** 2) * (self.hi - self.lo)
        if self.kind == "box":
            return (self.a1 - self.a0) * (self.b1 - self.b0) * (self.hi - self.lo)
        return self.vol

    def mass_g(self):
        return self.volume_mm3() * self.rho * 1e-6

    def bbox(self):
        if self.kind == "shell_half":
            r = self.r_out
            return ((-r, r), (-r, r), (self.lo, self.hi))
        if self.kind == "band":
            rad = math.sqrt(max(0.0, self.r2 ** 2 - min(abs(self.lo), abs(self.hi)) ** 2))
            return ((-rad, rad), (-rad, rad), (self.lo, self.hi))
        if self.kind == "tube":
            if self.axis == "x":
                return ((self.lo, self.hi), (-self.r2, self.r2), (-self.r2, self.r2))
            return ((-self.r2, self.r2), (-self.r2, self.r2), (self.lo, self.hi))
        if self.kind == "box":
            return ((self.a0, self.a1), (self.b0, self.b1), (self.lo, self.hi))
        if self.kind == "gear":
            return ((-self.r2, self.r2), (-self.r2, self.r2), (self.lo, self.hi))
        if self.kind == "rack":
            return ((self.lo, self.hi), (self.b0, self.b1), (self.a0, self.a1))
        # spring: витки-торы вдоль x
        pitch = (self.hi - self.lo) / max(1, self.coils)
        x0 = self.lo + pitch / 2.0 - self.r_wire
        x1 = self.hi - pitch / 2.0 + self.r_wire
        rr = self.r_mean + self.r_wire
        return ((x0, x1), (self.b0 - rr, self.b0 + rr), (self.a0 - rr, self.a0 + rr))

    def as_dict(self):
        d = asdict(self)
        d.pop("env", None)      # габарит отдаётся ниже как env_mm
        for key in ("lo", "hi", "r1", "r2", "a0", "a1", "b0", "b1", "r_out", "r_in",
                    "r_wire", "r_mean", "vol", "module"):
            d[key] = round(float(d[key]), 4)
        d["rho"] = round(self.rho)
        d["m_budget_g"] = round(self.m_budget_g, 4)
        d["volume_mm3"] = round(self.volume_mm3(), 3)
        d["mass_cad_g"] = round(self.mass_g(), 4)
        d["bbox_mm"] = [[round(v, 4) for v in r] for r in self.bbox()]
        d["env_mm"] = [[round(v, 4) for v in r] for r in self.env] if self.env else []
        return d


def _tube_r1(r2, m_g, rho, length):
    """Внутренний радиус трубы из бюджета массы: r1 = sqrt(r2^2 - m/(rho*pi*L))."""
    if length <= 0.0 or rho <= 0.0:
        return 0.0
    area = m_g / (rho * 1e-6) / length          # мм2 материала
    if area <= 0.0:
        return r2
    return math.sqrt(max(0.0, r2 * r2 - area / math.pi))


def _box_true(env_xyz, m_g, rho):
    """Коробка по массе: тонкое измерение габарита сжимается (по центру).

    Возвращает ((x0,x1),(y0,y1),(z0,z1)).  [выведено]
    """
    ext = [env_xyz[i][1] - env_xyz[i][0] for i in range(3)]
    vol = ext[0] * ext[1] * ext[2]
    f = 1.0
    if vol > 0.0 and m_g > 0.0 and rho > 0.0:
        f = min(1.0, m_g / (vol * rho * 1e-6))
    k = min(range(3), key=lambda i: ext[i])     # тонкое измерение
    c = 0.5 * (env_xyz[k][0] + env_xyz[k][1])
    h = ext[k] * f
    out = [list(env_xyz[i]) for i in range(3)]
    out[k] = [c - h / 2.0, c + h / 2.0]
    return tuple(tuple(v) for v in out)


def gear_profile(r_pitch_mm, module_mm):
    """Контур прямозубой шестерни: (точки [(x, y)], z, r_вершины, r_впадины).

    Зуб — трапеция: половина шага 10° при z18, вершина уже впадины. Эвольвента
    не строится: для компоновочного чертежа важен габарит и число зубьев.
    """
    teeth = int(round(2.0 * r_pitch_mm / module_mm))
    r_a = r_pitch_mm + module_mm
    r_f = r_pitch_mm - 1.25 * module_mm
    pa = 2.0 * math.pi / teeth
    pts = []
    for k in range(teeth):
        c = k * pa
        for rr, d in ((r_f, -0.45 * pa), (r_a, -0.22 * pa),
                      (r_a, 0.22 * pa), (r_f, 0.45 * pa)):
            a = c + d
            pts.append((rr * math.cos(a), rr * math.sin(a)))
        for frac in (0.6, 0.85):                # дуга впадины до следующего зуба
            a = c + 0.45 * pa + frac * (pa - 0.9 * pa)
            pts.append((r_f * math.cos(a), r_f * math.sin(a)))
    return pts, teeth, r_a, r_f


def rack_profile(x0, x1, z0, z1, module_mm, teeth):
    """Боковой профиль рейки (x,z) с трапециевидными зубьями.  [выведено]

    Шаг — `(x1−x0)/teeth`, т.е. тот же, что у шестерни (`π·module` при
    teeth = round(L/(π·module))). Зуб: впадина (root = z1 − module) →
    вершина (z1) с половинами 0.45 и 0.22 шага — те же дроби, что у
    `gear_profile`, поэтому рейка и пинион зацепляются одним модулем.
    Возвращает (точки в порядке обхода, root, pitch).
    """
    L = x1 - x0
    pitch = L / teeth
    root = z1 - module_mm
    top = []
    for k in range(teeth):
        c = x0 + (k + 0.5) * pitch
        top.append((c - 0.45 * pitch, root))
        top.append((c - 0.22 * pitch, z1))
        top.append((c + 0.22 * pitch, z1))
        top.append((c + 0.45 * pitch, root))
    pts = [(x0, z0), (x1, z0)] + list(reversed(top))
    return pts, root, pitch


def rack_volume_mm3(x0, x1, z0, z1, module_mm, teeth, width_mm):
    """Объём рейки по профилю: тело + трапеции зубьев.  [выведено]

    Площадь зуба = ((0.45+0.22)·pitch/2)·module; тело — (root−z0)·L.
    Проверяется независимой формулой в тесте, поэтому это не «назначенная» масса.
    """
    L = x1 - x0
    pitch = L / teeth
    root = z1 - module_mm
    tooth = 0.67 * pitch * module_mm
    return width_mm * (L * (root - z0) + teeth * tooth)


def gear_area_mm2(r_pitch_mm, module_mm):
    """Площадь контура шестерни по формуле шнурков (shoelace), мм2."""
    pts = gear_profile(r_pitch_mm, module_mm)[0]
    s = 0.0
    for i in range(len(pts)):
        x0, y0 = pts[i]
        x1, y1 = pts[(i + 1) % len(pts)]
        s += x0 * y1 - x1 * y0
    return abs(s) / 2.0


def _spring_wire_r(coil_od, turns, m_g, rho, length):
    """Радиус провода пружины из массы: turns*2*pi^2*(od/2 - r)*r^2 = m/rho.

    Виfтка — тор: V = 2*pi^2*R_mean*r^2, R_mean = od/2 - r. Левая часть монотонна
    по r, поэтому бисекция; шаг витка length/turns проверяется отдельно.
    """
    target = m_g / (rho * 1e-6)                  # мм3
    lo, hi = 1e-4, coil_od / 2.0 - 1e-4
    for _ in range(200):
        mid = 0.5 * (lo + hi)
        v = turns * 2.0 * math.pi ** 2 * (coil_od / 2.0 - mid) * mid * mid
        if v < target:
            lo = mid
        else:
            hi = mid
    return 0.5 * (lo + hi)


def _radial_shell(s):
    """Полусферы оболочки с шовным вырезом: по телу на слой и полюс.

    Шовный вырез — кольцевая ступенька на наружной поверхности у экватора:
    глубина SEAM_BED/2 = 0.5 мм, ширина SEAM_BED = 1.0 мм. Она снимается только
    с наружного слоя (PHEN); алюминиевый слой доходит до плоскости шва, поэтому
    в вырезе видна его кромка — так шов и выглядит в сборке.
    """
    out = []
    lm = mass.layer_masses_g(s)
    ro = s.D_mm / 2.0
    for i, (mat, t) in enumerate(s.layers):
        ri = ro - t
        for up in (1, -1):
            out.append(RadialBody(
                slug="shell-%s-%s" % ("up" if up > 0 else "low", mat.lower()),
                name="оболочка %s %.1f мм (%s)" % (mat, t, "верх" if up > 0 else "низ"),
                src="", body="stator", kind="shell_half",
                mat=mat, rho=mass.material_rho(mat), m_budget_g=lm[i] / 2.0,
                lo=0.0 if up > 0 else -ro, hi=ro if up > 0 else 0.0,
                r_out=ro, r_in=ri, up=up, rebate=(i == 0)))
        ro = ri
    return out


def _radial_ring(s):
    """Половинки сферического пояса кольца Pb (шов 1 мм вычтен)."""
    rh = mass.ring_half_height_mm(s)
    bed = P.SEAM_BED_MM / 2.0
    out = []
    for lo, hi, tag, slug in ((-rh, -bed, "низ", "ballast-ring-low"),
                              (bed, rh, "верх", "ballast-ring-high")):
        out.append(RadialBody(slug=slug, name="кольцо Pb (%s)" % tag, src="",
                              body="stator", kind="band", mat="PB", rho=P.PB_RHO,
                              m_budget_g=mass.ring_g(s) / 2.0, lo=lo, hi=hi,
                              r1=mass.ring_inner_r_mm(s), r2=mass.ring_outer_r_mm(s)))
    return out


def _radial_parts(s):
    """Детали механизма из `mass.shapes()`: 11 позиций бюджета + ползун."""
    shapes = {sh.name: sh for sh in mass.shapes(s)}
    out = []

    # --- груз-ползун: цилиндр Ø22 x 21.78 в ПАРКОВКЕ (центр в нуле); габарит
    # mass.shapes — заметание по x ±22.94, поэтому env хранится отдельно.
    sh = shapes["груз-ползун (заметание)"]
    L, r2 = s.load_len_mm, mass.radial_load_r_mm(s)
    # Канал под направляющую — реальное отверстие, а не подгонка стенки:
    # r1 = Øbore/2, объём π(r2²−r1²)L даёт честные 62.844 г (итерация 15).
    out.append(RadialBody(
        slug="load", name="груз-ползун Ø%.0f×%.2f (канал Ø%.1f)"
                         % (2.0 * r2, L, s.load_bore_mm), src=sh.src,
        body="car", kind="tube", mat="STEEL", rho=sh.rho, m_budget_g=sh.m_g,
        axis="x", lo=-L / 2.0, hi=L / 2.0,
        r1=s.load_bore_mm / 2.0, r2=r2, env=_xyz(sh)))

    # --- направляющая и каретка: трубы, стенка из массы
    for name, slug, mach, body in (
            ("направляющая Al Ø4", "guide", "направляющая Ø4", "stator"),
            ("каретка Al Ø22", "carriage", "каретка Ø22", "car")):
        sh = shapes[name]
        (x0, x1), _, _ = _xyz(sh)
        r2 = sh.r2
        L = x1 - x0
        out.append(RadialBody(
            slug=slug, name=mach, src=sh.name, body=body, kind="tube",
            mat=_mat_for(sh.rho), rho=sh.rho, m_budget_g=sh.m_g, axis="x",
            lo=x0, hi=x1, r1=_tube_r1(r2, sh.m_g, sh.rho, L), r2=r2,
            env=_xyz(sh)))

    if "пинион m0.5 z18" in shapes:
        out.extend(_rack_parts(s, shapes))
    else:
        out.extend(_toggle_parts(s, shapes))

    # --- коробки: мотор, энкодер, батарея, плата, провод
    for name, slug, mat, body, label in (
            ("мотор N20 (радиальный)", "motor", "MOTOR", "stator", "мотор N20"),
            ("энкодер AS5600 (радиальный)", "encoder", "MISC", "stator",
             "энкодер AS5600"),
            ("батарея 1S 200 мА·ч (радиальная)", "battery", "BATT", "stator",
             "батарея 1S 200 мА·ч"),
            ("плата ESP32-C3, IMU, DRV8833 (радиальная)", "pcb", "PCB", "stator",
             "плата ESP32-C3"),
            ("провод, разъём, клей, крепёж (радиальный)", "wiring", "MISC", "stator",
             "провод и крепёж")):
        sh = shapes[name]
        box = _box_true(_xyz(sh), sh.m_g, sh.rho)
        out.append(RadialBody(
            slug=slug, name=label, src=sh.name, body=body, kind="box", mat=mat,
            rho=sh.rho, m_budget_g=sh.m_g, axis=sh.axis,
            a0=box[0][0], a1=box[0][1], b0=box[1][0], b1=box[1][1],
            lo=box[2][0], hi=box[2][1], env=_xyz(sh)))
    return out


def _rack_parts(s, shapes):
    """Рейка, пинион, детент и две пружины возврата (артикул pyr68_radial).

    Вынесено из `_radial_parts` без изменений, чтобы перекидка (итерация 17)
    могла заменить этот узел своим, а тела радиального артикула остались
    байт-в-байт теми же: `make cad` сверяет sha256 в `cad/radial/manifest.json`.
    """
    out = []

    # --- магнит детента: кольцо на оси x, стенка из массы
    sh = shapes["магнит детента"]
    (x0, x1), _, _ = _xyz(sh)
    out.append(RadialBody(
        slug="detent", name="магнит детента", src=sh.name, body="car", kind="tube",
        mat="MAG", rho=sh.rho, m_budget_g=sh.m_g, axis="x", lo=x0, hi=x1,
        r1=_tube_r1(sh.r2, sh.m_g, sh.rho, x1 - x0), r2=sh.r2, env=_xyz(sh)))

    # --- шестерня: настоящий зуб m0.5, z18; толщина из массы
    sh = shapes["пинион m0.5 z18"]
    (x0, x1), (y0, y1), (z0, z1) = _xyz(sh)
    module = P.MS_RACK_PINION_MODULE
    _, teeth, r_a, r_f = gear_profile(s.pinion_r_mm, module)
    t_env = z1 - z0
    area = gear_area_mm2(s.pinion_r_mm, module)
    t = min(t_env, sh.m_g / (sh.rho * 1e-6 * area))
    out.append(RadialBody(
        slug="pinion", name="пинион m0.5 z%d" % teeth, src=sh.name, body="stator",
        kind="gear", mat="STEEL", rho=sh.rho, m_budget_g=sh.m_g, axis="z",
        lo=z0, hi=z0 + t, r1=r_f, r2=r_a, teeth=teeth, module=module,
        vol=area * t, env=_xyz(sh)))

    # --- пружины: два тела, витки-торы вдоль x, провод из массы
    sh = shapes["пружина возврата (2 шт)"]
    out.extend(_spring_bodies(s, sh))

    # --- рейка: не брусок, а боковой профиль с нарезанными зубьями m0.5.
    # Масса бюджета (1.3701 г) выведена из профиля: тело 45.9×3×1.1 плюс
    # 29 трапеций 0.5 мм; на брусок 45.9×3×1.6 приходилось 1.73 г.
    sh = shapes["рейка стальная m0.5"]
    (x0, x1), (y0, y1), (z0, z1) = _xyz(sh)
    module = P.MS_RACK_PINION_MODULE
    teeth = max(1, int(round((x1 - x0) / (math.pi * module))))
    vol = rack_volume_mm3(x0, x1, z0, z1, module, teeth, y1 - y0)
    out.append(RadialBody(
        slug="rack", name="рейка m0.5 z%d (зубья)" % teeth, src=sh.name,
        body="car", kind="rack", mat="STEEL", rho=sh.rho, m_budget_g=sh.m_g,
        axis="x", lo=x0, hi=x1, a0=z0, a1=z1, b0=y0, b1=y1,
        teeth=teeth, module=module, vol=vol, env=_xyz(sh)))

    return out


def _spring_bodies(s, sh):
    """Две пружины возврата: витки-торы вдоль x в кармане снизу.

    Габарит `mass.shapes` — коробка 16x16x4 (карман). Ось пружины — x (ход
    ползуна), диаметр витка — тонкое измерение кармана (4 мм), центры по y —
    ±0.75·диаметр, число витков — `params.RADIAL_SPRING_TURNS`.
    """
    (x0, x1), (y0, y1), (z0, z1) = _xyz(sh)
    length = x1 - x0
    coil_od = min(y1 - y0, z1 - z0)
    coils = int(P.RADIAL_SPRING_TURNS)
    each = sh.m_g / 2.0
    r_w = _spring_wire_r(coil_od, coils, each, 7850.0, length)
    r_mean = coil_od / 2.0 - r_w
    zc = 0.5 * (z0 + z1)
    yc = 0.75 * coil_od
    out = []
    for k, y in enumerate((-yc, yc)):
        out.append(RadialBody(
            slug="spring-%d" % (k + 1), name="пружина возврата %d (витков %d)" % (k + 1, coils),
            src=sh.name, body="stator", kind="spring", mat="STEEL", rho=7850.0,
            m_budget_g=each, axis="x", lo=x0, hi=x1, a0=zc, b0=y,
            coils=coils, r_wire=r_w, r_mean=r_mean, r_out=r_mean + r_w,
            vol=coils * 2.0 * math.pi ** 2 * r_mean * r_w * r_w, env=_xyz(sh)))
    return out


def _toggle_parts(s, shapes):
    """Узел перекидки: коромысло, собачка, пружины, соленоид, упор, гаситель, шайбы.

    Все тела mass-true: габарит из `mass.shapes()` (он же проверяется на
    попадание в полость), а масса — из объёма и плотности бюджета.  Поэтому
    сумма CAD сходится с `params.py` не «примерно», а в окно 0.5 г.

    Что в чертеже УСЛОВНО:
    * виток пружины нарисован тором постоянного радиуса провода — реальная
      пружина сжатия имеет поджатые концы, и на 9.4 мм хода её сила не строго
      линейна (в модели — линейная `toggle_k_n_per_mm`);
    * соленоид — труба Ø8 без катушки, ярма и плунжера: плунжер ходит внутрь и
      в чертёж не выведен, потому что его ход задаёт защёлка, а не бюджет масс;
    * эластомер упора — кольцо 2×Ø12 сплошным телом: профиль канавки и посадка
      в упор не заданы;
    * коромысло и собачка — бруски по габариту бюджета (4×7×2 и 5.5×4×2):
      ось качания, цапфы и пружина собачки в бюджет не входят.
    """
    out = []

    # --- бруски: коромысло и собачка (масса = объём × плотность, совпадает)
    for name, slug, label, body in (
            ("коромысло перекидное", "lever", "коромысло перекидное", "stator"),
            ("защёлка-собачка", "sear", "защёлка-собачка", "stator")):
        sh = shapes[name]
        (x0, x1), (y0, y1), (z0, z1) = _xyz(sh)
        out.append(RadialBody(
            slug=slug, name=label, src=sh.name, body=body, kind="box", mat="STEEL",
            rho=sh.rho, m_budget_g=sh.m_g, axis="x",
            a0=x0, a1=x1, b0=y0, b1=y1, lo=z0, hi=z1, env=_xyz(sh)))

    # --- две пружины перекидки: витки-торы вдоль x, провод из массы
    springs = [shapes["пружина перекидная #1"], shapes["пружина перекидная #2"]]
    coils = int(P.RADIAL_SPRING_TURNS)
    for k, sh in enumerate(springs):
        (x0, x1), _, (z0, z1) = _xyz(sh)
        yc = 0.5 * (sh.a0 + sh.a1)          # у rect на оси x: a — y, b — z
        zc = 0.5 * (sh.b0 + sh.b1)
        each = sh.m_g
        coil_od = min(sh.b1 - sh.b0, z1 - z0)
        r_w = _spring_wire_r(coil_od, coils, each, sh.rho, x1 - x0)
        r_mean = coil_od / 2.0 - r_w
        out.append(RadialBody(
            slug="spring-toggle-%d" % (k + 1),
            name="пружина перекидки %d (витков %d)" % (k + 1, coils),
            src=sh.name, body="stator", kind="spring", mat="STEEL", rho=sh.rho,
            m_budget_g=each, axis="x", lo=x0, hi=x1, a0=zc, b0=yc,
            coils=coils, r_wire=r_w, r_mean=r_mean, r_out=r_mean + r_w,
            vol=coils * 2.0 * math.pi ** 2 * r_mean * r_w * r_w, env=_xyz(sh)))

    # --- соленоид: труба Ø8 вдоль z, стенка из массы (катушка + гильза)
    sh = shapes["соленоид Ø8×11"]
    _, _, (z0, z1) = _xyz(sh)
    out.append(RadialBody(
        slug="solenoid", name="соленоид Ø8×11", src=sh.name, body="stator",
        kind="tube", mat="MISC", rho=sh.rho, m_budget_g=sh.m_g, axis="z",
        lo=z0, hi=z1, r1=_tube_r1(sh.r2, sh.m_g, sh.rho, z1 - z0), r2=sh.r2,
        env=_xyz(sh)))

    # --- упор и гаситель: кольца на оси x, стенка = бюджет (r1 задан каналом)
    for name, slug, label, mat in (
            ("эластомер упора", "bumper", "эластомер упора Ø12", "ELAST"),
            ("упор жёсткий Al", "stop", "упор жёсткий Al", "Al")):
        sh = shapes[name]
        (x0, x1), _, _ = _xyz(sh)
        out.append(RadialBody(
            slug=slug, name=label, src=sh.name, body="stator", kind="tube",
            mat=mat, rho=sh.rho, m_budget_g=sh.m_g, axis="x", lo=x0, hi=x1,
            r1=sh.r1, r2=sh.r2, env=_xyz(sh)))

    # --- балансировочные шайбы: кольца на полюсах −x и −z
    for name, slug, axis in (
            ("шайба балансировочная (задний полюс)", "washer-rear", "x"),
            ("шайба балансировочная (нижний полюс)", "washer-bottom", "z")):
        sh = shapes[name]
        lo_hi = _xyz(sh)[0] if axis == "x" else _xyz(sh)[2]
        out.append(RadialBody(
            slug=slug, name=name.replace("шайба балансировочная", "шайба"), src=sh.name,
            body="stator", kind="tube", mat="STEEL", rho=sh.rho, m_budget_g=sh.m_g,
            axis=axis, lo=lo_hi[0], hi=lo_hi[1], r1=sh.r1, r2=sh.r2, env=_xyz(sh)))
    return out


def radial_bodies(spec=None):
    """Все тела радиальной модели: 4 полусферы + кольцо + 15 деталей.  [выведено]"""
    s = _radial_spec(spec)
    return tuple(_radial_shell(s) + _radial_ring(s) + _radial_parts(s))


def radial_mates(spec=None):
    """Объявленные посадки радиального узла: пары slug'ов из `mass.mates()`."""
    s = _radial_spec(spec)
    by_src = {}
    for b in radial_bodies(s):
        if b.src:
            by_src.setdefault(b.src, []).append(b.slug)
    # ползун — не позиция бюджета (`load_g`), но в `mass.mates()` он назван по
    # своему габариту: без этой строки все его посадки выпадают
    by_src.setdefault("груз-ползун (заметание)", []).append("load")
    out = set()
    for a, b in mass.mates(s):
        for x in by_src.get(a, ()):
            for y in by_src.get(b, ()):
                if x != y:
                    out.add(frozenset((x, y)))
    # Слои оболочки склеены: PHEN 32.5..34 лежит НА Al 30..32.5 (общая
    # поверхность r=32.5), полусферы сходятся по плоскости шва z=0. В
    # `mass.mates()` этих пар нет — mass не делит оболочку на слои, — но в CAD
    # это контакт по построению, а не интерференция и не «зазор 0».
    for mat, _t in s.layers:
        m = mat.lower()
        out.add(frozenset(("shell-up-%s" % m, "shell-low-%s" % m)))
    for up in ("up", "low"):
        out.add(frozenset(("shell-%s-phen" % up, "shell-%s-al" % up)))
    return tuple(sorted(tuple(sorted(p)) for p in out))


def radial_verify(bs, spec=None):
    """Инварианты тел: состав, масса, габарит в полости, посадки.  [выведено]"""
    s = _radial_spec(spec)
    errs = []
    if not bs:
        return ["пустая модель"]

    # 1. состав: каждая позиция mass.shapes() представлена, лишних нет
    want = {sh.src for sh in mass.shapes(s) if sh.src}
    have = {b.src for b in bs if b.src}
    if want != have:
        errs.append("состав деталей не совпал: нет %r, лишние %r"
                    % (sorted(want - have), sorted(have - want)))
    # 2. полусферы: по одной на слой и полюс
    halves = [b for b in bs if b.kind == "shell_half"]
    if len(halves) != 2 * len(s.layers):
        errs.append("полусфер %d, ожидалось %d" % (len(halves), 2 * len(s.layers)))
    # 3. масса: тела + шов против номинала (окно TOL_TOTAL_G = 0.5 г)
    total = math.fsum(b.mass_g() for b in bs) + mass.seam_g(s)
    if abs(total - s.M_g) > TOL_TOTAL_G:
        errs.append("масса CAD %.3f г + шов %.3f г = %.3f г, номинал %.1f г"
                    % (math.fsum(b.mass_g() for b in bs), mass.seam_g(s), total, s.M_g))
    # 4. каждая деталь в своём окне против бюджета
    for b in bs:
        if b.m_budget_g <= 0.0:
            continue
        if abs(b.mass_g() - b.m_budget_g) > SLACK_PART * b.m_budget_g:
            errs.append("%s: %.3f г по геометрии, %.3f г в бюджете"
                        % (b.slug, b.mass_g(), b.m_budget_g))
    # 5. тело не выходит за свой габарит из mass.shapes()
    for b in bs:
        if not b.env:
            continue
        if b.kind in ("gear", "rack"):
            # шестерня и рейка рисуются профилем зубьев: проверяется ПОЛНЫЙ
            # bbox (у пиниона Ø10 по вершинам, у рейки зубья до z1)
            if not _inside(b.bbox(), b.env, tol=1e-6):
                errs.append("%s: габарит CAD %r не влезает в габарит mass.shapes %r"
                            % (b.slug, b.bbox(), b.env))
            continue
        if not _inside(b.bbox(), b.env, tol=1e-6):
            errs.append("%s: габарит CAD %r не влезает в габарит mass.shapes %r"
                        % (b.slug, b.bbox(), b.env))
    # 6. канал ползуна: соосен направляющей (иначе ползун не ходит)
    if abs(s.load_bore_offset_mm) > 0.05:
        errs.append("канал ползуна сдвинут на %.3f мм от оси направляющей (окно 0.05)"
                    % s.load_bore_offset_mm)
    # 7. геометрическая компоновка — тем же источником, что geom.py
    rep = mass.layout(s, clearance_mm=0.0)
    if not rep.assembles:
        errs.append("geom.py: пересечения тел %r" % (rep.body_cross,))
    return errs


def radial_model(spec=None):
    """Инварианты радиальной модели без OCP: тела и суммы.  [выведено]"""
    s = _radial_spec(spec)
    bs = radial_bodies(s)
    total = math.fsum(b.mass_g() for b in bs)
    return {
        "model": artefacts(s)["model"],
        "spec": s.key,
        "rev": P.REV,
        "date": P.DATE,
        "d_mm": s.D_mm,
        "m_g": s.M_g,
        "r_in_mm": mass.inner_r_mm(s),
        "stroke_mm": s.stroke_mm,
        "bodies": [b.as_dict() for b in bs],
        "totals": {
            "bodies": len(bs),
            "mass_model_g": round(total, 3),
            "seam_g": round(mass.seam_g(s), 3),
            "mass_with_seam_g": round(total + mass.seam_g(s), 3),
            "closure_g": round(total + mass.seam_g(s) - s.M_g, 4),
            "cavity_mm3": round(4.0 / 3.0 * math.pi * mass.inner_r_mm(s) ** 3, 1),
            "solid_sum_mm3": round(math.fsum(b.volume_mm3() for b in bs), 1),
            "interior_sum_mm3": round(math.fsum(b.volume_mm3() for b in bs
                                                if b.kind != "shell_half"), 1),
            "mechanism_g": round(math.fsum(p.m_g for p in s.parts), 2),
        },
        "mates": [list(p) for p in radial_mates(s)],
        "errors": radial_verify(bs, s),
    }


def radial_check(doc, spec=None):
    """Сверить model.json радиальной модели с единым источником.  [выведено]"""
    s = _radial_spec(spec)
    errs = []
    fresh = radial_bodies(s)
    got = doc.get("bodies") or []
    if len(got) != len(fresh):
        errs.append("тел в модели %d, по params.py %d" % (len(got), len(fresh)))
    by_slug = {b["slug"]: b for b in got}
    for want in fresh:
        have = by_slug.get(want.slug)
        if have is None:
            errs.append("нет тела %s (%s)" % (want.slug, want.name))
            continue
        exp = want.as_dict()
        for key, val in exp.items():
            if key in ("rho", "m_budget_g", "volume_mm3", "mass_cad_g"):
                if abs(float(have.get(key, 0)) - float(val)) > 1e-3 * max(1.0, abs(val)):
                    errs.append("%s.%s: %r в модели, %r по params.py"
                                % (want.slug, key, have.get(key), val))
            elif isinstance(val, (int, float)):
                if abs(float(have.get(key, 0)) - float(val)) > 2e-3:
                    errs.append("%s.%s: %.4f в модели, %.4f по params.py"
                                % (want.slug, key, float(have.get(key, 0)), val))
            elif isinstance(val, list) and val and isinstance(val[0], list):
                flat_w = [x for r in val for x in r]
                flat_h = [x for r in (have.get(key) or []) for x in r]
                if len(flat_w) != len(flat_h) or any(
                        abs(a - b) > 2e-3 for a, b in zip(flat_w, flat_h)):
                    errs.append("%s.%s: %r в модели, %r по params.py"
                                % (want.slug, key, have.get(key), val))
            elif val != have.get(key):
                errs.append("%s.%s: %r в модели, %r по params.py"
                            % (want.slug, key, have.get(key), val))

    tot = doc.get("totals") or {}
    fresh_tot = radial_model(s)["totals"]
    # суммы считаются детерминированно, поэтому допуск абсолютный: 0.05 г на
    # массу (это уже 20% окна 0.5 г) и 0.01 г на замыкание
    for key in ("bodies", "mass_model_g", "seam_g", "mass_with_seam_g", "closure_g"):
        tol_tot = 0.01 if key == "closure_g" else 0.05
        if abs(float(tot.get(key, 0)) - float(fresh_tot[key])) > tol_tot:
            errs.append("итог %s: %r в модели, %r по params.py"
                        % (key, tot.get(key), fresh_tot[key]))
    if abs(float(tot.get("closure_g", 9.0))) > TOL_TOTAL_G:
        errs.append("замыкание %.3f г вышло из окна %.1f г"
                    % (float(tot.get("closure_g", 0.0)), TOL_TOTAL_G))
    if tot.get("bodies") != len(fresh):
        errs.append("счётчик тел %r" % (tot.get("bodies"),))
    if not doc.get("checks", {}).get("interference") == []:
        errs.append("интерференций должно быть ноль: %r"
                    % (doc.get("checks", {}).get("interference"),))
    if doc.get("spec") != s.key:
        errs.append("модель собрана для %r, артикул %r" % (doc.get("spec"), s.key))
    if doc.get("rev") != P.REV:
        errs.append("ревизия модели %r, в params.py %r" % (doc.get("rev"), P.REV))
    if fresh:
        from dataclasses import fields as _fields
        names = {f.name for f in _fields(RadialBody)}
        rebuilt = [RadialBody(**{k: v for k, v in bd.items() if k in names})
                   for bd in got]
        errs.extend(radial_verify(tuple(rebuilt), s))
    return errs


# --- радиальная модель: тела, экспорт, проверки -----------------------------

def _bbox_opt(shape, ocp):
    """Точный габарит (AddOptimal): у тора обычный Bnd_Box шире на 0.17 мм на
    контрольных точках, и проверка «ядро против формулы» ложно падала."""
    box = ocp["Bnd_Box"]()
    ocp["BRepBndLib"].AddOptimal_s(shape, box, False, False)
    lo, hi = box.CornerMin(), box.CornerMax()
    return [[lo.X(), lo.Y(), lo.Z()], [hi.X(), hi.Y(), hi.Z()]]


def _cyl_axis(ocp, axis, lo, hi, r):
    """Цилиндр r вдоль `axis` от lo до hi (радиальные тела живут и по x)."""
    org = {"x": (lo, 0.0, 0.0), "y": (0.0, lo, 0.0), "z": (0.0, 0.0, lo)}[axis]
    d = {"x": (1.0, 0.0, 0.0), "y": (0.0, 1.0, 0.0), "z": (0.0, 0.0, 1.0)}[axis]
    return ocp["BRepPrimAPI_MakeCylinder"](
        ocp["gp_Ax2"](ocp["gp_Pnt"](*org), ocp["gp_Dir"](*d)), r, hi - lo).Shape()


def _rsolid(b, ocp):
    """B-rep тело по размерам `RadialBody`. Единственное место геометрии OCP."""
    Cut = ocp["BRepAlgoAPI_Cut"]
    Pnt, Dir, Ax2, Trsf, Vec = (ocp["gp_Pnt"], ocp["gp_Dir"], ocp["gp_Ax2"],
                               ocp["gp_Trsf"], ocp["gp_Vec"])
    if b.kind == "shell_half":
        sh = Cut(ocp["BRepPrimAPI_MakeSphere"](b.r_out).Shape(),
                 ocp["BRepPrimAPI_MakeSphere"](b.r_in).Shape()).Shape()
        # срезать противоположную полусферу: верх — оставить z >= 0, низ — z <= 0
        box = (ocp["BRepPrimAPI_MakeBox"](Pnt(-300, -300, -300), 600, 600, 300)
               if b.up > 0 else
               ocp["BRepPrimAPI_MakeBox"](Pnt(-300, -300, 0), 600, 600, 300))
        sh = Cut(sh, box.Shape()).Shape()
        if b.rebate:
            # шовный вырез: кольцевая ступенька на наружной поверхности у экватора
            h = P.SEAM_BED_MM
            ring = Cut(_cyl_axis(ocp, "z", -h / 2.0, h / 2.0, b.r_out + 1.0),
                       _cyl_axis(ocp, "z", -h / 2.0, h / 2.0,
                                 b.r_out - P.SEAM_DEPTH_MM)).Shape()
            sh = Cut(sh, ring).Shape()
        return sh
    if b.kind == "band":
        slab = ocp["BRepPrimAPI_MakeBox"](Pnt(-300, -300, b.lo), 600, 600,
                                          b.hi - b.lo).Shape()
        shell = ocp["BRepAlgoAPI_Common"](
            ocp["BRepPrimAPI_MakeSphere"](b.r2).Shape(), slab).Shape()
        return Cut(shell, _cyl_axis(ocp, "z", b.lo, b.hi, b.r1)).Shape()
    if b.kind == "tube":
        outer = _cyl_axis(ocp, b.axis, b.lo, b.hi, b.r2)
        if b.r1 <= 0.0:
            return outer
        return Cut(outer, _cyl_axis(ocp, b.axis, b.lo, b.hi, b.r1)).Shape()
    if b.kind == "box":
        return ocp["BRepPrimAPI_MakeBox"](Pnt(b.a0, b.b0, b.lo),
                                          b.a1 - b.a0, b.b1 - b.b0,
                                          b.hi - b.lo).Shape()
    if b.kind == "gear":
        pts = gear_profile(b.r1 + 1.25 * b.module, b.module)[0]
        poly = ocp["BRepBuilderAPI_MakePolygon"]()
        for x, y in pts:
            poly.Add(Pnt(x, y, 0.0))
        poly.Close()
        face = ocp["BRepBuilderAPI_MakeFace"](poly.Wire()).Face()
        t = b.hi - b.lo
        prism = ocp["BRepPrimAPI_MakePrism"](face, Vec(0, 0, t)).Shape()
        tr = Trsf()
        tr.SetTranslation(Vec(0, 0, b.lo))
        return ocp["BRepBuilderAPI_Transform"](prism, tr, True).Shape()
    if b.kind == "rack":
        pts, _root, _pitch = rack_profile(b.lo, b.hi, b.a0, b.a1, b.module, b.teeth)
        poly = ocp["BRepBuilderAPI_MakePolygon"]()
        for x, z in pts:
            poly.Add(Pnt(x, b.b0, z))
        poly.Close()
        face = ocp["BRepBuilderAPI_MakeFace"](poly.Wire()).Face()
        return ocp["BRepPrimAPI_MakePrism"](face, Vec(0, b.b1 - b.b0, 0)).Shape()
    if b.kind == "spring":
        comp = ocp["TopoDS_Compound"]()
        builder = ocp["BRep_Builder"]()
        builder.MakeCompound(comp)
        pitch = (b.hi - b.lo) / max(1, b.coils)
        for i in range(b.coils):
            x = b.lo + pitch * (i + 0.5)
            builder.Add(comp, ocp["BRepPrimAPI_MakeTorus"](
                Ax2(Pnt(x, b.b0, b.a0), Dir(1, 0, 0)), b.r_mean, b.r_wire).Shape())
        return comp
    raise ValueError("нет OCP-сборки для радиального kind %r" % b.kind)


def _radial_printable_shell(s, ocp):
    """Печатаемое тело оболочки: наружный слой целиком минус шовная канавка.

    STEP отдаёт полусферы по отдельности (их печатают и склеивают), а STL —
    одну замкнутую оболочку без внутреннего алюминия: иначе в файле оказались
    бы совпадающие поверхности слоёв и проверка замкнутости стала бы ложной.
    """
    mat, t = s.layers[0]
    ro = s.D_mm / 2.0
    ri = ro - t
    Cut = ocp["BRepAlgoAPI_Cut"]
    sh = Cut(ocp["BRepPrimAPI_MakeSphere"](ro).Shape(),
             ocp["BRepPrimAPI_MakeSphere"](ri).Shape()).Shape()
    h = P.SEAM_BED_MM
    ring = Cut(_cyl_axis(ocp, "z", -h / 2.0, h / 2.0, ro + 1.0),
               _cyl_axis(ocp, "z", -h / 2.0, h / 2.0,
                         ro - P.SEAM_DEPTH_MM)).Shape()
    return Cut(sh, ring).Shape()


def _write_all_radial_step(out, step_dir, shapes, names, ocp,
                           step_name=RADIAL_STEP_NAME, model=RADIAL_MODEL):
    """STEP сборки артикула и по деталям — за один форк."""
    _rebuild_assembly_step(os.path.join(out, step_name), shapes, names,
                           ocp, model=model, strict=False)
    for (b, sh), name in zip(shapes, names):
        _write_step(os.path.join(step_dir, "%s.step" % b.slug), [sh], [name],
                    ocp, model=model, strict=False)


def _radial_mesh_and_render(shell, shapes, ocp, scratch, stl, svg, svg_sec,
                            png, png_sec, title="apool pyr68_radial",
                            model=RADIAL_MODEL):
    """STL печатаемой оболочки + два SVG/PNG сборки (артикул задан `title`)."""
    tris = _triangles(shell, 0.35, ocp)
    _write_binary_stl(stl, tris, model=model)
    meshes, cut = [], []
    for b, sh in shapes:
        # у пружины тор Ø1.4: при angular 0.35 OCC даёт 2592 треугольника на
        # виток (26k на пружину) и SVG пухнет до мегабайт. 1.0 рад — 338/виток,
        # на глаз в PNG не отличить.
        ang = 1.0 if b.kind == "spring" else 0.35
        t = _triangles(sh, 0.35, ocp, ang)
        color = MAT_COLOR.get(b.mat, "#888888")
        if b.kind == "shell_half":
            meshes.append((t, _rgb_scaled(color, 0.55), 0.10))
        else:
            meshes.append((t, color, 1.0))
        cut.append((_triangles(_cut_half(sh, ocp), 0.35, ocp, ang), color))
    _svg(svg, meshes, 35.0, 22.0,
         "%s: сборка, оболочка полупрозрачна" % title)
    _svg(svg_sec, cut, 90.0, 0.0,
         "%s: разрез по оси x (плоскость y=0)" % title)
    _png(svg, png)
    _png(svg_sec, png_sec)
    return _triangle_count(stl)


def _radial_interference(step_dir, slugs, mates, ocp, report_path):
    """Интерференции по ЭКСПОРТИРОВАННОЙ геометрии (перечитать STEP).

    Возвращает (пересечения, мин. зазор вне посадок, пары посадок с зазором).
    Пары с объёмом общего тела > 0.5 мм3 — пересечение; 0.5 мм3 при плотности
    стали это 0.004 г, то есть заведомо не «допуск на касание».
    """
    import json as _json
    from OCP.STEPControl import STEPControl_Reader
    from OCP.BRepExtrema import BRepExtrema_DistShapeShape
    from OCP.IFSelect import IFSelect_RetDone
    shp = {}
    for slug in slugs:
        reader = STEPControl_Reader()
        if reader.ReadFile(os.path.join(step_dir, "%s.step" % slug)) != IFSelect_RetDone:
            raise RuntimeError("не прочитался STEP %s" % slug)
        reader.TransferRoots()
        shp[slug] = reader.OneShape()
    bbs = {k: tuple(zip(*_bbox_opt(v, ocp))) for k, v in shp.items()}
    hits, fits, mate_gaps = [], [], []
    best = (1e9, None)
    for i, a in enumerate(slugs):
        for b in slugs[i + 1:]:
            if a.startswith("shell-") and b.startswith("shell-"):
                # Оболочка в спецификации — ОДНА деталь: слои PHEN/Al склеены,
                # полусферы сходятся по шву z=0. Между собой они касаются
                # поверхностями и рёбрами по построению, поэтому пара слой-слой
                # не проверяется ни на интерференцию, ни на зазор.
                continue
            pair = sorted((a, b))
            is_mate = tuple(pair) in mates
            overlap = _bbox_overlap(bbs[a], bbs[b])
            if overlap:
                common = ocp["BRepAlgoAPI_Common"](shp[a], shp[b]).Shape()
                vol = _volume_mm3(common, ocp)
                if is_mate:
                    # Объявленная посадка: `mass.mates()` — «пары габаритов,
                    # которым стоять друг в друге можно». Каретка-обойма сидит
                    # НА грузе, направляющая проходит СКВОЗЬ ползун: в чертеже
                    # это перекрытие конструкции, а не столкновение. Проверка
                    # интерференций поэтому идёт по парам ВНЕ посадок — ровно
                    # так же, как `geom` считает пересечения тел.
                    if vol > 0.5:
                        fits.append({"a": pair[0], "b": pair[1],
                                     "overlap_mm3": round(vol, 3)})
                elif vol > 0.5:
                    hits.append({"a": pair[0], "b": pair[1],
                                 "overlap_mm3": round(vol, 3)})
            if is_mate:
                d = BRepExtrema_DistShapeShape(shp[a], shp[b])
                d.Perform()
                gap = d.Value() if d.IsDone() else -1.0
                mate_gaps.append({"a": pair[0], "b": pair[1], "gap_mm": round(gap, 4)})
            elif overlap:
                d = BRepExtrema_DistShapeShape(shp[a], shp[b])
                d.Perform()
                if d.IsDone() and d.Value() < best[0]:
                    best = (d.Value(), pair)
    rep = {"interference": hits, "fits": fits, "mate_gaps": mate_gaps,
           "min_clearance_mm": round(best[0], 4) if best[1] else None,
           "min_clearance_pair": best[1]}
    with open(report_path, "w", encoding="utf-8") as f:
        f.write(_json.dumps(rep, ensure_ascii=False))
    return rep


def _stl_read(stl_path):
    """Треугольники двоичного STL -> список [(a,b,c)] точек (tuple float)."""
    out = []
    with open(stl_path, "rb") as f:
        f.read(80)
        n = int.from_bytes(f.read(4), "little")
        for _ in range(n):
            data = f.read(50)
            vals = struct.unpack("<12fH", data)
            out.append(((vals[3], vals[4], vals[5]), (vals[6], vals[7], vals[8]),
                        (vals[9], vals[10], vals[11])))
    return out


def stl_stats(stl_path):
    """Замкнутость и вырожденность STL: (треугольники, рёбра, открытые рёбра).

    Каждое ребро замкнутой поверхности встречается ровно дважды. Вершины
    округляются до 1e-5 мм: сетка OCC даёт одни и те же точки на общих рёбрах,
    но после записи float32 это уже не гарантировано побитово.
    """
    tris = _stl_read(stl_path)
    edges = {}
    zero = 0
    for a, b, c in tris:
        if _triangle_area2((a, b, c)) <= 0.0:
            zero += 1
        pts = [tuple(round(x, 5) for x in p) for p in (a, b, c)]
        for i in range(3):
            e = tuple(sorted((pts[i], pts[(i + 1) % 3])))
            edges[e] = edges.get(e, 0) + 1
    open_edges = sum(1 for n in edges.values() if n != 2)
    return {"triangles": len(tris), "edges": len(edges),
            "open_edges": open_edges, "degenerate": zero}


def build_radial(spec=None, out="cad", verbose=True):
    """Собрать радиальную модель, экспортировать STEP/STL/SVG/PNG, записать инварианты."""
    s = _radial_spec(spec)
    art = artefacts(s)
    rd = os.path.join(out, art["dir"])
    step_dir = os.path.join(rd, "step")
    os.makedirs(step_dir, exist_ok=True)
    ocp = _ocp()

    bs = radial_bodies(s)
    doc = radial_model(s)
    if doc["errors"]:
        raise RuntimeError("модель не сошлась с params.py:\n  "
                           + "\n  ".join(doc["errors"]))
    shapes = []
    for b in bs:
        sh = _rsolid(b, ocp)
        vol = _volume_mm3(sh, ocp)
        if abs(vol - b.volume_mm3()) > max(0.05, TOL_KERNEL * b.volume_mm3()):
            raise RuntimeError("объём %s: ядро %.3f, формула %.3f"
                               % (b.slug, vol, b.volume_mm3()))
        bb = _bbox_opt(sh, ocp)
        # у шестерни габарит формулы — окружность по вершинам зубьев, а
        # полигон из дискретных точек всегда чуть уже: 0.08 мм это покрывает
        tol_bb = 0.08 if b.kind == "gear" else 0.02
        for k in range(3):
            lo_f, hi_f = b.bbox()[k]
            if abs(bb[0][k] - lo_f) > tol_bb or abs(bb[1][k] - hi_f) > tol_bb:
                raise RuntimeError("габарит ядра %s не совпал с формулой: %r vs %r"
                                   % (b.slug, bb, b.bbox()))
        shapes.append((b, sh))

    names = ["%s (%s)" % (b.name, b.slug) for b, _ in shapes]
    _silent(_write_all_radial_step, rd, step_dir, shapes, names, ocp,
            art["step"], art["model"])
    for b in bs:
        p = os.path.join(step_dir, "%s.step" % b.slug)
        if not os.path.exists(p) or os.path.getsize(p) < 1000:
            raise RuntimeError("STEP детали %s не создан" % b.slug)

    shell = _radial_printable_shell(s, ocp)
    stl = os.path.join(rd, art["stl"])
    svg = os.path.join(rd, art["svg"])
    svg_sec = os.path.join(rd, art["svg_section"])
    png = os.path.join(rd, art["png"])
    png_sec = os.path.join(rd, art["png_section"])
    _silent(_radial_mesh_and_render, shell, shapes, ocp, _scratch(),
            stl, svg, svg_sec, png, png_sec, title="apool %s" % s.key,
            model=art["model"])
    stats = stl_stats(stl)
    if stats["open_edges"] or stats["degenerate"]:
        raise RuntimeError("STL не замкнут/вырожден: %r" % (stats,))
    if stats["triangles"] < 500:
        raise RuntimeError("STL подозрительно пуст: %r" % (stats,))

    rep_path = os.path.join(_scratch(), "radial_interference.json")
    mates = radial_mates(s)
    _silent(_radial_interference, step_dir, [b.slug for b in bs], mates, ocp, rep_path)
    with open(rep_path, encoding="utf-8") as f:
        rep = json.load(f)
    if rep["interference"]:
        raise RuntimeError("интерференции по STEP: %r" % (rep["interference"],))

    doc["totals"]["stl_triangles"] = stats["triangles"]
    doc["checks"] = {
        "interference": rep["interference"],
        "fits": rep.get("fits", []),
        "mates": rep["mate_gaps"],
        "min_clearance_mm": rep["min_clearance_mm"],
        "min_clearance_pair": rep["min_clearance_pair"],
        "stl": stats,
        "kernel_volume_max_dev": round(max(
            abs(_volume_mm3(sh, ocp) - b.volume_mm3())
            for b, sh in shapes), 4),
    }
    # объёмы ядра в документ (для отчёта): формула остаётся источником истины
    for d, (b, sh) in zip(doc["bodies"], shapes):
        d["volume_kernel_mm3"] = round(_volume_mm3(sh, ocp), 3)

    files = {art["step"]: os.path.join(rd, art["step"]),
             art["stl"]: stl, art["svg"]: svg,
             art["svg_section"]: svg_sec, art["png"]: png,
             art["png_section"]: png_sec}
    for b in bs:
        rel = os.path.join("step", "%s.step" % b.slug)
        files[rel] = os.path.join(step_dir, "%s.step" % b.slug)

    json_path = os.path.join(rd, DOC_NAME)
    with open(json_path, "w", encoding="utf-8") as f:
        json.dump(doc, f, ensure_ascii=False, indent=1, sort_keys=True)
        f.write("\n")
    manifest = {}
    for name, path in sorted(files.items()):
        with open(path, "rb") as f:
            data = f.read()
        manifest[name] = {"sha256": hashlib.sha256(data).hexdigest(),
                          "bytes": len(data)}
    with open(json_path, "rb") as f:
        data = f.read()
    manifest[DOC_NAME] = {"sha256": hashlib.sha256(data).hexdigest(),
                          "bytes": len(data)}
    with open(os.path.join(rd, MANIFEST_NAME), "w", encoding="utf-8") as f:
        json.dump({"model": RADIAL_MODEL, "spec": s.key, "rev": P.REV,
                   "date": P.DATE, "step_header_time": "%sT00:00:00" % P.DATE,
                   "files": manifest}, f, ensure_ascii=False, indent=1,
                  sort_keys=True)
        f.write("\n")
    if verbose:
        for name, meta in sorted(manifest.items()):
            print("%-40s %8.1f КБ  %s" % (name, meta["bytes"] / 1024.0,
                                          meta["sha256"][:12]))
        print("масса CAD %.2f г + шов %.2f г = %.2f г (номинал %.1f г, окно %.1f)"
              % (doc["totals"]["mass_model_g"], doc["totals"]["seam_g"],
                 doc["totals"]["mass_with_seam_g"], s.M_g, TOL_TOTAL_G))
        print("STL: %d треугольников, открытых рёбер %d, вырожденных %d"
              % (stats["triangles"], stats["open_edges"], stats["degenerate"]))
        print("интерференций %d, мин. зазор вне посадок %r мм (%r)"
              % (len(rep["interference"]), rep["min_clearance_mm"],
                 rep["min_clearance_pair"]))
    return doc



def main(argv=None):
    import argparse
    ap = argparse.ArgumentParser(description="3D-модель apool: сборка и экспорт")
    ap.add_argument("--out", default="cad")
    ap.add_argument("--spec", default=DEFAULT_SPEC,
                    help="артикул: pyr68 (шарнир) | pyr68_radial | pyr68_spring")
    args = ap.parse_args(argv)
    if args.spec in ARTEFACTS:
        # радиальные артикулы пишут в cad/radial/ и cad/spring/: файлы шарнира
        # не трогаются, имена не пересекаются
        build_radial(args.spec, args.out)
    else:
        if args.spec != DEFAULT_SPEC:
            raise SystemExit("для %r модель не собрана (есть %s)"
                             % (args.spec, ", ".join([DEFAULT_SPEC] + sorted(ARTEFACTS))))
        build(args.spec, args.out)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
