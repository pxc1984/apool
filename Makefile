# APOOL — сборка проекта из исходников.
#
#   make            отчёт + тесты + чертёж + PDF
#   make test       проверки инженерной модели
#   make report     все расчёты таблицами в консоль и build/report.txt
#   make fig        чертёж fig/apool-layout.svg и листы графиков (charts, v0)
#   make pdf        PDF чертежа (A4, вектор) из SVG
#   make verify     пересобрать с нуля и проверить, что артефакты не разъехались
#   make verify-svg  то же только для SVG (не зависит от версии cairo — это и гоняет CI)
#   make verify-pdf  то же только для PDF (байт-в-байт зависит от libcairo/шрифтов)
#   make lock       пересобрать лок-файлы (uv.lock + requirements.txt), нужен uv
#   make sim        прогон физической симуляции (rapier3d, Rust) — отдельно, не в all
#   make sim-test   тесты симуляции
#   make cad        3D-модель как код: STEP/STL/PNG в cad/ (нужен OCP, отдельный venv)
#   make cad-clean  удалить CAD-venv и временные рабочие каталоги; экспорт в git сохраняется
#   make clean      убрать сборку и venv
#
# Артефакты в fig/ коммитятся: чертёж — часть проекта, а не мусор сборки.
# Ничего не правится в fig/ руками: правишь params.py, пересобираешь.
#
# Окружение. Рекомендуемый путь — uv (см. README):
#   uv venv && uv sync --extra fig
# Тогда make видит готовый .venv и только доставляет зависимости по лок-файлу.
# Без uv make тоже работает: $(PYTHON) -m venv + pip по тому же requirements.txt.
# Расчёты при этом остаются на stdlib: PYTHONPATH=src работает без venv вообще.

SHELL   := /bin/bash
PYTHON  ?= python3
VENV    := .venv
PY      := $(VENV)/bin/python
PIP     := $(VENV)/bin/pip
DEPS    := $(VENV)/.apool-deps

SRC     := src
export PYTHONPATH := $(SRC)

FIG_SVG := fig/apool-layout.svg
FIG_PDF := fig/apool-layout.pdf
CHR_SVG := fig/apool-charts.svg
CHR_PDF := fig/apool-charts.pdf
V0_SVG  := fig/apool-v0.svg
V0_PDF  := fig/apool-v0.pdf
MASS_SVG := fig/apool-mass.svg
MASS_PDF := fig/apool-mass.pdf
RAD_SVG  := fig/apool-radial.svg
RAD_PDF  := fig/apool-radial.pdf
REPORT  := build/report.txt

MODULES := $(wildcard $(SRC)/apool/*.py)
TESTS   := $(wildcard tests/*.py)

CAD_VENV := .cad-venv
CAD_PY   := $(CAD_VENV)/bin/python
CAD_PIP  := $(CAD_VENV)/bin/pip

.PHONY: all venv deps lock report fig pdf test verify verify-svg verify-pdf clean distclean help doc sim sim-test cad cad-clean

all: report test fig pdf

# --- окружение -----------------------------------------------------------------
# Две дороги к одному набору пинов:
#   uv venv && uv sync --extra fig   (рекомендуется, см. README)
#   make venv                        (без uv: python3 -m venv + pip)
# Зависимости доставляются один раз на requirements.txt — метка в .venv.
venv: deps

deps: $(DEPS)

$(DEPS): requirements.txt | $(VENV)/bin/python
	@if [ -x $(PIP) ]; then \
		$(PIP) -q install --disable-pip-version-check -r requirements.txt; \
	elif command -v uv >/dev/null; then \
		uv pip install -q --python $(PY) -r requirements.txt; \
	else \
		echo "в $(VENV) нет pip, а uv не установлен: поставь окружение через"; \
		echo "  uv venv && uv sync --extra fig     либо     pip install -e '.[fig]'"; \
		exit 1; \
	fi
	@mkdir -p $(dir $@) && touch $@

# venv создаётся только если его нет или он сломан: uv уже мог создать .venv
# (тогда pip в нём может отсутствовать — это нормально, см. $(DEPS)).
# Проверка внутри рецепта, а не только по дате: `make -B` (так работает verify)
# не должен сносить живое окружение под работающими артефактами.
$(VENV)/bin/python:
	@if [ ! -x $@ ] || ! $@ -c 'import encodings' 2>/dev/null; then \
		echo "venv: пересобираю $(VENV)"; \
		rm -rf $(VENV); $(PYTHON) -m venv $(VENV); \
	fi

# --- лок-файлы -----------------------------------------------------------------
# Единственный источник зависимостей — pyproject.toml. Из него uv делает uv.lock
# (полное дерево, все платформы), а из лока — requirements.txt с хешами для pip и
# для $(DEPS). Руками эти два файла не правятся: `make lock` перегенерирует оба.
# Требует uv (и сети) — поэтому не входит ни в all, ни в verify.
lock:
	uv lock
	uv export --format requirements-txt --no-emit-project --extra fig --locked -o requirements.txt

# --- расчёты -------------------------------------------------------------------
report: $(REPORT)

$(REPORT): $(MODULES) | $(DEPS)
	@mkdir -p build
	$(PY) -m apool.cli report | tee $@

# --- чертёж и PDF --------------------------------------------------------------
fig: $(FIG_SVG) $(CHR_SVG) $(V0_SVG) $(MASS_SVG) $(RAD_SVG)

$(FIG_SVG): $(MODULES) | $(DEPS)
	@mkdir -p fig
	$(PY) -m apool.cli figure $@

$(CHR_SVG) $(V0_SVG) $(MASS_SVG) $(RAD_SVG): $(MODULES) | $(DEPS)
	@mkdir -p fig
	$(PY) -m apool.cli charts $(CHR_SVG)

pdf: $(FIG_PDF) $(CHR_PDF) $(V0_PDF) $(MASS_PDF) $(RAD_PDF)

$(FIG_PDF): $(FIG_SVG) | $(DEPS)
	$(PY) -m apool.cli pdf $(FIG_SVG) $@

$(CHR_PDF) $(V0_PDF) $(MASS_PDF) $(RAD_PDF): $(CHR_SVG) $(V0_SVG) $(MASS_SVG) $(RAD_SVG) | $(DEPS)
	$(PY) -m apool.cli pdf $(CHR_SVG) $(CHR_PDF)
	$(PY) -m apool.cli pdf $(V0_SVG) $(V0_PDF)
	$(PY) -m apool.cli pdf $(MASS_SVG) $(MASS_PDF)
	$(PY) -m apool.cli pdf $(RAD_SVG) $(RAD_PDF)

# --- тесты ---------------------------------------------------------------------
test: | $(DEPS)
	$(PY) -m unittest discover -s tests -p 'test_*.py'

# --- воспроизводимость ---------------------------------------------------------
# Пересобираем всё принудительно и смотрим, изменились ли закоммиченные артефакты.
#
# Разделено на два шага намеренно: SVG целиком наш (текст, который печатает наш же
# код), а PDF делает libcairo через cairosvg и встраивает шрифты — его байты зависят
# от версии libcairo/fontconfig в системе, хотя код не менялся. Поэтому CI гоняет
# verify-svg строго, а verify-pdf — как сигнал (см. .github/workflows/ci.yml).
verify: verify-svg verify-pdf

verify-svg:
	$(MAKE) --no-print-directory -B $(FIG_SVG) $(CHR_SVG) $(V0_SVG) $(MASS_SVG) $(RAD_SVG)
	@if git diff --quiet -- $(FIG_SVG) $(CHR_SVG) $(V0_SVG) $(MASS_SVG) $(RAD_SVG); then \
		echo "verify-svg: SVG совпадают с исходниками"; \
	else \
		echo "verify-svg: SVG разъехались с исходниками (см. git diff)"; exit 1; \
	fi

verify-pdf:
	$(MAKE) --no-print-directory -B $(FIG_PDF) $(CHR_PDF) $(V0_PDF) $(MASS_PDF) $(RAD_PDF)
	@if git diff --quiet -- $(FIG_PDF) $(CHR_PDF) $(V0_PDF) $(MASS_PDF) $(RAD_PDF); then \
		echo "verify-pdf: PDF совпадают с исходниками"; \
	else \
		echo "verify-pdf: PDF разъехались (другая libcairo/шрифты или устаревший артефакт)"; exit 1; \
	fi

# --- динамика (rapier3d, Rust) ---------------------------------------------------
# Тяжёлый шаг: отдельная тулчейн-сборка и ~2.5 мин счёта. В all и verify не входит:
# проверка воспроизводимости python-артефактов не должна требовать Rust и сети.
# results.md в sim/ коммитится как отчёт конкретного прогона и перегенерируется целиком.
CARGO ?= $(shell command -v cargo 2>/dev/null || echo $(HOME)/.cargo/bin/cargo)

sim:
	cd sim && CARGO_BUILD_JOBS=4 $(CARGO) run --release -- all

sim-test:
	cd sim && CARGO_BUILD_JOBS=4 $(CARGO) test --release

cad-clean:
	rm -rf $(CAD_VENV)

cad: $(CAD_PY)
	PYTHONPATH=$(SRC) $(CAD_PY) -m apool.cad --out cad --spec pyr68
	PYTHONPATH=$(SRC) $(CAD_PY) -m apool.cad --out cad --spec pyr68_radial
	PYTHONPATH=$(SRC) $(CAD_PY) -m apool.cad --out cad --spec pyr68_spring

$(CAD_PY): cad-requirements.txt
	$(PYTHON) -m venv $(CAD_VENV)
	$(CAD_PIP) -q install --disable-pip-version-check --no-cache-dir -r cad-requirements.txt
	@touch $(CAD_PY)

# --- документация --------------------------------------------------------------
# Записка — markdown, читается на GitHub как есть. PDF только если есть pandoc:
# лёгкие зависимости важнее, чем ещё один рендерер в requirements.
doc:
	@command -v pandoc >/dev/null || { echo "pandoc не установлен — docs/*.md читаются как есть"; exit 0; }
	pandoc docs/design.md -o docs/apool-design.pdf --pdf-engine=xelatex -V lang=ru \
	  -V geometry=a4 -V fontsize=10pt -V mainfont="DejaVu Serif" || \
	  { echo "pandoc не смог собрать PDF (нет xelatex?)"; exit 0; }
	@echo "PDF: docs/apool-design.pdf"

# --- уборка --------------------------------------------------------------------
clean:
	rm -rf build
	find $(SRC) tests -name __pycache__ -type d -exec rm -rf {} + 2>/dev/null || true
	rm -rf sim/target target

distclean: clean
	rm -rf $(VENV) $(CAD_VENV) $(FIG_SVG) $(FIG_PDF) $(CHR_SVG) $(CHR_PDF) $(V0_SVG) $(V0_PDF) $(MASS_SVG) $(MASS_PDF) $(RAD_SVG) $(RAD_PDF)

help:
	@grep -E '^#   make' -A0 Makefile | sed 's/^#   //'
