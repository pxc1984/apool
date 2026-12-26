# APOOL — сборка проекта из исходников.
#
#   make            отчёт + тесты + чертёж + PDF
#   make test       проверки инженерной модели
#   make report     все расчёты таблицами в консоль и build/report.txt
#   make fig        чертёж fig/apool-layout.svg и листы графиков (charts, v0)
#   make pdf        PDF чертежа (A4, вектор) из SVG
#   make verify     пересобрать с нуля и проверить, что артефакты не разъехались
#   make sim        прогон физической симуляции (rapier3d, Rust) — отдельно, не в all
#   make sim-test   тесты симуляции
#   make clean      убрать сборку и venv
#
# Артефакты в fig/ коммитятся: чертёж — часть проекта, а не мусор сборки.
# Ничего не правится в fig/ руками: правишь params.py, пересобираешь.

SHELL   := /bin/bash
PYTHON  ?= python3
VENV    := .venv
PY      := $(VENV)/bin/python
PIP     := $(VENV)/bin/pip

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
REPORT  := build/report.txt

MODULES := $(wildcard $(SRC)/apool/*.py)
TESTS   := $(wildcard tests/*.py)

.PHONY: all venv report fig pdf test verify clean distclean help doc lean sim sim-test

all: report test fig pdf

# --- окружение -----------------------------------------------------------------
venv: $(VENV)/bin/python

$(VENV)/bin/python: requirements.txt
	$(PYTHON) -m venv $(VENV)
	$(PIP) -q install --disable-pip-version-check -r requirements.txt
	@touch $(VENV)/bin/python

# --- расчёты -------------------------------------------------------------------
report: $(REPORT)

$(REPORT): $(MODULES) | $(VENV)/bin/python
	@mkdir -p build
	$(PY) -m apool.cli report | tee $@

# --- чертёж и PDF --------------------------------------------------------------
fig: $(FIG_SVG) $(CHR_SVG) $(V0_SVG) $(MASS_SVG)

$(FIG_SVG): $(MODULES) | $(VENV)/bin/python
	@mkdir -p fig
	$(PY) -m apool.cli figure $@

$(CHR_SVG) $(V0_SVG) $(MASS_SVG): $(MODULES) | $(VENV)/bin/python
	@mkdir -p fig
	$(PY) -m apool.cli charts $(CHR_SVG)

pdf: $(FIG_PDF) $(CHR_PDF) $(V0_PDF) $(MASS_PDF)

$(FIG_PDF): $(FIG_SVG) | $(VENV)/bin/python
	$(PY) -m apool.cli pdf $(FIG_SVG) $@

$(CHR_PDF) $(V0_PDF) $(MASS_PDF): $(CHR_SVG) $(V0_SVG) $(MASS_SVG) | $(VENV)/bin/python
	$(PY) -m apool.cli pdf $(CHR_SVG) $(CHR_PDF)
	$(PY) -m apool.cli pdf $(V0_SVG) $(V0_PDF)
	$(PY) -m apool.cli pdf $(MASS_SVG) $(MASS_PDF)

# --- тесты ---------------------------------------------------------------------
test: | $(VENV)/bin/python
	$(PY) -m unittest discover -s tests -p 'test_*.py'

# --- воспроизводимость ---------------------------------------------------------
# Пересобираем всё принудительно и смотрим, изменились ли закоммиченные артефакты.
verify:
	$(MAKE) --no-print-directory -B fig pdf
	@if git diff --quiet -- $(FIG_SVG) $(FIG_PDF) $(CHR_SVG) $(CHR_PDF) $(V0_SVG) $(V0_PDF) $(MASS_SVG) $(MASS_PDF); then \
		echo "verify: артефакты совпадают с исходниками"; \
	else \
		echo "verify: артефакты разъехались с исходниками (см. git diff)"; exit 1; \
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

# --- документация --------------------------------------------------------------
# Записка — markdown, читается на GitHub как есть. PDF только если есть pandoc:
# лёгкие зависимости важнее, чем ещё один рендерер в requirements.
doc:
	@command -v pandoc >/dev/null || { echo "pandoc не установлен — docs/*.md читаются как есть"; exit 0; }
	pandoc docs/design.md -o docs/apool-design.pdf --pdf-engine=xelatex -V lang=ru \
	  -V geometry=a4 -V fontsize=10pt -V mainfont="DejaVu Serif" || \
	  { echo "pandoc не смог собрать PDF (нет xelatex?)"; exit 0; }
	@echo "PDF: docs/apool-design.pdf"

# --- формальная модель (Lean 4) ------------------------------------------------
# lake ставится через elan (https://github.com/leanprover/elan): ~/.elan/bin/lake.
LAKE ?= $(shell command -v lake 2>/dev/null || echo $(HOME)/.elan/bin/lake)

lean:
	cd lean && $(LAKE) build

# --- уборка --------------------------------------------------------------------
clean:
	rm -rf build
	find $(SRC) tests -name __pycache__ -type d -exec rm -rf {} + 2>/dev/null || true
	rm -rf sim/target

distclean: clean
	rm -rf $(VENV) $(FIG_SVG) $(FIG_PDF) $(CHR_SVG) $(CHR_PDF) $(V0_SVG) $(V0_PDF) $(MASS_SVG) $(MASS_PDF)

help:
	@grep -E '^#   make' -A0 Makefile | sed 's/^#   //'
