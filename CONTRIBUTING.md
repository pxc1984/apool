# Как контрибьютить

Репозиторий — инженерная модель, а не библиотека: код считается, чертежи и отчёт
генерируются из чисел `src/apool/params.py`. Поэтому главное правило —
**артефакты не правятся руками**, они пересобираются.

## Окружение

```bash
uv venv                      # или: python3 -m venv .venv
uv sync --extra fig          # или: make venv
```

`uv sync` ставит ровно то, что записано в `uv.lock`. Расчёты и тесты при этом
остаются на stdlib: для `PYTHONPATH=src python3 -m apool.cli report` окружение не
нужно вообще — `fig`-extra добавляет только `cairosvg` для PDF.

## Проверки перед коммитом

```bash
make -s all      # отчёт + тесты + SVG + PDF
make -s test     # только инварианты модели
make -s verify   # пересобрать артефакты и сверить с закоммиченными
```

`make verify` падает, если `fig/` разошёлся с кодом — тогда коммитится новый
артефакт, а не правится старый. PDF байт-в-байт зависит от версии libcairo и
шрифтов: если `verify-pdf` ругается, а SVG совпадают, сначала проверьте, что
`cairosvg` из `uv.lock`, а не из системы.

Rust (симуляция) — отдельно, в `all` не входит:

```bash
make sim-test                     # cargo test --release в sim/
cargo test --release --locked     # то же из корня (workspace)
```

Lean — локально и по надобности, в CI его нет (кэш mathlib 7.8 ГБ, 18457 jobs):

```bash
make lean                          # lake build в lean/
```

## Зависимости

Источник истины — `pyproject.toml`. `uv.lock` и `requirements.txt` (пины с
хешами для pip) генерируются, руками не правятся:

```bash
make lock     # uv lock && uv export … -o requirements.txt
```

Добавили зависимость — поправьте `pyproject.toml`, запустите `make lock`,
закоммитьте все три файла. Рантайм-расчёты обязаны оставаться stdlib: внешняя
зависимость там — это смена архитектуры, а не мелочь.

## Коммиты

Один коммит — одно законченное состояние с зелёными `make -s test`,
`make -s verify` и `cargo test --release`. Смысл в subject, детали в теле:
`sim: …`, `iter-06: …`, `arch: …`, `docs: …`.
