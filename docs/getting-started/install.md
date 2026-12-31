# Installation

## Requirements

- Python 3.8 through 3.15, including free-threaded 3.14t/3.15t
- A C17 compiler and CMake 3.22+ when building from source
- [`uv`](https://docs.astral.sh/uv/) (recommended) or `pip`

Box2D v3.2.0 is fetched and compiled automatically by CMake `FetchContent`
during source builds. A network connection (or a local Box2D source tree via
`FETCHCONTENT_SOURCE_DIR_BOX2D`) is therefore needed for source installs.

## From source

```sh
uv sync --group dev
```

or:

```sh
pip install .
```

## Development checks

```sh
uv run pytest
uv run mypy
uv run ruff check
uv run ruff format --check
clang-format --dry-run --Werror src/pybox2d/_ext/*.c src/pybox2d/_ext/*.h
uv run cmake -S . -B build/tidy -DCMAKE_BUILD_TYPE=Release -DPYBOX2D_ENABLE_CLANG_TIDY=ON
uv run cmake --build build/tidy --target _pybox2d
```

Build the documentation with:

```sh
uv sync --group docs
uv run sphinx-build -W -b html docs docs/_build/html
```

To build and serve the documentation locally at `http://127.0.0.1:8000`
(with live reload):

```sh
uv run sphinx-autobuild docs docs/_build/html --host 127.0.0.1 --port 8000
```

Use `uv run sphinx-build -W -b html docs docs/_build/html` for a one-shot
strict build.
