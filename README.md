# pybox2d

![PyPI - Version](https://img.shields.io/pypi/v/pybox2d?style=flat-square)
![Python - Version](https://img.shields.io/badge/python-%3E%3D3.8-brightgreen?style=flat-square)
![PyPI - Wheel](https://img.shields.io/pypi/wheel/pybox2d?style=flat-square)
![PyPI - Downloads](https://img.shields.io/pepy/dt/pybox2d?style=flat-square)
![Docs](https://img.shields.io/badge/docs-sphinx-blue?style=flat-square)
![License](https://img.shields.io/badge/license-Zlib-green?style=flat-square)

Python bindings for [Box2D](https://box2d.org) v3.2, written directly against
the CPython C API.

- CPython C-API extension, no ctypes/cffi/pybind11/nanobind
- Python 3.8 through 3.15, including free-threaded builds
- Full type stubs and strict Mypy support
- Sphinx documentation

## Quick start

```python
from pybox2d import BodyDef, BodyType, Circle, RigidBody, ShapeDef, World

world = World(gravity=(0.0, -9.81))
ground = world.create_body(BodyDef())
ground.create_box(10.0, 0.5)

body: RigidBody = world.create_body(
    BodyDef(type=BodyType.DYNAMIC, position=(0.0, 5.0))
)
body.create_circle(Circle(radius=0.5), ShapeDef())

for _ in range(60):
    world.step(1.0 / 60.0)

print(body.position)
world.close()
```

## Development

```sh
uv sync --group dev
uv run pytest
uv run mypy
uv run ruff check
uv run ruff format --check
uv run sphinx-build -W -b html docs docs/_build/html
uv run sphinx-autobuild docs docs/_build/html --host 127.0.0.1 --port 8000
```

C sources are formatted with standard `clang-format` and checked with
`clang-tidy` through CMake (see `.clang-format` and `.clang-tidy`):

```sh
clang-format --dry-run --Werror src/pybox2d/_ext/*.c src/pybox2d/_ext/*.h
uv run cmake -S . -B build/tidy -DCMAKE_BUILD_TYPE=Release -DPYBOX2D_ENABLE_CLANG_TIDY=ON
uv run cmake --build build/tidy --target _pybox2d
```

## License

`pybox2d` is licensed under the zlib License. See [LICENSE.md](LICENSE.md) and
[NOTICE.md](NOTICE.md).
