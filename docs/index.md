# pybox2d

`pybox2d` provides CPython C-API bindings for [Box2D](https://box2d.org)
v3.2, a 2D rigid-body physics engine written in C17. The extension is written
directly against the CPython C API without ctypes, cffi, pybind11, or nanobind.

- **World / Body / Shape / Chain / Joint**: physics simulation objects with
  lifetime checking and context-managed worlds.
- **Shapes**: circles, capsules, segments, convex polygons, and chains.
- **Joints**: distance, filter, motor, mover, pogo, prismatic, revolute, weld,
  and wheel joints.
- **Queries and events**: ray casts, AABB overlap queries, contact/sensor/body
  and joint events, snapshots.
- **Typing**: complete `.pyi` stubs, `py.typed`, strict Mypy support.
- **Free-threading**: per-world locking and the free-threaded module slot so
  independent worlds can run concurrently on Python 3.14t/3.15t.

```{toctree}
:maxdepth: 2
:caption: Getting started

getting-started/install
getting-started/quickstart
```

```{toctree}
:maxdepth: 2
:caption: Tutorials

tutorials/world-bodies
tutorials/shapes-joints
tutorials/queries-events
tutorials/free-threading
```

```{toctree}
:maxdepth: 2
:caption: Examples

examples/falling-box
```

```{toctree}
:maxdepth: 2
:caption: Reference

reference/api
reference/c-support
```
