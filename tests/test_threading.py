from __future__ import annotations

import sys
import threading

import pybox2d as b2


def test_gil_status_matches_build() -> None:
    if not hasattr(sys, "_is_gil_enabled"):
        return
    import sysconfig

    disabled_build = bool(sysconfig.get_config_var("Py_GIL_DISABLED"))
    if disabled_build:
        assert sys._is_gil_enabled() is False


def _simulate(worlds: list[b2.World], start: threading.Barrier) -> None:
    start.wait()
    for world in worlds:
        for _ in range(120):
            world.step(1.0 / 60.0)


def test_concurrent_independent_worlds() -> None:
    worlds: list[b2.World] = []
    bodies: list[b2.Body] = []
    for _ in range(4):
        w = b2.World()
        b = w.create_body(b2.BodyDef(type=b2.BodyType.DYNAMIC, position=(0.0, 10.0)))
        b.create_circle(b2.Circle(radius=0.5))
        worlds.append(w)
        bodies.append(b)
    barrier = threading.Barrier(4)
    threads = [threading.Thread(target=_simulate, args=([w], barrier)) for w in worlds]
    for t in threads:
        t.start()
    for t in threads:
        t.join()
    try:
        for b in bodies:
            assert b.position.y < 10.0
    finally:
        for w in worlds:
            w.close()


def test_same_world_serialized_access() -> None:
    with b2.World() as w:
        body = w.create_body(b2.BodyDef(type=b2.BodyType.DYNAMIC, position=(0.0, 10.0)))
        body.create_circle(b2.Circle(radius=0.5))
        errors: list[BaseException] = []

        def step_worker() -> None:
            try:
                for _ in range(120):
                    w.step(1.0 / 60.0)
            except BaseException as exc:  # pragma: no cover - surfaced below
                errors.append(exc)

        def read_worker() -> None:
            try:
                for _ in range(200):
                    _ = body.position
            except BaseException as exc:  # pragma: no cover - surfaced below
                errors.append(exc)

        threads = [threading.Thread(target=step_worker), threading.Thread(target=read_worker)]
        for t in threads:
            t.start()
        for t in threads:
            t.join()
        assert not errors
        assert body.position.y < 10.0
