# Box2D C API support

The binding targets **Box2D v3.2.0** (C17, single precision by default). The
current development snapshot implements the core simulation path:

- world creation, stepping, gravity/sleep/continuous/tuning settings, bounds,
  memory stats, static tree rebuild, state hash, snapshots, explosions;
- body creation, transforms, velocities, forces/impulses, masses, materials,
  sleep/enable/bullet flags, shape/joint enumeration;
- circle, capsule, segment, polygon (including convenience box/square) shapes,
  surface material, filter flags, sensor/contact/hit/pre-solve event flags,
  point tests, bounds, wind;
- chains with automatic ghost-point extrapolation;
- all Box2D v3.2 joint kinds with creation definitions and common properties;
- closest ray casts, AABB overlap queries, contact/sensor/body/joint events;
- geometry helpers for boxes/polygons and vector math helpers.

Configuration for the remaining low-level parts of Box2D's C API is tracked
in the project roadmap. The C extension keeps module state isolated and uses
per-world locking so new bindings can follow the same pattern.
