# Free-threading

On Python 3.14t/3.15t (`Py_GIL_DISABLED`), the extension declares
`Py_MOD_GIL_NOT_USED` and must not re-enable the GIL. Operations on the same
world are serialized by a per-world lock; independent worlds can simulate
concurrently in different threads. The GIL (when present) is released while
waiting for a world lock and around `World.step`, allowing other Python
threads to run during simulation.

Handles (`Body`, `Shape`, `Chain`, `Joint`) synchronize through their owning
world, and destroying a world makes all associated handles safely invalid.
