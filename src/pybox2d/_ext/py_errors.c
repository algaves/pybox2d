#include "py_compat.h"
#include "pybox2d.h"

PyObject *PyBox2D_Error = NULL;
PyObject *PyBox2D_ClosedError = NULL;
PyObject *PyBox2D_InvalidHandleError = NULL;
PyObject *PyBox2D_ReentrancyError = NULL;

int pybox2d_errors_init(PyObject *module) {
    PyBox2D_Error = PyErr_NewExceptionWithDoc(
        "pybox2d.Box2DError", "Base class for pybox2d errors.", PyExc_RuntimeError, NULL);
    if (PyBox2D_Error == NULL) {
        return -1;
    }
    PyBox2D_ClosedError = PyErr_NewExceptionWithDoc(
        "pybox2d.WorldClosedError", "Raised when operating on a closed world or stale handle.",
        PyBox2D_Error, NULL);
    if (PyBox2D_ClosedError == NULL) {
        return -1;
    }
    PyBox2D_InvalidHandleError = PyErr_NewExceptionWithDoc(
        "pybox2d.InvalidHandleError", "Raised when a Box2D handle is no longer valid.",
        PyBox2D_Error, NULL);
    if (PyBox2D_InvalidHandleError == NULL) {
        return -1;
    }
    PyBox2D_ReentrancyError = PyErr_NewExceptionWithDoc(
        "pybox2d.ReentrancyError", "Raised when a callback tries to re-enter a stepping world.",
        PyBox2D_Error, NULL);
    if (PyBox2D_ReentrancyError == NULL) {
        return -1;
    }

    if (pybox2d_module_add_object_ref(module, "Box2DError", PyBox2D_Error) < 0) {
        return -1;
    }
    if (pybox2d_module_add_object_ref(module, "WorldClosedError", PyBox2D_ClosedError) < 0) {
        return -1;
    }
    if (pybox2d_module_add_object_ref(module, "InvalidHandleError", PyBox2D_InvalidHandleError) <
        0) {
        return -1;
    }
    if (pybox2d_module_add_object_ref(module, "ReentrancyError", PyBox2D_ReentrancyError) < 0) {
        return -1;
    }
    return 0;
}
