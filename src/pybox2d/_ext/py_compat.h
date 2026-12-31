#ifndef PYBOX2D_COMPAT_H
#define PYBOX2D_COMPAT_H

#include <Python.h>

#if PY_VERSION_HEX < 0x030A00A3
static inline int pybox2d_module_add_object_ref(PyObject *module, const char *name,
                                                PyObject *value) {
    if (value == NULL) {
        if (!PyErr_Occurred()) {
            PyErr_SetString(PyExc_SystemError, "module add called with NULL value");
        }
        return -1;
    }
    Py_INCREF(value);
    if (PyModule_AddObject(module, name, value) < 0) {
        Py_DECREF(value);
        return -1;
    }
    return 0;
}
#else
#define pybox2d_module_add_object_ref PyModule_AddObjectRef
#endif

#if PY_VERSION_HEX < 0x03090000
static inline PyObject *pybox2d_new_ref(PyObject *obj) {
    Py_INCREF(obj);
    return obj;
}
#else
#define pybox2d_new_ref Py_NewRef
#endif

#endif
