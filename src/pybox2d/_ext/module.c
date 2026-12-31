#include "py_compat.h"
#include "pybox2d.h"

#define PYBOX2D_VERSION "v2026a0"

static int module_exec(PyObject *module) {
    if (pybox2d_errors_init(module) < 0) {
        return -1;
    }
    if (pybox2d_math_init(module) < 0) {
        return -1;
    }
    if (pybox2d_geometry_init(module) < 0) {
        return -1;
    }
    if (pybox2d_world_init(module) < 0) {
        return -1;
    }
    if (pybox2d_body_init(module) < 0) {
        return -1;
    }
    if (pybox2d_shape_init(module) < 0) {
        return -1;
    }
    if (pybox2d_joint_init(module) < 0) {
        return -1;
    }

    if (PyModule_AddStringConstant(module, "__version__", PYBOX2D_VERSION) < 0) {
        return -1;
    }
    if (PyModule_AddIntConstant(module, "B2_MAX_POLYGON_VERTICES", B2_MAX_POLYGON_VERTICES) < 0) {
        return -1;
    }
    if (PyModule_AddIntConstant(module, "B2_MAX_WORKERS", B2_MAX_WORKERS) < 0) {
        return -1;
    }
    if (PyModule_AddIntConstant(module, "B2_MAX_WORLDS", B2_MAX_WORLDS) < 0) {
        return -1;
    }
    if (PyModule_AddIntConstant(module, "B2_DEFAULT_CATEGORY_BITS", 1) < 0) {
        return -1;
    }
    PyObject *mask = PyLong_FromUnsignedLongLong(UINT64_MAX);
    if (mask == NULL) {
        return -1;
    }
    if (PyModule_AddObject(module, "B2_DEFAULT_MASK_BITS", mask) < 0) {
        Py_DECREF(mask);
        return -1;
    }
    if (PyModule_AddIntConstant(module, "IS_DOUBLE_PRECISION", b2IsDoublePrecision()) < 0) {
        return -1;
    }
    return 0;
}

static PyMethodDef module_methods[] = {
    {"world_from_snapshot", (PyCFunction)pybox2d_world_from_snapshot, METH_VARARGS | METH_KEYWORDS,
     "Create a World from snapshot bytes."},
    {NULL, NULL, 0, NULL},
};

static PyModuleDef_Slot module_slots[] = {
    {Py_mod_exec, module_exec},
#if PY_VERSION_HEX >= 0x030D0000 && defined(Py_GIL_DISABLED)
    {Py_mod_gil, Py_MOD_GIL_NOT_USED},
#endif
    {0, NULL},
};

static struct PyModuleDef module_def = {
    PyModuleDef_HEAD_INIT,
    .m_name = "pybox2d._pybox2d",
    .m_doc = "CPython C-API extension backing pybox2d.",
    .m_size = 0,
    .m_methods = module_methods,
    .m_slots = module_slots,
};

PyMODINIT_FUNC PyInit__pybox2d(void) {
    return PyModuleDef_Init(&module_def);
}
