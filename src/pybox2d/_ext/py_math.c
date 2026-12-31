#include "py_compat.h"
#include "pybox2d.h"

#include <math.h>

static PyObject *vec2_new(PyTypeObject *type, PyObject *args, PyObject *kwds) {
    static char *kwlist[] = {"x", "y", NULL};
    PyObject *x_obj = NULL;
    PyObject *y_obj = NULL;
    if (!PyArg_ParseTupleAndKeywords(args, kwds, "|OO:Vec2", kwlist, &x_obj, &y_obj)) {
        return NULL;
    }
    double x = 0.0;
    double y = 0.0;
    if (x_obj != NULL) {
        if (y_obj == NULL && !PyFloat_Check(x_obj) && !PyLong_Check(x_obj)) {
            b2Vec2 v;
            if (pybox2d_vec2_unpack(x_obj, &v) < 0) {
                return NULL;
            }
            x = v.x;
            y = v.y;
        } else {
            x = PyFloat_AsDouble(x_obj);
            if (x == -1.0 && PyErr_Occurred()) {
                return NULL;
            }
            if (y_obj != NULL) {
                y = PyFloat_AsDouble(y_obj);
                if (y == -1.0 && PyErr_Occurred()) {
                    return NULL;
                }
            }
        }
    }
    PyVec2Object *self = (PyVec2Object *)type->tp_alloc(type, 0);
    if (self == NULL) {
        return NULL;
    }
    self->x = x;
    self->y = y;
    return (PyObject *)self;
}

static PyObject *vec2_get_x(PyVec2Object *self, void *closure) {
    (void)closure;
    return PyFloat_FromDouble(self->x);
}

static int vec2_set_x(PyVec2Object *self, PyObject *value, void *closure) {
    (void)closure;
    if (value == NULL) {
        PyErr_SetString(PyExc_AttributeError, "cannot delete attribute");
        return -1;
    }
    double v = PyFloat_AsDouble(value);
    if (v == -1.0 && PyErr_Occurred()) {
        return -1;
    }
    self->x = v;
    return 0;
}

static PyObject *vec2_get_y(PyVec2Object *self, void *closure) {
    (void)closure;
    return PyFloat_FromDouble(self->y);
}

static int vec2_set_y(PyVec2Object *self, PyObject *value, void *closure) {
    (void)closure;
    if (value == NULL) {
        PyErr_SetString(PyExc_AttributeError, "cannot delete attribute");
        return -1;
    }
    double v = PyFloat_AsDouble(value);
    if (v == -1.0 && PyErr_Occurred()) {
        return -1;
    }
    self->y = v;
    return 0;
}

static PyObject *vec2_add(PyObject *a, PyObject *b) {
    b2Vec2 va;
    b2Vec2 vb;
    if (pybox2d_vec2_unpack(a, &va) < 0 || pybox2d_vec2_unpack(b, &vb) < 0) {
        PyErr_Clear();
        Py_RETURN_NOTIMPLEMENTED;
    }
    b2Vec2 r = {va.x + vb.x, va.y + vb.y};
    return pybox2d_vec2_wrap(r);
}

static PyObject *vec2_sub(PyObject *a, PyObject *b) {
    b2Vec2 va;
    b2Vec2 vb;
    if (pybox2d_vec2_unpack(a, &va) < 0 || pybox2d_vec2_unpack(b, &vb) < 0) {
        PyErr_Clear();
        Py_RETURN_NOTIMPLEMENTED;
    }
    b2Vec2 r = {va.x - vb.x, va.y - vb.y};
    return pybox2d_vec2_wrap(r);
}

static PyObject *vec2_mul(PyObject *a, PyObject *b) {
    PyVec2Object *v = NULL;
    PyObject *scalar_obj = NULL;
    if (PyObject_TypeCheck(a, &PyVec2_Type)) {
        v = (PyVec2Object *)a;
        scalar_obj = b;
    } else if (PyObject_TypeCheck(b, &PyVec2_Type)) {
        v = (PyVec2Object *)b;
        scalar_obj = a;
    } else {
        Py_RETURN_NOTIMPLEMENTED;
    }
    if (!PyFloat_Check(scalar_obj) && !PyLong_Check(scalar_obj)) {
        Py_RETURN_NOTIMPLEMENTED;
    }
    double s = PyFloat_AsDouble(scalar_obj);
    if (s == -1.0 && PyErr_Occurred()) {
        return NULL;
    }
    b2Vec2 r = {(float)(v->x * s), (float)(v->y * s)};
    return pybox2d_vec2_wrap(r);
}

static PyObject *vec2_truediv(PyObject *a, PyObject *b) {
    PyVec2Object *v = (PyVec2Object *)a;
    double s = PyFloat_AsDouble(b);
    if (s == -1.0 && PyErr_Occurred()) {
        PyErr_Clear();
        Py_RETURN_NOTIMPLEMENTED;
    }
    if (s == 0.0) {
        PyErr_SetString(PyExc_ZeroDivisionError, "division by zero");
        return NULL;
    }
    b2Vec2 r = {(float)(v->x / s), (float)(v->y / s)};
    return pybox2d_vec2_wrap(r);
}

static PyObject *vec2_neg(PyObject *a) {
    PyVec2Object *v = (PyVec2Object *)a;
    b2Vec2 r = {(float)-v->x, (float)-v->y};
    return pybox2d_vec2_wrap(r);
}

static PyObject *vec2_richcompare(PyObject *a, PyObject *b, int op) {
    if (op != Py_EQ && op != Py_NE) {
        Py_RETURN_NOTIMPLEMENTED;
    }
    b2Vec2 va;
    b2Vec2 vb;
    if (!PyObject_TypeCheck(a, &PyVec2_Type) || !PyObject_TypeCheck(b, &PyVec2_Type)) {
        Py_RETURN_NOTIMPLEMENTED;
    }
    if (pybox2d_vec2_unpack(a, &va) < 0 || pybox2d_vec2_unpack(b, &vb) < 0) {
        return NULL;
    }
    int eq = va.x == vb.x && va.y == vb.y;
    if (op == Py_NE) {
        eq = !eq;
    }
    return PyBool_FromLong(eq);
}

static Py_hash_t vec2_hash(PyObject *obj) {
    PyVec2Object *v = (PyVec2Object *)obj;
    union {
        double d;
        uint64_t u;
    } ux, uy;
    ux.d = v->x == 0.0 ? 0.0 : v->x;
    uy.d = v->y == 0.0 ? 0.0 : v->y;
    uint64_t h = ux.u ^ (uy.u * UINT64_C(0x9E3779B97F4A7C15));
    h ^= h >> 32;
    return (Py_hash_t)(h & PY_SSIZE_T_MAX);
}

static PyObject *vec2_dot(PyVec2Object *self, PyObject *arg) {
    b2Vec2 other;
    if (pybox2d_vec2_unpack(arg, &other) < 0) {
        return NULL;
    }
    return PyFloat_FromDouble((double)self->x * other.x + (double)self->y * other.y);
}

static PyObject *vec2_cross(PyVec2Object *self, PyObject *arg) {
    b2Vec2 other;
    if (pybox2d_vec2_unpack(arg, &other) < 0) {
        return NULL;
    }
    return PyFloat_FromDouble((double)self->x * other.y - (double)self->y * other.x);
}

static PyObject *vec2_length(PyVec2Object *self, PyObject *Py_UNUSED(ignored)) {
    return PyFloat_FromDouble(sqrt(self->x * self->x + self->y * self->y));
}

static PyObject *vec2_length_squared(PyVec2Object *self, PyObject *Py_UNUSED(ignored)) {
    return PyFloat_FromDouble(self->x * self->x + self->y * self->y);
}

static PyObject *vec2_normalized(PyVec2Object *self, PyObject *Py_UNUSED(ignored)) {
    double len = sqrt(self->x * self->x + self->y * self->y);
    if (len == 0.0) {
        return pybox2d_vec2_wrap((b2Vec2){0.0f, 0.0f});
    }
    return pybox2d_vec2_wrap((b2Vec2){(float)(self->x / len), (float)(self->y / len)});
}

static PyObject *vec2_rotated(PyVec2Object *self, PyObject *arg) {
    double angle = PyFloat_AsDouble(arg);
    if (angle == -1.0 && PyErr_Occurred()) {
        return NULL;
    }
    double c = cos(angle);
    double s = sin(angle);
    b2Vec2 r = {(float)(c * self->x - s * self->y), (float)(s * self->x + c * self->y)};
    return pybox2d_vec2_wrap(r);
}

static PyObject *vec2_to_tuple(PyVec2Object *self, PyObject *Py_UNUSED(ignored)) {
    return Py_BuildValue("(dd)", self->x, self->y);
}

static PyObject *vec2_repr(PyVec2Object *self) {
    char buf[96];
    PyOS_snprintf(buf, sizeof(buf), "Vec2(%g, %g)", self->x, self->y);
    return PyUnicode_FromString(buf);
}

static Py_ssize_t vec2_len(PyObject *self) {
    (void)self;
    return 2;
}

static PyObject *vec2_getitem(PyObject *obj, Py_ssize_t index) {
    PyVec2Object *self = (PyVec2Object *)obj;
    if (index == 0) {
        return PyFloat_FromDouble(self->x);
    }
    if (index == 1) {
        return PyFloat_FromDouble(self->y);
    }
    if (index < 0) {
        return vec2_getitem(obj, index + 2);
    }
    PyErr_SetString(PyExc_IndexError, "Vec2 index out of range");
    return NULL;
}

static PyObject *vec2_iter(PyObject *self) {
    return PySeqIter_New(self);
}

static PyNumberMethods vec2_as_number = {
    .nb_add = vec2_add,
    .nb_subtract = vec2_sub,
    .nb_multiply = vec2_mul,
    .nb_true_divide = vec2_truediv,
    .nb_negative = vec2_neg,
};

static PySequenceMethods vec2_as_sequence = {
    .sq_length = vec2_len,
    .sq_item = vec2_getitem,
};

static PyMethodDef vec2_methods[] = {
    {"dot", (PyCFunction)vec2_dot, METH_O, "Dot product with another vector."},
    {"cross", (PyCFunction)vec2_cross, METH_O, "2D cross product (z component)."},
    {"length", (PyCFunction)vec2_length, METH_NOARGS, "Euclidean length."},
    {"length_squared", (PyCFunction)vec2_length_squared, METH_NOARGS, "Squared length."},
    {"normalized", (PyCFunction)vec2_normalized, METH_NOARGS, "Unit vector in the same direction."},
    {"rotated", (PyCFunction)vec2_rotated, METH_O, "Rotate by an angle in radians."},
    {"to_tuple", (PyCFunction)vec2_to_tuple, METH_NOARGS, "Return (x, y)."},
    {NULL, NULL, 0, NULL},
};

static PyGetSetDef vec2_getset[] = {
    {"x", (getter)vec2_get_x, (setter)vec2_set_x, "X coordinate."},
    {"y", (getter)vec2_get_y, (setter)vec2_set_y, "Y coordinate."},
    {NULL, NULL, NULL, NULL},
};

PyTypeObject PyVec2_Type = {
    PyVarObject_HEAD_INIT(NULL, 0).tp_name = "pybox2d.Vec2",
    .tp_basicsize = sizeof(PyVec2Object),
    .tp_dealloc = (destructor)PyObject_Del,
    .tp_repr = (reprfunc)vec2_repr,
    .tp_as_number = &vec2_as_number,
    .tp_as_sequence = &vec2_as_sequence,
    .tp_hash = vec2_hash,
    .tp_flags = Py_TPFLAGS_DEFAULT,
    .tp_doc = "A 2D vector or point.",
    .tp_richcompare = vec2_richcompare,
    .tp_iter = vec2_iter,
    .tp_methods = vec2_methods,
    .tp_getset = vec2_getset,
    .tp_init = (initproc)0,
    .tp_new = vec2_new,
};

static PyObject *mod_dot(PyObject *module, PyObject *args) {
    (void)module;
    PyObject *a;
    PyObject *b;
    if (!PyArg_ParseTuple(args, "OO:dot", &a, &b)) {
        return NULL;
    }
    b2Vec2 va;
    b2Vec2 vb;
    if (pybox2d_vec2_unpack(a, &va) < 0 || pybox2d_vec2_unpack(b, &vb) < 0) {
        return NULL;
    }
    return PyFloat_FromDouble(b2Dot(va, vb));
}

static PyObject *mod_cross(PyObject *module, PyObject *args) {
    (void)module;
    PyObject *a;
    PyObject *b;
    if (!PyArg_ParseTuple(args, "OO:cross", &a, &b)) {
        return NULL;
    }
    b2Vec2 va;
    b2Vec2 vb;
    if (pybox2d_vec2_unpack(a, &va) < 0 || pybox2d_vec2_unpack(b, &vb) < 0) {
        return NULL;
    }
    return PyFloat_FromDouble(b2Cross(va, vb));
}

static PyObject *mod_normalize(PyObject *module, PyObject *arg) {
    (void)module;
    b2Vec2 v;
    if (pybox2d_vec2_unpack(arg, &v) < 0) {
        return NULL;
    }
    return pybox2d_vec2_wrap(b2Normalize(v));
}

static PyObject *mod_rotate(PyObject *module, PyObject *args) {
    (void)module;
    PyObject *vec;
    double angle;
    if (!PyArg_ParseTuple(args, "Od:rotate", &vec, &angle)) {
        return NULL;
    }
    b2Vec2 v;
    if (pybox2d_vec2_unpack(vec, &v) < 0) {
        return NULL;
    }
    return pybox2d_vec2_wrap(b2RotateVector(b2MakeRot((float)angle), v));
}

static PyObject *mod_is_valid_float(PyObject *module, PyObject *arg) {
    (void)module;
    double d = PyFloat_AsDouble(arg);
    if (d == -1.0 && PyErr_Occurred()) {
        return NULL;
    }
    return PyBool_FromLong(b2IsValidFloat((float)d));
}

static PyObject *mod_is_valid_vec2(PyObject *module, PyObject *arg) {
    (void)module;
    b2Vec2 v;
    if (pybox2d_vec2_unpack(arg, &v) < 0) {
        return NULL;
    }
    return PyBool_FromLong(b2IsValidVec2(v));
}

static PyObject *mod_get_length_units(PyObject *module, PyObject *Py_UNUSED(ignored)) {
    (void)module;
    return PyFloat_FromDouble(b2GetLengthUnitsPerMeter());
}

static PyObject *mod_set_length_units(PyObject *module, PyObject *arg) {
    (void)module;
    double units = PyFloat_AsDouble(arg);
    if (units == -1.0 && PyErr_Occurred()) {
        return NULL;
    }
    if (!isfinite(units) || units <= 0.0) {
        PyErr_SetString(PyExc_ValueError, "length units per meter must be finite and positive");
        return NULL;
    }
    b2SetLengthUnitsPerMeter((float)units);
    Py_RETURN_NONE;
}

static PyObject *mod_get_version(PyObject *module, PyObject *Py_UNUSED(ignored)) {
    (void)module;
    b2Version v = b2GetVersion();
    return Py_BuildValue("(iii)", v.major, v.minor, v.revision);
}

static PyObject *mod_get_byte_count(PyObject *module, PyObject *Py_UNUSED(ignored)) {
    (void)module;
    return PyLong_FromSize_t(b2GetByteCount());
}

static PyObject *mod_is_double_precision(PyObject *module, PyObject *Py_UNUSED(ignored)) {
    (void)module;
    return PyBool_FromLong(b2IsDoublePrecision());
}

static PyObject *mod_lerp(PyObject *module, PyObject *args) {
    (void)module;
    PyObject *a_obj;
    PyObject *b_obj;
    double t;
    if (!PyArg_ParseTuple(args, "OOd:lerp", &a_obj, &b_obj, &t)) {
        return NULL;
    }
    b2Vec2 a;
    b2Vec2 b;
    if (pybox2d_vec2_unpack(a_obj, &a) < 0 || pybox2d_vec2_unpack(b_obj, &b) < 0) {
        return NULL;
    }
    return pybox2d_vec2_wrap(b2Lerp(a, b, (float)t));
}

static PyObject *mod_distance(PyObject *module, PyObject *args) {
    (void)module;
    PyObject *a_obj;
    PyObject *b_obj;
    if (!PyArg_ParseTuple(args, "OO:distance", &a_obj, &b_obj)) {
        return NULL;
    }
    b2Vec2 a;
    b2Vec2 b;
    if (pybox2d_vec2_unpack(a_obj, &a) < 0 || pybox2d_vec2_unpack(b_obj, &b) < 0) {
        return NULL;
    }
    return PyFloat_FromDouble(b2Distance(a, b));
}

static PyObject *mod_clamp_vec2(PyObject *module, PyObject *args) {
    (void)module;
    PyObject *v_obj;
    double max_len;
    if (!PyArg_ParseTuple(args, "Od:clamp_length", &v_obj, &max_len)) {
        return NULL;
    }
    b2Vec2 v;
    if (pybox2d_vec2_unpack(v_obj, &v) < 0) {
        return NULL;
    }
    if (max_len < 0.0) {
        PyErr_SetString(PyExc_ValueError, "max_len must be non-negative");
        return NULL;
    }
    float len = b2Length(v);
    if (len > (float)max_len && len > 0.0f) {
        v = b2MulSV((float)max_len / len, v);
    }
    return pybox2d_vec2_wrap(v);
}

static PyMethodDef math_module_methods[] = {
    {"dot", mod_dot, METH_VARARGS, "Dot product of two vectors."},
    {"cross", mod_cross, METH_VARARGS, "2D cross product of two vectors."},
    {"normalize", mod_normalize, METH_O, "Return the normalized vector."},
    {"rotate", mod_rotate, METH_VARARGS, "Rotate a vector by an angle in radians."},
    {"is_valid_float", mod_is_valid_float, METH_O, "Return whether a float is finite."},
    {"is_valid_vec2", mod_is_valid_vec2, METH_O, "Return whether a vector is finite."},
    {"get_length_units_per_meter", mod_get_length_units, METH_NOARGS,
     "Return Box2D length units per meter."},
    {"set_length_units_per_meter", mod_set_length_units, METH_O,
     "Set Box2D length units per meter."},
    {"get_version", mod_get_version, METH_NOARGS,
     "Return Box2D version as (major, minor, revision)."},
    {"get_byte_count", mod_get_byte_count, METH_NOARGS, "Return Box2D allocated byte count."},
    {"is_double_precision", mod_is_double_precision, METH_NOARGS,
     "Return whether Box2D was built with double precision."},
    {"lerp", mod_lerp, METH_VARARGS, "Linearly interpolate two vectors."},
    {"distance", mod_distance, METH_VARARGS, "Distance between two points."},
    {"clamp_length", mod_clamp_vec2, METH_VARARGS, "Clamp a vector to a maximum length."},
    {NULL, NULL, 0, NULL},
};

int pybox2d_math_init(PyObject *module) {
    if (PyType_Ready(&PyVec2_Type) < 0) {
        return -1;
    }
    if (pybox2d_module_add_object_ref(module, "Vec2", (PyObject *)&PyVec2_Type) < 0) {
        return -1;
    }
    if (PyModule_AddFunctions(module, math_module_methods) < 0) {
        return -1;
    }
    PyObject *pi = PyFloat_FromDouble(B2_PI);
    if (pi == NULL) {
        return -1;
    }
    if (PyModule_AddObject(module, "PI", pi) < 0) {
        Py_DECREF(pi);
        return -1;
    }
    return 0;
}
