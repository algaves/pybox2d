#include "py_compat.h"
#include "pybox2d.h"

#include <math.h>
#include <string.h>

/* ------------------------------------------------------------------------- */
/* Generic attribute helpers                                                  */
/* ------------------------------------------------------------------------- */

static int attr_required(PyObject *obj, const char *name, PyObject **value) {
    PyObject *v = PyObject_GetAttrString(obj, name);
    if (v == NULL) {
        if (!PyErr_ExceptionMatches(PyExc_AttributeError)) {
            return -1;
        }
        PyErr_Clear();
        *value = NULL;
        return 0;
    }
    *value = v;
    return 1;
}

int pybox2d_attr_float(PyObject *obj, const char *name, float *out, int *found) {
    PyObject *v = NULL;
    int rc = attr_required(obj, name, &v);
    if (rc <= 0) {
        if (found != NULL) {
            *found = 0;
        }
        return rc;
    }
    double d = PyFloat_AsDouble(v);
    Py_DECREF(v);
    if (d == -1.0 && PyErr_Occurred()) {
        return -1;
    }
    *out = (float)d;
    if (found != NULL) {
        *found = 1;
    }
    return 1;
}

int pybox2d_attr_int(PyObject *obj, const char *name, int *out, int *found) {
    PyObject *v = NULL;
    int rc = attr_required(obj, name, &v);
    if (rc <= 0) {
        if (found != NULL) {
            *found = 0;
        }
        return rc;
    }
    long value = PyLong_AsLong(v);
    Py_DECREF(v);
    if (value == -1 && PyErr_Occurred()) {
        return -1;
    }
    *out = (int)value;
    if (found != NULL) {
        *found = 1;
    }
    return 1;
}

int pybox2d_attr_uint64(PyObject *obj, const char *name, uint64_t *out, int *found) {
    PyObject *v = NULL;
    int rc = attr_required(obj, name, &v);
    if (rc <= 0) {
        if (found != NULL) {
            *found = 0;
        }
        return rc;
    }
    unsigned long long value = PyLong_AsUnsignedLongLong(v);
    Py_DECREF(v);
    if (value == (unsigned long long)-1 && PyErr_Occurred()) {
        return -1;
    }
    *out = (uint64_t)value;
    if (found != NULL) {
        *found = 1;
    }
    return 1;
}

int pybox2d_attr_bool(PyObject *obj, const char *name, int *out, int *found) {
    PyObject *v = NULL;
    int rc = attr_required(obj, name, &v);
    if (rc <= 0) {
        if (found != NULL) {
            *found = 0;
        }
        return rc;
    }
    int truth = PyObject_IsTrue(v);
    Py_DECREF(v);
    if (truth < 0) {
        return -1;
    }
    *out = truth;
    if (found != NULL) {
        *found = 1;
    }
    return 1;
}

int pybox2d_attr_vec2(PyObject *obj, const char *name, b2Vec2 *out, int *found) {
    PyObject *v = NULL;
    int rc = attr_required(obj, name, &v);
    if (rc <= 0) {
        if (found != NULL) {
            *found = 0;
        }
        return rc;
    }
    if (v == Py_None) {
        Py_DECREF(v);
        if (found != NULL) {
            *found = 0;
        }
        return 1;
    }
    if (pybox2d_vec2_unpack(v, out) < 0) {
        Py_DECREF(v);
        return -1;
    }
    Py_DECREF(v);
    if (found != NULL) {
        *found = 1;
    }
    return 1;
}

int pybox2d_attr_frame(PyObject *obj, const char *name, b2Transform *out, int *found) {
    PyObject *v = NULL;
    int rc = attr_required(obj, name, &v);
    if (rc <= 0) {
        if (found != NULL) {
            *found = 0;
        }
        return rc;
    }
    if (pybox2d_parse_frame_arg(v, name, out) < 0) {
        Py_DECREF(v);
        return -1;
    }
    Py_DECREF(v);
    if (found != NULL) {
        *found = 1;
    }
    return 1;
}

int pybox2d_attr_string(PyObject *obj, const char *name, const char **out, int *found) {
    PyObject *v = NULL;
    int rc = attr_required(obj, name, &v);
    if (rc <= 0) {
        if (found != NULL) {
            *found = 0;
        }
        return rc;
    }
    if (v == Py_None) {
        Py_DECREF(v);
        if (found != NULL) {
            *found = 0;
        }
        return 1;
    }
    const char *s = PyUnicode_AsUTF8(v);
    if (s == NULL) {
        Py_DECREF(v);
        return -1;
    }
    *out = s;
    Py_DECREF(v);
    if (found != NULL) {
        *found = 1;
    }
    return 1;
}

int pybox2d_attr_object(PyObject *obj, const char *name, PyObject **out) {
    PyObject *v = NULL;
    int rc = attr_required(obj, name, &v);
    if (rc <= 0) {
        *out = NULL;
        return rc;
    }
    *out = v; /* new reference */
    return 1;
}

int pybox2d_parse_vec2_arg(PyObject *obj, const char *name, b2Vec2 *out) {
    (void)name;
    if (pybox2d_vec2_unpack(obj, out) < 0) {
        if (!PyErr_Occurred()) {
            PyErr_Format(PyExc_TypeError, "%s must be a Vec2 or a 2-sequence of floats", name);
        }
        return -1;
    }
    return 0;
}

int pybox2d_parse_float_arg(PyObject *obj, const char *name, float *out) {
    double d = PyFloat_AsDouble(obj);
    if (d == -1.0 && PyErr_Occurred()) {
        PyErr_Format(PyExc_TypeError, "%s must be a real number", name);
        return -1;
    }
    if (!isfinite(d)) {
        PyErr_Format(PyExc_ValueError, "%s must be finite", name);
        return -1;
    }
    *out = (float)d;
    return 0;
}

int pybox2d_parse_int_arg(PyObject *obj, const char *name, int *out) {
    long value = PyLong_AsLong(obj);
    if (value == -1 && PyErr_Occurred()) {
        PyErr_Format(PyExc_TypeError, "%s must be an integer", name);
        return -1;
    }
    *out = (int)value;
    return 0;
}

int pybox2d_parse_bool_arg(PyObject *obj, const char *name, int *out) {
    (void)name;
    int truth = PyObject_IsTrue(obj);
    if (truth < 0) {
        return -1;
    }
    *out = truth;
    return 0;
}

int pybox2d_parse_frame_arg(PyObject *obj, const char *name, b2Transform *out) {
    if (PyObject_TypeCheck(obj, &PyVec2_Type)) {
        /* Not a frame: a plain position is rejected to avoid ambiguity. */
        PyErr_Format(PyExc_TypeError, "%s must be (x, y, angle) or Transform", name);
        return -1;
    }
    PyObject *seq = PySequence_Fast(obj, "frame must be a sequence");
    if (seq == NULL) {
        return -1;
    }
    Py_ssize_t len = PySequence_Fast_GET_SIZE(seq);
    if (len != 3) {
        Py_DECREF(seq);
        PyErr_Format(PyExc_ValueError, "%s must contain exactly 3 values: (x, y, angle)", name);
        return -1;
    }
    double x = PyFloat_AsDouble(PySequence_Fast_GET_ITEM(seq, 0));
    double y = PyFloat_AsDouble(PySequence_Fast_GET_ITEM(seq, 1));
    double angle = PyFloat_AsDouble(PySequence_Fast_GET_ITEM(seq, 2));
    Py_DECREF(seq);
    if (PyErr_Occurred()) {
        return -1;
    }
    out->p.x = (float)x;
    out->p.y = (float)y;
    out->q = b2MakeRot((float)angle);
    return 0;
}

/* ------------------------------------------------------------------------- */
/* Vec2                                                                       */
/* ------------------------------------------------------------------------- */

PyObject *pybox2d_vec2_wrap(b2Vec2 v) {
    PyVec2Object *self = PyObject_New(PyVec2Object, &PyVec2_Type);
    if (self == NULL) {
        return NULL;
    }
    self->x = v.x;
    self->y = v.y;
    return (PyObject *)self;
}

int pybox2d_vec2_unpack(PyObject *obj, b2Vec2 *out) {
    if (PyObject_TypeCheck(obj, &PyVec2_Type)) {
        PyVec2Object *v = (PyVec2Object *)obj;
        out->x = (float)v->x;
        out->y = (float)v->y;
        return 0;
    }
    if (PyUnicode_Check(obj) || PyBytes_Check(obj) || PyObject_TypeCheck(obj, &PyPolygon_Type)) {
        PyErr_SetString(PyExc_TypeError, "expected a Vec2 or a 2-sequence of floats");
        return -1;
    }
    PyObject *seq = PySequence_Fast(obj, "expected a Vec2 or a 2-sequence of floats");
    if (seq == NULL) {
        return -1;
    }
    Py_ssize_t len = PySequence_Fast_GET_SIZE(seq);
    if (len != 2) {
        Py_DECREF(seq);
        PyErr_SetString(PyExc_ValueError, "expected exactly 2 coordinates");
        return -1;
    }
    double x = PyFloat_AsDouble(PySequence_Fast_GET_ITEM(seq, 0));
    double y = PyFloat_AsDouble(PySequence_Fast_GET_ITEM(seq, 1));
    Py_DECREF(seq);
    if (PyErr_Occurred()) {
        return -1;
    }
    out->x = (float)x;
    out->y = (float)y;
    return 0;
}

PyObject *pybox2d_make_transform(b2Transform transform) {
    PyObject *p = pybox2d_vec2_wrap(transform.p);
    if (p == NULL) {
        return NULL;
    }
    PyObject *result = Py_BuildValue("(Oif)", p, transform.q.c, transform.q.s);
    Py_DECREF(p);
    return result;
}

PyObject *pybox2d_make_aabb(b2AABB aabb) {
    PyObject *lo = pybox2d_vec2_wrap(aabb.lowerBound);
    PyObject *hi = pybox2d_vec2_wrap(aabb.upperBound);
    if (lo == NULL || hi == NULL) {
        Py_XDECREF(lo);
        Py_XDECREF(hi);
        return NULL;
    }
    PyObject *result = PyTuple_Pack(2, lo, hi);
    Py_DECREF(lo);
    Py_DECREF(hi);
    return result;
}

/* ------------------------------------------------------------------------- */
/* Locking helpers                                                            */
/* ------------------------------------------------------------------------- */

int pybox2d_world_lock(PyWorldObject *world) {
    if (world->lock == NULL) {
        PyErr_SetString(PyBox2D_ClosedError, "world is closed");
        return -1;
    }
    Py_BEGIN_ALLOW_THREADS PyThread_acquire_lock(world->lock, WAIT_LOCK);
    Py_END_ALLOW_THREADS if (world->closed) {
        PyThread_release_lock(world->lock);
        PyErr_SetString(PyBox2D_ClosedError, "world is closed");
        return -1;
    }
    return 0;
}

void pybox2d_world_unlock(PyWorldObject *world) {
    PyThread_release_lock(world->lock);
}

PyObject *pybox2d_make_defs_object(const char *class_name, PyObject *kwargs) {
    PyObject *mod = PyImport_ImportModule("pybox2d._defs");
    if (mod == NULL) {
        return NULL;
    }
    PyObject *cls = PyObject_GetAttrString(mod, class_name);
    Py_DECREF(mod);
    if (cls == NULL) {
        return NULL;
    }
    PyObject *args = PyTuple_New(0);
    if (args == NULL) {
        Py_DECREF(cls);
        return NULL;
    }
    PyObject *result = PyObject_Call(cls, args, kwargs);
    Py_DECREF(args);
    Py_DECREF(cls);
    return result;
}

PyObject *pybox2d_filter_to_py(const b2Filter *filter) {
    PyObject *kwargs = Py_BuildValue(
        "{s:K,s:K,s:i}", "category_bits", (unsigned long long)filter->categoryBits, "mask_bits",
        (unsigned long long)filter->maskBits, "group_index", filter->groupIndex);
    if (kwargs == NULL) {
        return NULL;
    }
    PyObject *result = pybox2d_make_defs_object("Filter", kwargs);
    Py_DECREF(kwargs);
    return result;
}

PyObject *pybox2d_surface_material_to_py(const b2SurfaceMaterial *mat) {
    PyObject *kwargs = Py_BuildValue(
        "{s:d,s:d,s:d,s:d,s:K,s:k}", "friction", (double)mat->friction, "restitution",
        (double)mat->restitution, "rolling_resistance", (double)mat->rollingResistance,
        "tangent_speed", (double)mat->tangentSpeed, "user_material_id",
        (unsigned long long)mat->userMaterialId, "custom_color", mat->customColor);
    if (kwargs == NULL) {
        return NULL;
    }
    PyObject *result = pybox2d_make_defs_object("SurfaceMaterial", kwargs);
    Py_DECREF(kwargs);
    return result;
}

PyObject *pybox2d_motion_locks_to_py(const b2MotionLocks *locks) {
    PyObject *kwargs = Py_BuildValue(
        "{s:O,s:O,s:O}", "linear_x", locks->linearX ? Py_True : Py_False, "linear_y",
        locks->linearY ? Py_True : Py_False, "angular_z", locks->angularZ ? Py_True : Py_False);
    if (kwargs == NULL) {
        return NULL;
    }
    PyObject *result = pybox2d_make_defs_object("MotionLocks", kwargs);
    Py_DECREF(kwargs);
    return result;
}
