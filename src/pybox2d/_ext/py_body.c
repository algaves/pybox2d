#include "py_compat.h"
#include "pybox2d.h"

#include <math.h>

static void body_dealloc(PyBodyObject *self) {
    Py_XDECREF(self->world);
    Py_TYPE(self)->tp_free((PyObject *)self);
}

static PyObject *body_repr(PyBodyObject *self) {
    return PyUnicode_FromFormat("<pybox2d.Body at %p>", (void *)self);
}

static PyObject *body_get_world(PyBodyObject *self, void *closure) {
    (void)closure;
    Py_INCREF(self->world);
    return self->world;
}

static PyObject *body_get_type(PyBodyObject *self, void *closure) {
    (void)closure;
    if (pybox2d_body_lock(self) < 0) {
        return NULL;
    }
    int type = (int)b2Body_GetType(self->id);
    pybox2d_world_unlock((PyWorldObject *)self->world);
    return PyLong_FromLong(type);
}

static int body_set_type(PyBodyObject *self, PyObject *value, void *closure) {
    (void)closure;
    if (value == NULL) {
        PyErr_SetString(PyExc_AttributeError, "cannot delete attribute");
        return -1;
    }
    int type;
    if (pybox2d_parse_int_arg(value, "type", &type) < 0) {
        return -1;
    }
    if (type < 0 || type > 2) {
        PyErr_SetString(PyExc_ValueError, "invalid BodyType");
        return -1;
    }
    if (pybox2d_body_lock(self) < 0) {
        return -1;
    }
    b2Body_SetType(self->id, (b2BodyType)type);
    pybox2d_world_unlock((PyWorldObject *)self->world);
    return 0;
}

static PyObject *body_get_position(PyBodyObject *self, void *closure) {
    (void)closure;
    if (pybox2d_body_lock(self) < 0) {
        return NULL;
    }
    b2Pos pos = b2Body_GetPosition(self->id);
    pybox2d_world_unlock((PyWorldObject *)self->world);
    return pybox2d_vec2_wrap((b2Vec2){(float)pos.x, (float)pos.y});
}

static int body_set_position(PyBodyObject *self, PyObject *value, void *closure) {
    (void)closure;
    if (value == NULL) {
        PyErr_SetString(PyExc_AttributeError, "cannot delete attribute");
        return -1;
    }
    b2Vec2 pos;
    if (pybox2d_vec2_unpack(value, &pos) < 0) {
        return -1;
    }
    if (pybox2d_body_lock(self) < 0) {
        return -1;
    }
    b2Rot rot = b2Body_GetRotation(self->id);
    b2Body_SetTransform(self->id, (b2Pos){pos.x, pos.y}, rot);
    pybox2d_world_unlock((PyWorldObject *)self->world);
    return 0;
}

static PyObject *body_get_angle(PyBodyObject *self, void *closure) {
    (void)closure;
    if (pybox2d_body_lock(self) < 0) {
        return NULL;
    }
    b2Rot rot = b2Body_GetRotation(self->id);
    float angle = b2Rot_GetAngle(rot);
    pybox2d_world_unlock((PyWorldObject *)self->world);
    return PyFloat_FromDouble(angle);
}

static int body_set_angle(PyBodyObject *self, PyObject *value, void *closure) {
    (void)closure;
    if (value == NULL) {
        PyErr_SetString(PyExc_AttributeError, "cannot delete attribute");
        return -1;
    }
    float angle;
    if (pybox2d_parse_float_arg(value, "angle", &angle) < 0) {
        return -1;
    }
    if (pybox2d_body_lock(self) < 0) {
        return -1;
    }
    b2Pos pos = b2Body_GetPosition(self->id);
    b2Body_SetTransform(self->id, pos, b2MakeRot(angle));
    pybox2d_world_unlock((PyWorldObject *)self->world);
    return 0;
}

static PyObject *body_get_linear_velocity(PyBodyObject *self, void *closure) {
    (void)closure;
    if (pybox2d_body_lock(self) < 0) {
        return NULL;
    }
    b2Vec2 v = b2Body_GetLinearVelocity(self->id);
    pybox2d_world_unlock((PyWorldObject *)self->world);
    return pybox2d_vec2_wrap(v);
}

static int body_set_linear_velocity(PyBodyObject *self, PyObject *value, void *closure) {
    (void)closure;
    if (value == NULL) {
        PyErr_SetString(PyExc_AttributeError, "cannot delete attribute");
        return -1;
    }
    b2Vec2 v;
    if (pybox2d_vec2_unpack(value, &v) < 0) {
        return -1;
    }
    if (pybox2d_body_lock(self) < 0) {
        return -1;
    }
    b2Body_SetLinearVelocity(self->id, v);
    pybox2d_world_unlock((PyWorldObject *)self->world);
    return 0;
}

#define BODY_GETSET_FLOAT(name, getter, setter)                                                    \
    static PyObject *body_get_##name(PyBodyObject *self, void *closure) {                          \
        (void)closure;                                                                             \
        if (pybox2d_body_lock(self) < 0) {                                                         \
            return NULL;                                                                           \
        }                                                                                          \
        float value = getter(self->id);                                                            \
        pybox2d_world_unlock((PyWorldObject *)self->world);                                        \
        return PyFloat_FromDouble(value);                                                          \
    }                                                                                              \
    static int body_set_##name(PyBodyObject *self, PyObject *value, void *closure) {               \
        (void)closure;                                                                             \
        if (value == NULL) {                                                                       \
            PyErr_SetString(PyExc_AttributeError, "cannot delete attribute");                      \
            return -1;                                                                             \
        }                                                                                          \
        float v;                                                                                   \
        if (pybox2d_parse_float_arg(value, #name, &v) < 0) {                                       \
            return -1;                                                                             \
        }                                                                                          \
        if (pybox2d_body_lock(self) < 0) {                                                         \
            return -1;                                                                             \
        }                                                                                          \
        setter(self->id, v);                                                                       \
        pybox2d_world_unlock((PyWorldObject *)self->world);                                        \
        return 0;                                                                                  \
    }

BODY_GETSET_FLOAT(angular_velocity, b2Body_GetAngularVelocity, b2Body_SetAngularVelocity)
BODY_GETSET_FLOAT(linear_damping, b2Body_GetLinearDamping, b2Body_SetLinearDamping)
BODY_GETSET_FLOAT(angular_damping, b2Body_GetAngularDamping, b2Body_SetAngularDamping)
BODY_GETSET_FLOAT(gravity_scale, b2Body_GetGravityScale, b2Body_SetGravityScale)
BODY_GETSET_FLOAT(sleep_threshold, b2Body_GetSleepThreshold, b2Body_SetSleepThreshold)
BODY_GETSET_FLOAT(safety_factor, b2Body_GetSafetyFactor, b2Body_SetSafetyFactor)

#define BODY_GETSET_BOOL(name, getter, setter)                                                     \
    static PyObject *body_get_##name(PyBodyObject *self, void *closure) {                          \
        (void)closure;                                                                             \
        if (pybox2d_body_lock(self) < 0) {                                                         \
            return NULL;                                                                           \
        }                                                                                          \
        int value = getter(self->id);                                                              \
        pybox2d_world_unlock((PyWorldObject *)self->world);                                        \
        return PyBool_FromLong(value);                                                             \
    }                                                                                              \
    static int body_set_##name(PyBodyObject *self, PyObject *value, void *closure) {               \
        (void)closure;                                                                             \
        if (value == NULL) {                                                                       \
            PyErr_SetString(PyExc_AttributeError, "cannot delete attribute");                      \
            return -1;                                                                             \
        }                                                                                          \
        int flag;                                                                                  \
        if (pybox2d_parse_bool_arg(value, #name, &flag) < 0) {                                     \
            return -1;                                                                             \
        }                                                                                          \
        if (pybox2d_body_lock(self) < 0) {                                                         \
            return -1;                                                                             \
        }                                                                                          \
        setter(self->id, flag != 0);                                                               \
        pybox2d_world_unlock((PyWorldObject *)self->world);                                        \
        return 0;                                                                                  \
    }

BODY_GETSET_BOOL(awake, b2Body_IsAwake, b2Body_SetAwake)
BODY_GETSET_BOOL(sleeping_enabled, b2Body_IsSleepingEnabled, b2Body_EnableSleeping)
BODY_GETSET_BOOL(bullet, b2Body_IsBullet, b2Body_SetBullet)
BODY_GETSET_BOOL(contact_recycling_enabled, b2Body_IsContactRecyclingEnabled,
                 b2Body_EnableContactRecycling)

static PyObject *body_get_enabled(PyBodyObject *self, void *closure) {
    (void)closure;
    if (pybox2d_body_lock(self) < 0) {
        return NULL;
    }
    int value = b2Body_IsEnabled(self->id);
    pybox2d_world_unlock((PyWorldObject *)self->world);
    return PyBool_FromLong(value);
}

static int body_set_enabled(PyBodyObject *self, PyObject *value, void *closure) {
    (void)closure;
    if (value == NULL) {
        PyErr_SetString(PyExc_AttributeError, "cannot delete attribute");
        return -1;
    }
    int flag;
    if (pybox2d_parse_bool_arg(value, "enabled", &flag) < 0) {
        return -1;
    }
    if (pybox2d_body_lock(self) < 0) {
        return -1;
    }
    if (flag) {
        b2Body_Enable(self->id);
    } else {
        b2Body_Disable(self->id);
    }
    pybox2d_world_unlock((PyWorldObject *)self->world);
    return 0;
}

static PyObject *body_get_name(PyBodyObject *self, void *closure) {
    (void)closure;
    if (pybox2d_body_lock(self) < 0) {
        return NULL;
    }
    const char *name = b2Body_GetName(self->id);
    PyObject *result = PyUnicode_FromString(name != NULL ? name : "");
    pybox2d_world_unlock((PyWorldObject *)self->world);
    return result;
}

static int body_set_name(PyBodyObject *self, PyObject *value, void *closure) {
    (void)closure;
    if (value == NULL) {
        PyErr_SetString(PyExc_AttributeError, "cannot delete attribute");
        return -1;
    }
    const char *name = PyUnicode_AsUTF8(value);
    if (name == NULL) {
        return -1;
    }
    if (pybox2d_body_lock(self) < 0) {
        return -1;
    }
    b2Body_SetName(self->id, name);
    pybox2d_world_unlock((PyWorldObject *)self->world);
    return 0;
}

static PyObject *body_get_mass(PyBodyObject *self, void *closure) {
    (void)closure;
    if (pybox2d_body_lock(self) < 0) {
        return NULL;
    }
    float mass = b2Body_GetMass(self->id);
    pybox2d_world_unlock((PyWorldObject *)self->world);
    return PyFloat_FromDouble(mass);
}

static PyObject *body_get_rotational_inertia(PyBodyObject *self, void *closure) {
    (void)closure;
    if (pybox2d_body_lock(self) < 0) {
        return NULL;
    }
    float value = b2Body_GetRotationalInertia(self->id);
    pybox2d_world_unlock((PyWorldObject *)self->world);
    return PyFloat_FromDouble(value);
}

static PyObject *body_get_local_center(PyBodyObject *self, void *closure) {
    (void)closure;
    if (pybox2d_body_lock(self) < 0) {
        return NULL;
    }
    b2Vec2 v = b2Body_GetLocalCenter(self->id);
    pybox2d_world_unlock((PyWorldObject *)self->world);
    return pybox2d_vec2_wrap(v);
}

static PyObject *body_get_world_center(PyBodyObject *self, void *closure) {
    (void)closure;
    if (pybox2d_body_lock(self) < 0) {
        return NULL;
    }
    b2Pos p = b2Body_GetWorldCenter(self->id);
    pybox2d_world_unlock((PyWorldObject *)self->world);
    return pybox2d_vec2_wrap((b2Vec2){(float)p.x, (float)p.y});
}

static PyObject *body_get_mass_data(PyBodyObject *self, void *closure) {
    (void)closure;
    if (pybox2d_body_lock(self) < 0) {
        return NULL;
    }
    b2MassData data = b2Body_GetMassData(self->id);
    pybox2d_world_unlock((PyWorldObject *)self->world);
    PyObject *center = pybox2d_vec2_wrap(data.center);
    if (center == NULL) {
        return NULL;
    }
    PyObject *result =
        Py_BuildValue("(dOd)", (double)data.mass, center, (double)data.rotationalInertia);
    Py_DECREF(center);
    return result;
}

static int body_set_mass_data(PyBodyObject *self, PyObject *value, void *closure) {
    (void)closure;
    if (value == NULL) {
        PyErr_SetString(PyExc_AttributeError, "cannot delete attribute");
        return -1;
    }
    PyObject *seq = PySequence_Fast(value, "mass_data must be (mass, center, inertia)");
    if (seq == NULL) {
        return -1;
    }
    if (PySequence_Fast_GET_SIZE(seq) != 3) {
        Py_DECREF(seq);
        PyErr_SetString(PyExc_ValueError, "mass_data must be (mass, center, inertia)");
        return -1;
    }
    b2MassData data;
    data.mass = (float)PyFloat_AsDouble(PySequence_Fast_GET_ITEM(seq, 0));
    if (PyErr_Occurred() ||
        pybox2d_vec2_unpack(PySequence_Fast_GET_ITEM(seq, 1), &data.center) < 0) {
        Py_DECREF(seq);
        if (!PyErr_Occurred()) {
            PyErr_SetString(PyExc_TypeError, "mass_data center must be a 2-sequence");
        }
        return -1;
    }
    data.rotationalInertia = (float)PyFloat_AsDouble(PySequence_Fast_GET_ITEM(seq, 2));
    Py_DECREF(seq);
    if (PyErr_Occurred()) {
        return -1;
    }
    if (pybox2d_body_lock(self) < 0) {
        return -1;
    }
    b2Body_SetMassData(self->id, data);
    pybox2d_world_unlock((PyWorldObject *)self->world);
    return 0;
}

static PyObject *body_set_transform(PyBodyObject *self, PyObject *args, PyObject *kwds) {
    static char *kwlist[] = {"position", "angle", NULL};
    PyObject *pos_obj;
    double angle = 0.0;
    if (!PyArg_ParseTupleAndKeywords(args, kwds, "O|d:set_transform", kwlist, &pos_obj, &angle)) {
        return NULL;
    }
    b2Vec2 pos;
    if (pybox2d_vec2_unpack(pos_obj, &pos) < 0) {
        return NULL;
    }
    if (pybox2d_body_lock(self) < 0) {
        return NULL;
    }
    b2Body_SetTransform(self->id, (b2Pos){pos.x, pos.y}, b2MakeRot((float)angle));
    pybox2d_world_unlock((PyWorldObject *)self->world);
    Py_RETURN_NONE;
}

static PyObject *body_get_transform(PyBodyObject *self, PyObject *Py_UNUSED(ignored)) {
    if (pybox2d_body_lock(self) < 0) {
        return NULL;
    }
    b2WorldTransform t = b2Body_GetTransform(self->id);
    pybox2d_world_unlock((PyWorldObject *)self->world);
    float angle = b2Rot_GetAngle(t.q);
    return Py_BuildValue("((dd)d)", (double)t.p.x, (double)t.p.y, (double)angle);
}

static PyObject *body_get_local_point(PyBodyObject *self, PyObject *arg) {
    b2Vec2 point;
    if (pybox2d_vec2_unpack(arg, &point) < 0) {
        return NULL;
    }
    if (pybox2d_body_lock(self) < 0) {
        return NULL;
    }
    b2Vec2 result = b2Body_GetLocalPoint(self->id, (b2Pos){point.x, point.y});
    pybox2d_world_unlock((PyWorldObject *)self->world);
    return pybox2d_vec2_wrap(result);
}

static PyObject *body_get_world_point(PyBodyObject *self, PyObject *arg) {
    b2Vec2 point;
    if (pybox2d_vec2_unpack(arg, &point) < 0) {
        return NULL;
    }
    if (pybox2d_body_lock(self) < 0) {
        return NULL;
    }
    b2Pos result = b2Body_GetWorldPoint(self->id, point);
    pybox2d_world_unlock((PyWorldObject *)self->world);
    return pybox2d_vec2_wrap((b2Vec2){(float)result.x, (float)result.y});
}

static PyObject *body_get_local_vector(PyBodyObject *self, PyObject *arg) {
    b2Vec2 v;
    if (pybox2d_vec2_unpack(arg, &v) < 0) {
        return NULL;
    }
    if (pybox2d_body_lock(self) < 0) {
        return NULL;
    }
    b2Vec2 result = b2Body_GetLocalVector(self->id, v);
    pybox2d_world_unlock((PyWorldObject *)self->world);
    return pybox2d_vec2_wrap(result);
}

static PyObject *body_get_world_vector(PyBodyObject *self, PyObject *arg) {
    b2Vec2 v;
    if (pybox2d_vec2_unpack(arg, &v) < 0) {
        return NULL;
    }
    if (pybox2d_body_lock(self) < 0) {
        return NULL;
    }
    b2Vec2 result = b2Body_GetWorldVector(self->id, v);
    pybox2d_world_unlock((PyWorldObject *)self->world);
    return pybox2d_vec2_wrap(result);
}

static PyObject *body_get_local_point_velocity(PyBodyObject *self, PyObject *arg) {
    b2Vec2 v;
    if (pybox2d_vec2_unpack(arg, &v) < 0) {
        return NULL;
    }
    if (pybox2d_body_lock(self) < 0) {
        return NULL;
    }
    b2Vec2 result = b2Body_GetLocalPointVelocity(self->id, v);
    pybox2d_world_unlock((PyWorldObject *)self->world);
    return pybox2d_vec2_wrap(result);
}

static PyObject *body_get_world_point_velocity(PyBodyObject *self, PyObject *arg) {
    b2Vec2 v;
    if (pybox2d_vec2_unpack(arg, &v) < 0) {
        return NULL;
    }
    if (pybox2d_body_lock(self) < 0) {
        return NULL;
    }
    b2Vec2 result = b2Body_GetWorldPointVelocity(self->id, (b2Pos){v.x, v.y});
    pybox2d_world_unlock((PyWorldObject *)self->world);
    return pybox2d_vec2_wrap(result);
}

static PyObject *body_apply_force(PyBodyObject *self, PyObject *args, PyObject *kwds) {
    static char *kwlist[] = {"force", "point", "wake", NULL};
    PyObject *force_obj;
    PyObject *point_obj;
    int wake = 1;
    if (!PyArg_ParseTupleAndKeywords(args, kwds, "OO|p:apply_force", kwlist, &force_obj, &point_obj,
                                     &wake)) {
        return NULL;
    }
    b2Vec2 force;
    b2Vec2 point;
    if (pybox2d_vec2_unpack(force_obj, &force) < 0 || pybox2d_vec2_unpack(point_obj, &point) < 0) {
        return NULL;
    }
    if (pybox2d_body_lock(self) < 0) {
        return NULL;
    }
    b2Body_ApplyForce(self->id, force, (b2Pos){point.x, point.y}, wake != 0);
    pybox2d_world_unlock((PyWorldObject *)self->world);
    Py_RETURN_NONE;
}

static PyObject *body_apply_force_to_center(PyBodyObject *self, PyObject *args, PyObject *kwds) {
    static char *kwlist[] = {"force", "wake", NULL};
    PyObject *force_obj;
    int wake = 1;
    if (!PyArg_ParseTupleAndKeywords(args, kwds, "O|p:apply_force_to_center", kwlist, &force_obj,
                                     &wake)) {
        return NULL;
    }
    b2Vec2 force;
    if (pybox2d_vec2_unpack(force_obj, &force) < 0) {
        return NULL;
    }
    if (pybox2d_body_lock(self) < 0) {
        return NULL;
    }
    b2Body_ApplyForceToCenter(self->id, force, wake != 0);
    pybox2d_world_unlock((PyWorldObject *)self->world);
    Py_RETURN_NONE;
}

static PyObject *body_apply_torque(PyBodyObject *self, PyObject *args, PyObject *kwds) {
    static char *kwlist[] = {"torque", "wake", NULL};
    double torque;
    int wake = 1;
    if (!PyArg_ParseTupleAndKeywords(args, kwds, "d|p:apply_torque", kwlist, &torque, &wake)) {
        return NULL;
    }
    if (pybox2d_body_lock(self) < 0) {
        return NULL;
    }
    b2Body_ApplyTorque(self->id, (float)torque, wake != 0);
    pybox2d_world_unlock((PyWorldObject *)self->world);
    Py_RETURN_NONE;
}

static PyObject *body_clear_forces(PyBodyObject *self, PyObject *Py_UNUSED(ignored)) {
    if (pybox2d_body_lock(self) < 0) {
        return NULL;
    }
    b2Body_ClearForces(self->id);
    pybox2d_world_unlock((PyWorldObject *)self->world);
    Py_RETURN_NONE;
}

static PyObject *body_apply_linear_impulse(PyBodyObject *self, PyObject *args, PyObject *kwds) {
    static char *kwlist[] = {"impulse", "point", "wake", NULL};
    PyObject *impulse_obj;
    PyObject *point_obj;
    int wake = 1;
    if (!PyArg_ParseTupleAndKeywords(args, kwds, "OO|p:apply_linear_impulse", kwlist, &impulse_obj,
                                     &point_obj, &wake)) {
        return NULL;
    }
    b2Vec2 impulse;
    b2Vec2 point;
    if (pybox2d_vec2_unpack(impulse_obj, &impulse) < 0 ||
        pybox2d_vec2_unpack(point_obj, &point) < 0) {
        return NULL;
    }
    if (pybox2d_body_lock(self) < 0) {
        return NULL;
    }
    b2Body_ApplyLinearImpulse(self->id, impulse, (b2Pos){point.x, point.y}, wake != 0);
    pybox2d_world_unlock((PyWorldObject *)self->world);
    Py_RETURN_NONE;
}

static PyObject *body_apply_linear_impulse_to_center(PyBodyObject *self, PyObject *args,
                                                     PyObject *kwds) {
    static char *kwlist[] = {"impulse", "wake", NULL};
    PyObject *impulse_obj;
    int wake = 1;
    if (!PyArg_ParseTupleAndKeywords(args, kwds, "O|p:apply_linear_impulse_to_center", kwlist,
                                     &impulse_obj, &wake)) {
        return NULL;
    }
    b2Vec2 impulse;
    if (pybox2d_vec2_unpack(impulse_obj, &impulse) < 0) {
        return NULL;
    }
    if (pybox2d_body_lock(self) < 0) {
        return NULL;
    }
    b2Body_ApplyLinearImpulseToCenter(self->id, impulse, wake != 0);
    pybox2d_world_unlock((PyWorldObject *)self->world);
    Py_RETURN_NONE;
}

static PyObject *body_apply_angular_impulse(PyBodyObject *self, PyObject *args, PyObject *kwds) {
    static char *kwlist[] = {"impulse", "wake", NULL};
    double impulse;
    int wake = 1;
    if (!PyArg_ParseTupleAndKeywords(args, kwds, "d|p:apply_angular_impulse", kwlist, &impulse,
                                     &wake)) {
        return NULL;
    }
    if (pybox2d_body_lock(self) < 0) {
        return NULL;
    }
    b2Body_ApplyAngularImpulse(self->id, (float)impulse, wake != 0);
    pybox2d_world_unlock((PyWorldObject *)self->world);
    Py_RETURN_NONE;
}

static PyObject *body_update_mass_from_shapes(PyBodyObject *self, PyObject *Py_UNUSED(ignored)) {
    if (pybox2d_body_lock(self) < 0) {
        return NULL;
    }
    b2Body_UpdateMassFromShapes(self->id);
    pybox2d_world_unlock((PyWorldObject *)self->world);
    Py_RETURN_NONE;
}

static PyObject *body_wake_touching(PyBodyObject *self, PyObject *Py_UNUSED(ignored)) {
    if (pybox2d_body_lock(self) < 0) {
        return NULL;
    }
    b2Body_WakeTouching(self->id);
    pybox2d_world_unlock((PyWorldObject *)self->world);
    Py_RETURN_NONE;
}

static PyObject *body_get_bounds(PyBodyObject *self, PyObject *Py_UNUSED(ignored)) {
    if (pybox2d_body_lock(self) < 0) {
        return NULL;
    }
    b2AABB aabb = b2Body_ComputeBounds(self->id);
    pybox2d_world_unlock((PyWorldObject *)self->world);
    return pybox2d_make_aabb(aabb);
}

static PyObject *body_shapes(PyBodyObject *self, PyObject *Py_UNUSED(ignored)) {
    PyWorldObject *world = (PyWorldObject *)self->world;
    if (pybox2d_body_lock(self) < 0) {
        return NULL;
    }
    int count = b2Body_GetShapeCount(self->id);
    if (count < 0) {
        pybox2d_world_unlock(world);
        PyErr_SetString(PyBox2D_Error, "failed to count shapes");
        return NULL;
    }
    b2ShapeId *ids = NULL;
    if (count > 0) {
        ids = PyMem_Malloc((size_t)count * sizeof(b2ShapeId));
        if (ids == NULL) {
            pybox2d_world_unlock(world);
            PyErr_NoMemory();
            return NULL;
        }
        int got = b2Body_GetShapes(self->id, ids, count);
        count = got > 0 ? got : 0;
    }
    PyObject *tuple = PyTuple_New(count);
    if (tuple == NULL) {
        PyMem_Free(ids);
        pybox2d_world_unlock(world);
        return NULL;
    }
    for (int i = 0; i < count; i++) {
        PyObject *shape = pybox2d_shape_wrap(world, ids[i]);
        if (shape == NULL) {
            Py_DECREF(tuple);
            PyMem_Free(ids);
            pybox2d_world_unlock(world);
            return NULL;
        }
        PyTuple_SET_ITEM(tuple, i, shape);
    }
    PyMem_Free(ids);
    pybox2d_world_unlock(world);
    return tuple;
}

static PyObject *body_get_shape_count(PyBodyObject *self, void *closure) {
    (void)closure;
    if (pybox2d_body_lock(self) < 0) {
        return NULL;
    }
    int count = b2Body_GetShapeCount(self->id);
    pybox2d_world_unlock((PyWorldObject *)self->world);
    return PyLong_FromLong(count);
}

static PyObject *body_joints(PyBodyObject *self, PyObject *Py_UNUSED(ignored)) {
    PyWorldObject *world = (PyWorldObject *)self->world;
    if (pybox2d_body_lock(self) < 0) {
        return NULL;
    }
    int count = b2Body_GetJointCount(self->id);
    if (count < 0) {
        pybox2d_world_unlock(world);
        PyErr_SetString(PyBox2D_Error, "failed to count joints");
        return NULL;
    }
    b2JointId *ids = NULL;
    if (count > 0) {
        ids = PyMem_Malloc((size_t)count * sizeof(b2JointId));
        if (ids == NULL) {
            pybox2d_world_unlock(world);
            PyErr_NoMemory();
            return NULL;
        }
        int got = b2Body_GetJoints(self->id, ids, count);
        count = got > 0 ? got : 0;
    }
    PyObject *tuple = PyTuple_New(count);
    if (tuple == NULL) {
        PyMem_Free(ids);
        pybox2d_world_unlock(world);
        return NULL;
    }
    for (int i = 0; i < count; i++) {
        PyObject *joint = pybox2d_joint_wrap(world, ids[i]);
        if (joint == NULL) {
            Py_DECREF(tuple);
            PyMem_Free(ids);
            pybox2d_world_unlock(world);
            return NULL;
        }
        PyTuple_SET_ITEM(tuple, i, joint);
    }
    PyMem_Free(ids);
    pybox2d_world_unlock(world);
    return tuple;
}

static PyObject *body_get_joint_count(PyBodyObject *self, void *closure) {
    (void)closure;
    if (pybox2d_body_lock(self) < 0) {
        return NULL;
    }
    int count = b2Body_GetJointCount(self->id);
    pybox2d_world_unlock((PyWorldObject *)self->world);
    return PyLong_FromLong(count);
}

static PyObject *body_destroy(PyBodyObject *self, PyObject *Py_UNUSED(ignored)) {
    if (pybox2d_body_lock(self) < 0) {
        return NULL;
    }
    b2DestroyBody(self->id);
    pybox2d_world_unlock((PyWorldObject *)self->world);
    Py_RETURN_NONE;
}

static PyObject *body_is_valid(PyBodyObject *self, PyObject *Py_UNUSED(ignored)) {
    PyWorldObject *world = (PyWorldObject *)self->world;
    if (pybox2d_world_lock(world) < 0) {
        return NULL;
    }
    int valid = b2Body_IsValid(self->id);
    pybox2d_world_unlock(world);
    return PyBool_FromLong(valid);
}

static PyObject *body_get_min_extent(PyBodyObject *self, void *closure) {
    (void)closure;
    if (pybox2d_body_lock(self) < 0) {
        return NULL;
    }
    float value = b2Body_GetMinExtent(self->id);
    pybox2d_world_unlock((PyWorldObject *)self->world);
    return PyFloat_FromDouble(value);
}

static PyObject *body_get_max_extent(PyBodyObject *self, void *closure) {
    (void)closure;
    if (pybox2d_body_lock(self) < 0) {
        return NULL;
    }
    float value = b2Body_GetMaxExtent(self->id);
    pybox2d_world_unlock((PyWorldObject *)self->world);
    return PyFloat_FromDouble(value);
}

static PyObject *body_create_circle(PyBodyObject *self, PyObject *args, PyObject *kwds) {
    static char *kwlist[] = {"circle", "defn", NULL};
    PyObject *circle_obj;
    PyObject *defn = NULL;
    if (!PyArg_ParseTupleAndKeywords(args, kwds, "O|O:create_circle", kwlist, &circle_obj, &defn)) {
        return NULL;
    }
    b2Circle circle = {{0.0f, 0.0f}, 1.0f};
    PyObject *center_obj = NULL;
    int rc = pybox2d_attr_object(circle_obj, "center", &center_obj);
    if (rc < 0) {
        return NULL;
    }
    if (rc > 0) {
        if (pybox2d_vec2_unpack(center_obj, &circle.center) < 0) {
            Py_DECREF(center_obj);
            return NULL;
        }
        Py_DECREF(center_obj);
    }
    if (pybox2d_attr_float(circle_obj, "radius", &circle.radius, NULL) < 0) {
        return NULL;
    }
    if (!(circle.radius > 0.0f)) {
        PyErr_SetString(PyExc_ValueError, "circle radius must be positive");
        return NULL;
    }
    b2ShapeDef def;
    if (pybox2d_read_shape_def(defn, &def) < 0) {
        return NULL;
    }
    PyWorldObject *world = (PyWorldObject *)self->world;
    if (pybox2d_body_lock(self) < 0) {
        return NULL;
    }
    b2ShapeId id = b2CreateCircleShape(self->id, &def, &circle);
    if (!b2Shape_IsValid(id)) {
        pybox2d_world_unlock(world);
        PyErr_SetString(PyBox2D_Error, "failed to create circle shape");
        return NULL;
    }
    PyObject *result = pybox2d_shape_wrap(world, id);
    pybox2d_world_unlock(world);
    return result;
}

static PyObject *body_create_capsule(PyBodyObject *self, PyObject *args, PyObject *kwds) {
    static char *kwlist[] = {"capsule", "defn", NULL};
    PyObject *capsule_obj;
    PyObject *defn = NULL;
    if (!PyArg_ParseTupleAndKeywords(args, kwds, "O|O:create_capsule", kwlist, &capsule_obj,
                                     &defn)) {
        return NULL;
    }
    b2Capsule capsule = {{0.0f, -0.5f}, {0.0f, 0.5f}, 0.5f};
    PyObject *c1 = NULL;
    PyObject *c2 = NULL;
    int rc = pybox2d_attr_object(capsule_obj, "center1", &c1);
    if (rc < 0) {
        return NULL;
    }
    if (rc > 0) {
        if (pybox2d_vec2_unpack(c1, &capsule.center1) < 0) {
            Py_DECREF(c1);
            return NULL;
        }
        Py_DECREF(c1);
    }
    rc = pybox2d_attr_object(capsule_obj, "center2", &c2);
    if (rc < 0) {
        return NULL;
    }
    if (rc > 0) {
        if (pybox2d_vec2_unpack(c2, &capsule.center2) < 0) {
            Py_DECREF(c2);
            return NULL;
        }
        Py_DECREF(c2);
    }
    if (pybox2d_attr_float(capsule_obj, "radius", &capsule.radius, NULL) < 0) {
        return NULL;
    }
    if (!(capsule.radius > 0.0f)) {
        PyErr_SetString(PyExc_ValueError, "capsule radius must be positive");
        return NULL;
    }
    b2ShapeDef def;
    if (pybox2d_read_shape_def(defn, &def) < 0) {
        return NULL;
    }
    PyWorldObject *world = (PyWorldObject *)self->world;
    if (pybox2d_body_lock(self) < 0) {
        return NULL;
    }
    b2ShapeId id = b2CreateCapsuleShape(self->id, &def, &capsule);
    if (!b2Shape_IsValid(id)) {
        pybox2d_world_unlock(world);
        PyErr_SetString(PyBox2D_Error, "failed to create capsule shape");
        return NULL;
    }
    PyObject *result = pybox2d_shape_wrap(world, id);
    pybox2d_world_unlock(world);
    return result;
}

static PyObject *body_create_segment(PyBodyObject *self, PyObject *args, PyObject *kwds) {
    static char *kwlist[] = {"segment", "defn", NULL};
    PyObject *segment_obj;
    PyObject *defn = NULL;
    if (!PyArg_ParseTupleAndKeywords(args, kwds, "O|O:create_segment", kwlist, &segment_obj,
                                     &defn)) {
        return NULL;
    }
    b2Segment segment = {{-0.5f, 0.0f}, {0.5f, 0.0f}};
    PyObject *p1 = NULL;
    PyObject *p2 = NULL;
    int rc = pybox2d_attr_object(segment_obj, "point1", &p1);
    if (rc < 0) {
        return NULL;
    }
    if (rc > 0) {
        if (pybox2d_vec2_unpack(p1, &segment.point1) < 0) {
            Py_DECREF(p1);
            return NULL;
        }
        Py_DECREF(p1);
    }
    rc = pybox2d_attr_object(segment_obj, "point2", &p2);
    if (rc < 0) {
        return NULL;
    }
    if (rc > 0) {
        if (pybox2d_vec2_unpack(p2, &segment.point2) < 0) {
            Py_DECREF(p2);
            return NULL;
        }
        Py_DECREF(p2);
    }
    b2ShapeDef def;
    if (pybox2d_read_shape_def(defn, &def) < 0) {
        return NULL;
    }
    PyWorldObject *world = (PyWorldObject *)self->world;
    if (pybox2d_body_lock(self) < 0) {
        return NULL;
    }
    b2ShapeId id = b2CreateSegmentShape(self->id, &def, &segment);
    if (!b2Shape_IsValid(id)) {
        pybox2d_world_unlock(world);
        PyErr_SetString(PyBox2D_Error, "failed to create segment shape");
        return NULL;
    }
    PyObject *result = pybox2d_shape_wrap(world, id);
    pybox2d_world_unlock(world);
    return result;
}

static PyObject *body_create_polygon(PyBodyObject *self, PyObject *args, PyObject *kwds) {
    static char *kwlist[] = {"polygon", "defn", NULL};
    PyObject *polygon_obj;
    PyObject *defn = NULL;
    if (!PyArg_ParseTupleAndKeywords(args, kwds, "O|O:create_polygon", kwlist, &polygon_obj,
                                     &defn)) {
        return NULL;
    }
    b2Polygon poly;
    if (pybox2d_polygon_unpack(polygon_obj, &poly) < 0) {
        return NULL;
    }
    b2ShapeDef def;
    if (pybox2d_read_shape_def(defn, &def) < 0) {
        return NULL;
    }
    PyWorldObject *world = (PyWorldObject *)self->world;
    if (pybox2d_body_lock(self) < 0) {
        return NULL;
    }
    b2ShapeId id = b2CreatePolygonShape(self->id, &def, &poly);
    if (!b2Shape_IsValid(id)) {
        pybox2d_world_unlock(world);
        PyErr_SetString(PyBox2D_Error, "failed to create polygon shape");
        return NULL;
    }
    PyObject *result = pybox2d_shape_wrap(world, id);
    pybox2d_world_unlock(world);
    return result;
}

static PyObject *body_create_box(PyBodyObject *self, PyObject *args, PyObject *kwds) {
    static char *kwlist[] = {"half_width", "half_height", "defn", NULL};
    double half_width;
    double half_height;
    PyObject *defn = NULL;
    if (!PyArg_ParseTupleAndKeywords(args, kwds, "dd|O:create_box", kwlist, &half_width,
                                     &half_height, &defn)) {
        return NULL;
    }
    if (half_width <= 0.0 || half_height <= 0.0) {
        PyErr_SetString(PyExc_ValueError, "half extents must be positive");
        return NULL;
    }
    b2ShapeDef def;
    if (pybox2d_read_shape_def(defn, &def) < 0) {
        return NULL;
    }
    b2Polygon poly = b2MakeBox((float)half_width, (float)half_height);
    PyWorldObject *world = (PyWorldObject *)self->world;
    if (pybox2d_body_lock(self) < 0) {
        return NULL;
    }
    b2ShapeId id = b2CreatePolygonShape(self->id, &def, &poly);
    if (!b2Shape_IsValid(id)) {
        pybox2d_world_unlock(world);
        PyErr_SetString(PyBox2D_Error, "failed to create box shape");
        return NULL;
    }
    PyObject *result = pybox2d_shape_wrap(world, id);
    pybox2d_world_unlock(world);
    return result;
}

static PyObject *body_create_square(PyBodyObject *self, PyObject *args, PyObject *kwds) {
    static char *kwlist[] = {"half_width", "defn", NULL};
    double half_width;
    PyObject *defn = NULL;
    if (!PyArg_ParseTupleAndKeywords(args, kwds, "d|O:create_square", kwlist, &half_width, &defn)) {
        return NULL;
    }
    if (half_width <= 0.0) {
        PyErr_SetString(PyExc_ValueError, "half_width must be positive");
        return NULL;
    }
    b2ShapeDef def;
    if (pybox2d_read_shape_def(defn, &def) < 0) {
        return NULL;
    }
    b2Polygon poly = b2MakeSquare((float)half_width);
    PyWorldObject *world = (PyWorldObject *)self->world;
    if (pybox2d_body_lock(self) < 0) {
        return NULL;
    }
    b2ShapeId id = b2CreatePolygonShape(self->id, &def, &poly);
    if (!b2Shape_IsValid(id)) {
        pybox2d_world_unlock(world);
        PyErr_SetString(PyBox2D_Error, "failed to create square shape");
        return NULL;
    }
    PyObject *result = pybox2d_shape_wrap(world, id);
    pybox2d_world_unlock(world);
    return result;
}

static PyObject *body_get_motion_locks(PyBodyObject *self, void *closure) {
    (void)closure;
    if (pybox2d_body_lock(self) < 0) {
        return NULL;
    }
    b2MotionLocks locks = b2Body_GetMotionLocks(self->id);
    pybox2d_world_unlock((PyWorldObject *)self->world);
    return pybox2d_motion_locks_to_py(&locks);
}

static int body_set_motion_locks(PyBodyObject *self, PyObject *value, void *closure) {
    (void)closure;
    if (value == NULL) {
        PyErr_SetString(PyExc_AttributeError, "cannot delete attribute");
        return -1;
    }
    if (pybox2d_body_lock(self) < 0) {
        return -1;
    }
    b2MotionLocks locks = b2Body_GetMotionLocks(self->id);
    pybox2d_world_unlock((PyWorldObject *)self->world);
    if (pybox2d_read_bool(value, "linear_x", &locks.linearX) < 0 ||
        pybox2d_read_bool(value, "linear_y", &locks.linearY) < 0 ||
        pybox2d_read_bool(value, "angular_z", &locks.angularZ) < 0) {
        return -1;
    }
    if (pybox2d_body_lock(self) < 0) {
        return -1;
    }
    b2Body_SetMotionLocks(self->id, locks);
    pybox2d_world_unlock((PyWorldObject *)self->world);
    return 0;
}

static PyObject *body_enable_contact_events(PyBodyObject *self, PyObject *arg) {
    int flag;
    if (pybox2d_parse_bool_arg(arg, "flag", &flag) < 0) {
        return NULL;
    }
    if (pybox2d_body_lock(self) < 0) {
        return NULL;
    }
    b2Body_EnableContactEvents(self->id, flag != 0);
    pybox2d_world_unlock((PyWorldObject *)self->world);
    Py_RETURN_NONE;
}

static PyObject *body_enable_hit_events(PyBodyObject *self, PyObject *arg) {
    int flag;
    if (pybox2d_parse_bool_arg(arg, "flag", &flag) < 0) {
        return NULL;
    }
    if (pybox2d_body_lock(self) < 0) {
        return NULL;
    }
    b2Body_EnableHitEvents(self->id, flag != 0);
    pybox2d_world_unlock((PyWorldObject *)self->world);
    Py_RETURN_NONE;
}

static PyObject *body_set_target_transform(PyBodyObject *self, PyObject *args) {
    PyObject *pos_obj;
    double angle;
    double time_step;
    int wake = 1;
    if (!PyArg_ParseTuple(args, "Odd|p:set_target_transform", &pos_obj, &angle, &time_step,
                          &wake)) {
        return NULL;
    }
    b2Vec2 pos;
    if (pybox2d_vec2_unpack(pos_obj, &pos) < 0) {
        return NULL;
    }
    if (!(time_step > 0.0)) {
        PyErr_SetString(PyExc_ValueError, "time_step must be positive");
        return NULL;
    }
    if (pybox2d_body_lock(self) < 0) {
        return NULL;
    }
    b2Body_SetTargetTransform(self->id,
                              (b2WorldTransform){(b2Pos){pos.x, pos.y}, b2MakeRot((float)angle)},
                              (float)time_step, wake != 0);
    pybox2d_world_unlock((PyWorldObject *)self->world);
    Py_RETURN_NONE;
}

static PyObject *body_get_max_extent_from_origin(PyBodyObject *self, void *closure) {
    (void)closure;
    if (pybox2d_body_lock(self) < 0) {
        return NULL;
    }
    float value = b2Body_GetMaxExtentFromOrigin(self->id);
    pybox2d_world_unlock((PyWorldObject *)self->world);
    return PyFloat_FromDouble(value);
}

static PyObject *body_get_contact_capacity(PyBodyObject *self, void *closure) {
    (void)closure;
    if (pybox2d_body_lock(self) < 0) {
        return NULL;
    }
    int capacity = b2Body_GetContactCapacity(self->id);
    pybox2d_world_unlock((PyWorldObject *)self->world);
    return PyLong_FromLong(capacity);
}

static PyMethodDef body_methods[] = {
    {"set_transform", (PyCFunction)body_set_transform, METH_VARARGS | METH_KEYWORDS,
     "set_transform(position, angle=0.0) -> None"},
    {"get_transform", (PyCFunction)body_get_transform, METH_NOARGS,
     "Return ((x, y), angle) world transform."},
    {"get_local_point", (PyCFunction)body_get_local_point, METH_O,
     "Convert a world point to body-local coordinates."},
    {"get_world_point", (PyCFunction)body_get_world_point, METH_O,
     "Convert a body-local point to world coordinates."},
    {"get_local_vector", (PyCFunction)body_get_local_vector, METH_O,
     "Convert a world vector to body-local coordinates."},
    {"get_world_vector", (PyCFunction)body_get_world_vector, METH_O,
     "Convert a body-local vector to world coordinates."},
    {"get_local_point_velocity", (PyCFunction)body_get_local_point_velocity, METH_O,
     "Velocity of a body-local point."},
    {"get_world_point_velocity", (PyCFunction)body_get_world_point_velocity, METH_O,
     "Velocity of a world point on the body."},
    {"apply_force", (PyCFunction)body_apply_force, METH_VARARGS | METH_KEYWORDS,
     "apply_force(force, point, wake=True) -> None"},
    {"apply_force_to_center", (PyCFunction)body_apply_force_to_center, METH_VARARGS | METH_KEYWORDS,
     "apply_force_to_center(force, wake=True) -> None"},
    {"apply_torque", (PyCFunction)body_apply_torque, METH_VARARGS | METH_KEYWORDS,
     "apply_torque(torque, wake=True) -> None"},
    {"clear_forces", (PyCFunction)body_clear_forces, METH_NOARGS, "Clear accumulated forces."},
    {"apply_linear_impulse", (PyCFunction)body_apply_linear_impulse, METH_VARARGS | METH_KEYWORDS,
     "apply_linear_impulse(impulse, point, wake=True) -> None"},
    {"apply_linear_impulse_to_center", (PyCFunction)body_apply_linear_impulse_to_center,
     METH_VARARGS | METH_KEYWORDS, "apply_linear_impulse_to_center(impulse, wake=True) -> None"},
    {"apply_angular_impulse", (PyCFunction)body_apply_angular_impulse, METH_VARARGS | METH_KEYWORDS,
     "apply_angular_impulse(impulse, wake=True) -> None"},
    {"update_mass_from_shapes", (PyCFunction)body_update_mass_from_shapes, METH_NOARGS,
     "Recompute mass properties from attached shapes."},
    {"wake_touching", (PyCFunction)body_wake_touching, METH_NOARGS, "Wake touching bodies."},
    {"get_bounds", (PyCFunction)body_get_bounds, METH_NOARGS, "Compute the body AABB."},
    {"shapes", (PyCFunction)body_shapes, METH_NOARGS, "Return a tuple of attached shapes."},
    {"joints", (PyCFunction)body_joints, METH_NOARGS, "Return a tuple of attached joints."},
    {"destroy", (PyCFunction)body_destroy, METH_NOARGS, "Destroy the body."},
    {"is_valid", (PyCFunction)body_is_valid, METH_NOARGS, "Return whether the handle is valid."},
    {"create_circle", (PyCFunction)body_create_circle, METH_VARARGS | METH_KEYWORDS,
     "create_circle(circle, defn=None) -> Shape"},
    {"create_capsule", (PyCFunction)body_create_capsule, METH_VARARGS | METH_KEYWORDS,
     "create_capsule(capsule, defn=None) -> Shape"},
    {"create_segment", (PyCFunction)body_create_segment, METH_VARARGS | METH_KEYWORDS,
     "create_segment(segment, defn=None) -> Shape"},
    {"create_polygon", (PyCFunction)body_create_polygon, METH_VARARGS | METH_KEYWORDS,
     "create_polygon(polygon, defn=None) -> Shape"},
    {"create_box", (PyCFunction)body_create_box, METH_VARARGS | METH_KEYWORDS,
     "create_box(half_width, half_height, defn=None) -> Shape"},
    {"create_square", (PyCFunction)body_create_square, METH_VARARGS | METH_KEYWORDS,
     "create_square(half_width, defn=None) -> Shape"},
    {"enable_contact_events", (PyCFunction)body_enable_contact_events, METH_O,
     "Enable or disable contact events on all shapes."},
    {"enable_hit_events", (PyCFunction)body_enable_hit_events, METH_O,
     "Enable or disable hit events on all shapes."},
    {"set_target_transform", (PyCFunction)body_set_target_transform, METH_VARARGS,
     "set_target_transform(position, angle, time_step, wake=True) -> None"},
    {NULL, NULL, 0, NULL},
};

static PyGetSetDef body_getset[] = {
    {"world", (getter)body_get_world, NULL, "Owning World."},
    {"type", (getter)body_get_type, (setter)body_set_type, "Body type."},
    {"position", (getter)body_get_position, (setter)body_set_position, "World position."},
    {"angle", (getter)body_get_angle, (setter)body_set_angle, "World rotation in radians."},
    {"linear_velocity", (getter)body_get_linear_velocity, (setter)body_set_linear_velocity,
     "Linear velocity."},
    {"angular_velocity", (getter)body_get_angular_velocity, (setter)body_set_angular_velocity,
     "Angular velocity."},
    {"linear_damping", (getter)body_get_linear_damping, (setter)body_set_linear_damping,
     "Linear damping."},
    {"angular_damping", (getter)body_get_angular_damping, (setter)body_set_angular_damping,
     "Angular damping."},
    {"gravity_scale", (getter)body_get_gravity_scale, (setter)body_set_gravity_scale,
     "Gravity scale."},
    {"sleep_threshold", (getter)body_get_sleep_threshold, (setter)body_set_sleep_threshold,
     "Sleep speed threshold."},
    {"safety_factor", (getter)body_get_safety_factor, (setter)body_set_safety_factor,
     "Continuous collision safety factor."},
    {"awake", (getter)body_get_awake, (setter)body_set_awake, "Whether the body is awake."},
    {"sleeping_enabled", (getter)body_get_sleeping_enabled, (setter)body_set_sleeping_enabled,
     "Whether the body may sleep."},
    {"bullet", (getter)body_get_bullet, (setter)body_set_bullet, "Whether the body is a bullet."},
    {"contact_recycling_enabled", (getter)body_get_contact_recycling_enabled,
     (setter)body_set_contact_recycling_enabled, "Enable contact recycling."},
    {"enabled", (getter)body_get_enabled, (setter)body_set_enabled, "Whether the body is enabled."},
    {"name", (getter)body_get_name, (setter)body_set_name, "Debug name."},
    {"mass", (getter)body_get_mass, NULL, "Mass."},
    {"rotational_inertia", (getter)body_get_rotational_inertia, NULL, "Rotational inertia."},
    {"local_center", (getter)body_get_local_center, NULL, "Center of mass in local space."},
    {"world_center", (getter)body_get_world_center, NULL, "Center of mass in world space."},
    {"mass_data", (getter)body_get_mass_data, (setter)body_set_mass_data,
     "Mass data as (mass, center, rotational_inertia)."},
    {"motion_locks", (getter)body_get_motion_locks, (setter)body_set_motion_locks, "Motion locks."},
    {"max_extent_from_origin", (getter)body_get_max_extent_from_origin, NULL,
     "Max extent from the world origin."},
    {"contact_capacity", (getter)body_get_contact_capacity, NULL, "Contact data capacity."},
    {"shape_count", (getter)body_get_shape_count, NULL, "Number of shapes."},
    {"joint_count", (getter)body_get_joint_count, NULL, "Number of joints."},
    {"min_extent", (getter)body_get_min_extent, NULL, "Minimum extent."},
    {"max_extent", (getter)body_get_max_extent, NULL, "Maximum extent."},
    {NULL, NULL, NULL, NULL},
};

PyTypeObject PyBody_Type = {
    PyVarObject_HEAD_INIT(NULL, 0).tp_name = "pybox2d.Body",
    .tp_basicsize = sizeof(PyBodyObject),
    .tp_dealloc = (destructor)body_dealloc,
    .tp_repr = (reprfunc)body_repr,
    .tp_flags = Py_TPFLAGS_DEFAULT,
    .tp_doc = "A Box2D rigid body.",
    .tp_methods = body_methods,
    .tp_getset = body_getset,
    .tp_free = PyObject_Del,
};

int pybox2d_body_init(PyObject *module) {
    if (PyType_Ready(&PyBody_Type) < 0) {
        return -1;
    }
    if (pybox2d_module_add_object_ref(module, "Body", (PyObject *)&PyBody_Type) < 0) {
        return -1;
    }
    return 0;
}
