#include "py_compat.h"
#include "pybox2d.h"

#include <float.h>
#include <math.h>

static PyTypeObject PyDistanceJoint_Type;
static PyTypeObject PyFilterJoint_Type;
static PyTypeObject PyMotorJoint_Type;
static PyTypeObject PyMoverJoint_Type;
static PyTypeObject PyPogoJoint_Type;
static PyTypeObject PyPrismaticJoint_Type;
static PyTypeObject PyRevoluteJoint_Type;
static PyTypeObject PyWeldJoint_Type;
static PyTypeObject PyWheelJoint_Type;

static PyTypeObject *joint_type_for(int type) {
    switch (type) {
    case b2_distanceJoint:
        return &PyDistanceJoint_Type;
    case b2_filterJoint:
        return &PyFilterJoint_Type;
    case b2_motorJoint:
        return &PyMotorJoint_Type;
    case b2_moverJoint:
        return &PyMoverJoint_Type;
    case b2_pogoJoint:
        return &PyPogoJoint_Type;
    case b2_prismaticJoint:
        return &PyPrismaticJoint_Type;
    case b2_revoluteJoint:
        return &PyRevoluteJoint_Type;
    case b2_weldJoint:
        return &PyWeldJoint_Type;
    case b2_wheelJoint:
        return &PyWheelJoint_Type;
    default:
        return &PyJoint_Type;
    }
}

static void joint_dealloc(PyJointObject *self) {
    Py_XDECREF(self->world);
    Py_TYPE(self)->tp_free((PyObject *)self);
}

static PyObject *joint_repr(PyJointObject *self) {
    return PyUnicode_FromFormat("<pybox2d.Joint at %p>", (void *)self);
}

static PyObject *joint_get_world(PyJointObject *self, void *closure) {
    (void)closure;
    Py_INCREF(self->world);
    return self->world;
}

static PyObject *joint_get_type(PyJointObject *self, void *closure) {
    (void)closure;
    return PyLong_FromLong(self->type);
}

static PyObject *joint_get_body_a(PyJointObject *self, void *closure) {
    (void)closure;
    PyWorldObject *world = (PyWorldObject *)self->world;
    if (pybox2d_joint_lock(self) < 0) {
        return NULL;
    }
    b2BodyId id = b2Joint_GetBodyA(self->id);
    PyObject *result = pybox2d_body_wrap(world, id);
    pybox2d_world_unlock(world);
    return result;
}

static PyObject *joint_get_body_b(PyJointObject *self, void *closure) {
    (void)closure;
    PyWorldObject *world = (PyWorldObject *)self->world;
    if (pybox2d_joint_lock(self) < 0) {
        return NULL;
    }
    b2BodyId id = b2Joint_GetBodyB(self->id);
    PyObject *result = pybox2d_body_wrap(world, id);
    pybox2d_world_unlock(world);
    return result;
}

static PyObject *joint_get_collide_connected(PyJointObject *self, void *closure) {
    (void)closure;
    if (pybox2d_joint_lock(self) < 0) {
        return NULL;
    }
    int value = b2Joint_GetCollideConnected(self->id);
    pybox2d_world_unlock((PyWorldObject *)self->world);
    return PyBool_FromLong(value);
}

static int joint_set_collide_connected(PyJointObject *self, PyObject *value, void *closure) {
    (void)closure;
    if (value == NULL) {
        PyErr_SetString(PyExc_AttributeError, "cannot delete attribute");
        return -1;
    }
    int flag;
    if (pybox2d_parse_bool_arg(value, "collide_connected", &flag) < 0) {
        return -1;
    }
    if (pybox2d_joint_lock(self) < 0) {
        return -1;
    }
    b2Joint_SetCollideConnected(self->id, flag != 0);
    pybox2d_world_unlock((PyWorldObject *)self->world);
    return 0;
}

static PyObject *frame_to_py(b2Transform t) {
    return Py_BuildValue("(ddf)", (double)t.p.x, (double)t.p.y, (double)b2Rot_GetAngle(t.q));
}

static PyObject *joint_get_local_frame_a(PyJointObject *self, void *closure) {
    (void)closure;
    if (pybox2d_joint_lock(self) < 0) {
        return NULL;
    }
    b2Transform t = b2Joint_GetLocalFrameA(self->id);
    pybox2d_world_unlock((PyWorldObject *)self->world);
    return frame_to_py(t);
}

static int set_frame_from_py(PyJointObject *self, PyObject *value, int which) {
    if (value == NULL) {
        PyErr_SetString(PyExc_AttributeError, "cannot delete attribute");
        return -1;
    }
    b2Transform t;
    if (pybox2d_parse_frame_arg(value, "local_frame", &t) < 0) {
        return -1;
    }
    if (pybox2d_joint_lock(self) < 0) {
        return -1;
    }
    if (which == 0) {
        b2Joint_SetLocalFrameA(self->id, t);
    } else {
        b2Joint_SetLocalFrameB(self->id, t);
    }
    pybox2d_world_unlock((PyWorldObject *)self->world);
    return 0;
}

static int joint_set_local_frame_a(PyJointObject *self, PyObject *value, void *closure) {
    (void)closure;
    return set_frame_from_py(self, value, 0);
}

static PyObject *joint_get_local_frame_b(PyJointObject *self, void *closure) {
    (void)closure;
    if (pybox2d_joint_lock(self) < 0) {
        return NULL;
    }
    b2Transform t = b2Joint_GetLocalFrameB(self->id);
    pybox2d_world_unlock((PyWorldObject *)self->world);
    return frame_to_py(t);
}

static int joint_set_local_frame_b(PyJointObject *self, PyObject *value, void *closure) {
    (void)closure;
    return set_frame_from_py(self, value, 1);
}

static PyObject *joint_get_force_threshold(PyJointObject *self, void *closure) {
    (void)closure;
    if (pybox2d_joint_lock(self) < 0) {
        return NULL;
    }
    float v = b2Joint_GetForceThreshold(self->id);
    pybox2d_world_unlock((PyWorldObject *)self->world);
    return PyFloat_FromDouble(v);
}

static int joint_set_force_threshold(PyJointObject *self, PyObject *value, void *closure) {
    (void)closure;
    if (value == NULL) {
        PyErr_SetString(PyExc_AttributeError, "cannot delete attribute");
        return -1;
    }
    float v;
    if (pybox2d_parse_float_arg(value, "force_threshold", &v) < 0) {
        return -1;
    }
    if (pybox2d_joint_lock(self) < 0) {
        return -1;
    }
    b2Joint_SetForceThreshold(self->id, v);
    pybox2d_world_unlock((PyWorldObject *)self->world);
    return 0;
}

static PyObject *joint_get_torque_threshold(PyJointObject *self, void *closure) {
    (void)closure;
    if (pybox2d_joint_lock(self) < 0) {
        return NULL;
    }
    float v = b2Joint_GetTorqueThreshold(self->id);
    pybox2d_world_unlock((PyWorldObject *)self->world);
    return PyFloat_FromDouble(v);
}

static int joint_set_torque_threshold(PyJointObject *self, PyObject *value, void *closure) {
    (void)closure;
    if (value == NULL) {
        PyErr_SetString(PyExc_AttributeError, "cannot delete attribute");
        return -1;
    }
    float v;
    if (pybox2d_parse_float_arg(value, "torque_threshold", &v) < 0) {
        return -1;
    }
    if (pybox2d_joint_lock(self) < 0) {
        return -1;
    }
    b2Joint_SetTorqueThreshold(self->id, v);
    pybox2d_world_unlock((PyWorldObject *)self->world);
    return 0;
}

static PyObject *joint_get_constraint_force(PyJointObject *self, void *closure) {
    (void)closure;
    if (pybox2d_joint_lock(self) < 0) {
        return NULL;
    }
    b2Vec2 v = b2Joint_GetConstraintForce(self->id);
    pybox2d_world_unlock((PyWorldObject *)self->world);
    return pybox2d_vec2_wrap(v);
}

static PyObject *joint_get_constraint_torque(PyJointObject *self, void *closure) {
    (void)closure;
    if (pybox2d_joint_lock(self) < 0) {
        return NULL;
    }
    float v = b2Joint_GetConstraintTorque(self->id);
    pybox2d_world_unlock((PyWorldObject *)self->world);
    return PyFloat_FromDouble(v);
}

static PyObject *joint_get_linear_separation(PyJointObject *self, void *closure) {
    (void)closure;
    if (pybox2d_joint_lock(self) < 0) {
        return NULL;
    }
    float v = b2Joint_GetLinearSeparation(self->id);
    pybox2d_world_unlock((PyWorldObject *)self->world);
    return PyFloat_FromDouble(v);
}

static PyObject *joint_get_angular_separation(PyJointObject *self, void *closure) {
    (void)closure;
    if (pybox2d_joint_lock(self) < 0) {
        return NULL;
    }
    float v = b2Joint_GetAngularSeparation(self->id);
    pybox2d_world_unlock((PyWorldObject *)self->world);
    return PyFloat_FromDouble(v);
}

static PyObject *joint_get_constraint_tuning(PyJointObject *self, void *closure) {
    (void)closure;
    if (pybox2d_joint_lock(self) < 0) {
        return NULL;
    }
    float hz;
    float dr;
    b2Joint_GetConstraintTuning(self->id, &hz, &dr);
    pybox2d_world_unlock((PyWorldObject *)self->world);
    return Py_BuildValue("(dd)", (double)hz, (double)dr);
}

static int joint_set_constraint_tuning(PyJointObject *self, PyObject *value, void *closure) {
    (void)closure;
    if (value == NULL) {
        PyErr_SetString(PyExc_AttributeError, "cannot delete attribute");
        return -1;
    }
    PyObject *seq = PySequence_Fast(value, "constraint_tuning must be (hertz, damping_ratio)");
    if (seq == NULL) {
        return -1;
    }
    if (PySequence_Fast_GET_SIZE(seq) != 2) {
        Py_DECREF(seq);
        PyErr_SetString(PyExc_ValueError, "constraint_tuning must be (hertz, damping_ratio)");
        return -1;
    }
    double hz = PyFloat_AsDouble(PySequence_Fast_GET_ITEM(seq, 0));
    double dr = PyFloat_AsDouble(PySequence_Fast_GET_ITEM(seq, 1));
    Py_DECREF(seq);
    if (PyErr_Occurred()) {
        return -1;
    }
    if (pybox2d_joint_lock(self) < 0) {
        return -1;
    }
    b2Joint_SetConstraintTuning(self->id, (float)hz, (float)dr);
    pybox2d_world_unlock((PyWorldObject *)self->world);
    return 0;
}

static PyObject *joint_wake_bodies(PyJointObject *self, PyObject *Py_UNUSED(ignored)) {
    if (pybox2d_joint_lock(self) < 0) {
        return NULL;
    }
    b2Joint_WakeBodies(self->id);
    pybox2d_world_unlock((PyWorldObject *)self->world);
    Py_RETURN_NONE;
}

static PyObject *joint_destroy(PyJointObject *self, PyObject *Py_UNUSED(ignored)) {
    if (pybox2d_joint_lock(self) < 0) {
        return NULL;
    }
    b2DestroyJoint(self->id);
    pybox2d_world_unlock((PyWorldObject *)self->world);
    Py_RETURN_NONE;
}

static PyObject *joint_is_valid(PyJointObject *self, PyObject *Py_UNUSED(ignored)) {
    PyWorldObject *world = (PyWorldObject *)self->world;
    if (pybox2d_world_lock(world) < 0) {
        return NULL;
    }
    int valid = b2Joint_IsValid(self->id);
    pybox2d_world_unlock(world);
    return PyBool_FromLong(valid);
}

/* ------------------------------------------------------------------------- */
/* Joint-specific properties                                                  */
/* ------------------------------------------------------------------------- */

static PyObject *joint_get_rest_length(PyJointObject *self, void *closure) {
    (void)closure;
    if (pybox2d_joint_lock(self) < 0) {
        return NULL;
    }
    float value;
    switch (self->type) {
    case b2_distanceJoint:
        value = b2DistanceJoint_GetRestLength(self->id);
        break;
    case b2_pogoJoint:
        value = b2PogoJoint_GetRestLength(self->id);
        break;
    default:
        pybox2d_world_unlock((PyWorldObject *)self->world);
        PyErr_SetString(PyExc_TypeError, "joint does not have a rest length");
        return NULL;
    }
    pybox2d_world_unlock((PyWorldObject *)self->world);
    return PyFloat_FromDouble(value);
}

static int joint_set_rest_length(PyJointObject *self, PyObject *value, void *closure) {
    (void)closure;
    if (value == NULL) {
        PyErr_SetString(PyExc_AttributeError, "cannot delete attribute");
        return -1;
    }
    float v;
    if (pybox2d_parse_float_arg(value, "rest_length", &v) < 0) {
        return -1;
    }
    if (pybox2d_joint_lock(self) < 0) {
        return -1;
    }
    switch (self->type) {
    case b2_distanceJoint:
        b2DistanceJoint_SetRestLength(self->id, v);
        break;
    case b2_pogoJoint:
        b2PogoJoint_SetRestLength(self->id, v);
        break;
    default:
        pybox2d_world_unlock((PyWorldObject *)self->world);
        PyErr_SetString(PyExc_TypeError, "joint does not have a rest length");
        return -1;
    }
    pybox2d_world_unlock((PyWorldObject *)self->world);
    return 0;
}

static PyObject *joint_get_spring_enabled(PyJointObject *self, void *closure) {
    (void)closure;
    if (pybox2d_joint_lock(self) < 0) {
        return NULL;
    }
    int value;
    switch (self->type) {
    case b2_distanceJoint:
        value = b2DistanceJoint_IsSpringEnabled(self->id);
        break;
    case b2_revoluteJoint:
        value = b2RevoluteJoint_IsSpringEnabled(self->id);
        break;
    case b2_prismaticJoint:
        value = b2PrismaticJoint_IsSpringEnabled(self->id);
        break;
    case b2_wheelJoint:
        value = b2WheelJoint_IsSpringEnabled(self->id);
        break;
    default:
        pybox2d_world_unlock((PyWorldObject *)self->world);
        PyErr_SetString(PyExc_TypeError, "joint has no spring");
        return NULL;
    }
    pybox2d_world_unlock((PyWorldObject *)self->world);
    return PyBool_FromLong(value);
}

static int joint_set_spring_enabled(PyJointObject *self, PyObject *value, void *closure) {
    (void)closure;
    if (value == NULL) {
        PyErr_SetString(PyExc_AttributeError, "cannot delete attribute");
        return -1;
    }
    int flag;
    if (pybox2d_parse_bool_arg(value, "spring_enabled", &flag) < 0) {
        return -1;
    }
    if (pybox2d_joint_lock(self) < 0) {
        return -1;
    }
    switch (self->type) {
    case b2_distanceJoint:
        b2DistanceJoint_EnableSpring(self->id, flag != 0);
        break;
    case b2_revoluteJoint:
        b2RevoluteJoint_EnableSpring(self->id, flag != 0);
        break;
    case b2_prismaticJoint:
        b2PrismaticJoint_EnableSpring(self->id, flag != 0);
        break;
    case b2_wheelJoint:
        b2WheelJoint_EnableSpring(self->id, flag != 0);
        break;
    default:
        pybox2d_world_unlock((PyWorldObject *)self->world);
        PyErr_SetString(PyExc_TypeError, "joint has no spring");
        return -1;
    }
    pybox2d_world_unlock((PyWorldObject *)self->world);
    return 0;
}

static PyObject *joint_get_spring_hertz(PyJointObject *self, void *closure) {
    (void)closure;
    if (pybox2d_joint_lock(self) < 0) {
        return NULL;
    }
    float value;
    switch (self->type) {
    case b2_distanceJoint:
        value = b2DistanceJoint_GetSpringHertz(self->id);
        break;
    case b2_revoluteJoint:
        value = b2RevoluteJoint_GetSpringHertz(self->id);
        break;
    case b2_prismaticJoint:
        value = b2PrismaticJoint_GetSpringHertz(self->id);
        break;
    case b2_wheelJoint:
        value = b2WheelJoint_GetSpringHertz(self->id);
        break;
    case b2_pogoJoint:
        value = b2PogoJoint_GetSpringHertz(self->id);
        break;
    default:
        pybox2d_world_unlock((PyWorldObject *)self->world);
        PyErr_SetString(PyExc_TypeError, "joint has no spring hertz");
        return NULL;
    }
    pybox2d_world_unlock((PyWorldObject *)self->world);
    return PyFloat_FromDouble(value);
}

static int joint_set_spring_hertz(PyJointObject *self, PyObject *value, void *closure) {
    (void)closure;
    if (value == NULL) {
        PyErr_SetString(PyExc_AttributeError, "cannot delete attribute");
        return -1;
    }
    float v;
    if (pybox2d_parse_float_arg(value, "spring_hertz", &v) < 0) {
        return -1;
    }
    if (pybox2d_joint_lock(self) < 0) {
        return -1;
    }
    switch (self->type) {
    case b2_distanceJoint:
        b2DistanceJoint_SetSpringHertz(self->id, v);
        break;
    case b2_revoluteJoint:
        b2RevoluteJoint_SetSpringHertz(self->id, v);
        break;
    case b2_prismaticJoint:
        b2PrismaticJoint_SetSpringHertz(self->id, v);
        break;
    case b2_wheelJoint:
        b2WheelJoint_SetSpringHertz(self->id, v);
        break;
    case b2_pogoJoint:
        b2PogoJoint_SetSpringHertz(self->id, v);
        break;
    default:
        pybox2d_world_unlock((PyWorldObject *)self->world);
        PyErr_SetString(PyExc_TypeError, "joint has no spring hertz");
        return -1;
    }
    pybox2d_world_unlock((PyWorldObject *)self->world);
    return 0;
}

static PyObject *joint_get_spring_damping_ratio(PyJointObject *self, void *closure) {
    (void)closure;
    if (pybox2d_joint_lock(self) < 0) {
        return NULL;
    }
    float value;
    switch (self->type) {
    case b2_distanceJoint:
        value = b2DistanceJoint_GetSpringDampingRatio(self->id);
        break;
    case b2_revoluteJoint:
        value = b2RevoluteJoint_GetSpringDampingRatio(self->id);
        break;
    case b2_prismaticJoint:
        value = b2PrismaticJoint_GetSpringDampingRatio(self->id);
        break;
    case b2_wheelJoint:
        value = b2WheelJoint_GetSpringDampingRatio(self->id);
        break;
    case b2_pogoJoint:
        value = b2PogoJoint_GetSpringDampingRatio(self->id);
        break;
    default:
        pybox2d_world_unlock((PyWorldObject *)self->world);
        PyErr_SetString(PyExc_TypeError, "joint has no spring damping ratio");
        return NULL;
    }
    pybox2d_world_unlock((PyWorldObject *)self->world);
    return PyFloat_FromDouble(value);
}

static int joint_set_spring_damping_ratio(PyJointObject *self, PyObject *value, void *closure) {
    (void)closure;
    if (value == NULL) {
        PyErr_SetString(PyExc_AttributeError, "cannot delete attribute");
        return -1;
    }
    float v;
    if (pybox2d_parse_float_arg(value, "spring_damping_ratio", &v) < 0) {
        return -1;
    }
    if (pybox2d_joint_lock(self) < 0) {
        return -1;
    }
    switch (self->type) {
    case b2_distanceJoint:
        b2DistanceJoint_SetSpringDampingRatio(self->id, v);
        break;
    case b2_revoluteJoint:
        b2RevoluteJoint_SetSpringDampingRatio(self->id, v);
        break;
    case b2_prismaticJoint:
        b2PrismaticJoint_SetSpringDampingRatio(self->id, v);
        break;
    case b2_wheelJoint:
        b2WheelJoint_SetSpringDampingRatio(self->id, v);
        break;
    case b2_pogoJoint:
        b2PogoJoint_SetSpringDampingRatio(self->id, v);
        break;
    default:
        pybox2d_world_unlock((PyWorldObject *)self->world);
        PyErr_SetString(PyExc_TypeError, "joint has no spring damping ratio");
        return -1;
    }
    pybox2d_world_unlock((PyWorldObject *)self->world);
    return 0;
}

static PyObject *joint_get_limit_enabled(PyJointObject *self, void *closure) {
    (void)closure;
    if (pybox2d_joint_lock(self) < 0) {
        return NULL;
    }
    int value;
    switch (self->type) {
    case b2_distanceJoint:
        value = b2DistanceJoint_IsLimitEnabled(self->id);
        break;
    case b2_revoluteJoint:
        value = b2RevoluteJoint_IsLimitEnabled(self->id);
        break;
    case b2_prismaticJoint:
        value = b2PrismaticJoint_IsLimitEnabled(self->id);
        break;
    case b2_wheelJoint:
        value = b2WheelJoint_IsLimitEnabled(self->id);
        break;
    default:
        pybox2d_world_unlock((PyWorldObject *)self->world);
        PyErr_SetString(PyExc_TypeError, "joint has no limit");
        return NULL;
    }
    pybox2d_world_unlock((PyWorldObject *)self->world);
    return PyBool_FromLong(value);
}

static int joint_set_limit_enabled(PyJointObject *self, PyObject *value, void *closure) {
    (void)closure;
    if (value == NULL) {
        PyErr_SetString(PyExc_AttributeError, "cannot delete attribute");
        return -1;
    }
    int flag;
    if (pybox2d_parse_bool_arg(value, "limit_enabled", &flag) < 0) {
        return -1;
    }
    if (pybox2d_joint_lock(self) < 0) {
        return -1;
    }
    switch (self->type) {
    case b2_distanceJoint:
        b2DistanceJoint_EnableLimit(self->id, flag != 0);
        break;
    case b2_revoluteJoint:
        b2RevoluteJoint_EnableLimit(self->id, flag != 0);
        break;
    case b2_prismaticJoint:
        b2PrismaticJoint_EnableLimit(self->id, flag != 0);
        break;
    case b2_wheelJoint:
        b2WheelJoint_EnableLimit(self->id, flag != 0);
        break;
    default:
        pybox2d_world_unlock((PyWorldObject *)self->world);
        PyErr_SetString(PyExc_TypeError, "joint has no limit");
        return -1;
    }
    pybox2d_world_unlock((PyWorldObject *)self->world);
    return 0;
}

static PyObject *joint_get_limits(PyJointObject *self, void *closure) {
    (void)closure;
    if (pybox2d_joint_lock(self) < 0) {
        return NULL;
    }
    float lower;
    float upper;
    switch (self->type) {
    case b2_distanceJoint:
        lower = b2DistanceJoint_GetLowerLimit(self->id);
        upper = b2DistanceJoint_GetUpperLimit(self->id);
        break;
    case b2_revoluteJoint:
        lower = b2RevoluteJoint_GetLowerLimit(self->id);
        upper = b2RevoluteJoint_GetUpperLimit(self->id);
        break;
    case b2_prismaticJoint:
        lower = b2PrismaticJoint_GetLowerLimit(self->id);
        upper = b2PrismaticJoint_GetUpperLimit(self->id);
        break;
    case b2_wheelJoint:
        lower = b2WheelJoint_GetLowerLimit(self->id);
        upper = b2WheelJoint_GetUpperLimit(self->id);
        break;
    default:
        pybox2d_world_unlock((PyWorldObject *)self->world);
        PyErr_SetString(PyExc_TypeError, "joint has no limits");
        return NULL;
    }
    pybox2d_world_unlock((PyWorldObject *)self->world);
    return Py_BuildValue("(dd)", (double)lower, (double)upper);
}

static int joint_set_limits(PyJointObject *self, PyObject *value, void *closure) {
    (void)closure;
    if (value == NULL) {
        PyErr_SetString(PyExc_AttributeError, "cannot delete attribute");
        return -1;
    }
    PyObject *seq = PySequence_Fast(value, "limits must be (lower, upper)");
    if (seq == NULL) {
        return -1;
    }
    if (PySequence_Fast_GET_SIZE(seq) != 2) {
        Py_DECREF(seq);
        PyErr_SetString(PyExc_ValueError, "limits must be (lower, upper)");
        return -1;
    }
    float lower = (float)PyFloat_AsDouble(PySequence_Fast_GET_ITEM(seq, 0));
    float upper = (float)PyFloat_AsDouble(PySequence_Fast_GET_ITEM(seq, 1));
    Py_DECREF(seq);
    if (PyErr_Occurred()) {
        return -1;
    }
    if (lower > upper) {
        PyErr_SetString(PyExc_ValueError, "lower limit must be <= upper limit");
        return -1;
    }
    if (pybox2d_joint_lock(self) < 0) {
        return -1;
    }
    switch (self->type) {
    case b2_distanceJoint:
        b2DistanceJoint_SetLimits(self->id, lower, upper);
        break;
    case b2_revoluteJoint:
        b2RevoluteJoint_SetLimits(self->id, lower, upper);
        break;
    case b2_prismaticJoint:
        b2PrismaticJoint_SetLimits(self->id, lower, upper);
        break;
    case b2_wheelJoint:
        b2WheelJoint_SetLimits(self->id, lower, upper);
        break;
    default:
        pybox2d_world_unlock((PyWorldObject *)self->world);
        PyErr_SetString(PyExc_TypeError, "joint has no limits");
        return -1;
    }
    pybox2d_world_unlock((PyWorldObject *)self->world);
    return 0;
}

static PyObject *joint_get_motor_enabled(PyJointObject *self, void *closure) {
    (void)closure;
    if (pybox2d_joint_lock(self) < 0) {
        return NULL;
    }
    int value;
    switch (self->type) {
    case b2_distanceJoint:
        value = b2DistanceJoint_IsMotorEnabled(self->id);
        break;
    case b2_revoluteJoint:
        value = b2RevoluteJoint_IsMotorEnabled(self->id);
        break;
    case b2_prismaticJoint:
        value = b2PrismaticJoint_IsMotorEnabled(self->id);
        break;
    case b2_wheelJoint:
        value = b2WheelJoint_IsMotorEnabled(self->id);
        break;
    default:
        pybox2d_world_unlock((PyWorldObject *)self->world);
        PyErr_SetString(PyExc_TypeError, "joint has no motor");
        return NULL;
    }
    pybox2d_world_unlock((PyWorldObject *)self->world);
    return PyBool_FromLong(value);
}

static int joint_set_motor_enabled(PyJointObject *self, PyObject *value, void *closure) {
    (void)closure;
    if (value == NULL) {
        PyErr_SetString(PyExc_AttributeError, "cannot delete attribute");
        return -1;
    }
    int flag;
    if (pybox2d_parse_bool_arg(value, "motor_enabled", &flag) < 0) {
        return -1;
    }
    if (pybox2d_joint_lock(self) < 0) {
        return -1;
    }
    switch (self->type) {
    case b2_distanceJoint:
        b2DistanceJoint_EnableMotor(self->id, flag != 0);
        break;
    case b2_revoluteJoint:
        b2RevoluteJoint_EnableMotor(self->id, flag != 0);
        break;
    case b2_prismaticJoint:
        b2PrismaticJoint_EnableMotor(self->id, flag != 0);
        break;
    case b2_wheelJoint:
        b2WheelJoint_EnableMotor(self->id, flag != 0);
        break;
    default:
        pybox2d_world_unlock((PyWorldObject *)self->world);
        PyErr_SetString(PyExc_TypeError, "joint has no motor");
        return -1;
    }
    pybox2d_world_unlock((PyWorldObject *)self->world);
    return 0;
}

static PyObject *joint_get_motor_speed(PyJointObject *self, void *closure) {
    (void)closure;
    if (pybox2d_joint_lock(self) < 0) {
        return NULL;
    }
    float value;
    switch (self->type) {
    case b2_distanceJoint:
        value = b2DistanceJoint_GetTargetMotorSpeed(self->id);
        break;
    case b2_revoluteJoint:
        value = b2RevoluteJoint_GetTargetMotorSpeed(self->id);
        break;
    case b2_prismaticJoint:
        value = b2PrismaticJoint_GetTargetMotorSpeed(self->id);
        break;
    case b2_wheelJoint:
        value = b2WheelJoint_GetTargetMotorSpeed(self->id);
        break;
    default:
        pybox2d_world_unlock((PyWorldObject *)self->world);
        PyErr_SetString(PyExc_TypeError, "joint has no motor");
        return NULL;
    }
    pybox2d_world_unlock((PyWorldObject *)self->world);
    return PyFloat_FromDouble(value);
}

static int joint_set_motor_speed(PyJointObject *self, PyObject *value, void *closure) {
    (void)closure;
    if (value == NULL) {
        PyErr_SetString(PyExc_AttributeError, "cannot delete attribute");
        return -1;
    }
    float v;
    if (pybox2d_parse_float_arg(value, "motor_speed", &v) < 0) {
        return -1;
    }
    if (pybox2d_joint_lock(self) < 0) {
        return -1;
    }
    switch (self->type) {
    case b2_distanceJoint:
        b2DistanceJoint_SetTargetMotorSpeed(self->id, v);
        break;
    case b2_revoluteJoint:
        b2RevoluteJoint_SetTargetMotorSpeed(self->id, v);
        break;
    case b2_prismaticJoint:
        b2PrismaticJoint_SetTargetMotorSpeed(self->id, v);
        break;
    case b2_wheelJoint:
        b2WheelJoint_SetTargetMotorSpeed(self->id, v);
        break;
    default:
        pybox2d_world_unlock((PyWorldObject *)self->world);
        PyErr_SetString(PyExc_TypeError, "joint has no motor");
        return -1;
    }
    pybox2d_world_unlock((PyWorldObject *)self->world);
    return 0;
}

static PyObject *joint_get_max_motor_effort(PyJointObject *self, void *closure) {
    (void)closure;
    if (pybox2d_joint_lock(self) < 0) {
        return NULL;
    }
    float value;
    switch (self->type) {
    case b2_distanceJoint:
        value = b2DistanceJoint_GetMaxMotorForce(self->id);
        break;
    case b2_revoluteJoint:
        value = b2RevoluteJoint_GetMaxMotorTorque(self->id);
        break;
    case b2_prismaticJoint:
        value = b2PrismaticJoint_GetMaxMotorForce(self->id);
        break;
    case b2_wheelJoint:
        value = b2WheelJoint_GetMaxMotorTorque(self->id);
        break;
    default:
        pybox2d_world_unlock((PyWorldObject *)self->world);
        PyErr_SetString(PyExc_TypeError, "joint has no motor");
        return NULL;
    }
    pybox2d_world_unlock((PyWorldObject *)self->world);
    return PyFloat_FromDouble(value);
}

static int joint_set_max_motor_effort(PyJointObject *self, PyObject *value, void *closure) {
    (void)closure;
    if (value == NULL) {
        PyErr_SetString(PyExc_AttributeError, "cannot delete attribute");
        return -1;
    }
    float v;
    if (pybox2d_parse_float_arg(value, "max_motor_effort", &v) < 0) {
        return -1;
    }
    if (pybox2d_joint_lock(self) < 0) {
        return -1;
    }
    switch (self->type) {
    case b2_distanceJoint:
        b2DistanceJoint_SetMaxMotorForce(self->id, v);
        break;
    case b2_revoluteJoint:
        b2RevoluteJoint_SetMaxMotorTorque(self->id, v);
        break;
    case b2_prismaticJoint:
        b2PrismaticJoint_SetMaxMotorForce(self->id, v);
        break;
    case b2_wheelJoint:
        b2WheelJoint_SetMaxMotorTorque(self->id, v);
        break;
    default:
        pybox2d_world_unlock((PyWorldObject *)self->world);
        PyErr_SetString(PyExc_TypeError, "joint has no motor");
        return -1;
    }
    pybox2d_world_unlock((PyWorldObject *)self->world);
    return 0;
}

static PyObject *joint_get_current_position(PyJointObject *self, void *closure) {
    (void)closure;
    if (pybox2d_joint_lock(self) < 0) {
        return NULL;
    }
    float value;
    switch (self->type) {
    case b2_distanceJoint:
        value = b2DistanceJoint_GetCurrentLength(self->id);
        break;
    case b2_revoluteJoint:
        value = b2RevoluteJoint_GetCurrentAngle(self->id);
        break;
    case b2_prismaticJoint:
        value = b2PrismaticJoint_GetCurrentTranslation(self->id);
        break;
    case b2_pogoJoint:
        value = b2PogoJoint_GetCurrentLength(self->id);
        break;
    default:
        pybox2d_world_unlock((PyWorldObject *)self->world);
        PyErr_SetString(PyExc_TypeError, "joint has no current position value");
        return NULL;
    }
    pybox2d_world_unlock((PyWorldObject *)self->world);
    return PyFloat_FromDouble(value);
}

static PyObject *joint_get_current_speed(PyJointObject *self, void *closure) {
    (void)closure;
    if (pybox2d_joint_lock(self) < 0) {
        return NULL;
    }
    float value;
    switch (self->type) {
    case b2_revoluteJoint:
        value = b2RevoluteJoint_GetCurrentSpeed(self->id);
        break;
    case b2_prismaticJoint:
        value = b2PrismaticJoint_GetCurrentSpeed(self->id);
        break;
    case b2_pogoJoint:
        value = b2PogoJoint_GetCurrentSpeed(self->id);
        break;
    default:
        pybox2d_world_unlock((PyWorldObject *)self->world);
        PyErr_SetString(PyExc_TypeError, "joint has no current speed");
        return NULL;
    }
    pybox2d_world_unlock((PyWorldObject *)self->world);
    return PyFloat_FromDouble(value);
}

static PyObject *joint_get_target_value(PyJointObject *self, void *closure) {
    (void)closure;
    if (pybox2d_joint_lock(self) < 0) {
        return NULL;
    }
    float value;
    switch (self->type) {
    case b2_revoluteJoint:
        value = b2RevoluteJoint_GetTargetAngle(self->id);
        break;
    case b2_prismaticJoint:
        value = b2PrismaticJoint_GetTargetTranslation(self->id);
        break;
    default:
        pybox2d_world_unlock((PyWorldObject *)self->world);
        PyErr_SetString(PyExc_TypeError, "joint has no target position");
        return NULL;
    }
    pybox2d_world_unlock((PyWorldObject *)self->world);
    return PyFloat_FromDouble(value);
}

static int joint_set_target_value(PyJointObject *self, PyObject *value, void *closure) {
    (void)closure;
    if (value == NULL) {
        PyErr_SetString(PyExc_AttributeError, "cannot delete attribute");
        return -1;
    }
    float v;
    if (pybox2d_parse_float_arg(value, "target", &v) < 0) {
        return -1;
    }
    if (pybox2d_joint_lock(self) < 0) {
        return -1;
    }
    switch (self->type) {
    case b2_revoluteJoint:
        b2RevoluteJoint_SetTargetAngle(self->id, v);
        break;
    case b2_prismaticJoint:
        b2PrismaticJoint_SetTargetTranslation(self->id, v);
        break;
    default:
        pybox2d_world_unlock((PyWorldObject *)self->world);
        PyErr_SetString(PyExc_TypeError, "joint has no target position");
        return -1;
    }
    pybox2d_world_unlock((PyWorldObject *)self->world);
    return 0;
}

static PyObject *joint_get_spring_force(PyJointObject *self, void *closure) {
    (void)closure;
    if (pybox2d_joint_lock(self) < 0) {
        return NULL;
    }
    if (self->type != b2_distanceJoint && self->type != b2_pogoJoint) {
        pybox2d_world_unlock((PyWorldObject *)self->world);
        PyErr_SetString(PyExc_TypeError, "joint has no spring force");
        return NULL;
    }
    float value = self->type == b2_distanceJoint ? b2DistanceJoint_GetSpringForce(self->id)
                                                 : b2PogoJoint_GetImpulse(self->id);
    pybox2d_world_unlock((PyWorldObject *)self->world);
    return PyFloat_FromDouble(value);
}

static PyObject *joint_get_spring_force_range(PyJointObject *self, void *closure) {
    (void)closure;
    if (pybox2d_joint_lock(self) < 0) {
        return NULL;
    }
    if (self->type != b2_distanceJoint) {
        pybox2d_world_unlock((PyWorldObject *)self->world);
        PyErr_SetString(PyExc_TypeError, "joint has no spring force range");
        return NULL;
    }
    float lower;
    float upper;
    b2DistanceJoint_GetSpringForceRange(self->id, &lower, &upper);
    pybox2d_world_unlock((PyWorldObject *)self->world);
    return Py_BuildValue("(dd)", (double)lower, (double)upper);
}

static int joint_set_spring_force_range(PyJointObject *self, PyObject *value, void *closure) {
    (void)closure;
    if (value == NULL) {
        PyErr_SetString(PyExc_AttributeError, "cannot delete attribute");
        return -1;
    }
    PyObject *seq = PySequence_Fast(value, "spring_force_range must be (lower, upper)");
    if (seq == NULL) {
        return -1;
    }
    if (PySequence_Fast_GET_SIZE(seq) != 2) {
        Py_DECREF(seq);
        PyErr_SetString(PyExc_ValueError, "spring_force_range must be (lower, upper)");
        return -1;
    }
    float lower = (float)PyFloat_AsDouble(PySequence_Fast_GET_ITEM(seq, 0));
    float upper = (float)PyFloat_AsDouble(PySequence_Fast_GET_ITEM(seq, 1));
    Py_DECREF(seq);
    if (PyErr_Occurred()) {
        return -1;
    }
    if (pybox2d_joint_lock(self) < 0) {
        return -1;
    }
    if (self->type != b2_distanceJoint) {
        pybox2d_world_unlock((PyWorldObject *)self->world);
        PyErr_SetString(PyExc_TypeError, "joint has no spring force range");
        return -1;
    }
    b2DistanceJoint_SetSpringForceRange(self->id, lower, upper);
    pybox2d_world_unlock((PyWorldObject *)self->world);
    return 0;
}

static PyObject *joint_get_linear_hertz(PyJointObject *self, void *closure) {
    (void)closure;
    if (pybox2d_joint_lock(self) < 0) {
        return NULL;
    }
    float value;
    switch (self->type) {
    case b2_weldJoint:
        value = b2WeldJoint_GetLinearHertz(self->id);
        break;
    case b2_motorJoint:
        value = b2MotorJoint_GetLinearHertz(self->id);
        break;
    default:
        pybox2d_world_unlock((PyWorldObject *)self->world);
        PyErr_SetString(PyExc_TypeError, "joint has no linear hertz");
        return NULL;
    }
    pybox2d_world_unlock((PyWorldObject *)self->world);
    return PyFloat_FromDouble(value);
}

static int joint_set_linear_hertz(PyJointObject *self, PyObject *value, void *closure) {
    (void)closure;
    if (value == NULL) {
        PyErr_SetString(PyExc_AttributeError, "cannot delete attribute");
        return -1;
    }
    float v;
    if (pybox2d_parse_float_arg(value, "linear_hertz", &v) < 0) {
        return -1;
    }
    if (pybox2d_joint_lock(self) < 0) {
        return -1;
    }
    switch (self->type) {
    case b2_weldJoint:
        b2WeldJoint_SetLinearHertz(self->id, v);
        break;
    case b2_motorJoint:
        b2MotorJoint_SetLinearHertz(self->id, v);
        break;
    default:
        pybox2d_world_unlock((PyWorldObject *)self->world);
        PyErr_SetString(PyExc_TypeError, "joint has no linear hertz");
        return -1;
    }
    pybox2d_world_unlock((PyWorldObject *)self->world);
    return 0;
}

static PyObject *joint_get_angular_hertz(PyJointObject *self, void *closure) {
    (void)closure;
    if (pybox2d_joint_lock(self) < 0) {
        return NULL;
    }
    float value;
    switch (self->type) {
    case b2_weldJoint:
        value = b2WeldJoint_GetAngularHertz(self->id);
        break;
    case b2_motorJoint:
        value = b2MotorJoint_GetAngularHertz(self->id);
        break;
    default:
        pybox2d_world_unlock((PyWorldObject *)self->world);
        PyErr_SetString(PyExc_TypeError, "joint has no angular hertz");
        return NULL;
    }
    pybox2d_world_unlock((PyWorldObject *)self->world);
    return PyFloat_FromDouble(value);
}

static int joint_set_angular_hertz(PyJointObject *self, PyObject *value, void *closure) {
    (void)closure;
    if (value == NULL) {
        PyErr_SetString(PyExc_AttributeError, "cannot delete attribute");
        return -1;
    }
    float v;
    if (pybox2d_parse_float_arg(value, "angular_hertz", &v) < 0) {
        return -1;
    }
    if (pybox2d_joint_lock(self) < 0) {
        return -1;
    }
    switch (self->type) {
    case b2_weldJoint:
        b2WeldJoint_SetAngularHertz(self->id, v);
        break;
    case b2_motorJoint:
        b2MotorJoint_SetAngularHertz(self->id, v);
        break;
    default:
        pybox2d_world_unlock((PyWorldObject *)self->world);
        PyErr_SetString(PyExc_TypeError, "joint has no angular hertz");
        return -1;
    }
    pybox2d_world_unlock((PyWorldObject *)self->world);
    return 0;
}

static PyObject *joint_get_linear_damping_ratio(PyJointObject *self, void *closure) {
    (void)closure;
    if (pybox2d_joint_lock(self) < 0) {
        return NULL;
    }
    float value;
    switch (self->type) {
    case b2_weldJoint:
        value = b2WeldJoint_GetLinearDampingRatio(self->id);
        break;
    case b2_motorJoint:
        value = b2MotorJoint_GetLinearDampingRatio(self->id);
        break;
    default:
        pybox2d_world_unlock((PyWorldObject *)self->world);
        PyErr_SetString(PyExc_TypeError, "joint has no linear damping ratio");
        return NULL;
    }
    pybox2d_world_unlock((PyWorldObject *)self->world);
    return PyFloat_FromDouble(value);
}

static int joint_set_linear_damping_ratio(PyJointObject *self, PyObject *value, void *closure) {
    (void)closure;
    if (value == NULL) {
        PyErr_SetString(PyExc_AttributeError, "cannot delete attribute");
        return -1;
    }
    float v;
    if (pybox2d_parse_float_arg(value, "linear_damping_ratio", &v) < 0) {
        return -1;
    }
    if (pybox2d_joint_lock(self) < 0) {
        return -1;
    }
    switch (self->type) {
    case b2_weldJoint:
        b2WeldJoint_SetLinearDampingRatio(self->id, v);
        break;
    case b2_motorJoint:
        b2MotorJoint_SetLinearDampingRatio(self->id, v);
        break;
    default:
        pybox2d_world_unlock((PyWorldObject *)self->world);
        PyErr_SetString(PyExc_TypeError, "joint has no linear damping ratio");
        return -1;
    }
    pybox2d_world_unlock((PyWorldObject *)self->world);
    return 0;
}

static PyObject *joint_get_angular_damping_ratio(PyJointObject *self, void *closure) {
    (void)closure;
    if (pybox2d_joint_lock(self) < 0) {
        return NULL;
    }
    float value;
    switch (self->type) {
    case b2_weldJoint:
        value = b2WeldJoint_GetAngularDampingRatio(self->id);
        break;
    case b2_motorJoint:
        value = b2MotorJoint_GetAngularDampingRatio(self->id);
        break;
    default:
        pybox2d_world_unlock((PyWorldObject *)self->world);
        PyErr_SetString(PyExc_TypeError, "joint has no angular damping ratio");
        return NULL;
    }
    pybox2d_world_unlock((PyWorldObject *)self->world);
    return PyFloat_FromDouble(value);
}

static int joint_set_angular_damping_ratio(PyJointObject *self, PyObject *value, void *closure) {
    (void)closure;
    if (value == NULL) {
        PyErr_SetString(PyExc_AttributeError, "cannot delete attribute");
        return -1;
    }
    float v;
    if (pybox2d_parse_float_arg(value, "angular_damping_ratio", &v) < 0) {
        return -1;
    }
    if (pybox2d_joint_lock(self) < 0) {
        return -1;
    }
    switch (self->type) {
    case b2_weldJoint:
        b2WeldJoint_SetAngularDampingRatio(self->id, v);
        break;
    case b2_motorJoint:
        b2MotorJoint_SetAngularDampingRatio(self->id, v);
        break;
    default:
        pybox2d_world_unlock((PyWorldObject *)self->world);
        PyErr_SetString(PyExc_TypeError, "joint has no angular damping ratio");
        return -1;
    }
    pybox2d_world_unlock((PyWorldObject *)self->world);
    return 0;
}

static PyMethodDef joint_methods[] = {
    {"wake_bodies", (PyCFunction)joint_wake_bodies, METH_NOARGS, "Wake attached bodies."},
    {"destroy", (PyCFunction)joint_destroy, METH_NOARGS, "Destroy the joint."},
    {"is_valid", (PyCFunction)joint_is_valid, METH_NOARGS, "Return whether the handle is valid."},
    {NULL, NULL, 0, NULL},
};

static PyGetSetDef joint_getset[] = {
    {"world", (getter)joint_get_world, NULL, "Owning World."},
    {"type", (getter)joint_get_type, NULL, "Joint type."},
    {"body_a", (getter)joint_get_body_a, NULL, "First body."},
    {"body_b", (getter)joint_get_body_b, NULL, "Second body."},
    {"collide_connected", (getter)joint_get_collide_connected, (setter)joint_set_collide_connected,
     "Whether attached bodies collide."},
    {"local_frame_a", (getter)joint_get_local_frame_a, (setter)joint_set_local_frame_a,
     "Local frame A as (x, y, angle)."},
    {"local_frame_b", (getter)joint_get_local_frame_b, (setter)joint_set_local_frame_b,
     "Local frame B as (x, y, angle)."},
    {"force_threshold", (getter)joint_get_force_threshold, (setter)joint_set_force_threshold,
     "Force event threshold."},
    {"torque_threshold", (getter)joint_get_torque_threshold, (setter)joint_set_torque_threshold,
     "Torque event threshold."},
    {"constraint_force", (getter)joint_get_constraint_force, NULL, "Constraint force."},
    {"constraint_torque", (getter)joint_get_constraint_torque, NULL, "Constraint torque."},
    {"linear_separation", (getter)joint_get_linear_separation, NULL, "Linear separation."},
    {"angular_separation", (getter)joint_get_angular_separation, NULL, "Angular separation."},
    {"constraint_tuning", (getter)joint_get_constraint_tuning, (setter)joint_set_constraint_tuning,
     "Constraint tuning as (hertz, damping_ratio)."},
    {"rest_length", (getter)joint_get_rest_length, (setter)joint_set_rest_length, "Rest length."},
    {"spring_enabled", (getter)joint_get_spring_enabled, (setter)joint_set_spring_enabled,
     "Whether the spring is enabled."},
    {"spring_hertz", (getter)joint_get_spring_hertz, (setter)joint_set_spring_hertz,
     "Spring frequency in hertz."},
    {"spring_damping_ratio", (getter)joint_get_spring_damping_ratio,
     (setter)joint_set_spring_damping_ratio, "Spring damping ratio."},
    {"limit_enabled", (getter)joint_get_limit_enabled, (setter)joint_set_limit_enabled,
     "Whether limits are enabled."},
    {"limits", (getter)joint_get_limits, (setter)joint_set_limits, "Limits as (lower, upper)."},
    {"motor_enabled", (getter)joint_get_motor_enabled, (setter)joint_set_motor_enabled,
     "Whether the motor is enabled."},
    {"motor_speed", (getter)joint_get_motor_speed, (setter)joint_set_motor_speed, "Target speed."},
    {"max_motor_effort", (getter)joint_get_max_motor_effort, (setter)joint_set_max_motor_effort,
     "Maximum motor force or torque."},
    {"current_position", (getter)joint_get_current_position, NULL,
     "Current length, angle, or translation."},
    {"current_speed", (getter)joint_get_current_speed, NULL, "Current speed."},
    {"target", (getter)joint_get_target_value, (setter)joint_set_target_value,
     "Target angle or translation."},
    {"spring_force", (getter)joint_get_spring_force, NULL, "Spring force or pogo impulse."},
    {"spring_force_range", (getter)joint_get_spring_force_range,
     (setter)joint_set_spring_force_range, "Distance joint spring force range."},
    {"linear_hertz", (getter)joint_get_linear_hertz, (setter)joint_set_linear_hertz,
     "Linear spring hertz."},
    {"angular_hertz", (getter)joint_get_angular_hertz, (setter)joint_set_angular_hertz,
     "Angular spring hertz."},
    {"linear_damping_ratio", (getter)joint_get_linear_damping_ratio,
     (setter)joint_set_linear_damping_ratio, "Linear damping ratio."},
    {"angular_damping_ratio", (getter)joint_get_angular_damping_ratio,
     (setter)joint_set_angular_damping_ratio, "Angular damping ratio."},
    {NULL, NULL, NULL, NULL},
};

PyTypeObject PyJoint_Type = {
    PyVarObject_HEAD_INIT(NULL, 0).tp_name = "pybox2d.Joint",
    .tp_basicsize = sizeof(PyJointObject),
    .tp_dealloc = (destructor)joint_dealloc,
    .tp_repr = (reprfunc)joint_repr,
    .tp_flags = Py_TPFLAGS_DEFAULT | Py_TPFLAGS_BASETYPE,
    .tp_doc = "A Box2D joint.",
    .tp_methods = joint_methods,
    .tp_getset = joint_getset,
    .tp_free = PyObject_Del,
};

#define DEFINE_JOINT_SUBTYPE(var, name)                                                            \
    static PyTypeObject var = {                                                                    \
        PyVarObject_HEAD_INIT(NULL, 0).tp_name = name,                                             \
        .tp_basicsize = sizeof(PyJointObject),                                                     \
        .tp_flags = Py_TPFLAGS_DEFAULT,                                                            \
        .tp_base = &PyJoint_Type,                                                                  \
    };

DEFINE_JOINT_SUBTYPE(PyDistanceJoint_Type, "pybox2d.DistanceJoint")
DEFINE_JOINT_SUBTYPE(PyFilterJoint_Type, "pybox2d.FilterJoint")
DEFINE_JOINT_SUBTYPE(PyMotorJoint_Type, "pybox2d.MotorJoint")
DEFINE_JOINT_SUBTYPE(PyMoverJoint_Type, "pybox2d.MoverJoint")
DEFINE_JOINT_SUBTYPE(PyPogoJoint_Type, "pybox2d.PogoJoint")
DEFINE_JOINT_SUBTYPE(PyPrismaticJoint_Type, "pybox2d.PrismaticJoint")
DEFINE_JOINT_SUBTYPE(PyRevoluteJoint_Type, "pybox2d.RevoluteJoint")
DEFINE_JOINT_SUBTYPE(PyWeldJoint_Type, "pybox2d.WeldJoint")
DEFINE_JOINT_SUBTYPE(PyWheelJoint_Type, "pybox2d.WheelJoint")

PyTypeObject *pybox2d_joint_type_for(int type) {
    return joint_type_for(type);
}

/* ------------------------------------------------------------------------- */
/* Joint creation                                                             */
/* ------------------------------------------------------------------------- */

static PyObject *world_create_joint_common(PyWorldObject *self, PyObject *defn,
                                           b2JointType expected, b2JointId *out_id) {
    if (defn == NULL || defn == Py_None) {
        PyErr_SetString(PyExc_TypeError, "a joint definition is required");
        return NULL;
    }
    b2JointDef base;
    if (pybox2d_read_joint_base(defn, self, &base) < 0) {
        return NULL;
    }

    b2JointId id = {0};
    switch (expected) {
    case b2_distanceJoint: {
        b2DistanceJointDef def = b2DefaultDistanceJointDef();
        def.base = base;
        if (pybox2d_read_float(defn, "length", &def.length) < 0 ||
            pybox2d_read_bool(defn, "enable_spring", &def.enableSpring) < 0 ||
            pybox2d_read_float(defn, "lower_spring_force", &def.lowerSpringForce) < 0 ||
            pybox2d_read_float(defn, "upper_spring_force", &def.upperSpringForce) < 0 ||
            pybox2d_read_float(defn, "hertz", &def.hertz) < 0 ||
            pybox2d_read_float(defn, "damping_ratio", &def.dampingRatio) < 0 ||
            pybox2d_read_bool(defn, "enable_limit", &def.enableLimit) < 0 ||
            pybox2d_read_float(defn, "min_length", &def.minLength) < 0 ||
            pybox2d_read_float(defn, "max_length", &def.maxLength) < 0 ||
            pybox2d_read_bool(defn, "enable_motor", &def.enableMotor) < 0 ||
            pybox2d_read_float(defn, "max_motor_force", &def.maxMotorForce) < 0 ||
            pybox2d_read_float(defn, "motor_speed", &def.motorSpeed) < 0) {
            return NULL;
        }
        if (pybox2d_world_lock(self) < 0) {
            return NULL;
        }
        id = b2CreateDistanceJoint(self->id, &def);
        break;
    }
    case b2_filterJoint: {
        b2FilterJointDef def = b2DefaultFilterJointDef();
        def.base = base;
        if (pybox2d_world_lock(self) < 0) {
            return NULL;
        }
        id = b2CreateFilterJoint(self->id, &def);
        break;
    }
    case b2_motorJoint: {
        b2MotorJointDef def = b2DefaultMotorJointDef();
        def.base = base;
        if (pybox2d_read_vec2(defn, "linear_velocity", &def.linearVelocity) < 0 ||
            pybox2d_read_float(defn, "max_velocity_force", &def.maxVelocityForce) < 0 ||
            pybox2d_read_float(defn, "angular_velocity", &def.angularVelocity) < 0 ||
            pybox2d_read_float(defn, "max_velocity_torque", &def.maxVelocityTorque) < 0 ||
            pybox2d_read_float(defn, "linear_hertz", &def.linearHertz) < 0 ||
            pybox2d_read_float(defn, "linear_damping_ratio", &def.linearDampingRatio) < 0 ||
            pybox2d_read_float(defn, "max_spring_force", &def.maxSpringForce) < 0 ||
            pybox2d_read_float(defn, "angular_hertz", &def.angularHertz) < 0 ||
            pybox2d_read_float(defn, "angular_damping_ratio", &def.angularDampingRatio) < 0 ||
            pybox2d_read_float(defn, "max_spring_torque", &def.maxSpringTorque) < 0) {
            return NULL;
        }
        if (pybox2d_world_lock(self) < 0) {
            return NULL;
        }
        id = b2CreateMotorJoint(self->id, &def);
        break;
    }
    case b2_moverJoint: {
        b2MoverJointDef def = b2DefaultMoverJointDef();
        def.base = base;
        if (pybox2d_read_vec2(defn, "linear_velocity", &def.linearVelocity) < 0 ||
            pybox2d_read_vec2(defn, "max_velocity_force", &def.maxVelocityForce) < 0) {
            return NULL;
        }
        if (pybox2d_world_lock(self) < 0) {
            return NULL;
        }
        id = b2CreateMoverJoint(self->id, &def);
        break;
    }
    case b2_pogoJoint: {
        b2PogoJointDef def = b2DefaultPogoJointDef();
        def.base = base;
        if (pybox2d_read_vec2(defn, "normal", &def.normal) < 0 ||
            pybox2d_read_float(defn, "hertz", &def.hertz) < 0 ||
            pybox2d_read_float(defn, "damping_ratio", &def.dampingRatio) < 0 ||
            pybox2d_read_float(defn, "rest_length", &def.restLength) < 0 ||
            pybox2d_read_float(defn, "max_tension_force", &def.maxTensionForce) < 0 ||
            pybox2d_read_float(defn, "max_compression_force", &def.maxCompressionForce) < 0 ||
            pybox2d_read_float(defn, "impulse", &def.impulse) < 0 ||
            pybox2d_read_float(defn, "velocity", &def.velocity) < 0) {
            return NULL;
        }
        if (pybox2d_world_lock(self) < 0) {
            return NULL;
        }
        id = b2CreatePogoJoint(self->id, &def);
        break;
    }
    case b2_prismaticJoint: {
        b2PrismaticJointDef def = b2DefaultPrismaticJointDef();
        def.base = base;
        if (pybox2d_read_bool(defn, "enable_spring", &def.enableSpring) < 0 ||
            pybox2d_read_float(defn, "hertz", &def.hertz) < 0 ||
            pybox2d_read_float(defn, "damping_ratio", &def.dampingRatio) < 0 ||
            pybox2d_read_float(defn, "target_translation", &def.targetTranslation) < 0 ||
            pybox2d_read_bool(defn, "enable_limit", &def.enableLimit) < 0 ||
            pybox2d_read_float(defn, "lower_translation", &def.lowerTranslation) < 0 ||
            pybox2d_read_float(defn, "upper_translation", &def.upperTranslation) < 0 ||
            pybox2d_read_bool(defn, "enable_motor", &def.enableMotor) < 0 ||
            pybox2d_read_float(defn, "max_motor_force", &def.maxMotorForce) < 0 ||
            pybox2d_read_float(defn, "motor_speed", &def.motorSpeed) < 0) {
            return NULL;
        }
        if (pybox2d_world_lock(self) < 0) {
            return NULL;
        }
        id = b2CreatePrismaticJoint(self->id, &def);
        break;
    }
    case b2_revoluteJoint: {
        b2RevoluteJointDef def = b2DefaultRevoluteJointDef();
        def.base = base;
        if (pybox2d_read_float(defn, "target_angle", &def.targetAngle) < 0 ||
            pybox2d_read_bool(defn, "enable_spring", &def.enableSpring) < 0 ||
            pybox2d_read_float(defn, "hertz", &def.hertz) < 0 ||
            pybox2d_read_float(defn, "damping_ratio", &def.dampingRatio) < 0 ||
            pybox2d_read_bool(defn, "enable_limit", &def.enableLimit) < 0 ||
            pybox2d_read_float(defn, "lower_angle", &def.lowerAngle) < 0 ||
            pybox2d_read_float(defn, "upper_angle", &def.upperAngle) < 0 ||
            pybox2d_read_bool(defn, "enable_motor", &def.enableMotor) < 0 ||
            pybox2d_read_float(defn, "max_motor_torque", &def.maxMotorTorque) < 0 ||
            pybox2d_read_float(defn, "motor_speed", &def.motorSpeed) < 0) {
            return NULL;
        }
        if (pybox2d_world_lock(self) < 0) {
            return NULL;
        }
        id = b2CreateRevoluteJoint(self->id, &def);
        break;
    }
    case b2_weldJoint: {
        b2WeldJointDef def = b2DefaultWeldJointDef();
        def.base = base;
        if (pybox2d_read_float(defn, "linear_hertz", &def.linearHertz) < 0 ||
            pybox2d_read_float(defn, "angular_hertz", &def.angularHertz) < 0 ||
            pybox2d_read_float(defn, "linear_damping_ratio", &def.linearDampingRatio) < 0 ||
            pybox2d_read_float(defn, "angular_damping_ratio", &def.angularDampingRatio) < 0) {
            return NULL;
        }
        if (pybox2d_world_lock(self) < 0) {
            return NULL;
        }
        id = b2CreateWeldJoint(self->id, &def);
        break;
    }
    case b2_wheelJoint: {
        b2WheelJointDef def = b2DefaultWheelJointDef();
        def.base = base;
        if (pybox2d_read_bool(defn, "enable_spring", &def.enableSpring) < 0 ||
            pybox2d_read_float(defn, "hertz", &def.hertz) < 0 ||
            pybox2d_read_float(defn, "damping_ratio", &def.dampingRatio) < 0 ||
            pybox2d_read_bool(defn, "enable_limit", &def.enableLimit) < 0 ||
            pybox2d_read_float(defn, "lower_translation", &def.lowerTranslation) < 0 ||
            pybox2d_read_float(defn, "upper_translation", &def.upperTranslation) < 0 ||
            pybox2d_read_bool(defn, "enable_motor", &def.enableMotor) < 0 ||
            pybox2d_read_float(defn, "max_motor_torque", &def.maxMotorTorque) < 0 ||
            pybox2d_read_float(defn, "motor_speed", &def.motorSpeed) < 0) {
            return NULL;
        }
        if (pybox2d_world_lock(self) < 0) {
            return NULL;
        }
        id = b2CreateWheelJoint(self->id, &def);
        break;
    }
    default:
        PyErr_SetString(PyExc_ValueError, "unknown joint type");
        return NULL;
    }
    if (!b2Joint_IsValid(id)) {
        pybox2d_world_unlock(self);
        PyErr_SetString(PyBox2D_Error, "failed to create joint");
        return NULL;
    }
    *out_id = id;
    return (PyObject *)self;
}

static PyObject *create_joint_member(PyWorldObject *self, PyObject *defn, b2JointType type) {
    b2JointId id;
    if (world_create_joint_common(self, defn, type, &id) == NULL) {
        return NULL;
    }
    PyWorldObject *world = (PyWorldObject *)self;
    PyObject *result = pybox2d_joint_wrap(world, id);
    pybox2d_world_unlock(world);
    return result;
}

PyObject *pybox2d_world_create_distance_joint(PyObject *self, PyObject *defn) {
    return create_joint_member((PyWorldObject *)self, defn, b2_distanceJoint);
}
PyObject *pybox2d_world_create_filter_joint(PyObject *self, PyObject *defn) {
    return create_joint_member((PyWorldObject *)self, defn, b2_filterJoint);
}
PyObject *pybox2d_world_create_motor_joint(PyObject *self, PyObject *defn) {
    return create_joint_member((PyWorldObject *)self, defn, b2_motorJoint);
}
PyObject *pybox2d_world_create_mover_joint(PyObject *self, PyObject *defn) {
    return create_joint_member((PyWorldObject *)self, defn, b2_moverJoint);
}
PyObject *pybox2d_world_create_pogo_joint(PyObject *self, PyObject *defn) {
    return create_joint_member((PyWorldObject *)self, defn, b2_pogoJoint);
}
PyObject *pybox2d_world_create_prismatic_joint(PyObject *self, PyObject *defn) {
    return create_joint_member((PyWorldObject *)self, defn, b2_prismaticJoint);
}
PyObject *pybox2d_world_create_revolute_joint(PyObject *self, PyObject *defn) {
    return create_joint_member((PyWorldObject *)self, defn, b2_revoluteJoint);
}
PyObject *pybox2d_world_create_weld_joint(PyObject *self, PyObject *defn) {
    return create_joint_member((PyWorldObject *)self, defn, b2_weldJoint);
}
PyObject *pybox2d_world_create_wheel_joint(PyObject *self, PyObject *defn) {
    return create_joint_member((PyWorldObject *)self, defn, b2_wheelJoint);
}

static int ready_subtype(PyTypeObject *type) {
    type->tp_base = &PyJoint_Type;
    return PyType_Ready(type);
}

int pybox2d_joint_init(PyObject *module) {
    if (PyType_Ready(&PyJoint_Type) < 0) {
        return -1;
    }
    if (pybox2d_module_add_object_ref(module, "Joint", (PyObject *)&PyJoint_Type) < 0) {
        return -1;
    }
    struct {
        PyTypeObject *type;
        const char *name;
    } subtypes[] = {
        {&PyDistanceJoint_Type, "DistanceJoint"}, {&PyFilterJoint_Type, "FilterJoint"},
        {&PyMotorJoint_Type, "MotorJoint"},       {&PyMoverJoint_Type, "MoverJoint"},
        {&PyPogoJoint_Type, "PogoJoint"},         {&PyPrismaticJoint_Type, "PrismaticJoint"},
        {&PyRevoluteJoint_Type, "RevoluteJoint"}, {&PyWeldJoint_Type, "WeldJoint"},
        {&PyWheelJoint_Type, "WheelJoint"},
    };
    for (size_t i = 0; i < sizeof(subtypes) / sizeof(subtypes[0]); i++) {
        if (ready_subtype(subtypes[i].type) < 0) {
            return -1;
        }
        if (pybox2d_module_add_object_ref(module, subtypes[i].name, (PyObject *)subtypes[i].type) <
            0) {
            return -1;
        }
    }
    return 0;
}
