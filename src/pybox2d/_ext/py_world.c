#include "py_compat.h"
#include "pybox2d.h"

#include <math.h>
#include <string.h>

PyWorldObject *pybox2d_world_from_object(PyObject *obj) {
    if (!PyObject_TypeCheck(obj, &PyWorld_Type)) {
        PyErr_SetString(PyExc_TypeError, "expected a World object");
        return NULL;
    }
    return (PyWorldObject *)obj;
}

PyBodyObject *pybox2d_body_from_object(PyObject *obj) {
    if (!PyObject_TypeCheck(obj, &PyBody_Type)) {
        PyErr_SetString(PyExc_TypeError, "expected a Body object");
        return NULL;
    }
    return (PyBodyObject *)obj;
}

PyShapeObject *pybox2d_shape_from_object(PyObject *obj) {
    if (!PyObject_TypeCheck(obj, &PyShape_Type)) {
        PyErr_SetString(PyExc_TypeError, "expected a Shape object");
        return NULL;
    }
    return (PyShapeObject *)obj;
}

PyChainObject *pybox2d_chain_from_object(PyObject *obj) {
    if (!PyObject_TypeCheck(obj, &PyChain_Type)) {
        PyErr_SetString(PyExc_TypeError, "expected a Chain object");
        return NULL;
    }
    return (PyChainObject *)obj;
}

PyJointObject *pybox2d_joint_from_object(PyObject *obj) {
    if (!PyObject_TypeCheck(obj, &PyJoint_Type)) {
        PyErr_SetString(PyExc_TypeError, "expected a Joint object");
        return NULL;
    }
    return (PyJointObject *)obj;
}

static PyObject *wrap_handle(PyTypeObject *type, PyWorldObject *world, void *id, size_t id_size) {
    PyObject *obj = type->tp_alloc(type, 0);
    if (obj == NULL) {
        return NULL;
    }
    Py_INCREF(world);
    if (type == &PyBody_Type) {
        ((PyBodyObject *)obj)->world = (PyObject *)world;
        memcpy(&((PyBodyObject *)obj)->id, id, id_size);
    } else if (type == &PyShape_Type) {
        ((PyShapeObject *)obj)->world = (PyObject *)world;
        memcpy(&((PyShapeObject *)obj)->id, id, id_size);
    } else if (type == &PyChain_Type) {
        ((PyChainObject *)obj)->world = (PyObject *)world;
        memcpy(&((PyChainObject *)obj)->id, id, id_size);
    }
    return obj;
}

PyObject *pybox2d_body_wrap(PyWorldObject *world, b2BodyId id) {
    return wrap_handle(&PyBody_Type, world, &id, sizeof(id));
}

PyObject *pybox2d_shape_wrap(PyWorldObject *world, b2ShapeId id) {
    return wrap_handle(&PyShape_Type, world, &id, sizeof(id));
}

PyObject *pybox2d_chain_wrap(PyWorldObject *world, b2ChainId id) {
    return wrap_handle(&PyChain_Type, world, &id, sizeof(id));
}

PyObject *pybox2d_joint_wrap(PyWorldObject *world, b2JointId id) {
    int type = (int)b2Joint_GetType(id);
    PyTypeObject *type_obj = pybox2d_joint_type_for(type);
    PyObject *obj = type_obj->tp_alloc(type_obj, 0);
    if (obj == NULL) {
        return NULL;
    }
    Py_INCREF(world);
    ((PyJointObject *)obj)->world = (PyObject *)world;
    ((PyJointObject *)obj)->id = id;
    ((PyJointObject *)obj)->type = type;
    return obj;
}

int pybox2d_body_lock(PyBodyObject *body) {
    PyWorldObject *world = (PyWorldObject *)body->world;
    if (pybox2d_world_lock(world) < 0) {
        return -1;
    }
    if (!b2Body_IsValid(body->id)) {
        pybox2d_world_unlock(world);
        PyErr_SetString(PyBox2D_InvalidHandleError, "body has been destroyed");
        return -1;
    }
    return 0;
}

int pybox2d_shape_lock(PyShapeObject *shape) {
    PyWorldObject *world = (PyWorldObject *)shape->world;
    if (pybox2d_world_lock(world) < 0) {
        return -1;
    }
    if (!b2Shape_IsValid(shape->id)) {
        pybox2d_world_unlock(world);
        PyErr_SetString(PyBox2D_InvalidHandleError, "shape has been destroyed");
        return -1;
    }
    return 0;
}

int pybox2d_joint_lock(PyJointObject *joint) {
    PyWorldObject *world = (PyWorldObject *)joint->world;
    if (pybox2d_world_lock(world) < 0) {
        return -1;
    }
    if (!b2Joint_IsValid(joint->id)) {
        pybox2d_world_unlock(world);
        PyErr_SetString(PyBox2D_InvalidHandleError, "joint has been destroyed");
        return -1;
    }
    return 0;
}

static int read_world_def(PyObject *defn, b2WorldDef *out) {
    *out = b2DefaultWorldDef();
    if (defn == NULL || defn == Py_None) {
        return 0;
    }
    if (!PyObject_HasAttrString(defn, "gravity")) {
        PyErr_SetString(PyExc_TypeError, "expected a WorldDef-compatible object");
        return -1;
    }
    if (pybox2d_read_vec2(defn, "gravity", &out->gravity) < 0 ||
        pybox2d_read_float(defn, "restitution_threshold", &out->restitutionThreshold) < 0 ||
        pybox2d_read_float(defn, "hit_event_threshold", &out->hitEventThreshold) < 0 ||
        pybox2d_read_float(defn, "contact_hertz", &out->contactHertz) < 0 ||
        pybox2d_read_float(defn, "contact_damping_ratio", &out->contactDampingRatio) < 0 ||
        pybox2d_read_float(defn, "contact_speed", &out->contactSpeed) < 0 ||
        pybox2d_read_float(defn, "maximum_linear_speed", &out->maximumLinearSpeed) < 0 ||
        pybox2d_read_int(defn, "restitution_iterations", &out->restitutionIterations) < 0 ||
        pybox2d_read_int(defn, "worker_count", &out->workerCount) < 0 ||
        pybox2d_read_bool(defn, "enable_restitution_propagation",
                          &out->enableRestitutionPropagation) < 0 ||
        pybox2d_read_bool(defn, "enable_sleep", &out->enableSleep) < 0 ||
        pybox2d_read_bool(defn, "enable_continuous", &out->enableContinuous) < 0) {
        return -1;
    }
    PyObject *capacity = NULL;
    int rc = pybox2d_attr_object(defn, "capacity", &capacity);
    if (rc < 0) {
        return -1;
    }
    if (rc > 0 && capacity != Py_None) {
        if (pybox2d_read_int(capacity, "static_shape_count", &out->capacity.staticShapeCount) < 0 ||
            pybox2d_read_int(capacity, "dynamic_shape_count", &out->capacity.dynamicShapeCount) <
                0 ||
            pybox2d_read_int(capacity, "static_body_count", &out->capacity.staticBodyCount) < 0 ||
            pybox2d_read_int(capacity, "dynamic_body_count", &out->capacity.dynamicBodyCount) < 0 ||
            pybox2d_read_int(capacity, "contact_count", &out->capacity.contactCount) < 0 ||
            pybox2d_read_int(capacity, "arena_byte_count", &out->capacity.arenaByteCount) < 0) {
            Py_DECREF(capacity);
            return -1;
        }
    }
    Py_XDECREF(capacity);
    return 0;
}

static PyObject *world_new(PyTypeObject *type, PyObject *args, PyObject *kwds) {
    static char *kwlist[] = {"gravity", "defn", NULL};
    PyObject *gravity_obj = NULL;
    PyObject *defn = NULL;
    if (!PyArg_ParseTupleAndKeywords(args, kwds, "|OO:World", kwlist, &gravity_obj, &defn)) {
        return NULL;
    }
    b2WorldDef def;
    if (read_world_def(defn, &def) < 0) {
        return NULL;
    }
    if (gravity_obj != NULL) {
        if (pybox2d_vec2_unpack(gravity_obj, &def.gravity) < 0) {
            return NULL;
        }
    }

    PyWorldObject *self = (PyWorldObject *)type->tp_alloc(type, 0);
    if (self == NULL) {
        return NULL;
    }
    self->lock = PyThread_allocate_lock();
    if (self->lock == NULL) {
        Py_DECREF(self);
        PyErr_NoMemory();
        return NULL;
    }
    self->closed = 0;
    self->id = b2CreateWorld(&def);
    if (!b2World_IsValid(self->id)) {
        PyThread_free_lock(self->lock);
        self->lock = NULL;
        Py_DECREF(self);
        PyErr_SetString(PyBox2D_Error, "failed to create Box2D world");
        return NULL;
    }
    return (PyObject *)self;
}

static void world_dealloc(PyWorldObject *self) {
    if (!self->closed && b2World_IsValid(self->id)) {
        b2DestroyWorld(self->id);
        self->closed = 1;
    }
    if (self->lock != NULL) {
        PyThread_free_lock(self->lock);
        self->lock = NULL;
    }
    Py_TYPE(self)->tp_free((PyObject *)self);
}

static PyObject *world_close(PyWorldObject *self, PyObject *Py_UNUSED(ignored)) {
    if (pybox2d_world_lock(self) < 0) {
        if (PyErr_ExceptionMatches(PyBox2D_ClosedError)) {
            PyErr_Clear();
            Py_RETURN_NONE;
        }
        return NULL;
    }
    b2DestroyWorld(self->id);
    self->closed = 1;
    pybox2d_world_unlock(self);
    Py_RETURN_NONE;
}

static PyObject *world_enter(PyWorldObject *self, PyObject *Py_UNUSED(ignored)) {
    if (self->closed) {
        PyErr_SetString(PyBox2D_ClosedError, "world is closed");
        return NULL;
    }
    Py_INCREF(self);
    return (PyObject *)self;
}

static PyObject *world_exit(PyWorldObject *self, PyObject *args) {
    (void)args;
    return world_close(self, NULL);
}

static PyObject *world_step(PyWorldObject *self, PyObject *args, PyObject *kwds) {
    static char *kwlist[] = {"time_step", "sub_step_count", NULL};
    double time_step;
    int sub_steps = 4;
    if (!PyArg_ParseTupleAndKeywords(args, kwds, "d|i:step", kwlist, &time_step, &sub_steps)) {
        return NULL;
    }
    if (!(time_step > 0.0) || !isfinite(time_step)) {
        PyErr_SetString(PyExc_ValueError, "time_step must be finite and positive");
        return NULL;
    }
    if (sub_steps < 1) {
        PyErr_SetString(PyExc_ValueError, "sub_step_count must be >= 1");
        return NULL;
    }
    if (pybox2d_world_lock(self) < 0) {
        return NULL;
    }
    Py_BEGIN_ALLOW_THREADS b2World_Step(self->id, (float)time_step, sub_steps);
    Py_END_ALLOW_THREADS pybox2d_world_unlock(self);
    Py_RETURN_NONE;
}

static PyObject *world_create_body(PyWorldObject *self, PyObject *args, PyObject *kwds) {
    static char *kwlist[] = {"defn", NULL};
    PyObject *defn = NULL;
    if (!PyArg_ParseTupleAndKeywords(args, kwds, "|O:create_body", kwlist, &defn)) {
        return NULL;
    }
    b2BodyDef def;
    if (pybox2d_read_body_def(defn, &def) < 0) {
        return NULL;
    }
    if (pybox2d_world_lock(self) < 0) {
        return NULL;
    }
    b2BodyId id = b2CreateBody(self->id, &def);
    if (!b2Body_IsValid(id)) {
        pybox2d_world_unlock(self);
        PyErr_SetString(PyBox2D_Error, "failed to create body");
        return NULL;
    }
    PyObject *result = pybox2d_body_wrap(self, id);
    pybox2d_world_unlock(self);
    return result;
}

typedef struct {
    b2Vec2 *points;
    b2SurfaceMaterial *materials;
} ChainBuffers;

static void chain_buffers_free(ChainBuffers *bufs) {
    PyMem_Free(bufs->points);
    PyMem_Free(bufs->materials);
    bufs->points = NULL;
    bufs->materials = NULL;
}

static int read_chain_def(PyObject *defn, b2ChainDef *out, ChainBuffers *bufs) {
    *out = b2DefaultChainDef();
    bufs->points = NULL;
    bufs->materials = NULL;
    if (defn == NULL || defn == Py_None) {
        PyErr_SetString(PyExc_TypeError, "a ChainDef is required");
        return -1;
    }
    PyObject *points_obj = NULL;
    int rc = pybox2d_attr_object(defn, "points", &points_obj);
    if (rc <= 0) {
        if (rc == 0) {
            PyErr_SetString(PyExc_AttributeError, "ChainDef.points is required");
        }
        return -1;
    }
    PyObject *seq = PySequence_Fast(points_obj, "points must be a sequence");
    Py_DECREF(points_obj);
    if (seq == NULL) {
        return -1;
    }
    Py_ssize_t n = PySequence_Fast_GET_SIZE(seq);
    if (n < 2 || n > 65535) {
        Py_DECREF(seq);
        PyErr_SetString(PyExc_ValueError, "chain needs at least 2 points");
        return -1;
    }
    b2Vec2 *points = PyMem_Calloc((size_t)n, sizeof(b2Vec2));
    if (points == NULL) {
        Py_DECREF(seq);
        PyErr_NoMemory();
        return -1;
    }
    for (Py_ssize_t i = 0; i < n; i++) {
        if (pybox2d_vec2_unpack(PySequence_Fast_GET_ITEM(seq, i), &points[i]) < 0) {
            PyMem_Free(points);
            Py_DECREF(seq);
            return -1;
        }
    }
    Py_DECREF(seq);
    bufs->points = points;
    out->points = points;
    out->pointCount = (int)n;

    int found = 0;
    b2Vec2 ghost = {0.0f, 0.0f};
    if (pybox2d_attr_vec2(defn, "ghost1", &ghost, &found) < 0) {
        chain_buffers_free(bufs);
        return -1;
    }
    if (found) {
        out->ghost1 = ghost;
    }
    if (pybox2d_attr_vec2(defn, "ghost2", &ghost, &found) < 0) {
        chain_buffers_free(bufs);
        return -1;
    }
    if (found) {
        out->ghost2 = ghost;
    }
    /* Open chains require explicit finite ghost points. If omitted, extrapolate
       a short distance beyond each endpoint so constructing a chain is ergonomic. */
    if (!out->isLoop) {
        PyObject *g1 = PyObject_GetAttrString(defn, "ghost1");
        if (g1 == NULL) {
            PyErr_Clear();
        }
        if (g1 == NULL || g1 == Py_None) {
            Py_XDECREF(g1);
            b2Vec2 p0 = points[0];
            b2Vec2 p1 = points[1];
            b2Vec2 dir = b2Sub(p0, p1);
            float len = b2Length(dir);
            b2Vec2 offset = len > 1e-6f ? b2MulSV(0.1f / len, dir) : (b2Vec2){-0.1f, 0.0f};
            out->ghost1 = b2Add(p0, offset);
        } else {
            Py_DECREF(g1);
        }
        PyObject *g2 = PyObject_GetAttrString(defn, "ghost2");
        if (g2 == NULL) {
            PyErr_Clear();
        }
        if (g2 == NULL || g2 == Py_None) {
            Py_XDECREF(g2);
            b2Vec2 p0 = points[n - 2];
            b2Vec2 p1 = points[n - 1];
            b2Vec2 dir = b2Sub(p1, p0);
            float len = b2Length(dir);
            b2Vec2 offset = len > 1e-6f ? b2MulSV(0.1f / len, dir) : (b2Vec2){0.1f, 0.0f};
            out->ghost2 = b2Add(p1, offset);
        } else {
            Py_DECREF(g2);
        }
    }
    PyObject *filter = NULL;
    rc = pybox2d_attr_object(defn, "filter", &filter);
    if (rc < 0) {
        chain_buffers_free(bufs);
        return -1;
    }
    if (rc > 0) {
        int err = pybox2d_read_filter(filter, &out->filter);
        Py_DECREF(filter);
        if (err < 0) {
            chain_buffers_free(bufs);
            return -1;
        }
    }
    if (pybox2d_read_bool(defn, "is_loop", &out->isLoop) < 0 ||
        pybox2d_read_bool(defn, "enable_sensor_events", &out->enableSensorEvents) < 0) {
        chain_buffers_free(bufs);
        return -1;
    }
    PyObject *materials = NULL;
    rc = pybox2d_attr_object(defn, "materials", &materials);
    if (rc < 0) {
        chain_buffers_free(bufs);
        return -1;
    }
    if (rc > 0 && materials != Py_None) {
        PyObject *mseq = PySequence_Fast(materials, "materials must be a sequence");
        Py_DECREF(materials);
        if (mseq == NULL) {
            chain_buffers_free(bufs);
            return -1;
        }
        Py_ssize_t m = PySequence_Fast_GET_SIZE(mseq);
        if (m != 1 && m != (out->isLoop ? n : n - 1)) {
            Py_DECREF(mseq);
            chain_buffers_free(bufs);
            PyErr_SetString(PyExc_ValueError,
                            "ChainDef.materials must contain 1 or segment-count entries");
            return -1;
        }
        b2SurfaceMaterial *mats = PyMem_Calloc((size_t)m, sizeof(b2SurfaceMaterial));
        if (mats == NULL) {
            Py_DECREF(mseq);
            chain_buffers_free(bufs);
            PyErr_NoMemory();
            return -1;
        }
        for (Py_ssize_t i = 0; i < m; i++) {
            if (pybox2d_read_surface_material(PySequence_Fast_GET_ITEM(mseq, i), &mats[i]) < 0) {
                PyMem_Free(mats);
                Py_DECREF(mseq);
                chain_buffers_free(bufs);
                return -1;
            }
        }
        Py_DECREF(mseq);
        bufs->materials = mats;
        out->materials = mats;
        out->materialCount = (int)m;
    } else {
        Py_XDECREF(materials);
    }
    return 0;
}

static PyObject *world_create_chain(PyWorldObject *self, PyObject *args, PyObject *kwds) {
    static char *kwlist[] = {"body", "defn", NULL};
    PyObject *body_obj;
    PyObject *defn = NULL;
    if (!PyArg_ParseTupleAndKeywords(args, kwds, "O|O:create_chain", kwlist, &body_obj, &defn)) {
        return NULL;
    }
    PyBodyObject *body = pybox2d_body_from_object(body_obj);
    if (body == NULL) {
        return NULL;
    }
    if (body->world != (PyObject *)self) {
        PyErr_SetString(PyExc_ValueError, "body belongs to a different world");
        return NULL;
    }
    b2ChainDef def;
    ChainBuffers bufs;
    if (read_chain_def(defn, &def, &bufs) < 0) {
        return NULL;
    }
    if (pybox2d_world_lock(self) < 0) {
        chain_buffers_free(&bufs);
        return NULL;
    }
    if (!b2Body_IsValid(body->id)) {
        pybox2d_world_unlock(self);
        chain_buffers_free(&bufs);
        PyErr_SetString(PyBox2D_InvalidHandleError, "body has been destroyed");
        return NULL;
    }
    b2ChainId id = b2CreateChain(body->id, &def);
    chain_buffers_free(&bufs);
    if (!b2Chain_IsValid(id)) {
        pybox2d_world_unlock(self);
        PyErr_SetString(PyBox2D_Error, "failed to create chain");
        return NULL;
    }
    PyObject *result = pybox2d_chain_wrap(self, id);
    pybox2d_world_unlock(self);
    return result;
}

static void chain_dealloc(PyChainObject *self) {
    Py_XDECREF(self->world);
    Py_TYPE(self)->tp_free((PyObject *)self);
}

static PyObject *chain_repr(PyChainObject *self) {
    return PyUnicode_FromFormat("<pybox2d.Chain at %p>", (void *)self);
}

static PyObject *chain_get_world(PyChainObject *self, void *closure) {
    (void)closure;
    Py_INCREF(self->world);
    return self->world;
}

static PyObject *chain_get_segment_count(PyChainObject *self, void *closure) {
    (void)closure;
    PyWorldObject *world = (PyWorldObject *)self->world;
    if (pybox2d_world_lock(world) < 0) {
        return NULL;
    }
    if (!b2Chain_IsValid(self->id)) {
        pybox2d_world_unlock(world);
        PyErr_SetString(PyBox2D_InvalidHandleError, "chain has been destroyed");
        return NULL;
    }
    int count = b2Chain_GetSegmentCount(self->id);
    pybox2d_world_unlock(world);
    return PyLong_FromLong(count);
}

static PyObject *chain_segments(PyChainObject *self, PyObject *Py_UNUSED(ignored)) {
    PyWorldObject *world = (PyWorldObject *)self->world;
    if (pybox2d_world_lock(world) < 0) {
        return NULL;
    }
    if (!b2Chain_IsValid(self->id)) {
        pybox2d_world_unlock(world);
        PyErr_SetString(PyBox2D_InvalidHandleError, "chain has been destroyed");
        return NULL;
    }
    int count = b2Chain_GetSegmentCount(self->id);
    b2ShapeId *ids = NULL;
    if (count > 0) {
        ids = PyMem_Malloc((size_t)count * sizeof(b2ShapeId));
        if (ids == NULL) {
            pybox2d_world_unlock(world);
            PyErr_NoMemory();
            return NULL;
        }
        int got = b2Chain_GetSegments(self->id, ids, count);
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

static PyObject *chain_destroy(PyChainObject *self, PyObject *Py_UNUSED(ignored)) {
    PyWorldObject *world = (PyWorldObject *)self->world;
    if (pybox2d_world_lock(world) < 0) {
        return NULL;
    }
    if (!b2Chain_IsValid(self->id)) {
        pybox2d_world_unlock(world);
        PyErr_SetString(PyBox2D_InvalidHandleError, "chain has been destroyed");
        return NULL;
    }
    b2DestroyChain(self->id);
    pybox2d_world_unlock(world);
    Py_RETURN_NONE;
}

static PyObject *chain_is_valid(PyChainObject *self, PyObject *Py_UNUSED(ignored)) {
    PyWorldObject *world = (PyWorldObject *)self->world;
    if (pybox2d_world_lock(world) < 0) {
        return NULL;
    }
    int valid = b2Chain_IsValid(self->id);
    pybox2d_world_unlock(world);
    return PyBool_FromLong(valid);
}

static PyMethodDef chain_methods[] = {
    {"segments", (PyCFunction)chain_segments, METH_NOARGS, "Return segment shapes."},
    {"destroy", (PyCFunction)chain_destroy, METH_NOARGS, "Destroy the chain."},
    {"is_valid", (PyCFunction)chain_is_valid, METH_NOARGS, "Return whether the handle is valid."},
    {NULL, NULL, 0, NULL},
};

static PyGetSetDef chain_getset[] = {
    {"world", (getter)chain_get_world, NULL, "Owning World."},
    {"segment_count", (getter)chain_get_segment_count, NULL, "Number of segments."},
    {NULL, NULL, NULL, NULL},
};

PyTypeObject PyChain_Type = {
    PyVarObject_HEAD_INIT(NULL, 0).tp_name = "pybox2d.Chain",
    .tp_basicsize = sizeof(PyChainObject),
    .tp_dealloc = (destructor)chain_dealloc,
    .tp_repr = (reprfunc)chain_repr,
    .tp_flags = Py_TPFLAGS_DEFAULT,
    .tp_doc = "A Box2D chain shape.",
    .tp_methods = chain_methods,
    .tp_getset = chain_getset,
    .tp_free = PyObject_Del,
};

#define WORLD_PROP_VEC2(name, getter_call, setter_call)                                            \
    static PyObject *world_get_##name(PyWorldObject *self, void *closure) {                        \
        (void)closure;                                                                             \
        if (pybox2d_world_lock(self) < 0) {                                                        \
            return NULL;                                                                           \
        }                                                                                          \
        b2Vec2 value = getter_call;                                                                \
        pybox2d_world_unlock(self);                                                                \
        return pybox2d_vec2_wrap(value);                                                           \
    }                                                                                              \
    static int world_set_##name(PyWorldObject *self, PyObject *value, void *closure) {             \
        (void)closure;                                                                             \
        if (value == NULL) {                                                                       \
            PyErr_SetString(PyExc_AttributeError, "cannot delete attribute");                      \
            return -1;                                                                             \
        }                                                                                          \
        b2Vec2 v;                                                                                  \
        if (pybox2d_vec2_unpack(value, &v) < 0) {                                                  \
            return -1;                                                                             \
        }                                                                                          \
        if (pybox2d_world_lock(self) < 0) {                                                        \
            return -1;                                                                             \
        }                                                                                          \
        setter_call;                                                                               \
        pybox2d_world_unlock(self);                                                                \
        return 0;                                                                                  \
    }

WORLD_PROP_VEC2(gravity, b2World_GetGravity(self->id), b2World_SetGravity(self->id, v))

#define WORLD_PROP_FLOAT(name, getter_call, setter_call)                                           \
    static PyObject *world_get_##name(PyWorldObject *self, void *closure) {                        \
        (void)closure;                                                                             \
        if (pybox2d_world_lock(self) < 0) {                                                        \
            return NULL;                                                                           \
        }                                                                                          \
        float value = getter_call;                                                                 \
        pybox2d_world_unlock(self);                                                                \
        return PyFloat_FromDouble(value);                                                          \
    }                                                                                              \
    static int world_set_##name(PyWorldObject *self, PyObject *value, void *closure) {             \
        (void)closure;                                                                             \
        if (value == NULL) {                                                                       \
            PyErr_SetString(PyExc_AttributeError, "cannot delete attribute");                      \
            return -1;                                                                             \
        }                                                                                          \
        float v;                                                                                   \
        if (pybox2d_parse_float_arg(value, #name, &v) < 0) {                                       \
            return -1;                                                                             \
        }                                                                                          \
        if (pybox2d_world_lock(self) < 0) {                                                        \
            return -1;                                                                             \
        }                                                                                          \
        setter_call;                                                                               \
        pybox2d_world_unlock(self);                                                                \
        return 0;                                                                                  \
    }

WORLD_PROP_FLOAT(restitution_threshold, b2World_GetRestitutionThreshold(self->id),
                 b2World_SetRestitutionThreshold(self->id, v))
WORLD_PROP_FLOAT(hit_event_threshold, b2World_GetHitEventThreshold(self->id),
                 b2World_SetHitEventThreshold(self->id, v))
WORLD_PROP_FLOAT(maximum_linear_speed, b2World_GetMaxLinearSpeed(self->id),
                 b2World_SetMaxLinearSpeed(self->id, v))

static PyObject *world_get_sleeping_enabled(PyWorldObject *self, void *closure) {
    (void)closure;
    if (pybox2d_world_lock(self) < 0) {
        return NULL;
    }
    int value = b2World_IsSleepingEnabled(self->id);
    pybox2d_world_unlock(self);
    return PyBool_FromLong(value);
}

static int world_set_sleeping_enabled(PyWorldObject *self, PyObject *value, void *closure) {
    (void)closure;
    if (value == NULL) {
        PyErr_SetString(PyExc_AttributeError, "cannot delete attribute");
        return -1;
    }
    int flag;
    if (pybox2d_parse_bool_arg(value, "sleeping_enabled", &flag) < 0) {
        return -1;
    }
    if (pybox2d_world_lock(self) < 0) {
        return -1;
    }
    b2World_EnableSleeping(self->id, flag != 0);
    pybox2d_world_unlock(self);
    return 0;
}

static PyObject *world_get_continuous_enabled(PyWorldObject *self, void *closure) {
    (void)closure;
    if (pybox2d_world_lock(self) < 0) {
        return NULL;
    }
    int value = b2World_IsContinuousEnabled(self->id);
    pybox2d_world_unlock(self);
    return PyBool_FromLong(value);
}

static int world_set_continuous_enabled(PyWorldObject *self, PyObject *value, void *closure) {
    (void)closure;
    if (value == NULL) {
        PyErr_SetString(PyExc_AttributeError, "cannot delete attribute");
        return -1;
    }
    int flag;
    if (pybox2d_parse_bool_arg(value, "continuous_enabled", &flag) < 0) {
        return -1;
    }
    if (pybox2d_world_lock(self) < 0) {
        return -1;
    }
    b2World_EnableContinuous(self->id, flag != 0);
    pybox2d_world_unlock(self);
    return 0;
}

static PyObject *world_get_closed(PyWorldObject *self, void *closure) {
    (void)closure;
    return PyBool_FromLong(self->closed);
}

static PyObject *world_get_awake_body_count(PyWorldObject *self, void *closure) {
    (void)closure;
    if (pybox2d_world_lock(self) < 0) {
        return NULL;
    }
    int value = b2World_GetAwakeBodyCount(self->id);
    pybox2d_world_unlock(self);
    return PyLong_FromLong(value);
}

static PyObject *world_get_bounds(PyWorldObject *self, PyObject *Py_UNUSED(ignored)) {
    if (pybox2d_world_lock(self) < 0) {
        return NULL;
    }
    b2AABB aabb = b2World_GetBounds(self->id);
    pybox2d_world_unlock(self);
    return pybox2d_make_aabb(aabb);
}

static PyObject *world_set_contact_tuning(PyWorldObject *self, PyObject *args) {
    double hertz;
    double damping;
    double speed;
    if (!PyArg_ParseTuple(args, "ddd:set_contact_tuning", &hertz, &damping, &speed)) {
        return NULL;
    }
    if (pybox2d_world_lock(self) < 0) {
        return NULL;
    }
    b2World_SetContactTuning(self->id, (float)hertz, (float)damping, (float)speed);
    pybox2d_world_unlock(self);
    Py_RETURN_NONE;
}

static PyObject *world_get_contact_tuning(PyWorldObject *self, PyObject *Py_UNUSED(ignored)) {
    if (pybox2d_world_lock(self) < 0) {
        return NULL;
    }
    float hertz;
    float damping;
    float speed;
    b2World_GetContactTuning(self->id, &hertz, &damping, &speed);
    pybox2d_world_unlock(self);
    return Py_BuildValue("(ddd)", (double)hertz, (double)damping, (double)speed);
}

static PyObject *world_dump_memory_stats(PyWorldObject *self, PyObject *Py_UNUSED(ignored)) {
    if (pybox2d_world_lock(self) < 0) {
        return NULL;
    }
    b2World_DumpMemoryStats(self->id);
    pybox2d_world_unlock(self);
    Py_RETURN_NONE;
}

static PyObject *world_rebuild_static_tree(PyWorldObject *self, PyObject *Py_UNUSED(ignored)) {
    if (pybox2d_world_lock(self) < 0) {
        return NULL;
    }
    b2World_RebuildStaticTree(self->id);
    pybox2d_world_unlock(self);
    Py_RETURN_NONE;
}

static PyObject *world_get_state_hash(PyWorldObject *self, PyObject *Py_UNUSED(ignored)) {
    if (pybox2d_world_lock(self) < 0) {
        return NULL;
    }
    uint64_t hash = b2World_GetStateHash(self->id);
    pybox2d_world_unlock(self);
    return PyLong_FromUnsignedLongLong(hash);
}

static PyMethodDef world_methods[] = {
    {"close", (PyCFunction)world_close, METH_NOARGS, "Destroy the world and invalidate handles."},
    {"__enter__", (PyCFunction)world_enter, METH_NOARGS, "Enter the world context."},
    {"__exit__", (PyCFunction)world_exit, METH_VARARGS, "Close the world context."},
    {"step", (PyCFunction)world_step, METH_VARARGS | METH_KEYWORDS,
     "step(time_step, sub_step_count=4) -> None\nAdvance the simulation."},
    {"create_body", (PyCFunction)world_create_body, METH_VARARGS | METH_KEYWORDS,
     "create_body(defn=None) -> Body\nCreate a body from a BodyDef."},
    {"create_chain", (PyCFunction)world_create_chain, METH_VARARGS | METH_KEYWORDS,
     "create_chain(body, defn) -> Chain\nCreate a chain shape attached to a body."},
    {"get_bounds", (PyCFunction)world_get_bounds, METH_NOARGS,
     "Return the world bounding box as (lower, upper)."},
    {"set_contact_tuning", (PyCFunction)world_set_contact_tuning, METH_VARARGS,
     "Set contact hertz, damping ratio, and speed."},
    {"get_contact_tuning", (PyCFunction)world_get_contact_tuning, METH_NOARGS,
     "Return (hertz, damping_ratio, speed)."},
    {"dump_memory_stats", (PyCFunction)world_dump_memory_stats, METH_NOARGS,
     "Log Box2D memory statistics."},
    {"rebuild_static_tree", (PyCFunction)world_rebuild_static_tree, METH_NOARGS,
     "Rebuild the static broad-phase tree."},
    {"get_state_hash", (PyCFunction)world_get_state_hash, METH_NOARGS,
     "Return a deterministic hash of the world state."},
    {"create_distance_joint", pybox2d_world_create_distance_joint, METH_O,
     "Create a distance joint."},
    {"create_filter_joint", pybox2d_world_create_filter_joint, METH_O, "Create a filter joint."},
    {"create_motor_joint", pybox2d_world_create_motor_joint, METH_O, "Create a motor joint."},
    {"create_mover_joint", pybox2d_world_create_mover_joint, METH_O, "Create a mover joint."},
    {"create_pogo_joint", pybox2d_world_create_pogo_joint, METH_O, "Create a pogo joint."},
    {"create_prismatic_joint", pybox2d_world_create_prismatic_joint, METH_O,
     "Create a prismatic joint."},
    {"create_revolute_joint", pybox2d_world_create_revolute_joint, METH_O,
     "Create a revolute joint."},
    {"create_weld_joint", pybox2d_world_create_weld_joint, METH_O, "Create a weld joint."},
    {"create_wheel_joint", pybox2d_world_create_wheel_joint, METH_O, "Create a wheel joint."},
    {"overlap_aabb", (PyCFunction)pybox2d_world_overlap_aabb, METH_VARARGS | METH_KEYWORDS,
     "overlap_aabb(lower_bound, upper_bound, filter=None) -> list[Shape]"},
    {"cast_ray_closest", (PyCFunction)pybox2d_world_cast_ray_closest, METH_VARARGS | METH_KEYWORDS,
     "cast_ray_closest(origin, translation, filter=None) -> result tuple or None"},
    {"contact_events", (PyCFunction)pybox2d_world_contact_events, METH_NOARGS,
     "Return (begins, ends, hits) contact events from the last step."},
    {"sensor_events", (PyCFunction)pybox2d_world_sensor_events, METH_NOARGS,
     "Return (begins, ends) sensor events from the last step."},
    {"body_events", (PyCFunction)pybox2d_world_body_events, METH_NOARGS,
     "Return body move events from the last step."},
    {"joint_events", (PyCFunction)pybox2d_world_joint_events, METH_NOARGS,
     "Return joint events from the last step."},
    {"get_snapshot", (PyCFunction)pybox2d_world_get_snapshot, METH_NOARGS,
     "Return a bytes snapshot of the world state."},
    {"restore_snapshot", (PyCFunction)pybox2d_world_restore_snapshot, METH_O,
     "Restore the world state from snapshot bytes."},
    {"explode", (PyCFunction)pybox2d_world_explode, METH_O, "Apply an ExplosionDef to the world."},
    {"get_profile", (PyCFunction)pybox2d_world_profile, METH_NOARGS,
     "Return profiling timings as a dict."},
    {"get_counters", (PyCFunction)pybox2d_world_counters, METH_NOARGS,
     "Return simulation counters as a dict."},
    {"get_max_capacity", (PyCFunction)pybox2d_world_capacity, METH_NOARGS,
     "Return maximum world capacity as a dict."},
    {"get_worker_count", (PyCFunction)pybox2d_world_get_worker_count, METH_NOARGS,
     "Return the worker thread count."},
    {"set_worker_count", (PyCFunction)pybox2d_world_set_worker_count, METH_O,
     "Set the worker thread count."},
    {"cast_mover", (PyCFunction)pybox2d_world_cast_mover, METH_VARARGS | METH_KEYWORDS,
     "cast_mover(origin, mover, translation, filter=None) -> float"},
    {NULL, NULL, 0, NULL},
};

static PyGetSetDef world_getset[] = {
    {"gravity", (getter)world_get_gravity, (setter)world_set_gravity, "World gravity vector."},
    {"sleeping_enabled", (getter)world_get_sleeping_enabled, (setter)world_set_sleeping_enabled,
     "Whether bodies may sleep."},
    {"continuous_enabled", (getter)world_get_continuous_enabled,
     (setter)world_set_continuous_enabled, "Whether continuous collision is enabled."},
    {"restitution_threshold", (getter)world_get_restitution_threshold,
     (setter)world_set_restitution_threshold, "Restitution speed threshold."},
    {"hit_event_threshold", (getter)world_get_hit_event_threshold,
     (setter)world_set_hit_event_threshold, "Hit event speed threshold."},
    {"maximum_linear_speed", (getter)world_get_maximum_linear_speed,
     (setter)world_set_maximum_linear_speed, "Maximum linear speed."},
    {"closed", (getter)world_get_closed, NULL, "True if the world has been destroyed."},
    {"awake_body_count", (getter)world_get_awake_body_count, NULL, "Number of awake bodies."},
    {NULL, NULL, NULL, NULL},
};

PyTypeObject PyWorld_Type = {
    PyVarObject_HEAD_INIT(NULL, 0).tp_name = "pybox2d.World",
    .tp_basicsize = sizeof(PyWorldObject),
    .tp_dealloc = (destructor)world_dealloc,
    .tp_flags = Py_TPFLAGS_DEFAULT,
    .tp_doc = "A Box2D physics world.",
    .tp_methods = world_methods,
    .tp_getset = world_getset,
    .tp_new = world_new,
    .tp_free = PyObject_Del,
};

int pybox2d_world_init(PyObject *module) {
    if (PyType_Ready(&PyChain_Type) < 0) {
        return -1;
    }
    if (PyType_Ready(&PyWorld_Type) < 0) {
        return -1;
    }
    if (pybox2d_module_add_object_ref(module, "Chain", (PyObject *)&PyChain_Type) < 0) {
        return -1;
    }
    if (pybox2d_module_add_object_ref(module, "World", (PyObject *)&PyWorld_Type) < 0) {
        return -1;
    }
    return 0;
}
