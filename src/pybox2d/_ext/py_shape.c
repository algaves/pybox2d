#include "py_compat.h"
#include "pybox2d.h"

static void shape_dealloc(PyShapeObject *self) {
    Py_XDECREF(self->world);
    Py_TYPE(self)->tp_free((PyObject *)self);
}

static PyObject *shape_repr(PyShapeObject *self) {
    return PyUnicode_FromFormat("<pybox2d.Shape at %p>", (void *)self);
}

static PyObject *shape_get_world(PyShapeObject *self, void *closure) {
    (void)closure;
    Py_INCREF(self->world);
    return self->world;
}

static PyObject *shape_get_body(PyShapeObject *self, void *closure) {
    (void)closure;
    PyWorldObject *world = (PyWorldObject *)self->world;
    if (pybox2d_shape_lock(self) < 0) {
        return NULL;
    }
    b2BodyId body_id = b2Shape_GetBody(self->id);
    PyObject *body = pybox2d_body_wrap(world, body_id);
    pybox2d_world_unlock(world);
    return body;
}

static PyObject *shape_get_type(PyShapeObject *self, void *closure) {
    (void)closure;
    if (pybox2d_shape_lock(self) < 0) {
        return NULL;
    }
    int type = (int)b2Shape_GetType(self->id);
    pybox2d_world_unlock((PyWorldObject *)self->world);
    return PyLong_FromLong(type);
}

static PyObject *shape_get_is_sensor(PyShapeObject *self, void *closure) {
    (void)closure;
    if (pybox2d_shape_lock(self) < 0) {
        return NULL;
    }
    int value = b2Shape_IsSensor(self->id);
    pybox2d_world_unlock((PyWorldObject *)self->world);
    return PyBool_FromLong(value);
}

#define SHAPE_GETSET_FLOAT(name, getter, setter)                                                   \
    static PyObject *shape_get_##name(PyShapeObject *self, void *closure) {                        \
        (void)closure;                                                                             \
        if (pybox2d_shape_lock(self) < 0) {                                                        \
            return NULL;                                                                           \
        }                                                                                          \
        float value = getter(self->id);                                                            \
        pybox2d_world_unlock((PyWorldObject *)self->world);                                        \
        return PyFloat_FromDouble(value);                                                          \
    }                                                                                              \
    static int shape_set_##name(PyShapeObject *self, PyObject *value, void *closure) {             \
        (void)closure;                                                                             \
        if (value == NULL) {                                                                       \
            PyErr_SetString(PyExc_AttributeError, "cannot delete attribute");                      \
            return -1;                                                                             \
        }                                                                                          \
        float v;                                                                                   \
        if (pybox2d_parse_float_arg(value, #name, &v) < 0) {                                       \
            return -1;                                                                             \
        }                                                                                          \
        if (pybox2d_shape_lock(self) < 0) {                                                        \
            return -1;                                                                             \
        }                                                                                          \
        setter(self->id, v);                                                                       \
        pybox2d_world_unlock((PyWorldObject *)self->world);                                        \
        return 0;                                                                                  \
    }

SHAPE_GETSET_FLOAT(friction, b2Shape_GetFriction, b2Shape_SetFriction)
SHAPE_GETSET_FLOAT(restitution, b2Shape_GetRestitution, b2Shape_SetRestitution)

static PyObject *shape_get_density(PyShapeObject *self, void *closure) {
    (void)closure;
    if (pybox2d_shape_lock(self) < 0) {
        return NULL;
    }
    float value = b2Shape_GetDensity(self->id);
    pybox2d_world_unlock((PyWorldObject *)self->world);
    return PyFloat_FromDouble(value);
}

static int shape_set_density(PyShapeObject *self, PyObject *value, void *closure) {
    (void)closure;
    if (value == NULL) {
        PyErr_SetString(PyExc_AttributeError, "cannot delete attribute");
        return -1;
    }
    float density;
    if (pybox2d_parse_float_arg(value, "density", &density) < 0) {
        return -1;
    }
    if (pybox2d_shape_lock(self) < 0) {
        return -1;
    }
    b2Shape_SetDensity(self->id, density, true);
    pybox2d_world_unlock((PyWorldObject *)self->world);
    return 0;
}

#define SHAPE_GETSET_FLAG(name, getter, setter)                                                    \
    static PyObject *shape_get_##name(PyShapeObject *self, void *closure) {                        \
        (void)closure;                                                                             \
        if (pybox2d_shape_lock(self) < 0) {                                                        \
            return NULL;                                                                           \
        }                                                                                          \
        int value = getter(self->id);                                                              \
        pybox2d_world_unlock((PyWorldObject *)self->world);                                        \
        return PyBool_FromLong(value);                                                             \
    }                                                                                              \
    static int shape_set_##name(PyShapeObject *self, PyObject *value, void *closure) {             \
        (void)closure;                                                                             \
        if (value == NULL) {                                                                       \
            PyErr_SetString(PyExc_AttributeError, "cannot delete attribute");                      \
            return -1;                                                                             \
        }                                                                                          \
        int flag;                                                                                  \
        if (pybox2d_parse_bool_arg(value, #name, &flag) < 0) {                                     \
            return -1;                                                                             \
        }                                                                                          \
        if (pybox2d_shape_lock(self) < 0) {                                                        \
            return -1;                                                                             \
        }                                                                                          \
        setter(self->id, flag != 0);                                                               \
        pybox2d_world_unlock((PyWorldObject *)self->world);                                        \
        return 0;                                                                                  \
    }

SHAPE_GETSET_FLAG(sensor_events_enabled, b2Shape_AreSensorEventsEnabled, b2Shape_EnableSensorEvents)
SHAPE_GETSET_FLAG(contact_events_enabled, b2Shape_AreContactEventsEnabled,
                  b2Shape_EnableContactEvents)
SHAPE_GETSET_FLAG(pre_solve_events_enabled, b2Shape_ArePreSolveEventsEnabled,
                  b2Shape_EnablePreSolveEvents)
SHAPE_GETSET_FLAG(hit_events_enabled, b2Shape_AreHitEventsEnabled, b2Shape_EnableHitEvents)

static PyObject *shape_get_user_material(PyShapeObject *self, void *closure) {
    (void)closure;
    if (pybox2d_shape_lock(self) < 0) {
        return NULL;
    }
    uint64_t value = b2Shape_GetUserMaterial(self->id);
    pybox2d_world_unlock((PyWorldObject *)self->world);
    return PyLong_FromUnsignedLongLong(value);
}

static int shape_set_user_material(PyShapeObject *self, PyObject *value, void *closure) {
    (void)closure;
    if (value == NULL) {
        PyErr_SetString(PyExc_AttributeError, "cannot delete attribute");
        return -1;
    }
    unsigned long long material = PyLong_AsUnsignedLongLong(value);
    if (material == (unsigned long long)-1 && PyErr_Occurred()) {
        return -1;
    }
    if (pybox2d_shape_lock(self) < 0) {
        return -1;
    }
    b2Shape_SetUserMaterial(self->id, (uint64_t)material);
    pybox2d_world_unlock((PyWorldObject *)self->world);
    return 0;
}

static PyObject *shape_test_point(PyShapeObject *self, PyObject *arg) {
    b2Vec2 point;
    if (pybox2d_vec2_unpack(arg, &point) < 0) {
        return NULL;
    }
    if (pybox2d_shape_lock(self) < 0) {
        return NULL;
    }
    int result = b2Shape_TestPoint(self->id, (b2Pos){point.x, point.y});
    pybox2d_world_unlock((PyWorldObject *)self->world);
    return PyBool_FromLong(result);
}

static PyObject *shape_get_bounds(PyShapeObject *self, PyObject *Py_UNUSED(ignored)) {
    if (pybox2d_shape_lock(self) < 0) {
        return NULL;
    }
    b2AABB aabb = b2Shape_GetBounds(self->id);
    pybox2d_world_unlock((PyWorldObject *)self->world);
    return pybox2d_make_aabb(aabb);
}

static PyObject *shape_get_circle(PyShapeObject *self, PyObject *Py_UNUSED(ignored)) {
    if (pybox2d_shape_lock(self) < 0) {
        return NULL;
    }
    if (b2Shape_GetType(self->id) != b2_circleShape) {
        pybox2d_world_unlock((PyWorldObject *)self->world);
        PyErr_SetString(PyExc_TypeError, "shape is not a circle");
        return NULL;
    }
    b2Circle circle = b2Shape_GetCircle(self->id);
    pybox2d_world_unlock((PyWorldObject *)self->world);
    PyObject *center = pybox2d_vec2_wrap(circle.center);
    if (center == NULL) {
        return NULL;
    }
    PyObject *result = Py_BuildValue("(Od)", center, (double)circle.radius);
    Py_DECREF(center);
    return result;
}

static PyObject *shape_get_capsule(PyShapeObject *self, PyObject *Py_UNUSED(ignored)) {
    if (pybox2d_shape_lock(self) < 0) {
        return NULL;
    }
    if (b2Shape_GetType(self->id) != b2_capsuleShape) {
        pybox2d_world_unlock((PyWorldObject *)self->world);
        PyErr_SetString(PyExc_TypeError, "shape is not a capsule");
        return NULL;
    }
    b2Capsule capsule = b2Shape_GetCapsule(self->id);
    pybox2d_world_unlock((PyWorldObject *)self->world);
    PyObject *c1 = pybox2d_vec2_wrap(capsule.center1);
    PyObject *c2 = pybox2d_vec2_wrap(capsule.center2);
    if (c1 == NULL || c2 == NULL) {
        Py_XDECREF(c1);
        Py_XDECREF(c2);
        return NULL;
    }
    PyObject *result = Py_BuildValue("(OOd)", c1, c2, (double)capsule.radius);
    Py_DECREF(c1);
    Py_DECREF(c2);
    return result;
}

static PyObject *shape_get_segment(PyShapeObject *self, PyObject *Py_UNUSED(ignored)) {
    if (pybox2d_shape_lock(self) < 0) {
        return NULL;
    }
    b2ShapeType type = b2Shape_GetType(self->id);
    if (type != b2_segmentShape && type != b2_chainSegmentShape) {
        pybox2d_world_unlock((PyWorldObject *)self->world);
        PyErr_SetString(PyExc_TypeError, "shape is not a segment");
        return NULL;
    }
    b2Segment segment = b2Shape_GetSegment(self->id);
    pybox2d_world_unlock((PyWorldObject *)self->world);
    PyObject *p1 = pybox2d_vec2_wrap(segment.point1);
    PyObject *p2 = pybox2d_vec2_wrap(segment.point2);
    if (p1 == NULL || p2 == NULL) {
        Py_XDECREF(p1);
        Py_XDECREF(p2);
        return NULL;
    }
    PyObject *result = PyTuple_Pack(2, p1, p2);
    Py_DECREF(p1);
    Py_DECREF(p2);
    return result;
}

static PyObject *shape_get_polygon(PyShapeObject *self, PyObject *Py_UNUSED(ignored)) {
    if (pybox2d_shape_lock(self) < 0) {
        return NULL;
    }
    if (b2Shape_GetType(self->id) != b2_polygonShape) {
        pybox2d_world_unlock((PyWorldObject *)self->world);
        PyErr_SetString(PyExc_TypeError, "shape is not a polygon");
        return NULL;
    }
    b2Polygon polygon = b2Shape_GetPolygon(self->id);
    pybox2d_world_unlock((PyWorldObject *)self->world);
    return pybox2d_polygon_wrap(&polygon);
}

static PyObject *shape_destroy(PyShapeObject *self, PyObject *args, PyObject *kwds) {
    static char *kwlist[] = {"update_body_mass", NULL};
    int update_mass = 1;
    if (!PyArg_ParseTupleAndKeywords(args, kwds, "|p:destroy", kwlist, &update_mass)) {
        return NULL;
    }
    if (pybox2d_shape_lock(self) < 0) {
        return NULL;
    }
    b2DestroyShape(self->id, update_mass != 0);
    pybox2d_world_unlock((PyWorldObject *)self->world);
    Py_RETURN_NONE;
}

static PyObject *shape_is_valid(PyShapeObject *self, PyObject *Py_UNUSED(ignored)) {
    PyWorldObject *world = (PyWorldObject *)self->world;
    if (pybox2d_world_lock(world) < 0) {
        return NULL;
    }
    int valid = b2Shape_IsValid(self->id);
    pybox2d_world_unlock(world);
    return PyBool_FromLong(valid);
}

static PyObject *shape_apply_wind(PyShapeObject *self, PyObject *args, PyObject *kwds) {
    static char *kwlist[] = {"wind", "drag", "lift", "wake", NULL};
    PyObject *wind_obj;
    double drag = 1.0;
    double lift = 0.0;
    int wake = 1;
    if (!PyArg_ParseTupleAndKeywords(args, kwds, "O|ddp:apply_wind", kwlist, &wind_obj, &drag,
                                     &lift, &wake)) {
        return NULL;
    }
    b2Vec2 wind;
    if (pybox2d_vec2_unpack(wind_obj, &wind) < 0) {
        return NULL;
    }
    if (pybox2d_shape_lock(self) < 0) {
        return NULL;
    }
    b2Shape_ApplyWind(self->id, wind, (float)drag, (float)lift, wake != 0);
    pybox2d_world_unlock((PyWorldObject *)self->world);
    Py_RETURN_NONE;
}

static PyObject *shape_get_surface_material(PyShapeObject *self, void *closure) {
    (void)closure;
    if (pybox2d_shape_lock(self) < 0) {
        return NULL;
    }
    b2SurfaceMaterial mat = b2Shape_GetSurfaceMaterial(self->id);
    pybox2d_world_unlock((PyWorldObject *)self->world);
    return pybox2d_surface_material_to_py(&mat);
}

static int shape_set_surface_material(PyShapeObject *self, PyObject *value, void *closure) {
    (void)closure;
    if (value == NULL) {
        PyErr_SetString(PyExc_AttributeError, "cannot delete attribute");
        return -1;
    }
    b2SurfaceMaterial mat;
    if (pybox2d_read_surface_material(value, &mat) < 0) {
        return -1;
    }
    if (pybox2d_shape_lock(self) < 0) {
        return -1;
    }
    b2Shape_SetSurfaceMaterial(self->id, &mat);
    pybox2d_world_unlock((PyWorldObject *)self->world);
    return 0;
}

static PyObject *shape_get_filter(PyShapeObject *self, void *closure) {
    (void)closure;
    if (pybox2d_shape_lock(self) < 0) {
        return NULL;
    }
    b2Filter filter = b2Shape_GetFilter(self->id);
    pybox2d_world_unlock((PyWorldObject *)self->world);
    return pybox2d_filter_to_py(&filter);
}

static int shape_set_filter(PyShapeObject *self, PyObject *value, void *closure) {
    (void)closure;
    if (value == NULL) {
        PyErr_SetString(PyExc_AttributeError, "cannot delete attribute");
        return -1;
    }
    b2Filter filter = b2DefaultFilter();
    if (pybox2d_read_filter(value, &filter) < 0) {
        return -1;
    }
    if (pybox2d_shape_lock(self) < 0) {
        return -1;
    }
    b2Shape_SetFilter(self->id, filter);
    pybox2d_world_unlock((PyWorldObject *)self->world);
    return 0;
}

static PyObject *shape_get_parent_chain(PyShapeObject *self, void *closure) {
    (void)closure;
    PyWorldObject *world = (PyWorldObject *)self->world;
    if (pybox2d_shape_lock(self) < 0) {
        return NULL;
    }
    b2ChainId chain = b2Shape_GetParentChain(self->id);
    if (!b2Chain_IsValid(chain)) {
        pybox2d_world_unlock(world);
        Py_RETURN_NONE;
    }
    PyObject *result = pybox2d_chain_wrap(world, chain);
    pybox2d_world_unlock(world);
    return result;
}

static PyObject *shape_compute_mass_data(PyShapeObject *self, PyObject *Py_UNUSED(ignored)) {
    if (pybox2d_shape_lock(self) < 0) {
        return NULL;
    }
    b2MassData data = b2Shape_ComputeMassData(self->id);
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

static PyObject *shape_get_closest_point(PyShapeObject *self, PyObject *arg) {
    b2Vec2 target;
    if (pybox2d_vec2_unpack(arg, &target) < 0) {
        return NULL;
    }
    if (pybox2d_shape_lock(self) < 0) {
        return NULL;
    }
    b2Pos p = b2Shape_GetClosestPoint(self->id, (b2Pos){target.x, target.y});
    pybox2d_world_unlock((PyWorldObject *)self->world);
    return pybox2d_vec2_wrap((b2Vec2){(float)p.x, (float)p.y});
}

static PyObject *shape_sensor_data(PyShapeObject *self, PyObject *Py_UNUSED(ignored)) {
    PyWorldObject *world = (PyWorldObject *)self->world;
    if (pybox2d_shape_lock(self) < 0) {
        return NULL;
    }
    int capacity = b2Shape_GetSensorCapacity(self->id);
    b2ShapeId *ids = NULL;
    if (capacity > 0) {
        ids = PyMem_Malloc((size_t)capacity * sizeof(b2ShapeId));
        if (ids == NULL) {
            pybox2d_world_unlock(world);
            PyErr_NoMemory();
            return NULL;
        }
        int count = b2Shape_GetSensorData(self->id, ids, capacity);
        if (count < 0) {
            count = 0;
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
    pybox2d_world_unlock(world);
    return PyTuple_New(0);
}

static PyObject *shape_set_density_method(PyShapeObject *self, PyObject *args, PyObject *kwds) {
    static char *kwlist[] = {"density", "update_body_mass", NULL};
    double density;
    int update_mass = 1;
    if (!PyArg_ParseTupleAndKeywords(args, kwds, "d|p:set_density", kwlist, &density,
                                     &update_mass)) {
        return NULL;
    }
    if (pybox2d_shape_lock(self) < 0) {
        return NULL;
    }
    b2Shape_SetDensity(self->id, (float)density, update_mass != 0);
    pybox2d_world_unlock((PyWorldObject *)self->world);
    Py_RETURN_NONE;
}

static PyObject *shape_get_contact_capacity(PyShapeObject *self, void *closure) {
    (void)closure;
    if (pybox2d_shape_lock(self) < 0) {
        return NULL;
    }
    int capacity = b2Shape_GetContactCapacity(self->id);
    pybox2d_world_unlock((PyWorldObject *)self->world);
    return PyLong_FromLong(capacity);
}

static PyMethodDef shape_methods[] = {
    {"test_point", (PyCFunction)shape_test_point, METH_O, "Test whether a world point is inside."},
    {"get_bounds", (PyCFunction)shape_get_bounds, METH_NOARGS, "Return the world AABB."},
    {"get_circle", (PyCFunction)shape_get_circle, METH_NOARGS,
     "Return (center, radius) for a circle shape."},
    {"get_capsule", (PyCFunction)shape_get_capsule, METH_NOARGS,
     "Return (center1, center2, radius) for a capsule shape."},
    {"get_segment", (PyCFunction)shape_get_segment, METH_NOARGS,
     "Return (point1, point2) for a segment shape."},
    {"get_polygon", (PyCFunction)shape_get_polygon, METH_NOARGS,
     "Return a Polygon for a polygon shape."},
    {"destroy", (PyCFunction)shape_destroy, METH_VARARGS | METH_KEYWORDS,
     "destroy(update_body_mass=True) -> None"},
    {"is_valid", (PyCFunction)shape_is_valid, METH_NOARGS, "Return whether the handle is valid."},
    {"apply_wind", (PyCFunction)shape_apply_wind, METH_VARARGS | METH_KEYWORDS,
     "apply_wind(wind, drag=1.0, lift=0.0, wake=True) -> None"},
    {"compute_mass_data", (PyCFunction)shape_compute_mass_data, METH_NOARGS,
     "Compute shape mass properties as (mass, center, inertia)."},
    {"get_closest_point", (PyCFunction)shape_get_closest_point, METH_O,
     "Closest point on the shape to a target point."},
    {"sensor_data", (PyCFunction)shape_sensor_data, METH_NOARGS,
     "Return shapes currently overlapping this sensor."},
    {"set_density", (PyCFunction)shape_set_density_method, METH_VARARGS | METH_KEYWORDS,
     "set_density(density, update_body_mass=True) -> None"},
    {NULL, NULL, 0, NULL},
};

static PyGetSetDef shape_getset[] = {
    {"world", (getter)shape_get_world, NULL, "Owning World."},
    {"body", (getter)shape_get_body, NULL, "Owning Body."},
    {"type", (getter)shape_get_type, NULL, "Shape type."},
    {"is_sensor", (getter)shape_get_is_sensor, NULL, "Whether the shape is a sensor."},
    {"density", (getter)shape_get_density, (setter)shape_set_density, "Area density."},
    {"friction", (getter)shape_get_friction, (setter)shape_set_friction, "Friction coefficient."},
    {"restitution", (getter)shape_get_restitution, (setter)shape_set_restitution,
     "Restitution coefficient."},
    {"user_material", (getter)shape_get_user_material, (setter)shape_set_user_material,
     "User material identifier."},
    {"sensor_events_enabled", (getter)shape_get_sensor_events_enabled,
     (setter)shape_set_sensor_events_enabled, "Enable sensor events."},
    {"contact_events_enabled", (getter)shape_get_contact_events_enabled,
     (setter)shape_set_contact_events_enabled, "Enable contact events."},
    {"pre_solve_events_enabled", (getter)shape_get_pre_solve_events_enabled,
     (setter)shape_set_pre_solve_events_enabled, "Enable pre-solve events."},
    {"hit_events_enabled", (getter)shape_get_hit_events_enabled,
     (setter)shape_set_hit_events_enabled, "Enable hit events."},
    {"surface_material", (getter)shape_get_surface_material, (setter)shape_set_surface_material,
     "Surface material."},
    {"filter", (getter)shape_get_filter, (setter)shape_set_filter, "Collision filter."},
    {"parent_chain", (getter)shape_get_parent_chain, NULL, "Owning chain, if any."},
    {"contact_capacity", (getter)shape_get_contact_capacity, NULL, "Contact data capacity."},
    {NULL, NULL, NULL, NULL},
};

PyTypeObject PyShape_Type = {
    PyVarObject_HEAD_INIT(NULL, 0).tp_name = "pybox2d.Shape",
    .tp_basicsize = sizeof(PyShapeObject),
    .tp_dealloc = (destructor)shape_dealloc,
    .tp_repr = (reprfunc)shape_repr,
    .tp_flags = Py_TPFLAGS_DEFAULT,
    .tp_doc = "A Box2D shape attached to a body.",
    .tp_methods = shape_methods,
    .tp_getset = shape_getset,
    .tp_free = PyObject_Del,
};

int pybox2d_shape_init(PyObject *module) {
    if (PyType_Ready(&PyShape_Type) < 0) {
        return -1;
    }
    if (pybox2d_module_add_object_ref(module, "Shape", (PyObject *)&PyShape_Type) < 0) {
        return -1;
    }
    return 0;
}
