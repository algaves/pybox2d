#include "pybox2d.h"

static int append_pair(PyObject *list, PyWorldObject *world, b2ShapeId a, b2ShapeId b) {
    PyObject *sa = pybox2d_shape_wrap(world, a);
    PyObject *sb = pybox2d_shape_wrap(world, b);
    if (sa == NULL || sb == NULL) {
        Py_XDECREF(sa);
        Py_XDECREF(sb);
        return -1;
    }
    PyObject *pair = PyTuple_Pack(2, sa, sb);
    Py_DECREF(sa);
    Py_DECREF(sb);
    if (pair == NULL) {
        return -1;
    }
    int rc = PyList_Append(list, pair);
    Py_DECREF(pair);
    return rc;
}

static PyObject *list_or_null(Py_ssize_t n) {
    return PyList_New(n);
}

PyObject *pybox2d_world_contact_events(PyObject *self_obj, PyObject *Py_UNUSED(ignored)) {
    PyWorldObject *world = (PyWorldObject *)self_obj;
    if (pybox2d_world_lock(world) < 0) {
        return NULL;
    }
    b2ContactEvents events = b2World_GetContactEvents(world->id);
    PyObject *begins = PyList_New(0);
    PyObject *ends = PyList_New(0);
    PyObject *hits = list_or_null(events.hitCount);
    if (begins == NULL || ends == NULL || hits == NULL) {
        Py_XDECREF(begins);
        Py_XDECREF(ends);
        Py_XDECREF(hits);
        pybox2d_world_unlock(world);
        return NULL;
    }
    for (int i = 0; i < events.beginCount; i++) {
        if (append_pair(begins, world, events.beginEvents[i].shapeIdA,
                        events.beginEvents[i].shapeIdB) < 0) {
            Py_DECREF(begins);
            Py_DECREF(ends);
            Py_DECREF(hits);
            pybox2d_world_unlock(world);
            return NULL;
        }
    }
    for (int i = 0; i < events.endCount; i++) {
        if (append_pair(ends, world, events.endEvents[i].shapeIdA, events.endEvents[i].shapeIdB) <
            0) {
            Py_DECREF(begins);
            Py_DECREF(ends);
            Py_DECREF(hits);
            pybox2d_world_unlock(world);
            return NULL;
        }
    }
    for (int i = 0; i < events.hitCount; i++) {
        b2ContactHitEvent *ev = &events.hitEvents[i];
        PyObject *sa = pybox2d_shape_wrap(world, ev->shapeIdA);
        PyObject *sb = pybox2d_shape_wrap(world, ev->shapeIdB);
        PyObject *point = pybox2d_vec2_wrap((b2Vec2){(float)ev->point.x, (float)ev->point.y});
        PyObject *normal = pybox2d_vec2_wrap(ev->normal);
        if (sa == NULL || sb == NULL || point == NULL || normal == NULL) {
            Py_XDECREF(sa);
            Py_XDECREF(sb);
            Py_XDECREF(point);
            Py_XDECREF(normal);
            Py_DECREF(begins);
            Py_DECREF(ends);
            Py_DECREF(hits);
            pybox2d_world_unlock(world);
            return NULL;
        }
        PyObject *hit = Py_BuildValue("(OOOOd)", sa, sb, point, normal, (double)ev->approachSpeed);
        Py_DECREF(sa);
        Py_DECREF(sb);
        Py_DECREF(point);
        Py_DECREF(normal);
        if (hit == NULL) {
            Py_DECREF(begins);
            Py_DECREF(ends);
            Py_DECREF(hits);
            pybox2d_world_unlock(world);
            return NULL;
        }
        PyList_SET_ITEM(hits, i, hit);
    }
    pybox2d_world_unlock(world);
    return Py_BuildValue("(NNN)", begins, ends, hits);
}

PyObject *pybox2d_world_sensor_events(PyObject *self_obj, PyObject *Py_UNUSED(ignored)) {
    PyWorldObject *world = (PyWorldObject *)self_obj;
    if (pybox2d_world_lock(world) < 0) {
        return NULL;
    }
    b2SensorEvents events = b2World_GetSensorEvents(world->id);
    PyObject *begins = PyList_New(0);
    PyObject *ends = PyList_New(0);
    if (begins == NULL || ends == NULL) {
        Py_XDECREF(begins);
        Py_XDECREF(ends);
        pybox2d_world_unlock(world);
        return NULL;
    }
    for (int i = 0; i < events.beginCount; i++) {
        PyObject *sensor = pybox2d_shape_wrap(world, events.beginEvents[i].sensorShapeId);
        PyObject *visitor = pybox2d_shape_wrap(world, events.beginEvents[i].visitorShapeId);
        if (sensor == NULL || visitor == NULL) {
            Py_XDECREF(sensor);
            Py_XDECREF(visitor);
            goto fail;
        }
        PyObject *pair = PyTuple_Pack(2, sensor, visitor);
        Py_DECREF(sensor);
        Py_DECREF(visitor);
        if (pair == NULL || PyList_Append(begins, pair) < 0) {
            Py_XDECREF(pair);
            goto fail;
        }
        Py_DECREF(pair);
    }
    for (int i = 0; i < events.endCount; i++) {
        PyObject *sensor = pybox2d_shape_wrap(world, events.endEvents[i].sensorShapeId);
        PyObject *visitor = pybox2d_shape_wrap(world, events.endEvents[i].visitorShapeId);
        if (sensor == NULL || visitor == NULL) {
            Py_XDECREF(sensor);
            Py_XDECREF(visitor);
            goto fail;
        }
        PyObject *pair = PyTuple_Pack(2, sensor, visitor);
        Py_DECREF(sensor);
        Py_DECREF(visitor);
        if (pair == NULL || PyList_Append(ends, pair) < 0) {
            Py_XDECREF(pair);
            goto fail;
        }
        Py_DECREF(pair);
    }
    pybox2d_world_unlock(world);
    return Py_BuildValue("(NN)", begins, ends);
fail:
    Py_DECREF(begins);
    Py_DECREF(ends);
    pybox2d_world_unlock(world);
    return NULL;
}

PyObject *pybox2d_world_body_events(PyObject *self_obj, PyObject *Py_UNUSED(ignored)) {
    PyWorldObject *world = (PyWorldObject *)self_obj;
    if (pybox2d_world_lock(world) < 0) {
        return NULL;
    }
    b2BodyEvents events = b2World_GetBodyEvents(world->id);
    PyObject *list = PyList_New(events.moveCount);
    if (list == NULL) {
        pybox2d_world_unlock(world);
        return NULL;
    }
    for (int i = 0; i < events.moveCount; i++) {
        b2BodyMoveEvent *ev = &events.moveEvents[i];
        PyObject *body = pybox2d_body_wrap(world, ev->bodyId);
        PyObject *pos =
            pybox2d_vec2_wrap((b2Vec2){(float)ev->transform.p.x, (float)ev->transform.p.y});
        if (body == NULL || pos == NULL) {
            Py_XDECREF(body);
            Py_XDECREF(pos);
            Py_DECREF(list);
            pybox2d_world_unlock(world);
            return NULL;
        }
        PyObject *item = Py_BuildValue("(OOdi)", body, pos, (double)b2Rot_GetAngle(ev->transform.q),
                                       ev->fellAsleep ? 1 : 0);
        Py_DECREF(body);
        Py_DECREF(pos);
        if (item == NULL) {
            Py_DECREF(list);
            pybox2d_world_unlock(world);
            return NULL;
        }
        PyList_SET_ITEM(list, i, item);
    }
    pybox2d_world_unlock(world);
    return list;
}

PyObject *pybox2d_world_joint_events(PyObject *self_obj, PyObject *Py_UNUSED(ignored)) {
    PyWorldObject *world = (PyWorldObject *)self_obj;
    if (pybox2d_world_lock(world) < 0) {
        return NULL;
    }
    b2JointEvents events = b2World_GetJointEvents(world->id);
    PyObject *list = PyList_New(events.count);
    if (list == NULL) {
        pybox2d_world_unlock(world);
        return NULL;
    }
    for (int i = 0; i < events.count; i++) {
        PyObject *joint = pybox2d_joint_wrap(world, events.jointEvents[i].jointId);
        if (joint == NULL) {
            Py_DECREF(list);
            pybox2d_world_unlock(world);
            return NULL;
        }
        PyList_SET_ITEM(list, i, joint);
    }
    pybox2d_world_unlock(world);
    return list;
}

PyObject *pybox2d_world_get_snapshot(PyObject *self_obj, PyObject *Py_UNUSED(ignored)) {
    PyWorldObject *world = (PyWorldObject *)self_obj;
    if (pybox2d_world_lock(world) < 0) {
        return NULL;
    }
    int size = b2World_GetSnapshot(world->id, NULL, 0);
    if (size <= 0) {
        pybox2d_world_unlock(world);
        PyErr_SetString(PyBox2D_Error, "failed to query snapshot size");
        return NULL;
    }
    PyObject *bytes = PyBytes_FromStringAndSize(NULL, size);
    if (bytes == NULL) {
        pybox2d_world_unlock(world);
        return NULL;
    }
    int written = b2World_GetSnapshot(world->id, (uint8_t *)PyBytes_AS_STRING(bytes), size);
    pybox2d_world_unlock(world);
    if (written != size) {
        Py_DECREF(bytes);
        PyErr_SetString(PyBox2D_Error, "snapshot size changed while reading");
        return NULL;
    }
    return bytes;
}

PyObject *pybox2d_world_restore_snapshot(PyObject *self_obj, PyObject *arg) {
    PyWorldObject *world = (PyWorldObject *)self_obj;
    if (!PyBytes_Check(arg)) {
        PyErr_SetString(PyExc_TypeError, "snapshot must be bytes");
        return NULL;
    }
    char *data = PyBytes_AS_STRING(arg);
    Py_ssize_t len = PyBytes_GET_SIZE(arg);
    if (len > INT32_MAX) {
        PyErr_SetString(PyExc_ValueError, "snapshot too large");
        return NULL;
    }
    if (pybox2d_world_lock(world) < 0) {
        return NULL;
    }
    bool ok = b2World_RestoreFromSnapshot(world->id, (const uint8_t *)data, (int)len);
    pybox2d_world_unlock(world);
    if (!ok) {
        PyErr_SetString(PyBox2D_Error, "failed to restore snapshot");
        return NULL;
    }
    Py_RETURN_NONE;
}

PyObject *pybox2d_world_explode(PyObject *self_obj, PyObject *arg) {
    PyWorldObject *world = (PyWorldObject *)self_obj;
    b2ExplosionDef def = b2DefaultExplosionDef();
    if (pybox2d_read_uint64(arg, "mask_bits", &def.maskBits) < 0 ||
        pybox2d_read_vec2(arg, "position", (b2Vec2 *)&def.position) < 0 ||
        pybox2d_read_float(arg, "radius", &def.radius) < 0 ||
        pybox2d_read_float(arg, "falloff", &def.falloff) < 0 ||
        pybox2d_read_float(arg, "impulse_per_length", &def.impulsePerLength) < 0) {
        return NULL;
    }
    if (pybox2d_world_lock(world) < 0) {
        return NULL;
    }
    b2World_Explode(world->id, &def);
    pybox2d_world_unlock(world);
    Py_RETURN_NONE;
}

static int dict_set_float(PyObject *dict, const char *key, float value) {
    PyObject *v = PyFloat_FromDouble(value);
    if (v == NULL) {
        return -1;
    }
    int rc = PyDict_SetItemString(dict, key, v);
    Py_DECREF(v);
    return rc;
}

static int dict_set_int(PyObject *dict, const char *key, long long value) {
    PyObject *v = PyLong_FromLongLong(value);
    if (v == NULL) {
        return -1;
    }
    int rc = PyDict_SetItemString(dict, key, v);
    Py_DECREF(v);
    return rc;
}

PyObject *pybox2d_world_profile(PyObject *self_obj, PyObject *Py_UNUSED(ignored)) {
    PyWorldObject *world = (PyWorldObject *)self_obj;
    if (pybox2d_world_lock(world) < 0) {
        return NULL;
    }
    b2Profile p = b2World_GetProfile(world->id);
    pybox2d_world_unlock(world);
    PyObject *d = PyDict_New();
    if (d == NULL) {
        return NULL;
    }
#define PROFILE_ITEM(name)                                                                         \
    if (dict_set_float(d, #name, p.name) < 0) {                                                    \
        Py_DECREF(d);                                                                              \
        return NULL;                                                                               \
    }
    PROFILE_ITEM(step)
    PROFILE_ITEM(pairs)
    PROFILE_ITEM(collide)
    PROFILE_ITEM(solve)
    PROFILE_ITEM(solverSetup)
    PROFILE_ITEM(constraints)
    PROFILE_ITEM(prepareConstraints)
    PROFILE_ITEM(integrateVelocities)
    PROFILE_ITEM(warmStart)
    PROFILE_ITEM(solveImpulses)
    PROFILE_ITEM(integratePositions)
    PROFILE_ITEM(relaxImpulses)
    PROFILE_ITEM(restitution)
    PROFILE_ITEM(storeImpulses)
    PROFILE_ITEM(splitIslands)
    PROFILE_ITEM(transforms)
    PROFILE_ITEM(sensorHits)
    PROFILE_ITEM(jointEvents)
    PROFILE_ITEM(hitEvents)
    PROFILE_ITEM(refit)
    PROFILE_ITEM(bullets)
    PROFILE_ITEM(sleepIslands)
    PROFILE_ITEM(sensors)
#undef PROFILE_ITEM
    return d;
}

PyObject *pybox2d_world_counters(PyObject *self_obj, PyObject *Py_UNUSED(ignored)) {
    PyWorldObject *world = (PyWorldObject *)self_obj;
    if (pybox2d_world_lock(world) < 0) {
        return NULL;
    }
    b2Counters c = b2World_GetCounters(world->id);
    pybox2d_world_unlock(world);
    PyObject *d = PyDict_New();
    if (d == NULL) {
        return NULL;
    }
#define COUNTER_ITEM(name)                                                                         \
    if (dict_set_int(d, #name, (long long)c.name) < 0) {                                           \
        Py_DECREF(d);                                                                              \
        return NULL;                                                                               \
    }
    COUNTER_ITEM(byteCount)
    COUNTER_ITEM(bodyCount)
    COUNTER_ITEM(shapeCount)
    COUNTER_ITEM(contactCount)
    COUNTER_ITEM(jointCount)
    COUNTER_ITEM(islandCount)
    COUNTER_ITEM(staticTreeHeight)
    COUNTER_ITEM(treeHeight)
    COUNTER_ITEM(taskCount)
    COUNTER_ITEM(awakeContactCount)
    COUNTER_ITEM(recycledContactCount)
#undef COUNTER_ITEM
    PyObject *colors = PyList_New(B2_GRAPH_COLOR_COUNT);
    if (colors == NULL) {
        Py_DECREF(d);
        return NULL;
    }
    for (int i = 0; i < B2_GRAPH_COLOR_COUNT; i++) {
        PyList_SET_ITEM(colors, i, PyLong_FromLong(c.colorCounts[i]));
    }
    if (PyDict_SetItemString(d, "colorCounts", colors) < 0) {
        Py_DECREF(colors);
        Py_DECREF(d);
        return NULL;
    }
    Py_DECREF(colors);
    return d;
}

PyObject *pybox2d_world_capacity(PyObject *self_obj, PyObject *Py_UNUSED(ignored)) {
    PyWorldObject *world = (PyWorldObject *)self_obj;
    if (pybox2d_world_lock(world) < 0) {
        return NULL;
    }
    b2Capacity c = b2World_GetMaxCapacity(world->id);
    pybox2d_world_unlock(world);
    return Py_BuildValue("{s:i,s:i,s:i,s:i,s:i,s:i}", "staticShapeCount", c.staticShapeCount,
                         "dynamicShapeCount", c.dynamicShapeCount, "staticBodyCount",
                         c.staticBodyCount, "dynamicBodyCount", c.dynamicBodyCount, "contactCount",
                         c.contactCount, "arenaByteCount", c.arenaByteCount);
}

PyObject *pybox2d_world_get_worker_count(PyObject *self_obj, PyObject *Py_UNUSED(ignored)) {
    PyWorldObject *world = (PyWorldObject *)self_obj;
    if (pybox2d_world_lock(world) < 0) {
        return NULL;
    }
    int count = b2World_GetWorkerCount(world->id);
    pybox2d_world_unlock(world);
    return PyLong_FromLong(count);
}

PyObject *pybox2d_world_set_worker_count(PyObject *self_obj, PyObject *arg) {
    PyWorldObject *world = (PyWorldObject *)self_obj;
    int count;
    if (pybox2d_parse_int_arg(arg, "count", &count) < 0) {
        return NULL;
    }
    if (count < 1 || count > B2_MAX_WORKERS) {
        PyErr_Format(PyExc_ValueError, "worker count must be in [1, %d]", B2_MAX_WORKERS);
        return NULL;
    }
    if (pybox2d_world_lock(world) < 0) {
        return NULL;
    }
    b2World_SetWorkerCount(world->id, count);
    pybox2d_world_unlock(world);
    Py_RETURN_NONE;
}

PyObject *pybox2d_world_cast_mover(PyObject *self_obj, PyObject *args, PyObject *kwds) {
    static char *kwlist[] = {"origin", "mover", "translation", "filter", NULL};
    PyObject *origin_obj;
    PyObject *mover_obj;
    PyObject *translation_obj;
    PyObject *filter_obj = NULL;
    if (!PyArg_ParseTupleAndKeywords(args, kwds, "OOO|O:cast_mover", kwlist, &origin_obj,
                                     &mover_obj, &translation_obj, &filter_obj)) {
        return NULL;
    }
    b2Vec2 origin;
    b2Vec2 translation;
    if (pybox2d_vec2_unpack(origin_obj, &origin) < 0 ||
        pybox2d_vec2_unpack(translation_obj, &translation) < 0) {
        return NULL;
    }
    b2Capsule mover = {{0.0f, -0.5f}, {0.0f, 0.5f}, 0.5f};
    PyObject *c1 = NULL;
    PyObject *c2 = NULL;
    int rc = pybox2d_attr_object(mover_obj, "center1", &c1);
    if (rc < 0) {
        return NULL;
    }
    if (rc > 0) {
        if (pybox2d_vec2_unpack(c1, &mover.center1) < 0) {
            Py_DECREF(c1);
            return NULL;
        }
        Py_DECREF(c1);
    }
    rc = pybox2d_attr_object(mover_obj, "center2", &c2);
    if (rc < 0) {
        return NULL;
    }
    if (rc > 0) {
        if (pybox2d_vec2_unpack(c2, &mover.center2) < 0) {
            Py_DECREF(c2);
            return NULL;
        }
        Py_DECREF(c2);
    }
    if (pybox2d_attr_float(mover_obj, "radius", &mover.radius, NULL) < 0) {
        return NULL;
    }
    if (!(mover.radius > 0.0f)) {
        PyErr_SetString(PyExc_ValueError, "mover radius must be positive");
        return NULL;
    }
    b2QueryFilter filter = b2DefaultQueryFilter();
    if (filter_obj != NULL) {
        if (pybox2d_read_uint64(filter_obj, "category_bits", &filter.categoryBits) < 0 ||
            pybox2d_read_uint64(filter_obj, "mask_bits", &filter.maskBits) < 0) {
            return NULL;
        }
    }
    PyWorldObject *world = (PyWorldObject *)self_obj;
    if (pybox2d_world_lock(world) < 0) {
        return NULL;
    }
    float fraction =
        b2World_CastMover(world->id, (b2Pos){origin.x, origin.y}, &mover, translation, filter);
    pybox2d_world_unlock(world);
    return PyFloat_FromDouble(fraction);
}

PyObject *pybox2d_world_from_snapshot(PyObject *module, PyObject *args, PyObject *kwds) {
    (void)module;
    static char *kwlist[] = {"snapshot", "worker_count", NULL};
    PyObject *data_obj;
    int worker_count = 0;
    if (!PyArg_ParseTupleAndKeywords(args, kwds, "O|i:world_from_snapshot", kwlist, &data_obj,
                                     &worker_count)) {
        return NULL;
    }
    if (!PyBytes_Check(data_obj)) {
        PyErr_SetString(PyExc_TypeError, "snapshot must be bytes");
        return NULL;
    }
    Py_ssize_t len = PyBytes_GET_SIZE(data_obj);
    if (len > INT32_MAX) {
        PyErr_SetString(PyExc_ValueError, "snapshot too large");
        return NULL;
    }
    PyWorldObject *self = PyObject_New(PyWorldObject, &PyWorld_Type);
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
    self->id = b2CreateWorldFromSnapshot((const uint8_t *)PyBytes_AS_STRING(data_obj), (int)len,
                                         worker_count);
    if (!b2World_IsValid(self->id)) {
        PyThread_free_lock(self->lock);
        self->lock = NULL;
        Py_DECREF(self);
        PyErr_SetString(PyBox2D_Error, "failed to create world from snapshot");
        return NULL;
    }
    return (PyObject *)self;
}
