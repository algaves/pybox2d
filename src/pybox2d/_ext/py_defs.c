#include "pybox2d.h"

#include <float.h>
#include <string.h>

static int read_bool_if_present(PyObject *obj, const char *name, bool *out) {
    int found = 0;
    int value = 0;
    if (pybox2d_attr_bool(obj, name, &value, &found) < 0) {
        return -1;
    }
    if (found) {
        *out = value != 0;
    }
    return 0;
}

static int read_float_if_present(PyObject *obj, const char *name, float *out) {
    int found = 0;
    float value = 0.0f;
    if (pybox2d_attr_float(obj, name, &value, &found) < 0) {
        return -1;
    }
    if (found) {
        *out = value;
    }
    return 0;
}

static int read_uint64_if_present(PyObject *obj, const char *name, uint64_t *out) {
    int found = 0;
    uint64_t value = 0;
    if (pybox2d_attr_uint64(obj, name, &value, &found) < 0) {
        return -1;
    }
    if (found) {
        *out = value;
    }
    return 0;
}

static int read_int_if_present(PyObject *obj, const char *name, int *out) {
    int found = 0;
    int value = 0;
    if (pybox2d_attr_int(obj, name, &value, &found) < 0) {
        return -1;
    }
    if (found) {
        *out = value;
    }
    return 0;
}

static int read_vec2_if_present(PyObject *obj, const char *name, b2Vec2 *out) {
    int found = 0;
    b2Vec2 value = {0.0f, 0.0f};
    if (pybox2d_attr_vec2(obj, name, &value, &found) < 0) {
        return -1;
    }
    if (found) {
        *out = value;
    }
    return 0;
}

static int read_frame_if_present(PyObject *obj, const char *name, b2Transform *out) {
    int found = 0;
    b2Transform value = {0};
    if (pybox2d_attr_frame(obj, name, &value, &found) < 0) {
        return -1;
    }
    if (found) {
        *out = value;
    }
    return 0;
}

int pybox2d_read_body_def(PyObject *defn, b2BodyDef *out) {
    *out = b2DefaultBodyDef();
    if (defn == NULL || defn == Py_None) {
        return 0;
    }
    if (!PyObject_HasAttrString(defn, "type")) {
        PyErr_SetString(PyExc_TypeError, "expected a BodyDef-compatible object");
        return -1;
    }
    int type = 0;
    if (pybox2d_attr_int(defn, "type", &type, NULL) < 0) {
        return -1;
    }
    out->type = (b2BodyType)type;
    if (read_vec2_if_present(defn, "position", (b2Vec2 *)&out->position) < 0) {
        return -1;
    }
    int found = 0;
    float angle = 0.0f;
    if (pybox2d_attr_float(defn, "angle", &angle, &found) < 0) {
        return -1;
    }
    if (found) {
        out->rotation = b2MakeRot(angle);
    }
    if (read_vec2_if_present(defn, "linear_velocity", &out->linearVelocity) < 0 ||
        read_float_if_present(defn, "angular_velocity", &out->angularVelocity) < 0 ||
        read_float_if_present(defn, "linear_damping", &out->linearDamping) < 0 ||
        read_float_if_present(defn, "angular_damping", &out->angularDamping) < 0 ||
        read_float_if_present(defn, "gravity_scale", &out->gravityScale) < 0 ||
        read_float_if_present(defn, "sleep_threshold", &out->sleepThreshold) < 0 ||
        read_float_if_present(defn, "safety_factor", &out->safetyFactor) < 0) {
        return -1;
    }
    const char *name = NULL;
    if (pybox2d_attr_string(defn, "name", &name, &found) < 0) {
        return -1;
    }
    if (found && name != NULL) {
        out->name = name;
    }
    if (read_bool_if_present(defn, "enable_sleep", &out->enableSleep) < 0 ||
        read_bool_if_present(defn, "is_awake", &out->isAwake) < 0 ||
        read_bool_if_present(defn, "is_bullet", &out->isBullet) < 0 ||
        read_bool_if_present(defn, "is_enabled", &out->isEnabled) < 0 ||
        read_bool_if_present(defn, "allow_fast_rotation", &out->allowFastRotation) < 0 ||
        read_bool_if_present(defn, "enable_contact_recycling", &out->enableContactRecycling) < 0) {
        return -1;
    }
    PyObject *locks = NULL;
    int rc = pybox2d_attr_object(defn, "motion_locks", &locks);
    if (rc < 0) {
        return -1;
    }
    if (rc > 0 && locks != Py_None) {
        if (read_bool_if_present(locks, "linear_x", &out->motionLocks.linearX) < 0 ||
            read_bool_if_present(locks, "linear_y", &out->motionLocks.linearY) < 0 ||
            read_bool_if_present(locks, "angular_z", &out->motionLocks.angularZ) < 0) {
            Py_DECREF(locks);
            return -1;
        }
    }
    Py_XDECREF(locks);
    return 0;
}

static int read_surface_material(PyObject *material, b2SurfaceMaterial *out) {
    if (material == NULL || material == Py_None) {
        return 0;
    }
    if (read_float_if_present(material, "friction", &out->friction) < 0 ||
        read_float_if_present(material, "restitution", &out->restitution) < 0 ||
        read_float_if_present(material, "rolling_resistance", &out->rollingResistance) < 0 ||
        read_float_if_present(material, "tangent_speed", &out->tangentSpeed) < 0 ||
        read_uint64_if_present(material, "user_material_id", &out->userMaterialId) < 0) {
        return -1;
    }
    int found = 0;
    uint64_t color = 0;
    if (pybox2d_attr_uint64(material, "custom_color", &color, &found) < 0) {
        return -1;
    }
    if (found) {
        out->customColor = (uint32_t)color;
    }
    return 0;
}

int pybox2d_read_filter(PyObject *filter, b2Filter *out) {
    if (filter == NULL || filter == Py_None) {
        return 0;
    }
    return read_uint64_if_present(filter, "category_bits", &out->categoryBits) < 0 ||
                   read_uint64_if_present(filter, "mask_bits", &out->maskBits) < 0 ||
                   read_int_if_present(filter, "group_index", &out->groupIndex) < 0
               ? -1
               : 0;
}

int pybox2d_read_shape_def(PyObject *defn, b2ShapeDef *out) {
    *out = b2DefaultShapeDef();
    if (defn == NULL || defn == Py_None) {
        return 0;
    }
    if (!PyObject_HasAttrString(defn, "density")) {
        PyErr_SetString(PyExc_TypeError, "expected a ShapeDef-compatible object");
        return -1;
    }
    PyObject *material = NULL;
    int rc = pybox2d_attr_object(defn, "material", &material);
    if (rc < 0) {
        return -1;
    }
    if (rc > 0) {
        int err = read_surface_material(material, &out->material);
        Py_DECREF(material);
        if (err < 0) {
            return -1;
        }
    }
    if (read_float_if_present(defn, "density", &out->density) < 0) {
        return -1;
    }
    PyObject *filter = NULL;
    rc = pybox2d_attr_object(defn, "filter", &filter);
    if (rc < 0) {
        return -1;
    }
    if (rc > 0) {
        int err = pybox2d_read_filter(filter, &out->filter);
        Py_DECREF(filter);
        if (err < 0) {
            return -1;
        }
    }
    if (read_bool_if_present(defn, "enable_custom_filtering", &out->enableCustomFiltering) < 0 ||
        read_bool_if_present(defn, "is_sensor", &out->isSensor) < 0 ||
        read_bool_if_present(defn, "enable_sensor_events", &out->enableSensorEvents) < 0 ||
        read_bool_if_present(defn, "enable_contact_events", &out->enableContactEvents) < 0 ||
        read_bool_if_present(defn, "enable_hit_events", &out->enableHitEvents) < 0 ||
        read_bool_if_present(defn, "enable_pre_solve_events", &out->enablePreSolveEvents) < 0 ||
        read_bool_if_present(defn, "invoke_contact_creation", &out->invokeContactCreation) < 0 ||
        read_bool_if_present(defn, "update_body_mass", &out->updateBodyMass) < 0) {
        return -1;
    }
    return 0;
}

int pybox2d_read_surface_material(PyObject *material, b2SurfaceMaterial *out) {
    *out = b2DefaultSurfaceMaterial();
    return read_surface_material(material, out);
}

int pybox2d_read_joint_base(PyObject *defn, PyWorldObject *world, b2JointDef *out) {
    memset(out, 0, sizeof(*out));
    out->localFrameA.q = b2Rot_identity;
    out->localFrameB.q = b2Rot_identity;
    out->forceThreshold = FLT_MAX;
    out->torqueThreshold = FLT_MAX;
    out->constraintHertz = 60.0f;
    out->constraintDampingRatio = 2.0f;
    out->drawScale = b2GetLengthUnitsPerMeter();

    if (defn == NULL || defn == Py_None) {
        PyErr_SetString(PyExc_TypeError, "a joint definition is required");
        return -1;
    }
    PyObject *body_a = NULL;
    PyObject *body_b = NULL;
    int rc = pybox2d_attr_object(defn, "body_a", &body_a);
    if (rc <= 0) {
        if (rc == 0) {
            PyErr_SetString(PyExc_AttributeError, "joint definition is missing body_a");
        }
        return -1;
    }
    rc = pybox2d_attr_object(defn, "body_b", &body_b);
    if (rc <= 0) {
        if (rc == 0) {
            PyErr_SetString(PyExc_AttributeError, "joint definition is missing body_b");
        }
        Py_DECREF(body_a);
        return -1;
    }
    PyBodyObject *ba = pybox2d_body_from_object(body_a);
    PyBodyObject *bb = pybox2d_body_from_object(body_b);
    Py_DECREF(body_a);
    Py_DECREF(body_b);
    if (ba == NULL || bb == NULL) {
        return -1;
    }
    if (ba->world != (PyObject *)world || bb->world != (PyObject *)world) {
        PyErr_SetString(PyExc_ValueError, "joint bodies must belong to the same world");
        return -1;
    }
    if (B2_ID_EQUALS(ba->id, bb->id)) {
        PyErr_SetString(PyExc_ValueError, "joint must connect two distinct bodies");
        return -1;
    }
    out->bodyIdA = ba->id;
    out->bodyIdB = bb->id;

    if (read_frame_if_present(defn, "local_frame_a", &out->localFrameA) < 0 ||
        read_frame_if_present(defn, "local_frame_b", &out->localFrameB) < 0 ||
        read_float_if_present(defn, "force_threshold", &out->forceThreshold) < 0 ||
        read_float_if_present(defn, "torque_threshold", &out->torqueThreshold) < 0 ||
        read_float_if_present(defn, "constraint_hertz", &out->constraintHertz) < 0 ||
        read_float_if_present(defn, "constraint_damping_ratio", &out->constraintDampingRatio) < 0 ||
        read_float_if_present(defn, "draw_scale", &out->drawScale) < 0 ||
        read_bool_if_present(defn, "collide_connected", &out->collideConnected) < 0) {
        return -1;
    }
    return 0;
}

/* Helpers exposed for world/chain readers. */
int pybox2d_read_bool(PyObject *obj, const char *name, bool *out) {
    return read_bool_if_present(obj, name, out);
}

int pybox2d_read_float(PyObject *obj, const char *name, float *out) {
    return read_float_if_present(obj, name, out);
}

int pybox2d_read_int(PyObject *obj, const char *name, int *out) {
    return read_int_if_present(obj, name, out);
}

int pybox2d_read_vec2(PyObject *obj, const char *name, b2Vec2 *out) {
    return read_vec2_if_present(obj, name, out);
}

int pybox2d_read_uint64(PyObject *obj, const char *name, uint64_t *out) {
    return read_uint64_if_present(obj, name, out);
}

int pybox2d_read_frame(PyObject *obj, const char *name, b2Transform *out) {
    return read_frame_if_present(obj, name, out);
}
