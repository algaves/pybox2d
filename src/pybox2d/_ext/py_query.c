#include "pybox2d.h"

typedef struct {
    PyObject *list;
    PyWorldObject *world;
} OverlapContext;

static bool overlap_callback(b2ShapeId shape_id, void *context) {
    OverlapContext *ctx = (OverlapContext *)context;
    PyObject *shape = pybox2d_shape_wrap(ctx->world, shape_id);
    if (shape == NULL) {
        return false;
    }
    int rc = PyList_Append(ctx->list, shape);
    Py_DECREF(shape);
    if (rc < 0) {
        return false;
    }
    return true;
}

static int read_query_filter(PyObject *obj, b2QueryFilter *out) {
    *out = b2DefaultQueryFilter();
    if (obj == NULL || obj == Py_None) {
        return 0;
    }
    if (pybox2d_read_uint64(obj, "category_bits", &out->categoryBits) < 0 ||
        pybox2d_read_uint64(obj, "mask_bits", &out->maskBits) < 0) {
        return -1;
    }
    return 0;
}

PyObject *pybox2d_world_overlap_aabb(PyObject *self_obj, PyObject *args, PyObject *kwds) {
    static char *kwlist[] = {"lower_bound", "upper_bound", "filter", NULL};
    PyObject *lower_obj;
    PyObject *upper_obj;
    PyObject *filter_obj = NULL;
    if (!PyArg_ParseTupleAndKeywords(args, kwds, "OO|O:overlap_aabb", kwlist, &lower_obj,
                                     &upper_obj, &filter_obj)) {
        return NULL;
    }
    b2Vec2 lower;
    b2Vec2 upper;
    if (pybox2d_vec2_unpack(lower_obj, &lower) < 0 || pybox2d_vec2_unpack(upper_obj, &upper) < 0) {
        return NULL;
    }
    if (lower.x > upper.x || lower.y > upper.y) {
        PyErr_SetString(PyExc_ValueError, "lower_bound must be <= upper_bound");
        return NULL;
    }
    b2QueryFilter filter;
    if (read_query_filter(filter_obj, &filter) < 0) {
        return NULL;
    }
    PyWorldObject *world = pybox2d_world_from_object(self_obj);
    if (world == NULL) {
        return NULL;
    }
    if (pybox2d_world_lock(world) < 0) {
        return NULL;
    }
    PyObject *list = PyList_New(0);
    if (list == NULL) {
        pybox2d_world_unlock(world);
        return NULL;
    }
    OverlapContext ctx = {list, world};
    b2AABB aabb = {lower, upper};
    b2World_OverlapAABB(world->id, (b2Pos){0.0f, 0.0f}, aabb, filter, overlap_callback, &ctx);
    pybox2d_world_unlock(world);
    return list;
}

PyObject *pybox2d_world_cast_ray_closest(PyObject *self_obj, PyObject *args, PyObject *kwds) {
    static char *kwlist[] = {"origin", "translation", "filter", NULL};
    PyObject *origin_obj;
    PyObject *translation_obj;
    PyObject *filter_obj = NULL;
    if (!PyArg_ParseTupleAndKeywords(args, kwds, "OO|O:cast_ray_closest", kwlist, &origin_obj,
                                     &translation_obj, &filter_obj)) {
        return NULL;
    }
    b2Vec2 origin;
    b2Vec2 translation;
    if (pybox2d_vec2_unpack(origin_obj, &origin) < 0 ||
        pybox2d_vec2_unpack(translation_obj, &translation) < 0) {
        return NULL;
    }
    b2QueryFilter filter;
    if (read_query_filter(filter_obj, &filter) < 0) {
        return NULL;
    }
    PyWorldObject *world = pybox2d_world_from_object(self_obj);
    if (world == NULL) {
        return NULL;
    }
    if (pybox2d_world_lock(world) < 0) {
        return NULL;
    }
    b2RayResult result =
        b2World_CastRayClosest(world->id, (b2Pos){origin.x, origin.y}, translation, filter);
    if (!result.hit) {
        pybox2d_world_unlock(world);
        Py_RETURN_NONE;
    }
    PyObject *shape = pybox2d_shape_wrap(world, result.shapeId);
    pybox2d_world_unlock(world);
    if (shape == NULL) {
        return NULL;
    }
    PyObject *point = pybox2d_vec2_wrap((b2Vec2){result.point.x, result.point.y});
    PyObject *normal = pybox2d_vec2_wrap(result.normal);
    if (point == NULL || normal == NULL) {
        Py_DECREF(shape);
        Py_XDECREF(point);
        Py_XDECREF(normal);
        return NULL;
    }
    PyObject *tuple = Py_BuildValue("(OOOd)", shape, point, normal, (double)result.fraction);
    Py_DECREF(shape);
    Py_DECREF(point);
    Py_DECREF(normal);
    return tuple;
}
