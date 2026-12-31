#include "py_compat.h"
#include "pybox2d.h"

#include <math.h>

PyObject *pybox2d_polygon_wrap(const b2Polygon *polygon) {
    PyPolygonObject *self = PyObject_New(PyPolygonObject, &PyPolygon_Type);
    if (self == NULL) {
        return NULL;
    }
    self->polygon = *polygon;
    return (PyObject *)self;
}

static int parse_points(PyObject *obj, b2Vec2 *points, int capacity, int *count) {
    if (PyUnicode_Check(obj) || PyBytes_Check(obj)) {
        PyErr_SetString(PyExc_TypeError, "points must be a sequence of 2-sequences");
        return -1;
    }
    PyObject *seq = PySequence_Fast(obj, "points must be a sequence");
    if (seq == NULL) {
        return -1;
    }
    Py_ssize_t n = PySequence_Fast_GET_SIZE(seq);
    if (n < 1 || n > capacity) {
        Py_DECREF(seq);
        PyErr_Format(PyExc_ValueError, "expected between 1 and %d points", capacity);
        return -1;
    }
    for (Py_ssize_t i = 0; i < n; i++) {
        if (pybox2d_vec2_unpack(PySequence_Fast_GET_ITEM(seq, i), &points[i]) < 0) {
            Py_DECREF(seq);
            return -1;
        }
    }
    Py_DECREF(seq);
    *count = (int)n;
    return 0;
}

static int polygon_from_points(PyObject *obj, float radius, b2Polygon *out) {
    b2Vec2 points[B2_MAX_POLYGON_VERTICES];
    int count = 0;
    if (parse_points(obj, points, B2_MAX_POLYGON_VERTICES, &count) < 0) {
        return -1;
    }
    b2Hull hull = b2ComputeHull(points, count);
    if (hull.count < 3) {
        PyErr_SetString(PyExc_ValueError, "points do not form a valid convex polygon");
        return -1;
    }
    *out = b2MakePolygon(&hull, radius);
    return 0;
}

static PyObject *polygon_new(PyTypeObject *type, PyObject *args, PyObject *kwds) {
    static char *kwlist[] = {"vertices", "radius", NULL};
    PyObject *vertices = NULL;
    double radius = 0.0;
    if (!PyArg_ParseTupleAndKeywords(args, kwds, "O|d:Polygon", kwlist, &vertices, &radius)) {
        return NULL;
    }
    b2Polygon poly;
    if (polygon_from_points(vertices, (float)radius, &poly) < 0) {
        return NULL;
    }
    PyPolygonObject *self = (PyPolygonObject *)type->tp_alloc(type, 0);
    if (self == NULL) {
        return NULL;
    }
    self->polygon = poly;
    return (PyObject *)self;
}

int pybox2d_polygon_unpack(PyObject *obj, b2Polygon *out) {
    if (PyObject_TypeCheck(obj, &PyPolygon_Type)) {
        *out = ((PyPolygonObject *)obj)->polygon;
        return 0;
    }
    return polygon_from_points(obj, 0.0f, out);
}

static PyObject *polygon_get_count(PyPolygonObject *self, void *closure) {
    (void)closure;
    return PyLong_FromLong(self->polygon.count);
}

static PyObject *polygon_get_radius(PyPolygonObject *self, void *closure) {
    (void)closure;
    return PyFloat_FromDouble(self->polygon.radius);
}

static PyObject *polygon_get_centroid(PyPolygonObject *self, void *closure) {
    (void)closure;
    return pybox2d_vec2_wrap(self->polygon.centroid);
}

static PyObject *polygon_get_vertices(PyPolygonObject *self, void *closure) {
    (void)closure;
    PyObject *tuple = PyTuple_New(self->polygon.count);
    if (tuple == NULL) {
        return NULL;
    }
    for (int i = 0; i < self->polygon.count; i++) {
        PyObject *v = pybox2d_vec2_wrap(self->polygon.vertices[i]);
        if (v == NULL) {
            Py_DECREF(tuple);
            return NULL;
        }
        PyTuple_SET_ITEM(tuple, i, v);
    }
    return tuple;
}

static PyObject *polygon_get_normals(PyPolygonObject *self, void *closure) {
    (void)closure;
    PyObject *tuple = PyTuple_New(self->polygon.count);
    if (tuple == NULL) {
        return NULL;
    }
    for (int i = 0; i < self->polygon.count; i++) {
        PyObject *v = pybox2d_vec2_wrap(self->polygon.normals[i]);
        if (v == NULL) {
            Py_DECREF(tuple);
            return NULL;
        }
        PyTuple_SET_ITEM(tuple, i, v);
    }
    return tuple;
}

static PyObject *polygon_repr(PyPolygonObject *self) {
    char buf[96];
    PyOS_snprintf(buf, sizeof(buf), "Polygon(count=%d, radius=%g)", self->polygon.count,
                  (double)self->polygon.radius);
    return PyUnicode_FromString(buf);
}

static PyGetSetDef polygon_getset[] = {
    {"count", (getter)polygon_get_count, NULL, "Number of vertices."},
    {"radius", (getter)polygon_get_radius, NULL, "Rounding radius."},
    {"centroid", (getter)polygon_get_centroid, NULL, "Centroid."},
    {"vertices", (getter)polygon_get_vertices, NULL, "Polygon vertices."},
    {"normals", (getter)polygon_get_normals, NULL, "Outward normals."},
    {NULL, NULL, NULL, NULL},
};

PyTypeObject PyPolygon_Type = {
    PyVarObject_HEAD_INIT(NULL, 0).tp_name = "pybox2d.Polygon",
    .tp_basicsize = sizeof(PyPolygonObject),
    .tp_dealloc = (destructor)PyObject_Del,
    .tp_repr = (reprfunc)polygon_repr,
    .tp_flags = Py_TPFLAGS_DEFAULT,
    .tp_doc = "A convex polygon with up to B2_MAX_POLYGON_VERTICES vertices.",
    .tp_getset = polygon_getset,
    .tp_new = polygon_new,
};

static PyObject *geo_make_box(PyObject *module, PyObject *args) {
    (void)module;
    double half_width;
    double half_height;
    if (!PyArg_ParseTuple(args, "dd:make_box", &half_width, &half_height)) {
        return NULL;
    }
    if (half_width <= 0.0 || half_height <= 0.0) {
        PyErr_SetString(PyExc_ValueError, "half extents must be positive");
        return NULL;
    }
    b2Polygon poly = b2MakeBox((float)half_width, (float)half_height);
    return pybox2d_polygon_wrap(&poly);
}

static PyObject *geo_make_square(PyObject *module, PyObject *arg) {
    (void)module;
    double half_width = PyFloat_AsDouble(arg);
    if (half_width == -1.0 && PyErr_Occurred()) {
        return NULL;
    }
    if (half_width <= 0.0) {
        PyErr_SetString(PyExc_ValueError, "half_width must be positive");
        return NULL;
    }
    b2Polygon poly = b2MakeSquare((float)half_width);
    return pybox2d_polygon_wrap(&poly);
}

static PyObject *geo_make_rounded_box(PyObject *module, PyObject *args) {
    (void)module;
    double half_width;
    double half_height;
    double radius;
    if (!PyArg_ParseTuple(args, "ddd:make_rounded_box", &half_width, &half_height, &radius)) {
        return NULL;
    }
    if (half_width <= 0.0 || half_height <= 0.0 || radius < 0.0) {
        PyErr_SetString(PyExc_ValueError, "invalid box dimensions or radius");
        return NULL;
    }
    b2Polygon poly = b2MakeRoundedBox((float)half_width, (float)half_height, (float)radius);
    return pybox2d_polygon_wrap(&poly);
}

static PyObject *geo_make_offset_box(PyObject *module, PyObject *args) {
    (void)module;
    double half_width;
    double half_height;
    PyObject *center_obj;
    double angle = 0.0;
    if (!PyArg_ParseTuple(args, "ddO|d:make_offset_box", &half_width, &half_height, &center_obj,
                          &angle)) {
        return NULL;
    }
    b2Vec2 center;
    if (pybox2d_vec2_unpack(center_obj, &center) < 0) {
        return NULL;
    }
    b2Polygon poly =
        b2MakeOffsetBox((float)half_width, (float)half_height, center, b2MakeRot((float)angle));
    return pybox2d_polygon_wrap(&poly);
}

static PyObject *geo_make_polygon(PyObject *module, PyObject *args, PyObject *kwds) {
    (void)module;
    static char *kwlist[] = {"vertices", "radius", NULL};
    PyObject *vertices;
    double radius = 0.0;
    if (!PyArg_ParseTupleAndKeywords(args, kwds, "O|d:make_polygon", kwlist, &vertices, &radius)) {
        return NULL;
    }
    b2Polygon poly;
    if (polygon_from_points(vertices, (float)radius, &poly) < 0) {
        return NULL;
    }
    return pybox2d_polygon_wrap(&poly);
}

static int read_circle_obj(PyObject *obj, b2Circle *out) {
    out->center = (b2Vec2){0.0f, 0.0f};
    out->radius = 1.0f;
    PyObject *center = NULL;
    int rc = pybox2d_attr_object(obj, "center", &center);
    if (rc < 0) {
        return -1;
    }
    if (rc > 0) {
        if (pybox2d_vec2_unpack(center, &out->center) < 0) {
            Py_DECREF(center);
            return -1;
        }
        Py_DECREF(center);
    }
    if (pybox2d_attr_float(obj, "radius", &out->radius, NULL) < 0) {
        return -1;
    }
    if (!(out->radius > 0.0f)) {
        PyErr_SetString(PyExc_ValueError, "circle radius must be positive");
        return -1;
    }
    return 0;
}

static int read_capsule_obj(PyObject *obj, b2Capsule *out) {
    out->center1 = (b2Vec2){0.0f, -0.5f};
    out->center2 = (b2Vec2){0.0f, 0.5f};
    out->radius = 0.5f;
    PyObject *c1 = NULL;
    PyObject *c2 = NULL;
    int rc = pybox2d_attr_object(obj, "center1", &c1);
    if (rc < 0) {
        return -1;
    }
    if (rc > 0) {
        if (pybox2d_vec2_unpack(c1, &out->center1) < 0) {
            Py_DECREF(c1);
            return -1;
        }
        Py_DECREF(c1);
    }
    rc = pybox2d_attr_object(obj, "center2", &c2);
    if (rc < 0) {
        return -1;
    }
    if (rc > 0) {
        if (pybox2d_vec2_unpack(c2, &out->center2) < 0) {
            Py_DECREF(c2);
            return -1;
        }
        Py_DECREF(c2);
    }
    if (pybox2d_attr_float(obj, "radius", &out->radius, NULL) < 0) {
        return -1;
    }
    if (!(out->radius > 0.0f)) {
        PyErr_SetString(PyExc_ValueError, "capsule radius must be positive");
        return -1;
    }
    return 0;
}

static PyObject *mass_to_tuple(b2MassData data) {
    PyObject *center = pybox2d_vec2_wrap(data.center);
    if (center == NULL) {
        return NULL;
    }
    PyObject *result =
        Py_BuildValue("(dOd)", (double)data.mass, center, (double)data.rotationalInertia);
    Py_DECREF(center);
    return result;
}

static PyObject *geo_make_offset_rounded_box(PyObject *module, PyObject *args) {
    (void)module;
    double half_width;
    double half_height;
    PyObject *center_obj;
    double angle = 0.0;
    double radius = 0.0;
    if (!PyArg_ParseTuple(args, "ddO|dd:make_offset_rounded_box", &half_width, &half_height,
                          &center_obj, &angle, &radius)) {
        return NULL;
    }
    b2Vec2 center;
    if (pybox2d_vec2_unpack(center_obj, &center) < 0) {
        return NULL;
    }
    if (half_width <= 0.0 || half_height <= 0.0 || radius < 0.0) {
        PyErr_SetString(PyExc_ValueError, "invalid box dimensions or radius");
        return NULL;
    }
    b2Polygon poly = b2MakeOffsetRoundedBox((float)half_width, (float)half_height, center,
                                            b2MakeRot((float)angle), (float)radius);
    return pybox2d_polygon_wrap(&poly);
}

static PyObject *geo_point_in_circle(PyObject *module, PyObject *args) {
    (void)module;
    PyObject *circle_obj;
    PyObject *point_obj;
    if (!PyArg_ParseTuple(args, "OO:point_in_circle", &circle_obj, &point_obj)) {
        return NULL;
    }
    b2Circle circle;
    b2Vec2 point;
    if (read_circle_obj(circle_obj, &circle) < 0 || pybox2d_vec2_unpack(point_obj, &point) < 0) {
        return NULL;
    }
    return PyBool_FromLong(b2PointInCircle(&circle, point));
}

static PyObject *geo_point_in_capsule(PyObject *module, PyObject *args) {
    (void)module;
    PyObject *capsule_obj;
    PyObject *point_obj;
    if (!PyArg_ParseTuple(args, "OO:point_in_capsule", &capsule_obj, &point_obj)) {
        return NULL;
    }
    b2Capsule capsule;
    b2Vec2 point;
    if (read_capsule_obj(capsule_obj, &capsule) < 0 || pybox2d_vec2_unpack(point_obj, &point) < 0) {
        return NULL;
    }
    return PyBool_FromLong(b2PointInCapsule(&capsule, point));
}

static PyObject *geo_point_in_polygon(PyObject *module, PyObject *args) {
    (void)module;
    PyObject *poly_obj;
    PyObject *point_obj;
    if (!PyArg_ParseTuple(args, "OO:point_in_polygon", &poly_obj, &point_obj)) {
        return NULL;
    }
    b2Polygon polygon;
    b2Vec2 point;
    if (pybox2d_polygon_unpack(poly_obj, &polygon) < 0 ||
        pybox2d_vec2_unpack(point_obj, &point) < 0) {
        return NULL;
    }
    return PyBool_FromLong(b2PointInPolygon(&polygon, point));
}

static PyObject *geo_circle_mass(PyObject *module, PyObject *args) {
    (void)module;
    PyObject *circle_obj;
    double density;
    if (!PyArg_ParseTuple(args, "Od:circle_mass", &circle_obj, &density)) {
        return NULL;
    }
    b2Circle circle;
    if (read_circle_obj(circle_obj, &circle) < 0) {
        return NULL;
    }
    return mass_to_tuple(b2ComputeCircleMass(&circle, (float)density));
}

static PyObject *geo_capsule_mass(PyObject *module, PyObject *args) {
    (void)module;
    PyObject *capsule_obj;
    double density;
    if (!PyArg_ParseTuple(args, "Od:capsule_mass", &capsule_obj, &density)) {
        return NULL;
    }
    b2Capsule capsule;
    if (read_capsule_obj(capsule_obj, &capsule) < 0) {
        return NULL;
    }
    return mass_to_tuple(b2ComputeCapsuleMass(&capsule, (float)density));
}

static PyObject *geo_polygon_mass(PyObject *module, PyObject *args) {
    (void)module;
    PyObject *poly_obj;
    double density;
    if (!PyArg_ParseTuple(args, "Od:polygon_mass", &poly_obj, &density)) {
        return NULL;
    }
    b2Polygon polygon;
    if (pybox2d_polygon_unpack(poly_obj, &polygon) < 0) {
        return NULL;
    }
    return mass_to_tuple(b2ComputePolygonMass(&polygon, (float)density));
}

static PyMethodDef geometry_methods[] = {
    {"make_box", geo_make_box, METH_VARARGS, "Create a box polygon from half extents."},
    {"make_square", geo_make_square, METH_O, "Create a square polygon from a half width."},
    {"make_rounded_box", geo_make_rounded_box, METH_VARARGS,
     "Create a rounded box polygon (half_width, half_height, radius)."},
    {"make_offset_box", geo_make_offset_box, METH_VARARGS,
     "Create an offset box polygon (half_width, half_height, center, angle=0)."},
    {"make_polygon", (PyCFunction)geo_make_polygon, METH_VARARGS | METH_KEYWORDS,
     "Create a convex hull polygon from points and an optional radius."},
    {"make_offset_rounded_box", geo_make_offset_rounded_box, METH_VARARGS,
     "Create an offset rounded box polygon."},
    {"point_in_circle", geo_point_in_circle, METH_VARARGS, "Test a point against a circle."},
    {"point_in_capsule", geo_point_in_capsule, METH_VARARGS, "Test a point against a capsule."},
    {"point_in_polygon", geo_point_in_polygon, METH_VARARGS, "Test a point against a polygon."},
    {"circle_mass", geo_circle_mass, METH_VARARGS, "Compute circle mass properties."},
    {"capsule_mass", geo_capsule_mass, METH_VARARGS, "Compute capsule mass properties."},
    {"polygon_mass", geo_polygon_mass, METH_VARARGS, "Compute polygon mass properties."},
    {NULL, NULL, 0, NULL},
};

int pybox2d_geometry_init(PyObject *module) {
    if (PyType_Ready(&PyPolygon_Type) < 0) {
        return -1;
    }
    if (pybox2d_module_add_object_ref(module, "Polygon", (PyObject *)&PyPolygon_Type) < 0) {
        return -1;
    }
    if (PyModule_AddFunctions(module, geometry_methods) < 0) {
        return -1;
    }
    return 0;
}
