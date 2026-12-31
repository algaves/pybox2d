#ifndef PYBOX2D_H
#define PYBOX2D_H

#define PY_SSIZE_T_CLEAN
#include <Python.h>

#include <box2d/box2d.h>

/* ------------------------------------------------------------------------- */
/* Value objects                                                              */
/* ------------------------------------------------------------------------- */

typedef struct {
    PyObject_HEAD double x;
    double y;
} PyVec2Object;

extern PyTypeObject PyVec2_Type;

PyObject *pybox2d_vec2_wrap(b2Vec2 v);
int pybox2d_vec2_unpack(PyObject *obj, b2Vec2 *out);

typedef struct {
    PyObject_HEAD b2Polygon polygon;
} PyPolygonObject;

extern PyTypeObject PyPolygon_Type;

PyObject *pybox2d_polygon_wrap(const b2Polygon *polygon);
int pybox2d_polygon_unpack(PyObject *obj, b2Polygon *out);

/* ------------------------------------------------------------------------- */
/* Engine objects                                                             */
/* ------------------------------------------------------------------------- */

typedef struct {
    PyObject_HEAD b2WorldId id;
    PyThread_type_lock lock;
    int closed;
} PyWorldObject;

extern PyTypeObject PyWorld_Type;

typedef struct {
    PyObject_HEAD PyObject *world; /* PyWorldObject *, strong reference */
    b2BodyId id;
} PyBodyObject;

extern PyTypeObject PyBody_Type;

typedef struct {
    PyObject_HEAD PyObject *world;
    b2ShapeId id;
} PyShapeObject;

extern PyTypeObject PyShape_Type;

typedef struct {
    PyObject_HEAD PyObject *world;
    b2ChainId id;
} PyChainObject;

extern PyTypeObject PyChain_Type;

typedef struct {
    PyObject_HEAD PyObject *world;
    b2JointId id;
    int type;
} PyJointObject;

extern PyTypeObject PyJoint_Type;

int pybox2d_world_lock(PyWorldObject *world);
void pybox2d_world_unlock(PyWorldObject *world);

PyWorldObject *pybox2d_world_from_object(PyObject *obj);
PyBodyObject *pybox2d_body_from_object(PyObject *obj);
int pybox2d_body_lock(PyBodyObject *body);
PyShapeObject *pybox2d_shape_from_object(PyObject *obj);
int pybox2d_shape_lock(PyShapeObject *shape);
PyChainObject *pybox2d_chain_from_object(PyObject *obj);
PyJointObject *pybox2d_joint_from_object(PyObject *obj);
int pybox2d_joint_lock(PyJointObject *joint);

PyObject *pybox2d_body_wrap(PyWorldObject *world, b2BodyId id);
PyObject *pybox2d_shape_wrap(PyWorldObject *world, b2ShapeId id);
PyObject *pybox2d_chain_wrap(PyWorldObject *world, b2ChainId id);
PyObject *pybox2d_joint_wrap(PyWorldObject *world, b2JointId id);
PyTypeObject *pybox2d_joint_type_for(int type);

PyObject *pybox2d_world_create_distance_joint(PyObject *self, PyObject *defn);
PyObject *pybox2d_world_create_filter_joint(PyObject *self, PyObject *defn);
PyObject *pybox2d_world_create_motor_joint(PyObject *self, PyObject *defn);
PyObject *pybox2d_world_create_mover_joint(PyObject *self, PyObject *defn);
PyObject *pybox2d_world_create_pogo_joint(PyObject *self, PyObject *defn);
PyObject *pybox2d_world_create_prismatic_joint(PyObject *self, PyObject *defn);
PyObject *pybox2d_world_create_revolute_joint(PyObject *self, PyObject *defn);
PyObject *pybox2d_world_create_weld_joint(PyObject *self, PyObject *defn);
PyObject *pybox2d_world_create_wheel_joint(PyObject *self, PyObject *defn);

PyObject *pybox2d_world_overlap_aabb(PyObject *self, PyObject *args, PyObject *kwds);
PyObject *pybox2d_world_cast_ray_closest(PyObject *self, PyObject *args, PyObject *kwds);
PyObject *pybox2d_world_contact_events(PyObject *self, PyObject *ignored);
PyObject *pybox2d_world_sensor_events(PyObject *self, PyObject *ignored);
PyObject *pybox2d_world_body_events(PyObject *self, PyObject *ignored);
PyObject *pybox2d_world_joint_events(PyObject *self, PyObject *ignored);
PyObject *pybox2d_world_get_snapshot(PyObject *self, PyObject *ignored);
PyObject *pybox2d_world_restore_snapshot(PyObject *self, PyObject *arg);
PyObject *pybox2d_world_explode(PyObject *self, PyObject *arg);
PyObject *pybox2d_world_profile(PyObject *self, PyObject *ignored);
PyObject *pybox2d_world_counters(PyObject *self, PyObject *ignored);
PyObject *pybox2d_world_capacity(PyObject *self, PyObject *ignored);
PyObject *pybox2d_world_get_worker_count(PyObject *self, PyObject *ignored);
PyObject *pybox2d_world_set_worker_count(PyObject *self, PyObject *arg);
PyObject *pybox2d_world_cast_mover(PyObject *self, PyObject *args, PyObject *kwds);
PyObject *pybox2d_world_from_snapshot(PyObject *module, PyObject *args, PyObject *kwds);

/* ------------------------------------------------------------------------- */
/* Attribute/argument helpers                                                 */
/* ------------------------------------------------------------------------- */

int pybox2d_attr_float(PyObject *obj, const char *name, float *out, int *found);
int pybox2d_attr_int(PyObject *obj, const char *name, int *out, int *found);
int pybox2d_attr_uint64(PyObject *obj, const char *name, uint64_t *out, int *found);
int pybox2d_attr_bool(PyObject *obj, const char *name, int *out, int *found);
int pybox2d_attr_vec2(PyObject *obj, const char *name, b2Vec2 *out, int *found);
int pybox2d_attr_frame(PyObject *obj, const char *name, b2Transform *out, int *found);
int pybox2d_attr_string(PyObject *obj, const char *name, const char **out, int *found);
int pybox2d_attr_object(PyObject *obj, const char *name, PyObject **out);

int pybox2d_parse_vec2_arg(PyObject *obj, const char *name, b2Vec2 *out);
int pybox2d_parse_float_arg(PyObject *obj, const char *name, float *out);
int pybox2d_parse_int_arg(PyObject *obj, const char *name, int *out);
int pybox2d_parse_bool_arg(PyObject *obj, const char *name, int *out);
int pybox2d_parse_frame_arg(PyObject *obj, const char *name, b2Transform *out);

PyObject *pybox2d_make_transform(b2Transform transform);
PyObject *pybox2d_make_aabb(b2AABB aabb);
PyObject *pybox2d_make_defs_object(const char *class_name, PyObject *kwargs);
PyObject *pybox2d_filter_to_py(const b2Filter *filter);
PyObject *pybox2d_surface_material_to_py(const b2SurfaceMaterial *mat);
PyObject *pybox2d_motion_locks_to_py(const b2MotionLocks *locks);

/* ------------------------------------------------------------------------- */
/* Shared definition readers                                                  */
/* ------------------------------------------------------------------------- */

int pybox2d_read_body_def(PyObject *defn, b2BodyDef *out);
int pybox2d_read_shape_def(PyObject *defn, b2ShapeDef *out);
int pybox2d_read_joint_base(PyObject *defn, PyWorldObject *world, b2JointDef *out);
int pybox2d_read_filter(PyObject *filter, b2Filter *out);
int pybox2d_read_surface_material(PyObject *material, b2SurfaceMaterial *out);
int pybox2d_read_bool(PyObject *obj, const char *name, bool *out);
int pybox2d_read_float(PyObject *obj, const char *name, float *out);
int pybox2d_read_int(PyObject *obj, const char *name, int *out);
int pybox2d_read_vec2(PyObject *obj, const char *name, b2Vec2 *out);
int pybox2d_read_uint64(PyObject *obj, const char *name, uint64_t *out);
int pybox2d_read_frame(PyObject *obj, const char *name, b2Transform *out);

/* ------------------------------------------------------------------------- */
/* Type init hooks                                                            */
/* ------------------------------------------------------------------------- */

int pybox2d_errors_init(PyObject *module);
int pybox2d_math_init(PyObject *module);
int pybox2d_geometry_init(PyObject *module);
int pybox2d_world_init(PyObject *module);
int pybox2d_body_init(PyObject *module);
int pybox2d_shape_init(PyObject *module);
int pybox2d_joint_init(PyObject *module);

/* Exceptions populated by py_errors.c. */
extern PyObject *PyBox2D_Error;
extern PyObject *PyBox2D_ClosedError;
extern PyObject *PyBox2D_InvalidHandleError;
extern PyObject *PyBox2D_ReentrancyError;

#endif
