"""Pure-Python value and definition objects for pybox2d.

These are plain data containers. Conversion to Box2D's C structures happens in
the compiled extension. Default values mirror Box2D's ``b2Default*Def`` helpers.
"""

from __future__ import annotations

from dataclasses import dataclass, field
from typing import Optional, Sequence, Tuple

Vec2Like = Tuple[float, float]
UINT64_MAX = (1 << 64) - 1
FLT_MAX = 3.4028234663852886e38


@dataclass
class Filter:
    category_bits: int = 1
    mask_bits: int = UINT64_MAX
    group_index: int = 0


@dataclass
class QueryFilter:
    category_bits: int = 1
    mask_bits: int = UINT64_MAX


@dataclass
class SurfaceMaterial:
    friction: float = 0.6
    restitution: float = 0.0
    rolling_resistance: float = 0.0
    tangent_speed: float = 0.0
    user_material_id: int = 0
    custom_color: int = 0


@dataclass
class MotionLocks:
    linear_x: bool = False
    linear_y: bool = False
    angular_z: bool = False


@dataclass
class Capacity:
    static_shape_count: int = 0
    dynamic_shape_count: int = 0
    static_body_count: int = 0
    dynamic_body_count: int = 0
    contact_count: int = 0
    arena_byte_count: int = 0


@dataclass
class WorldDef:
    gravity: Vec2Like = (0.0, -10.0)
    restitution_threshold: float = 1.0
    restitution_iterations: int = 2
    enable_restitution_propagation: bool = False
    hit_event_threshold: float = 1.0
    contact_hertz: float = 30.0
    contact_damping_ratio: float = 10.0
    contact_speed: float = 3.0
    maximum_linear_speed: float = 400.0
    enable_sleep: bool = True
    enable_continuous: bool = True
    worker_count: int = 1
    capacity: Capacity = field(default_factory=Capacity)
    user_data: object = None


@dataclass
class BodyDef:
    type: int = 0
    position: Vec2Like = (0.0, 0.0)
    angle: float = 0.0
    linear_velocity: Vec2Like = (0.0, 0.0)
    angular_velocity: float = 0.0
    linear_damping: float = 0.0
    angular_damping: float = 0.0
    gravity_scale: float = 1.0
    sleep_threshold: float = 0.05
    safety_factor: float = 0.5
    name: Optional[str] = None
    motion_locks: MotionLocks = field(default_factory=MotionLocks)
    enable_sleep: bool = True
    is_awake: bool = True
    is_bullet: bool = False
    is_enabled: bool = True
    allow_fast_rotation: bool = False
    enable_contact_recycling: bool = True
    user_data: object = None


@dataclass
class ShapeDef:
    material: SurfaceMaterial = field(default_factory=SurfaceMaterial)
    density: float = 1.0
    filter: Filter = field(default_factory=Filter)
    enable_custom_filtering: bool = False
    is_sensor: bool = False
    enable_sensor_events: bool = False
    enable_contact_events: bool = False
    enable_hit_events: bool = False
    enable_pre_solve_events: bool = False
    invoke_contact_creation: bool = True
    update_body_mass: bool = True
    user_data: object = None


@dataclass
class ChainDef:
    points: Sequence[Vec2Like] = field(default_factory=tuple)
    ghost1: Optional[Vec2Like] = None
    ghost2: Optional[Vec2Like] = None
    materials: Optional[Sequence[SurfaceMaterial]] = None
    filter: Filter = field(default_factory=Filter)
    is_loop: bool = False
    enable_sensor_events: bool = False
    user_data: object = None


@dataclass
class Circle:
    center: Vec2Like = (0.0, 0.0)
    radius: float = 1.0


@dataclass
class Capsule:
    center1: Vec2Like = (0.0, -0.5)
    center2: Vec2Like = (0.0, 0.5)
    radius: float = 0.5


@dataclass
class Segment:
    point1: Vec2Like = (-0.5, 0.0)
    point2: Vec2Like = (0.5, 0.0)


@dataclass
class ExplosionDef:
    mask_bits: int = UINT64_MAX
    position: Vec2Like = (0.0, 0.0)
    radius: float = 1.0
    falloff: float = 0.0
    impulse_per_length: float = 1.0


# Local frames are (x, y, angle_radians) tuples.
FrameLike = Tuple[float, float, float]


@dataclass
class JointDef:
    body_a: object = None
    body_b: object = None
    local_frame_a: FrameLike = (0.0, 0.0, 0.0)
    local_frame_b: FrameLike = (0.0, 0.0, 0.0)
    force_threshold: float = FLT_MAX
    torque_threshold: float = FLT_MAX
    constraint_hertz: float = 60.0
    constraint_damping_ratio: float = 2.0
    draw_scale: float = 1.0
    collide_connected: bool = False
    user_data: object = None


@dataclass
class DistanceJointDef(JointDef):
    length: float = 1.0
    enable_spring: bool = False
    lower_spring_force: float = -FLT_MAX
    upper_spring_force: float = FLT_MAX
    hertz: float = 0.0
    damping_ratio: float = 0.0
    enable_limit: bool = False
    min_length: float = 0.0
    max_length: float = FLT_MAX
    enable_motor: bool = False
    max_motor_force: float = 0.0
    motor_speed: float = 0.0


@dataclass
class FilterJointDef(JointDef):
    pass


@dataclass
class MotorJointDef(JointDef):
    linear_velocity: Vec2Like = (0.0, 0.0)
    max_velocity_force: float = 0.0
    angular_velocity: float = 0.0
    max_velocity_torque: float = 0.0
    linear_hertz: float = 0.0
    linear_damping_ratio: float = 0.0
    max_spring_force: float = 0.0
    angular_hertz: float = 0.0
    angular_damping_ratio: float = 0.0
    max_spring_torque: float = 0.0


@dataclass
class MoverJointDef(JointDef):
    linear_velocity: Vec2Like = (0.0, 0.0)
    max_velocity_force: Vec2Like = (0.0, 0.0)


@dataclass
class PogoJointDef(JointDef):
    normal: Vec2Like = (0.0, 1.0)
    hertz: float = 0.0
    damping_ratio: float = 0.0
    rest_length: float = 0.0
    max_tension_force: float = 0.0
    max_compression_force: float = 0.0
    impulse: float = 0.0
    velocity: float = 0.0


@dataclass
class PrismaticJointDef(JointDef):
    enable_spring: bool = False
    hertz: float = 0.0
    damping_ratio: float = 0.0
    target_translation: float = 0.0
    enable_limit: bool = False
    lower_translation: float = 0.0
    upper_translation: float = 0.0
    enable_motor: bool = False
    max_motor_force: float = 0.0
    motor_speed: float = 0.0


@dataclass
class RevoluteJointDef(JointDef):
    target_angle: float = 0.0
    enable_spring: bool = False
    hertz: float = 0.0
    damping_ratio: float = 0.0
    enable_limit: bool = False
    lower_angle: float = 0.0
    upper_angle: float = 0.0
    enable_motor: bool = False
    max_motor_torque: float = 0.0
    motor_speed: float = 0.0


@dataclass
class WeldJointDef(JointDef):
    linear_hertz: float = 0.0
    angular_hertz: float = 0.0
    linear_damping_ratio: float = 0.0
    angular_damping_ratio: float = 0.0


@dataclass
class WheelJointDef(JointDef):
    enable_spring: bool = False
    hertz: float = 0.0
    damping_ratio: float = 0.0
    enable_limit: bool = False
    lower_translation: float = 0.0
    upper_translation: float = 0.0
    enable_motor: bool = False
    max_motor_torque: float = 0.0
    motor_speed: float = 0.0
