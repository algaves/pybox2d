"""Minimal falling-box demo."""

from pybox2d import BodyDef, BodyType, Circle, RigidBody, ShapeDef, World


def main() -> None:
    """Run a dynamic circle falling onto a static box."""
    world = World(gravity=(0.0, -9.81))
    ground = world.create_body(BodyDef())
    ground.create_box(10.0, 0.5)

    box: RigidBody = world.create_body(BodyDef(type=BodyType.DYNAMIC, position=(0.0, 5.0)))
    box.create_circle(Circle(radius=0.5), ShapeDef())

    for _ in range(120):
        world.step(1.0 / 60.0)

    print(f"box position: {box.position}")
    world.close()


if __name__ == "__main__":
    main()
