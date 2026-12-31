"""Generate src/pybox2d/_enums.py from a Box2D source tree."""

from __future__ import annotations

import re
import sys
from pathlib import Path


def snake(name: str) -> str:
    name = re.sub(r"(?<!^)(?=[A-Z][a-z])", "_", name)
    name = re.sub(r"(?<=[a-z0-9])(?=[A-Z])", "_", name)
    return name.upper()


def parse_enum(text: str, type_name: str) -> list[tuple[str, str]]:
    match = re.search(
        r"typedef enum\s+" + re.escape(type_name) + r"\s*\{(.*?)\}\s*" + re.escape(type_name),
        text,
        re.S,
    )
    if not match:
        raise ValueError(type_name)
    body = re.sub(r"//[^\n]*", "", match.group(1))
    body = re.sub(r"/\*.*?\*/", "", body, flags=re.S)
    entries = []
    value = 0
    for item in body.split(","):
        item = item.strip()
        if not item:
            continue
        if "=" in item:
            name, raw = [part.strip() for part in item.split("=", 1)]
            value = int(raw, 0)
        else:
            name = item
        entries.append((name, str(value)))
        value += 1
    return entries


def main() -> None:
    root = Path(sys.argv[1] if len(sys.argv) > 1 else "/tmp/opencode/box2d-src")
    types_h = (root / "include/box2d/types.h").read_text()
    collision_h = (root / "include/box2d/collision.h").read_text()
    all_h = types_h + collision_h

    lines = ['"""Python enums and constants mirrored from Box2D."""', "", "from enum import IntEnum", ""]

    def emit(name: str, values: list[tuple[str, int]]) -> None:
        lines.append("")
        lines.append(f"class {name}(IntEnum):")
        for key, value in values:
            lines.append(f"    {key} = {value}")

    emit("BodyType", [("STATIC", 0), ("KINEMATIC", 1), ("DYNAMIC", 2)])
    emit("ShapeType", [("CIRCLE", 0), ("CAPSULE", 1), ("SEGMENT", 2), ("POLYGON", 3), ("CHAIN_SEGMENT", 4)])
    emit("JointType", [("DISTANCE", 0), ("FILTER", 1), ("MOTOR", 2), ("MOVER", 3), ("POGO", 4), ("PRISMATIC", 5), ("REVOLUTE", 6), ("WELD", 7), ("WHEEL", 8)])
    toi = [("UNKNOWN", 0), ("FAILED", 1), ("OVERLAPPED", 2), ("HIT", 3), ("SEPARATED", 4)]
    emit("TOIState", toi)
    replay = [
        ("OVERLAP_AABB", 0), ("OVERLAP_SHAPE", 1), ("CAST_RAY", 2), ("CAST_SHAPE", 3),
        ("COLLIDE_MOVER", 4), ("CAST_RAY_CLOSEST", 5), ("CAST_MOVER", 6),
    ]
    emit("ReplayQueryType", replay)
    colors = []
    for key, value in parse_enum(types_h, "b2HexColor"):
        key = key.replace("b2_color", "")
        if key.startswith("Box2D"):
            name = "BOX2D_" + snake(key[5:])
        else:
            name = snake(key)
        colors.append((name, int(value, 0)))
    emit("HexColor", colors)

    lines += [
        "",
        "",
        "B2_DEFAULT_CATEGORY_BITS = 1",
        "B2_DEFAULT_MASK_BITS = (1 << 64) - 1",
        "B2_MAX_POLYGON_VERTICES = 8",
        "B2_MAX_WORKERS = 32",
        "B2_MAX_WORLDS = 128",
        "B2_PI = 3.14159265359",
        "",
    ]
    out = Path(__file__).resolve().parent.parent / "src/pybox2d/_enums.py"
    out.write_text("\n".join(lines), encoding="utf-8")


if __name__ == "__main__":
    main()
