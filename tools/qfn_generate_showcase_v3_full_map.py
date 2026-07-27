#!/usr/bin/env python3

from datetime import datetime
from pathlib import Path
import shutil
import xml.etree.ElementTree as ET

ROOT = Path.home() / "go1_project3_showcase_ws"

WORLD_SOURCE = ROOT / "src/qfn_worlds/worlds/qfn_benchmark_world_v1.world"
WORLD_TARGET = ROOT / "src/qfn_worlds/worlds/qfn_showcase_v3.world"

MAP_PGM = ROOT / "src/qfn_maps/maps/qfn_showcase_v3.pgm"
MAP_YAML = ROOT / "src/qfn_maps/maps/qfn_showcase_v3.yaml"
LAYOUT_YAML = ROOT / "src/qfn_worlds/config/qfn_showcase_v3_layout.yaml"
ROUTE_YAML = ROOT / "src/qfn_maps/routes/qfn_showcase_v3_route.yaml"

RESOLUTION = 0.05
ORIGIN_X = -15.0
ORIGIN_Y = -10.0
WIDTH = 600
HEIGHT = 400

START = (-12.5, -7.5, 0.0)
GOAL = (12.3, 7.4, 0.0)

# name, x, y, size_x, size_y, size_z, rgba
BOXES = [
    ("showcase_boundary_north", 0.0, 9.90, 30.0, 0.20, 1.20, "0.42 0.46 0.52 1"),
    ("showcase_boundary_south", 0.0, -9.90, 30.0, 0.20, 1.20, "0.42 0.46 0.52 1"),
    ("showcase_boundary_west", -14.90, 0.0, 0.20, 20.0, 1.20, "0.42 0.46 0.52 1"),
    ("showcase_boundary_east", 14.90, 0.0, 0.20, 20.0, 1.20, "0.42 0.46 0.52 1"),
    ("showcase_wall_left_vertical", -7.0, 2.0, 0.40, 13.50, 1.20, "0.38 0.47 0.62 1"),
    ("showcase_wall_middle_horizontal", 0.0, -1.20, 13.80, 0.40, 1.20, "0.38 0.47 0.62 1"),
    ("showcase_wall_right_vertical", 7.0, 5.0, 0.40, 7.00, 1.20, "0.38 0.47 0.62 1"),
    ("showcase_island_lower", 0.0, -5.40, 3.00, 2.00, 1.20, "0.50 0.34 0.23 1"),
    ("showcase_island_upper", -1.0, 4.60, 3.50, 2.20, 1.20, "0.50 0.34 0.23 1"),
]

WAYPOINTS = [
    (-9.5, -7.3),
    (-6.0, -6.8),
    (-2.5, -7.0),
    (3.5, -6.0),
    (7.8, -2.5),
    (9.5, 1.5),
    (10.5, 5.0),
]


def tag_name(tag: str) -> str:
    return tag.rsplit("}", 1)[-1]


def add(parent: ET.Element, tag: str, text: str) -> ET.Element:
    node = ET.SubElement(parent, tag)
    node.text = text
    return node


def make_box_model(spec) -> ET.Element:
    name, x, y, sx, sy, sz, color = spec

    model = ET.Element("model", {"name": name})
    add(model, "static", "true")
    add(model, "pose", f"{x} {y} {sz / 2.0} 0 0 0")

    link = ET.SubElement(model, "link", {"name": "link"})

    collision = ET.SubElement(link, "collision", {"name": "collision"})
    collision_geometry = ET.SubElement(collision, "geometry")
    collision_box = ET.SubElement(collision_geometry, "box")
    add(collision_box, "size", f"{sx} {sy} {sz}")

    surface = ET.SubElement(collision, "surface")
    friction = ET.SubElement(surface, "friction")
    ode = ET.SubElement(friction, "ode")
    add(ode, "mu", "0.8")
    add(ode, "mu2", "0.8")

    visual = ET.SubElement(link, "visual", {"name": "visual"})
    visual_geometry = ET.SubElement(visual, "geometry")
    visual_box = ET.SubElement(visual_geometry, "box")
    add(visual_box, "size", f"{sx} {sy} {sz}")

    material = ET.SubElement(visual, "material")
    add(material, "ambient", color)
    add(material, "diffuse", color)

    return model


def ensure_include(world: ET.Element, uri_text: str) -> None:
    for child in world:
        if tag_name(child.tag) != "include":
            continue
        uri = child.find("uri")
        if uri is not None and (uri.text or "").strip() == uri_text:
            return

    include = ET.Element("include")
    add(include, "uri", uri_text)
    world.insert(0, include)


def backup_outputs() -> Path:
    stamp = datetime.now().strftime("%Y%m%d_%H%M%S")
    backup = ROOT / "backups" / f"showcase_v3_full_map_{stamp}"

    for path in (WORLD_TARGET, MAP_PGM, MAP_YAML, LAYOUT_YAML, ROUTE_YAML):
        if path.exists():
            backup.mkdir(parents=True, exist_ok=True)
            shutil.copy2(path, backup / path.name)

    return backup


def generate_world() -> int:
    if not WORLD_SOURCE.exists():
        raise FileNotFoundError(WORLD_SOURCE)

    tree = ET.parse(WORLD_SOURCE)
    root = tree.getroot()

    world = next(
        (node for node in root.iter() if tag_name(node.tag) == "world"),
        None,
    )
    if world is None:
        raise RuntimeError("No <world> element found in benchmark world.")

    world.set("name", "qfn_showcase_v3")

    removed = 0
    for child in list(world):
        if tag_name(child.tag) == "model":
            world.remove(child)
            removed += 1

    ensure_include(world, "model://sun")
    ensure_include(world, "model://ground_plane")

    insert_at = len(world)
    for index, child in enumerate(list(world)):
        if tag_name(child.tag) in {"gui", "plugin"}:
            insert_at = index
            break

    for offset, spec in enumerate(BOXES):
        world.insert(insert_at + offset, make_box_model(spec))

    ET.indent(tree, space="  ")
    WORLD_TARGET.parent.mkdir(parents=True, exist_ok=True)
    tree.write(WORLD_TARGET, encoding="utf-8", xml_declaration=True)

    ET.parse(WORLD_TARGET)
    return removed


def mark_rectangle(pixels: bytearray, x, y, sx, sy) -> None:
    px0 = max(0, int((x - sx / 2 - ORIGIN_X) / RESOLUTION))
    px1 = min(WIDTH - 1, int((x + sx / 2 - ORIGIN_X) / RESOLUTION))
    py0 = max(0, int((y - sy / 2 - ORIGIN_Y) / RESOLUTION))
    py1 = min(HEIGHT - 1, int((y + sy / 2 - ORIGIN_Y) / RESOLUTION))

    for py in range(py0, py1 + 1):
        image_y = HEIGHT - 1 - py
        row = image_y * WIDTH
        for px in range(px0, px1 + 1):
            pixels[row + px] = 0


def generate_map() -> None:
    pixels = bytearray([254] * (WIDTH * HEIGHT))
    for _, x, y, sx, sy, _, _ in BOXES:
        mark_rectangle(pixels, x, y, sx, sy)

    MAP_PGM.parent.mkdir(parents=True, exist_ok=True)
    with MAP_PGM.open("wb") as output:
        output.write(
            f"P5\n# QFN Showcase V3\n{WIDTH} {HEIGHT}\n255\n".encode("ascii")
        )
        output.write(pixels)

    MAP_YAML.write_text(
        "image: qfn_showcase_v3.pgm\n"
        "mode: trinary\n"
        f"resolution: {RESOLUTION}\n"
        f"origin: [{ORIGIN_X}, {ORIGIN_Y}, 0.0]\n"
        "negate: 0\n"
        "occupied_thresh: 0.65\n"
        "free_thresh: 0.196\n",
        encoding="utf-8",
    )


def generate_layout() -> None:
    lines = [
        "name: qfn_showcase_v3",
        "map:",
        f"  resolution: {RESOLUTION}",
        f"  origin: [{ORIGIN_X}, {ORIGIN_Y}, 0.0]",
        f"  size_pixels: [{WIDTH}, {HEIGHT}]",
        "start:",
        f"  x: {START[0]}",
        f"  y: {START[1]}",
        f"  yaw: {START[2]}",
        "goal:",
        f"  x: {GOAL[0]}",
        f"  y: {GOAL[1]}",
        f"  yaw: {GOAL[2]}",
        "static_boxes:",
    ]

    for name, x, y, sx, sy, sz, _ in BOXES:
        lines.append(
            f"  - {{name: {name}, x: {x}, y: {y}, "
            f"size_x: {sx}, size_y: {sy}, size_z: {sz}}}"
        )

    LAYOUT_YAML.parent.mkdir(parents=True, exist_ok=True)
    LAYOUT_YAML.write_text("\n".join(lines) + "\n", encoding="utf-8")


def generate_route() -> None:
    lines = [
        "name: qfn_showcase_v3_route",
        "start:",
        f"  x: {START[0]}",
        f"  y: {START[1]}",
        f"  yaw: {START[2]}",
        "reference_waypoints:",
    ]

    for x, y in WAYPOINTS:
        lines.append(f"  - [{x}, {y}]")

    lines.extend([
        "goal:",
        f"  x: {GOAL[0]}",
        f"  y: {GOAL[1]}",
        f"  yaw: {GOAL[2]}",
    ])

    ROUTE_YAML.parent.mkdir(parents=True, exist_ok=True)
    ROUTE_YAML.write_text("\n".join(lines) + "\n", encoding="utf-8")


def verify() -> None:
    for path in (WORLD_TARGET, MAP_PGM, MAP_YAML, LAYOUT_YAML, ROUTE_YAML):
        if not path.exists():
            raise RuntimeError(f"Missing output: {path}")

    tree = ET.parse(WORLD_TARGET)
    model_names = {
        node.attrib.get("name", "")
        for node in tree.getroot().iter()
        if tag_name(node.tag) == "model"
    }

    required = {item[0] for item in BOXES}
    missing = sorted(required - model_names)
    if missing:
        raise RuntimeError(f"Missing generated models: {missing}")

    forbidden = {"indoor_floor_overlay", "indoor_start_safe_buffer"}
    present_forbidden = sorted(forbidden & model_names)
    if present_forbidden:
        raise RuntimeError(f"Forbidden overlay models found: {present_forbidden}")

    with MAP_PGM.open("rb") as input_file:
        if input_file.readline().strip() != b"P5":
            raise RuntimeError("PGM header is not P5.")


def main() -> None:
    backup = backup_outputs()
    removed = generate_world()
    generate_map()
    generate_layout()
    generate_route()
    verify()

    print("[PASS] Showcase V3 complete map generated")
    print(f"[REMOVED OLD DIRECT MODELS] {removed}")
    print(f"[ADDED STATIC MODELS] {len(BOXES)}")
    print(f"[WORLD] {WORLD_TARGET}")
    print(f"[MAP] {MAP_PGM}")
    print(f"[MAP YAML] {MAP_YAML}")
    print(f"[LAYOUT] {LAYOUT_YAML}")
    print(f"[ROUTE] {ROUTE_YAML}")
    print(f"[BACKUP] {backup}")
    print("[SAFETY] No transparent overlay or extra floor was added")


if __name__ == "__main__":
    main()
