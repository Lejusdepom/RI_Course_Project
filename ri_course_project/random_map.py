import random
import xml.etree.ElementTree as ET
from dataclasses import dataclass

from ri_course_project.map_generator.creat_map import (
    OBSTACLE_HEIGHT,
    SPAWN_POSES,
    WALL_HEIGHT,
    WALL_THICKNESS,
    WORLD_HEIGHT,
    WORLD_WIDTH,
)

@dataclass(frozen=True)
class Obstacle:
    x: float
    y: float
    width: float
    depth: float


def generate_obstacles(seed: int, count: int = 18) -> list[Obstacle]:
    if count < 0:
        raise ValueError('Obstacle count cannot be negative')

    rng = random.Random(seed)
    obstacles: list[Obstacle] = []
    spawn_clearance = 1.0
    obstacle_clearance = 0.25
    placement_limit = 1000
    x_limit = WORLD_WIDTH / 2 - WALL_THICKNESS - 0.2
    y_limit = WORLD_HEIGHT / 2 - WALL_THICKNESS - 0.2

    for index in range(count):
        for _attempt in range(placement_limit):
            width = round(rng.uniform(0.45, 1.2), 3)
            depth = round(rng.uniform(0.45, 1.2), 3)
            candidate = Obstacle(
                x=round(rng.uniform(-x_limit + width / 2, x_limit - width / 2), 3),
                y=round(rng.uniform(-y_limit + depth / 2, y_limit - depth / 2), 3),
                width=width,
                depth=depth,
            )

            if any(
                max(abs(candidate.x - x) - candidate.width / 2, 0.0) ** 2
                + max(abs(candidate.y - y) - candidate.depth / 2, 0.0) ** 2
                < spawn_clearance**2
                for x, y in SPAWN_POSES
            ):
                continue

            if any(
                abs(candidate.x - obstacle.x)
                < (candidate.width + obstacle.width) / 2 + obstacle_clearance
                and abs(candidate.y - obstacle.y)
                < (candidate.depth + obstacle.depth) / 2 + obstacle_clearance
                for obstacle in obstacles
            ):
                continue

            obstacles.append(candidate)
            break
        else:
            raise ValueError(
                f'Could not place obstacle {index + 1} of {count}; '
                'reduce the obstacle count'
            )

    return obstacles


def _add_box_model(
    world: ET.Element,
    name: str,
    x: float,
    y: float,
    width: float,
    depth: float,
    height: float,
    color: tuple[float, float, float, float],
) -> None:
    model = ET.SubElement(world, 'model', {'name': name})
    ET.SubElement(model, 'static').text = 'true'
    ET.SubElement(model, 'pose').text = f'{x} {y} 0 0 0 0'
    link = ET.SubElement(model, 'link', {'name': 'link'})
    ET.SubElement(link, 'pose').text = f'0 0 {height / 2} 0 0 0'

    for geometry_name in ('collision', 'visual'):
        geometry_element = ET.SubElement(link, geometry_name, {'name': geometry_name})
        geometry = ET.SubElement(geometry_element, 'geometry')
        box = ET.SubElement(geometry, 'box')
        ET.SubElement(box, 'size').text = f'{width} {depth} {height}'

        if geometry_name == 'visual':
            material = ET.SubElement(geometry_element, 'material')
            ET.SubElement(material, 'ambient').text = ' '.join(map(str, color))
            ET.SubElement(material, 'diffuse').text = ' '.join(map(str, color))


def generate_world(seed: int, obstacle_count: int = 18) -> str:
    root = ET.Element('sdf', {'version': '1.9'})
    world = ET.SubElement(root, 'world', {'name': 'collaborative_slam'})

    physics = ET.SubElement(world, 'physics', {'name': 'default_physics', 'type': 'ignored'})
    ET.SubElement(physics, 'max_step_size').text = '0.001'
    ET.SubElement(physics, 'real_time_factor').text = '1.0'
    for filename, name in (
        ('gz-sim-physics-system', 'gz::sim::systems::Physics'),
        ('gz-sim-user-commands-system', 'gz::sim::systems::UserCommands'),
        ('gz-sim-scene-broadcaster-system', 'gz::sim::systems::SceneBroadcaster'),
        ('gz-sim-sensors-system', 'gz::sim::systems::Sensors'),
    ):
        plugin = ET.SubElement(world, 'plugin', {'filename': filename, 'name': name})
        if name == 'gz::sim::systems::Sensors':
            ET.SubElement(plugin, 'render_engine').text = 'ogre2'
    ET.SubElement(
        world,
        'plugin',
        {'filename': 'gz-sim-imu-system', 'name': 'gz::sim::systems::Imu'},
    )

    light = ET.SubElement(world, 'light', {'name': 'sun', 'type': 'directional'})
    ET.SubElement(light, 'cast_shadows').text = 'true'
    ET.SubElement(light, 'pose').text = '0 0 10 0 0 0'
    ET.SubElement(light, 'diffuse').text = '0.8 0.8 0.8 1'
    ET.SubElement(light, 'specular').text = '0.2 0.2 0.2 1'
    ET.SubElement(light, 'direction').text = '-0.5 0.1 -0.9'

    ground = ET.SubElement(world, 'model', {'name': 'ground_plane'})
    ET.SubElement(ground, 'static').text = 'true'
    ground_link = ET.SubElement(ground, 'link', {'name': 'link'})
    for geometry_name in ('collision', 'visual'):
        geometry_element = ET.SubElement(ground_link, geometry_name, {'name': geometry_name})
        geometry = ET.SubElement(geometry_element, 'geometry')
        plane = ET.SubElement(geometry, 'plane')
        ET.SubElement(plane, 'normal').text = '0 0 1'
        ET.SubElement(plane, 'size').text = '100 100'
        if geometry_name == 'visual':
            material = ET.SubElement(geometry_element, 'material')
            ET.SubElement(material, 'ambient').text = '0.7 0.7 0.7 1'
            ET.SubElement(material, 'diffuse').text = '0.7 0.7 0.7 1'

    half_width = WORLD_WIDTH / 2
    half_height = WORLD_HEIGHT / 2
    _add_box_model(
        world, 'wall_north', 0, half_height - WALL_THICKNESS / 2,
        WORLD_WIDTH, WALL_THICKNESS, WALL_HEIGHT, (0.3, 0.3, 0.3, 1),
    )
    _add_box_model(
        world, 'wall_south', 0, -half_height + WALL_THICKNESS / 2,
        WORLD_WIDTH, WALL_THICKNESS, WALL_HEIGHT, (0.3, 0.3, 0.3, 1),
    )
    _add_box_model(
        world, 'wall_east', half_width - WALL_THICKNESS / 2, 0,
        WALL_THICKNESS, WORLD_HEIGHT, WALL_HEIGHT, (0.3, 0.3, 0.3, 1),
    )
    _add_box_model(
        world, 'wall_west', -half_width + WALL_THICKNESS / 2, 0,
        WALL_THICKNESS, WORLD_HEIGHT, WALL_HEIGHT, (0.3, 0.3, 0.3, 1),
    )

    for index, obstacle in enumerate(generate_obstacles(seed, obstacle_count)):
        _add_box_model(
            world,
            f'obstacle_{index:02d}',
            obstacle.x,
            obstacle.y,
            obstacle.width,
            obstacle.depth,
            OBSTACLE_HEIGHT,
            (0.45, 0.45, 0.5, 1),
        )

    ET.indent(root, space='  ')
    return ET.tostring(root, encoding='unicode', xml_declaration=True) + '\n'
