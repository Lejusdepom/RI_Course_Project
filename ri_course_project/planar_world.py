"""Static 2D geometry extracted from the simulation world SDF."""

import math
import xml.etree.ElementTree as ET
from dataclasses import dataclass
from pathlib import Path

import numpy as np

from ri_course_project.robot_interface import SPAWN_CLEARANCE_RADIUS


@dataclass(frozen=True)
class Box:
    center_x: float
    center_y: float
    width: float
    depth: float
    yaw: float = 0.0

    def __post_init__(self) -> None:
        if self.width <= 0.0 or self.depth <= 0.0:
            raise ValueError('Box dimensions must be positive')
        for value in (self.center_x, self.center_y, self.width, self.depth, self.yaw):
            if not math.isfinite(value):
                raise ValueError('Box values must be finite')

    def corners(self) -> list[tuple[float, float]]:
        half_width = self.width / 2.0
        half_depth = self.depth / 2.0
        cosine = math.cos(self.yaw)
        sine = math.sin(self.yaw)
        result = []
        for local_x, local_y in (
            (-half_width, -half_depth),
            (half_width, -half_depth),
            (half_width, half_depth),
            (-half_width, half_depth),
        ):
            result.append((
                self.center_x + cosine * local_x - sine * local_y,
                self.center_y + sine * local_x + cosine * local_y,
            ))
        return result

    def bounds(self) -> tuple[float, float, float, float]:
        corners = self.corners()
        xs = [x for x, _ in corners]
        ys = [y for _, y in corners]
        return min(xs), max(xs), min(ys), max(ys)

    def ray_distance(
        self,
        origin_x: float,
        origin_y: float,
        direction_x: float,
        direction_y: float,
        max_range: float,
    ) -> float:
        """Distance from ``origin`` to the box along a unit direction, or inf."""
        relative_x = origin_x - self.center_x
        relative_y = origin_y - self.center_y
        cosine = math.cos(-self.yaw)
        sine = math.sin(-self.yaw)
        local_origin_x = cosine * relative_x - sine * relative_y
        local_origin_y = sine * relative_x + cosine * relative_y
        local_direction_x = cosine * direction_x - sine * direction_y
        local_direction_y = sine * direction_x + cosine * direction_y

        t_min = 0.0
        t_max = max_range
        for origin, direction, half_size in (
            (local_origin_x, local_direction_x, self.width / 2.0),
            (local_origin_y, local_direction_y, self.depth / 2.0),
        ):
            if abs(direction) < 1e-12:
                if origin < -half_size or origin > half_size:
                    return math.inf
                continue

            t1 = (-half_size - origin) / direction
            t2 = (half_size - origin) / direction
            if t1 > t2:
                t1, t2 = t2, t1
            t_min = max(t_min, t1)
            t_max = min(t_max, t2)
            if t_min > t_max:
                return math.inf

        if t_min > max_range or t_max < 0.0:
            return math.inf
        return t_min


class PlanarWorld:
    def __init__(self, boxes: tuple[Box, ...] | list[Box] = ()) -> None:
        self.boxes = tuple(boxes)
        self._centers = np.array(
            [(box.center_x, box.center_y) for box in self.boxes],
            dtype=float,
        ).reshape((-1, 2))
        self._half_sizes = np.array(
            [(box.width / 2.0, box.depth / 2.0) for box in self.boxes],
            dtype=float,
        ).reshape((-1, 2))
        self._cosines = np.array(
            [math.cos(box.yaw) for box in self.boxes], dtype=float
        )
        self._sines = np.array(
            [math.sin(box.yaw) for box in self.boxes], dtype=float
        )

    @classmethod
    def from_sdf(cls, sdf_text: str) -> 'PlanarWorld':
        root = ET.fromstring(sdf_text)
        world = root if root.tag == 'world' else root.find('world')
        if world is None:
            raise ValueError('The SDF file has no world element')

        boxes: list[Box] = []
        for model in world.findall('model'):
            static = (model.findtext('static') or '').strip().lower()
            if static != 'true':
                continue

            model_pose = _parse_pose(model.find('pose'))
            model_x, model_y = model_pose[0], model_pose[1]
            model_yaw = model_pose[5]

            for link in model.findall('link'):
                link_pose = _parse_pose(link.find('pose'))
                link_x, link_y, link_yaw = _compose_pose(
                    model_x, model_y, model_yaw, link_pose
                )
                for collision in link.findall('collision'):
                    collision_pose = _parse_pose(collision.find('pose'))
                    box_x, box_y, box_yaw = _compose_pose(
                        link_x, link_y, link_yaw, collision_pose
                    )
                    box_element = collision.find('geometry/box')
                    if box_element is None:
                        continue
                    size_element = box_element.find('size')
                    if size_element is None or not size_element.text:
                        continue
                    values = [float(value) for value in size_element.text.split()]
                    if len(values) < 2 or not all(
                        math.isfinite(value) for value in values[:2]
                    ):
                        raise ValueError('Invalid box size in SDF')
                    boxes.append(
                        Box(box_x, box_y, values[0], values[1], box_yaw)
                    )

        return cls(boxes)

    def raycast(
        self,
        origin_x: float,
        origin_y: float,
        angle: float,
        max_range: float,
        min_range: float = 0.0,
    ) -> float:
        if max_range <= 0.0:
            return math.inf
        direction_x = math.cos(angle)
        direction_y = math.sin(angle)
        nearest = math.inf
        for box in self.boxes:
            distance = box.ray_distance(
                origin_x,
                origin_y,
                direction_x,
                direction_y,
                max_range,
            )
            if distance < nearest:
                nearest = distance
        if nearest > max_range or not math.isfinite(nearest):
            return math.inf
        return max(nearest, min_range)

    def raycast_many(
        self,
        origin_x: float,
        origin_y: float,
        angles: list[float],
        max_range: float,
        min_range: float = 0.0,
    ) -> list[float]:
        """Vectorized ray cast for all lidar beams at once."""
        if max_range <= 0.0:
            return [math.inf] * len(angles)
        if not self.boxes:
            return [math.inf] * len(angles)

        angles_array = np.asarray(angles, dtype=float)
        directions_x = np.cos(angles_array)[np.newaxis, :]
        directions_y = np.sin(angles_array)[np.newaxis, :]

        relative_x = (origin_x - self._centers[:, 0])[:, np.newaxis]
        relative_y = (origin_y - self._centers[:, 1])[:, np.newaxis]
        half_width = self._half_sizes[:, 0][:, np.newaxis]
        half_depth = self._half_sizes[:, 1][:, np.newaxis]
        cosine = self._cosines[:, np.newaxis]
        sine = self._sines[:, np.newaxis]

        local_origin_x = cosine * relative_x + sine * relative_y
        local_origin_y = -sine * relative_x + cosine * relative_y
        local_direction_x = cosine * directions_x + sine * directions_y
        local_direction_y = -sine * directions_x + cosine * directions_y

        t_min = np.zeros(
            (len(self.boxes), len(angles_array)), dtype=float
        )
        t_max = np.full_like(t_min, float(max_range))
        valid = np.ones(t_min.shape, dtype=bool)

        for origin, direction, half_size in (
            (local_origin_x, local_direction_x, half_width),
            (local_origin_y, local_direction_y, half_depth),
        ):
            parallel = np.abs(direction) < 1e-12
            safe_direction = np.where(parallel, 1.0, direction)
            first = (-half_size - origin) / safe_direction
            second = (half_size - origin) / safe_direction
            t_low = np.minimum(first, second)
            t_high = np.maximum(first, second)

            inside = np.abs(origin) <= half_size
            t_low = np.where(parallel, np.where(inside, -np.inf, np.inf), t_low)
            t_high = np.where(parallel, np.where(inside, np.inf, -np.inf), t_high)
            valid &= (t_low <= t_high)

            t_min = np.maximum(t_min, t_low)
            t_max = np.minimum(t_max, t_high)

        valid &= t_min <= t_max
        distances = np.where(valid, t_min, np.inf)
        nearest = np.min(distances, axis=0)
        nearest = np.where(nearest > max_range, np.inf, nearest)
        if min_range > 0.0:
            nearest = np.where(
                np.isfinite(nearest), np.maximum(nearest, min_range), np.inf
            )
        return [float(distance) for distance in nearest]

    def bounds(self) -> tuple[float, float, float, float]:
        if not self.boxes:
            return 0.0, 0.0, 0.0, 0.0
        bounds = [box.bounds() for box in self.boxes]
        return (
            min(item[0] for item in bounds),
            max(item[1] for item in bounds),
            min(item[2] for item in bounds),
            max(item[3] for item in bounds),
        )


def load_world_file(path: str | Path) -> PlanarWorld:
    return PlanarWorld.from_sdf(Path(path).read_text(encoding='utf-8'))


def find_spawn_positions(
    world: PlanarWorld,
    proposed: list[tuple[float, float]] | tuple[tuple[float, float], ...],
) -> list[tuple[float, float]]:
    """Keep safe poses or find the nearest free 5 cm grid point inside the world."""
    radius = SPAWN_CLEARANCE_RADIUS
    min_x, max_x, min_y, max_y = world.bounds()
    if (
        not world.boxes
        or max_x - min_x < 2 * radius
        or max_y - min_y < 2 * radius
    ):
        raise ValueError('World has no bounded area for a free spawn')

    def clear_mask(xs: np.ndarray, ys: np.ndarray) -> np.ndarray:
        clear = (
            (xs >= min_x + radius) & (xs <= max_x - radius)
            & (ys >= min_y + radius) & (ys <= max_y - radius)
        )
        for box in world.boxes:
            dx, dy = xs - box.center_x, ys - box.center_y
            cosine, sine = math.cos(box.yaw), math.sin(box.yaw)
            local_x = cosine * dx + sine * dy
            local_y = -sine * dx + cosine * dy
            nearest_x = np.maximum(np.abs(local_x) - box.width / 2, 0.0)
            nearest_y = np.maximum(np.abs(local_y) - box.depth / 2, 0.0)
            clear &= nearest_x**2 + nearest_y**2 >= radius**2
        return clear

    positions: list[tuple[float, float]] = []
    candidates: tuple[np.ndarray, np.ndarray] | None = None
    for x, y in proposed:
        if not math.isfinite(x) or not math.isfinite(y):
            raise ValueError('Proposed spawn positions must be finite')

        def separated(xs: np.ndarray, ys: np.ndarray) -> np.ndarray:
            result = np.ones(xs.shape, dtype=bool)
            for other_x, other_y in positions:
                result &= (
                    (xs - other_x)**2 + (ys - other_y)**2 >= (2 * radius)**2
                )
            return result

        xs, ys = np.array([x]), np.array([y])
        if (clear_mask(xs, ys) & separated(xs, ys))[0]:
            positions.append((x, y))
            continue

        if candidates is None:
            grid_x, grid_y = np.meshgrid(
                np.arange(min_x + radius, max_x - radius, 0.05),
                np.arange(min_y + radius, max_y - radius, 0.05),
            )
            xs, ys = grid_x.ravel(), grid_y.ravel()
            clear = clear_mask(xs, ys)
            candidates = xs[clear], ys[clear]
        xs, ys = candidates
        available = separated(xs, ys)
        if not np.any(available):
            raise ValueError(f'Could not find a free spawn near ({x:.2f}, {y:.2f})')
        available_x, available_y = xs[available], ys[available]
        nearest = int(np.argmin((available_x - x)**2 + (available_y - y)**2))
        positions.append((
            float(available_x[nearest]), float(available_y[nearest])
        ))

    return positions


def _parse_pose(element: ET.Element | None) -> tuple[float, ...]:
    if element is None or not element.text or not element.text.strip():
        return (0.0, 0.0, 0.0, 0.0, 0.0, 0.0)
    values = tuple(float(value) for value in element.text.split())
    if len(values) != 6 or not all(math.isfinite(value) for value in values):
        raise ValueError('Expected a six-value finite SDF pose')
    return values


def _compose_pose(
    parent_x: float,
    parent_y: float,
    parent_yaw: float,
    local_pose: tuple[float, ...],
) -> tuple[float, float, float]:
    local_x, local_y, local_yaw = local_pose[0], local_pose[1], local_pose[5]
    cosine = math.cos(parent_yaw)
    sine = math.sin(parent_yaw)
    return (
        parent_x + cosine * local_x - sine * local_y,
        parent_y + sine * local_x + cosine * local_y,
        parent_yaw + local_yaw,
    )
