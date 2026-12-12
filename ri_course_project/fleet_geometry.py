"""Geometry helpers for comparing and aligning independent robot maps.

Each robot runs its own ``slam_toolbox`` instance, so every map lives in a
different ``robot_N/map`` frame.  This module extracts straight wall segments
from an occupancy grid and matches them across robots using descriptors that
are invariant to translation and rotation.  The result is a rigid 2-D
transform that maps one map frame onto another, which is exactly what is
needed to draw a hypothesis and to plan a rendezvous.

Only the standard scientific stack already used by the project is required
(``numpy`` and ``opencv``); no extra SLAM or planning package is needed.
"""

from __future__ import annotations

import heapq
import math
from dataclasses import dataclass

import cv2
import numpy as np

FREE_THRESHOLD = 40
OCCUPIED_THRESHOLD = 50


def wrap_pi(angle: float) -> float:
    """Wrap an angle to ``(-pi, pi]``."""
    return math.atan2(math.sin(angle), math.cos(angle))


def canonical_angle(angle: float) -> float:
    """Angle of an *undirected* line, wrapped to ``[-pi/2, pi/2)``."""
    wrapped = wrap_pi(angle)
    if wrapped >= math.pi / 2:
        wrapped -= math.pi
    elif wrapped < -math.pi / 2:
        wrapped += math.pi
    return wrapped


@dataclass(frozen=True)
class Segment:
    """A straight wall segment in map coordinates."""

    x1: float
    y1: float
    x2: float
    y2: float

    @property
    def midpoint(self) -> np.ndarray:
        return np.array([(self.x1 + self.x2) / 2.0, (self.y1 + self.y2) / 2.0])

    @property
    def length(self) -> float:
        return math.hypot(self.x2 - self.x1, self.y2 - self.y1)

    @property
    def angle(self) -> float:
        return canonical_angle(math.atan2(self.y2 - self.y1, self.x2 - self.x1))

    def endpoints(self) -> tuple[np.ndarray, np.ndarray]:
        return np.array([self.x1, self.y1]), np.array([self.x2, self.y2])


@dataclass(frozen=True)
class Transform2D:
    """Rigid transform ``p_out = R(angle) @ p_in + translation``."""

    angle: float
    tx: float
    ty: float

    def apply(self, points: np.ndarray) -> np.ndarray:
        points = np.asarray(points, dtype=float)
        single = points.ndim == 1
        points = np.atleast_2d(points)
        cosine = math.cos(self.angle)
        sine = math.sin(self.angle)
        rotated = np.column_stack((
            cosine * points[:, 0] - sine * points[:, 1],
            sine * points[:, 0] + cosine * points[:, 1],
        ))
        result = rotated + np.array([self.tx, self.ty])
        return result[0] if single else result

    def inverse(self) -> 'Transform2D':
        cosine = math.cos(self.angle)
        sine = math.sin(self.angle)
        tx = -(cosine * self.tx + sine * self.ty)
        ty = -(-sine * self.tx + cosine * self.ty)
        return Transform2D(-self.angle, tx, ty)

    def compose(self, other: 'Transform2D') -> 'Transform2D':
        """Return ``self ∘ other`` (apply ``other`` first, then ``self``)."""
        translation = self.apply(np.array([other.tx, other.ty]))
        return Transform2D(
            self.angle + other.angle,
            float(translation[0]),
            float(translation[1]),
        )


def pose_transform(x: float, y: float, yaw: float) -> Transform2D:
    return Transform2D(yaw, x, y)


def _grid_array(grid) -> np.ndarray | None:
    width = int(grid.info.width)
    height = int(grid.info.height)
    if width == 0 or height == 0 or len(grid.data) != width * height:
        return None
    return np.asarray(grid.data, dtype=np.int16).reshape(height, width)


def extract_segments(
    grid,
    min_length: float = 0.35,
    max_segments: int = 30,
) -> list[Segment]:
    """Extract straight occupied-wall segments from one occupancy grid."""
    data = _grid_array(grid)
    if data is None:
        return []
    height, width = data.shape
    resolution = float(grid.info.resolution)
    if resolution <= 0.0:
        return []
    origin = grid.info.origin.position

    occupied = (data >= OCCUPIED_THRESHOLD).astype(np.uint8) * 255
    if not occupied.any():
        return []

    # Image row 0 is the top of the map, i.e. the largest world y.  A small
    # dilation reconnects walls that the occupancy grid left dotted.
    image = cv2.flip(occupied, 0)
    image = cv2.dilate(image, np.ones((3, 3), np.uint8), iterations=1)

    lines = cv2.HoughLinesP(
        image,
        rho=1,
        theta=math.pi / 180.0,
        threshold=18,
        minLineLength=max(6, int(min_length / resolution)),
        maxLineGap=max(4, int(0.20 / resolution)),
    )
    if lines is None:
        return []

    segments: list[Segment] = []
    for x1, y1, x2, y2 in lines[:, 0, :]:
        # cv2 image pixel -> world coordinates.  ``row`` is measured from the
        # top of the flipped image, so flip it back into grid coordinates.
        wx1 = origin.x + (float(x1) + 0.5) * resolution
        wy1 = origin.y + (height - 1 - float(y1) + 0.5) * resolution
        wx2 = origin.x + (float(x2) + 0.5) * resolution
        wy2 = origin.y + (height - 1 - float(y2) + 0.5) * resolution
        segment = Segment(wx1, wy1, wx2, wy2)
        if segment.length >= min_length:
            segments.append(segment)

    if not segments:
        return []

    # Merge near-duplicate Hough detections (same line, similar offset).
    segments.sort(key=lambda item: item.length, reverse=True)
    buckets: dict[tuple[int, int], Segment] = {}
    for segment in segments:
        angle = segment.angle
        offset = -math.sin(angle) * segment.midpoint[0] + math.cos(angle) * segment.midpoint[1]
        key = (round(angle / (math.pi / 18.0)), round(offset / 0.20))
        buckets.setdefault(key, segment)

    merged = sorted(buckets.values(), key=lambda item: item.length, reverse=True)
    return merged[:max_segments]


def _pair_descriptors(segments: list[Segment]) -> tuple[np.ndarray, np.ndarray]:
    """Relative pose of every ordered segment pair, in segment i's frame."""
    count = len(segments)
    descriptors = []
    indices = []
    for i in range(count):
        for j in range(count):
            if i == j:
                continue
            first = segments[i]
            second = segments[j]
            delta = second.midpoint - first.midpoint
            distance = float(np.hypot(delta[0], delta[1]))
            if distance < 0.25 or distance > 8.0:
                continue
            angle = first.angle
            cosine = math.cos(-angle)
            sine = math.sin(-angle)
            u = cosine * delta[0] - sine * delta[1]
            v = sine * delta[0] + cosine * delta[1]
            descriptors.append((
                u,
                v,
                canonical_angle(second.angle - first.angle),
                first.length,
                second.length,
            ))
            indices.append((i, j))
    if not descriptors:
        return np.empty((0, 5)), np.empty((0, 2), dtype=int)
    return np.asarray(descriptors, dtype=float), np.asarray(indices, dtype=int)


@dataclass
class MatchResult:
    transform: Transform2D
    matches: int
    matched_length: float
    correspondences: list[tuple[int, int]]


def _score_transform(
    transform: Transform2D,
    first: list[Segment],
    second: list[Segment],
    distance_tolerance: float,
    angle_tolerance: float,
    length_tolerance: float,
) -> tuple[int, float, list[tuple[int, int]]]:
    """How many segments of ``first`` are explained by transforming ``second``."""
    second_midpoints = np.asarray([segment.midpoint for segment in second])
    transformed = transform.apply(second_midpoints)
    second_angles = np.asarray([segment.angle for segment in second])
    second_lengths = np.asarray([segment.length for segment in second])

    order = sorted(range(len(first)), key=lambda index: first[index].length, reverse=True)
    used: set[int] = set()
    correspondences: list[tuple[int, int]] = []
    matched_length = 0.0

    for i in order:
        delta = transformed - first[i].midpoint
        distances = np.hypot(delta[:, 0], delta[:, 1])
        angle_errors = np.abs(np.vectorize(canonical_angle)(
            second_angles + transform.angle - first[i].angle
        ))
        length_errors = np.abs(second_lengths - first[i].length)
        valid = (
            (distances <= distance_tolerance)
            & (angle_errors <= angle_tolerance)
            & (length_errors <= length_tolerance)
        )
        if not valid.any():
            continue
        candidates = np.where(valid)[0]
        best = int(candidates[np.argmin(distances[candidates])])
        if best in used:
            continue
        used.add(best)
        correspondences.append((i, best))
        matched_length += first[i].length

    return len(correspondences), matched_length, correspondences


def _refine(
    first: list[Segment],
    second: list[Segment],
    correspondences: list[tuple[int, int]],
    candidate: Transform2D,
) -> Transform2D:
    sum_sin = 0.0
    sum_cos = 0.0
    for i, j in correspondences:
        # Segment orientations are undirected, so refine the *residual*
        # around the candidate instead of re-estimating from scratch (which
        # could flip the whole map by 180 degrees).
        residual = canonical_angle(
            first[i].angle - second[j].angle - candidate.angle
        )
        weight = max(0.1, first[i].length)
        sum_sin += weight * math.sin(residual)
        sum_cos += weight * math.cos(residual)
    angle = candidate.angle + math.atan2(sum_sin, sum_cos)
    cosine = math.cos(angle)
    sine = math.sin(angle)
    translations = []
    for i, j in correspondences:
        first_midpoint = first[i].midpoint
        second_midpoint = second[j].midpoint
        translations.append((
            first_midpoint[0] - (cosine * second_midpoint[0] - sine * second_midpoint[1]),
            first_midpoint[1] - (sine * second_midpoint[0] + cosine * second_midpoint[1]),
        ))
    translation = np.mean(np.asarray(translations), axis=0)
    return Transform2D(angle, float(translation[0]), float(translation[1]))


def estimate_transform(
    first: list[Segment],
    second: list[Segment],
    distance_tolerance: float = 0.35,
    angle_tolerance: float = 0.20,
    length_tolerance: float = 0.45,
    candidate_limit: int = 160,
) -> MatchResult | None:
    """Find the rigid transform mapping ``second``'s map onto ``first``'s map.

    Segment *pairs* are described by the relative pose of their midpoints in
    the first segment's local frame.  Those descriptors do not change when a
    whole map is translated or rotated, so identical wall layouts produce
    near-identical descriptors.  Candidate transforms are then scored against
    every segment, which rejects accidental single-segment matches.

    Kept as a lightweight fallback; the coordinator uses :func:`align_maps`,
    which scores against full maps rather than only matched segments.
    """
    if len(first) < 2 or len(second) < 2:
        return None

    descriptors_a, indices_a = _pair_descriptors(first)
    descriptors_b, indices_b = _pair_descriptors(second)
    if descriptors_a.size == 0 or descriptors_b.size == 0:
        return None

    delta_u = np.abs(descriptors_a[:, None, 0] - descriptors_b[None, :, 0])
    delta_v = np.abs(descriptors_a[:, None, 1] - descriptors_b[None, :, 1])
    delta_angle = np.abs(np.vectorize(wrap_pi)(
        descriptors_a[:, None, 2] - descriptors_b[None, :, 2]
    ))
    delta_length_a = np.abs(descriptors_a[:, None, 3] - descriptors_b[None, :, 3])
    delta_length_b = np.abs(descriptors_a[:, None, 4] - descriptors_b[None, :, 4])

    valid = (
        (delta_u <= distance_tolerance)
        & (delta_v <= distance_tolerance)
        & (delta_angle <= angle_tolerance)
        & (delta_length_a <= length_tolerance)
        & (delta_length_b <= length_tolerance)
    )
    if not valid.any():
        return None

    cost = (
        (delta_u / max(distance_tolerance, 1e-6)) ** 2
        + (delta_v / max(distance_tolerance, 1e-6)) ** 2
        + (delta_angle / max(angle_tolerance, 1e-6)) ** 2
        + (delta_length_a / max(length_tolerance, 1e-6)) ** 2
        + (delta_length_b / max(length_tolerance, 1e-6)) ** 2
    )
    pair_indices = np.argwhere(valid)
    pair_costs = cost[valid]
    order = np.argsort(pair_costs)[:candidate_limit]

    best: MatchResult | None = None
    seen: set[tuple[int, int, int, int]] = set()
    for pair_index in order:
        a_index, b_index = pair_indices[pair_index]
        i, _j = indices_a[a_index]
        k, _l = indices_b[b_index]
        key = (int(i), int(_j), int(k), int(_l))
        if key in seen:
            continue
        seen.add(key)

        base_angle = wrap_pi(first[i].angle - second[k].angle)
        first_midpoint = first[i].midpoint
        second_midpoint = second[k].midpoint

        for angle in (base_angle, wrap_pi(base_angle + math.pi)):
            cosine = math.cos(angle)
            sine = math.sin(angle)
            tx = first_midpoint[0] - (
                cosine * second_midpoint[0] - sine * second_midpoint[1]
            )
            ty = first_midpoint[1] - (
                sine * second_midpoint[0] + cosine * second_midpoint[1]
            )
            transform = Transform2D(angle, float(tx), float(ty))
            matches, matched_length, correspondences = _score_transform(
                transform,
                first,
                second,
                distance_tolerance,
                angle_tolerance,
                length_tolerance,
            )
            if matches < 2:
                continue
            refined = _refine(first, second, correspondences, transform)
            refined_matches, refined_length, refined_correspondences = _score_transform(
                refined,
                first,
                second,
                distance_tolerance,
                angle_tolerance,
                length_tolerance,
            )
            if (
                best is None
                or (refined_matches, refined_length)
                > (best.matches, best.matched_length)
            ):
                best = MatchResult(
                    refined,
                    refined_matches,
                    refined_length,
                    refined_correspondences,
                )

    return best


def occupied_points(grid, max_points: int = 2000) -> np.ndarray:
    """World coordinates of occupied cells, downsampled for visualisation."""
    data = _grid_array(grid)
    if data is None:
        return np.empty((0, 2))
    rows, cols = np.nonzero(data >= OCCUPIED_THRESHOLD)
    if rows.size == 0:
        return np.empty((0, 2))
    resolution = float(grid.info.resolution)
    origin = grid.info.origin.position
    points = np.column_stack((
        origin.x + (cols + 0.5) * resolution,
        origin.y + (rows + 0.5) * resolution,
    ))
    if len(points) > max_points:
        stride = int(math.ceil(len(points) / max_points))
        points = points[::stride]
    return points


def alignment_score(
    grid,
    points: np.ndarray,
    radius: int = 1,
) -> tuple[float, int]:
    """Fraction of transformed occupied points that land on known obstacles.

    Points that fall into unknown cells of ``grid`` are ignored; only the
    known part of the map is used.  The returned integer is the number of
    points that could be evaluated, so the caller can require a minimum
    amount of overlap before trusting a transform.
    """
    data = _grid_array(grid)
    if data is None or len(points) == 0:
        return 0.0, 0
    height, width = data.shape
    resolution = float(grid.info.resolution)
    origin = grid.info.origin.position
    if resolution <= 0.0:
        return 0.0, 0

    hits = 0
    known = 0
    for x, y in np.asarray(points, dtype=float):
        col = int(math.floor((x - origin.x) / resolution))
        row = int(math.floor((y - origin.y) / resolution))
        if col < 0 or row < 0 or col >= width or row >= height:
            continue
        row_min = max(0, row - radius)
        row_max = min(height, row + radius + 1)
        col_min = max(0, col - radius)
        col_max = min(width, col + radius + 1)
        patch = data[row_min:row_max, col_min:col_max]
        if (patch >= OCCUPIED_THRESHOLD).any():
            hits += 1
        elif (patch >= 0).all():
            # Known free space where the other map claims a wall: a strong
            # indication that the transform is wrong.  Count it as a miss.
            pass
        else:
            # Mostly unknown: the maps simply do not overlap here.
            continue
        known += 1
    if known == 0:
        return 0.0, 0
    return hits / known, known


def _rasterize(
    points: np.ndarray,
    origin: np.ndarray,
    resolution: float,
    shape: tuple[int, int],
) -> np.ndarray:
    """Binary occupancy image of a point set on a fixed canvas."""
    image = np.zeros(shape, dtype=np.uint8)
    if len(points) == 0:
        return image
    cols = np.floor((points[:, 0] - origin[0]) / resolution).astype(int)
    rows = np.floor((points[:, 1] - origin[1]) / resolution).astype(int)
    valid = (
        (cols >= 0) & (cols < shape[1]) & (rows >= 0) & (rows < shape[0])
    )
    image[rows[valid], cols[valid]] = 1
    return image


def _correlate_translation(
    first_points: np.ndarray,
    second_points: np.ndarray,
    resolution: float,
) -> tuple[float, float]:
    """Translation that best overlaps ``second_points`` onto ``first_points``.

    Both point sets are expressed in the same frame (the second one already
    rotated by the candidate angle).  A padded FFT cross-correlation finds
    the shift with the most shared occupied cells, which is robust to the
    dotted/noisy walls produced by independent SLAM runs.
    """
    all_points = np.vstack((first_points, second_points))
    low = all_points.min(axis=0) - 1.0
    high = all_points.max(axis=0) + 1.0
    width = int(math.ceil((high[0] - low[0]) / resolution)) + 1
    height = int(math.ceil((high[1] - low[1]) / resolution)) + 1
    if width < 2 or height < 2:
        return 0.0, 0.0

    first_image = _rasterize(
        first_points, low, resolution, (height, width)
    ).astype(np.float32)
    second_image = _rasterize(
        second_points, low, resolution, (height, width)
    ).astype(np.float32)
    first_image = cv2.GaussianBlur(first_image, (0, 0), 1.0)
    second_image = cv2.GaussianBlur(second_image, (0, 0), 1.0)

    padded = (
        cv2.getOptimalDFTSize(2 * height - 1),
        cv2.getOptimalDFTSize(2 * width - 1),
    )
    spectrum_first = np.fft.rfft2(first_image, s=padded)
    spectrum_second = np.fft.rfft2(second_image, s=padded)
    correlation = np.fft.irfft2(
        spectrum_first * np.conj(spectrum_second), s=padded
    )
    peak = np.unravel_index(int(np.argmax(correlation)), correlation.shape)
    shift_row = peak[0] if peak[0] <= padded[0] // 2 else peak[0] - padded[0]
    shift_col = peak[1] if peak[1] <= padded[1] // 2 else peak[1] - padded[1]
    return shift_col * resolution, shift_row * resolution


def align_maps(
    first_grid,
    second_grid,
    first_segments: list[Segment] | None = None,
    second_segments: list[Segment] | None = None,
    distance_tolerance: float = 0.35,
    angle_tolerance: float = 0.20,
    length_tolerance: float = 0.45,
    resolution: float = 0.10,
    max_points: int = 1500,
) -> MatchResult | None:
    """Register ``second_grid``'s map frame onto ``first_grid``'s map frame.

    Unlike the segment-pair matcher, this scores a candidate transform against
    *all* occupied cells of both maps, so an accidental match of a couple of
    long walls (which is common in a rectangular world) cannot win.  The
    pipeline is:

    1. sweep candidate rotations (coarse, then refined around the best one);
    2. find the translation for each rotation by FFT cross-correlation;
    3. rank candidates by the fraction of the second map's walls that land on
       the first map's walls;
    4. refine the winner and compute segment correspondences for display.
    """
    first_points = occupied_points(first_grid, max_points=max_points)
    second_points = occupied_points(second_grid, max_points=max_points)
    if len(first_points) < 10 or len(second_points) < 10:
        return None

    first_mask = _grid_array(first_grid)
    if first_mask is None:
        return None
    first_mask = first_mask >= OCCUPIED_THRESHOLD
    first_hits = cv2.dilate(
        first_mask.astype(np.uint8), np.ones((3, 3), np.uint8)
    ).astype(bool)
    height, width = first_hits.shape
    first_resolution = float(first_grid.info.resolution)
    first_origin = first_grid.info.origin.position
    if first_resolution <= 0.0:
        return None

    def score(transform: Transform2D) -> tuple[float, float]:
        transformed = transform.apply(second_points)
        cols = np.floor(
            (transformed[:, 0] - first_origin.x) / first_resolution
        ).astype(int)
        rows = np.floor(
            (transformed[:, 1] - first_origin.y) / first_resolution
        ).astype(int)
        inside = (
            (cols >= 0) & (cols < width) & (rows >= 0) & (rows < height)
        )
        evaluated = int(inside.sum())
        if evaluated == 0:
            return 0.0, 0.0
        hits = int(first_hits[rows[inside], cols[inside]].sum())
        recall = hits / len(second_points)
        precision = hits / evaluated
        return recall, precision

    def build(angle: float) -> tuple[float, float, float, float]:
        rotated = Transform2D(angle, 0.0, 0.0).apply(second_points)
        tx, ty = _correlate_translation(first_points, rotated, resolution)
        transform = Transform2D(angle, tx, ty)
        recall, precision = score(transform)
        return recall, precision, tx, ty

    # Coarse rotation sweep.  Some redundancy is intentional: the correlation
    # peak of a wrong rotation can still look plausible, so every rotation is
    # evaluated against the full map before refining.
    best: tuple[float, float, float, float, float] | None = None
    coarse_step = math.pi / 14.0
    coarse_angles = np.arange(-math.pi, math.pi, coarse_step)
    for angle in coarse_angles:
        recall, precision, tx, ty = build(float(angle))
        if best is None or recall > best[0]:
            best = (recall, precision, float(angle), tx, ty)
    if best is None:
        return None

    best_angle = best[2]
    for offset in np.linspace(-coarse_step, coarse_step, 9):
        angle = float(best_angle + offset)
        recall, precision, tx, ty = build(angle)
        if recall > best[0]:
            best = (recall, precision, angle, tx, ty)

    recall, precision, angle, tx, ty = best
    # Fine translation search around the correlation peak.
    for dx in np.linspace(-0.15, 0.15, 7):
        for dy in np.linspace(-0.15, 0.15, 7):
            candidate = Transform2D(angle, tx + float(dx), ty + float(dy))
            candidate_recall, candidate_precision = score(candidate)
            if candidate_recall > recall:
                recall, precision = candidate_recall, candidate_precision
                tx, ty = candidate.tx, candidate.ty

    transform = Transform2D(angle, tx, ty)

    if first_segments is None:
        first_segments = extract_segments(first_grid)
    if second_segments is None:
        second_segments = extract_segments(second_grid)
    if len(first_segments) < 2 or len(second_segments) < 2:
        return MatchResult(transform, 0, 0.0, [])

    matches, matched_length, correspondences = _score_transform(
        transform,
        first_segments,
        second_segments,
        distance_tolerance,
        angle_tolerance,
        length_tolerance,
    )
    return MatchResult(transform, matches, matched_length, correspondences)


def world_to_cell(grid, x: float, y: float) -> tuple[int, int] | None:
    width = int(grid.info.width)
    height = int(grid.info.height)
    resolution = float(grid.info.resolution)
    if width == 0 or height == 0 or resolution <= 0.0:
        return None
    origin = grid.info.origin.position
    col = int(math.floor((x - origin.x) / resolution))
    row = int(math.floor((y - origin.y) / resolution))
    if col < 0 or row < 0 or col >= width or row >= height:
        return None
    return row, col


def cell_to_world(grid, row: int, col: int) -> tuple[float, float]:
    resolution = float(grid.info.resolution)
    origin = grid.info.origin.position
    return (
        origin.x + (col + 0.5) * resolution,
        origin.y + (row + 0.5) * resolution,
    )


def plan_path(
    grid,
    start: tuple[float, float],
    goal: tuple[float, float],
    allow_unknown: bool = False,
    max_expansions: int = 200_000,
) -> list[tuple[float, float]]:
    """A* path between two map points, following free (or unknown) cells."""
    data = _grid_array(grid)
    if data is None:
        return []
    height, width = data.shape
    free = (data >= 0) & (data <= FREE_THRESHOLD)
    if allow_unknown:
        free = free | (data < 0)

    start_cell = world_to_cell(grid, *start)
    goal_cell = world_to_cell(grid, *goal)
    if start_cell is None or goal_cell is None:
        return []

    def nearest_free(cell: tuple[int, int], radius: int = 6) -> tuple[int, int] | None:
        row, col = cell
        if free[row, col]:
            return cell
        best = None
        best_distance = math.inf
        for d_row in range(-radius, radius + 1):
            for d_col in range(-radius, radius + 1):
                n_row, n_col = row + d_row, col + d_col
                if not (0 <= n_row < height and 0 <= n_col < width):
                    continue
                if not free[n_row, n_col]:
                    continue
                distance = d_row * d_row + d_col * d_col
                if distance < best_distance:
                    best_distance = distance
                    best = (n_row, n_col)
        return best

    start_cell = nearest_free(start_cell)
    goal_cell = nearest_free(goal_cell)
    if start_cell is None or goal_cell is None:
        return []
    if start_cell == goal_cell:
        return [goal]

    neighbours = (
        (-1, 0, 1.0), (1, 0, 1.0), (0, -1, 1.0), (0, 1, 1.0),
        (-1, -1, math.sqrt(2)), (-1, 1, math.sqrt(2)),
        (1, -1, math.sqrt(2)), (1, 1, math.sqrt(2)),
    )
    frontier: list[tuple[float, tuple[int, int]]] = [(0.0, start_cell)]
    came_from: dict[tuple[int, int], tuple[int, int]] = {}
    cost_so_far = {start_cell: 0.0}
    expansions = 0

    while frontier:
        _priority, current = heapq.heappop(frontier)
        if current == goal_cell:
            break
        expansions += 1
        if expansions > max_expansions:
            return []
        row, col = current
        for d_row, d_col, step in neighbours:
            n_row, n_col = row + d_row, col + d_col
            if not (0 <= n_row < height and 0 <= n_col < width):
                continue
            if not free[n_row, n_col]:
                continue
            # Do not cut through an occupied diagonal corner.
            if d_row and d_col:
                if not free[row + d_row, col] or not free[row, col + d_col]:
                    continue
            new_cost = cost_so_far[current] + step
            neighbour = (n_row, n_col)
            if neighbour in cost_so_far and new_cost >= cost_so_far[neighbour]:
                continue
            cost_so_far[neighbour] = new_cost
            heuristic = math.hypot(n_row - goal_cell[0], n_col - goal_cell[1])
            heapq.heappush(frontier, (new_cost + heuristic, neighbour))
            came_from[neighbour] = current

    if goal_cell not in came_from and goal_cell != start_cell:
        return []

    cells = [goal_cell]
    while cells[-1] != start_cell:
        cells.append(came_from[cells[-1]])
    cells.reverse()

    points = [cell_to_world(grid, row, col) for row, col in cells]
    # Drop intermediate points that are closer than 0.20 m to keep the path
    # small without changing its shape.
    simplified = [points[0]]
    for point in points[1:-1]:
        if math.hypot(point[0] - simplified[-1][0], point[1] - simplified[-1][1]) >= 0.20:
            simplified.append(point)
    simplified.append(points[-1])
    return simplified
