"""Open routes through WFC walls before converting the grid to SDF."""

import heapq

import cv2 as cv
import numpy as np
from numpy.lib.stride_tricks import sliding_window_view


def _cheapest_passage(cost, reachable, targets):
    """Search from the connected area, preferring less demolition, then shorter paths."""
    queue = [(0, 0, tuple(point)) for point in np.argwhere(reachable)]
    heapq.heapify(queue)
    parent = {}
    seen = reachable.copy()
    while queue:
        removed, steps, point = heapq.heappop(queue)
        if targets[point]:
            path = []
            while point in parent:
                path.append(point)
                point = parent[point]
            return path

        y, x = point
        for other in ((y - 1, x), (y + 1, x), (y, x - 1), (y, x + 1)):
            ny, nx = other
            if not (0 <= ny < cost.shape[0] and 0 <= nx < cost.shape[1]):
                continue
            if seen[other]:
                continue
            # Every incoming edge has the same cost for this destination.
            seen[other] = True
            parent[other] = point
            heapq.heappush(queue, (removed + cost[other], steps + 1, other))
    raise RuntimeError("No route within the grid")


def open_passages(pixels, footprint):
    """Return the original RGB array if connected, otherwise a repaired copy.

    A position is the top-left corner of a rectangle large enough for the
    robot. Adjacent clear positions allow a continuous move without clipping
    corners. Each iteration joins a room or opens access to a narrow pocket.
    """
    walls = cv.cvtColor(pixels, cv.COLOR_RGB2GRAY) <= 127
    original = walls.copy()
    height, width = footprint
    windows = sliding_window_view(walls, footprint)
    while True:
        cost = windows.sum(axis=(-2, -1), dtype=np.int64)
        if cost.min() > 0:
            # No clear starting position. Open the least obstructed footprint.
            y, x = np.unravel_index(cost.argmin(), cost.shape)
            walls[y:y + height, x:x + width] = False
            continue

        _, labels = cv.connectedComponents((cost == 0).astype('uint8'), connectivity=4)
        largest = np.bincount(labels.ravel())[1:].argmax() + 1
        reachable = labels == largest
        covered = cv.dilate(
            np.pad(reachable.astype('uint8'), ((0, height - 1), (0, width - 1))),
            np.ones(footprint, dtype='uint8'), anchor=(width - 1, height - 1),
        )
        missing = ~walls & (covered == 0)
        targets = sliding_window_view(missing, footprint).any(axis=(-2, -1))
        targets |= (labels != 0) & ~reachable
        if not targets.any():
            break
        for y, x in _cheapest_passage(cost, reachable, targets):
            walls[y:y + height, x:x + width] = False

    removed = original & ~walls
    if not removed.any():
        return pixels
    repaired = pixels.copy()
    repaired[removed] = 255
    return repaired
