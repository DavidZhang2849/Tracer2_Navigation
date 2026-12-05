"""Planar proportional control and local costmap checks for goal refinement."""

from dataclasses import dataclass
import math

import numpy as np


@dataclass(frozen=True)
class RefinementParameters:
    position_tolerance: float = 0.01
    yaw_tolerance: float = 0.02
    linear_kp: float = 0.3
    approach_yaw_kp: float = 0.3
    final_yaw_kp: float = 0.5
    max_linear_speed: float = 0.08
    max_angular_speed: float = 0.35
    max_position_error: float = 0.75
    control_frequency: float = 20.0
    timeout: float = 60.0

    def __post_init__(self):
        for name, value in vars(self).items():
            if not math.isfinite(value) or value <= 0:
                raise ValueError(f'goal_refinement.{name} must be positive and finite')
        if self.position_tolerance >= self.max_position_error:
            raise ValueError('position_tolerance must be less than max_position_error')
        if self.yaw_tolerance >= math.pi:
            raise ValueError('yaw_tolerance must be less than pi')


def yaw_error(target, current):
    return math.remainder(target - current, math.tau)


class ProportionalRefinement:
    def __init__(self, parameters):
        self.parameters = parameters
        self.position_reached = False

    def command(self, current, target):
        x, y, yaw = current
        dx, dy = target[0] - x, target[1] - y
        distance = math.hypot(dx, dy)
        error = yaw_error(target[2], yaw)
        p = self.parameters
        self.position_reached |= distance <= p.position_tolerance
        if self.position_reached:
            linear = 0.0
            angular = p.final_yaw_kp * error if abs(error) > p.yaw_tolerance else 0.0
        else:
            forward_error = dx * math.cos(yaw) + dy * math.sin(yaw)
            linear = p.linear_kp * forward_error
            angular = p.approach_yaw_kp * yaw_error(math.atan2(dy, dx), yaw)
        linear = max(-p.max_linear_speed, min(p.max_linear_speed, linear))
        angular = max(-p.max_angular_speed, min(p.max_angular_speed, angular))
        return linear, angular, distance, error


def polygon_hits_cells(polygon, cell_centers, margin):
    """Test cell centers inside the footprint or close enough to touch an edge."""
    x, y = cell_centers.T
    inside = np.zeros_like(x, dtype=bool)
    for start, end in zip(polygon, np.roll(polygon, -1, axis=0)):
        edge = end - start
        edge_length_squared = edge @ edge
        if edge_length_squared == 0.0:
            continue
        offset = cell_centers - start
        along = np.clip((offset @ edge) / edge_length_squared, 0, 1)
        distance_squared = np.sum((offset - along[:, None] * edge) ** 2, axis=1)
        if np.any(distance_squared <= margin ** 2):
            return True
        if edge[1] != 0.0:
            crosses = (start[1] > y) != (end[1] > y)
            inside ^= crosses & (x < start[0] + (y - start[1]) * edge[0] / edge[1])
    return bool(np.any(inside))


def motion_is_clear(costmap, footprint, pose, linear, angular, horizon=0.6):
    """Check the swept padded footprint against a Nav2 raw costmap."""
    meta = costmap.metadata
    resolution = meta.resolution
    origin = np.array([meta.origin.position.x, meta.origin.position.y])
    if not math.isfinite(resolution) or resolution <= 0 or not np.isfinite(origin).all():
        raise ValueError('invalid local costmap geometry')
    width, height = meta.size_x, meta.size_y
    costs = np.asarray(costmap.data, dtype=np.uint8).reshape(height, width)
    radius = np.max(np.linalg.norm(footprint, axis=1))
    max_sweep = horizon * (abs(linear) + radius * abs(angular))
    steps = max(1, math.ceil(max_sweep / (0.5 * resolution)))
    interpolation_margin = max_sweep / (2 * steps)
    cell_margin = resolution / math.sqrt(2) + interpolation_margin

    x, y, yaw = pose
    for elapsed in np.linspace(0, horizon, steps + 1):
        turn = angular * elapsed
        travel = linear * elapsed * np.sinc(turn / (2 * math.pi))
        center = np.array([x + travel * math.cos(yaw + turn / 2),
                           y + travel * math.sin(yaw + turn / 2)])
        c, s = math.cos(yaw + turn), math.sin(yaw + turn)
        polygon = footprint @ np.array([[c, s], [-s, c]]) + center
        lower = np.floor((polygon.min(axis=0) - interpolation_margin - origin) /
                         resolution).astype(int)
        upper = np.floor((polygon.max(axis=0) + interpolation_margin - origin) /
                         resolution).astype(int)
        if np.any(lower < 0) or np.any(upper >= [width, height]):
            return False
        column, row = np.floor((center - origin) / resolution).astype(int)
        # 253 is the inscribed inflation cost. 254 and 255 are lethal and unknown.
        if not (0 <= row < height and 0 <= column < width) or costs[row, column] >= 253:
            return False
        col0, row0 = np.maximum(lower - 1, 0)
        col1, row1 = np.minimum(upper + 2, [width, height])
        rows, cols = np.where(costs[row0:row1, col0:col1] >= 254)
        if rows.size:
            centers = origin + (np.column_stack((cols + col0, rows + row0)) + 0.5) * resolution
            if polygon_hits_cells(polygon, centers, cell_margin):
                return False
    return True
