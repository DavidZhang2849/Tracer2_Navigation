"""Room and straight doorway routes exported by map_room_trajectory_annotator."""

from collections import deque
from dataclasses import dataclass
import json
import math
from pathlib import Path

from .configuration import read_yaml


_EPSILON = 1e-8


def difference(a, b):
    return a[0] - b[0], a[1] - b[1]


def cross(a, b):
    return a[0] * b[1] - a[1] * b[0]


def dot(a, b):
    return a[0] * b[0] + a[1] * b[1]


def orientation(a, b, c):
    area = cross(difference(b, a), difference(c, a))
    # Coordinates returned by the TF pose transform can be NumPy scalars.
    return int(area > _EPSILON) - int(area < -_EPSILON)


def on_segment(a, b, point):
    return orientation(a, b, point) == 0 and dot(
        difference(point, a), difference(point, b)) <= _EPSILON


def intersects(a, b, c, d):
    return (orientation(a, b, c) * orientation(a, b, d) < 0 and
            orientation(c, d, a) * orientation(c, d, b) < 0
            or any((on_segment(a, b, c), on_segment(a, b, d),
                    on_segment(c, d, a), on_segment(c, d, b))))


def edges(polygon):
    return zip(polygon, (*polygon[1:], polygon[0]))


def contains(polygon, point):
    """Use an even-odd ray test. Boundary points do not belong to a room."""
    x, y = point
    inside = False
    for a, b in edges(polygon):
        if on_segment(a, b, point):
            return False
        if (a[1] > y) != (b[1] > y):
            inside ^= x < a[0] + (b[0] - a[0]) * (y - a[1]) / (b[1] - a[1])
    return inside


def xy(record):
    point = float(record['x']), float(record['y'])
    if not all(map(math.isfinite, point)):
        raise ValueError('coordinates must be finite')
    return point


def room_polygon(records):
    points = tuple(map(xy, records))
    if len(points) > 1 and points[0] == points[-1]:
        points = points[:-1]
    if len(points) < 3 or len(set(points)) != len(points):
        raise ValueError('room polygons need at least three distinct vertices')
    segments = list(edges(points))
    for i, (a, b) in enumerate(segments):
        for c, d in segments[i + 2:]:
            if a != d and intersects(a, b, c, d):
                raise ValueError('room polygon intersects itself')
    if abs(sum(cross(a, b) for a, b in segments)) <= _EPSILON:
        raise ValueError('room polygon has no area')
    return points


@dataclass(frozen=True)
class DoorLine:
    start: tuple[float, float]
    unit: tuple[float, float]
    length: float

    @classmethod
    def from_points(cls, points):
        if len(points) < 2:
            raise ValueError('a door trajectory needs at least two points')
        delta = difference(points[-1], points[0])
        length = math.hypot(*delta)
        if not math.isfinite(length) or length < 0.10:
            raise ValueError('door trajectory length must be at least 0.10 m')
        line = cls(points[0], (delta[0] / length, delta[1] / length), length)
        previous = -math.inf
        for point in points:
            along, lateral = line.project(point)
            if abs(lateral) > 0.001 or along <= previous:
                raise ValueError('door trajectory must follow an ordered straight line')
            previous = along
        return line

    @property
    def yaw(self):
        return math.atan2(self.unit[1], self.unit[0])

    def project(self, point):
        displacement = difference(point, self.start)
        return dot(displacement, self.unit), cross(self.unit, displacement)

    def point(self, distance):
        return (self.start[0] + distance * self.unit[0],
                self.start[1] + distance * self.unit[1])


@dataclass(frozen=True)
class Door:
    name: str
    source: str
    destination: str
    points: tuple[tuple[float, float], ...]
    yaw: float


class RoomMap:
    def __init__(self, data):
        self.rooms = {name: room_polygon(records) for name, records in data['rooms'].items()}
        if not self.rooms:
            raise ValueError('annotation has no rooms')
        self.outgoing = {name: [] for name in self.rooms}
        used = set()
        for connector in data['connectors']:
            source, destination = connector['from'], connector['to']
            if source == destination or source not in self.rooms or destination not in self.rooms:
                raise ValueError('connector must join two defined rooms')
            frame_start, frame_end = map(xy, connector['door_points'])
            if math.dist(frame_start, frame_end) <= _EPSILON:
                raise ValueError('connector needs two distinct door-frame points')
            directions = [(connector['trajectory_name'], source, destination)]
            reverse = connector.get('reverse_trajectory_name')
            if reverse:
                directions.append((reverse, destination, source))
            for name, start, end in directions:
                if not name or name in used:
                    raise ValueError(f'missing or reused door trajectory name: {name!r}')
                points = tuple(map(xy, data['trajectories'][name]))
                line = DoorLine.from_points(points)
                if self.room_at(points[0]) != start or self.room_at(points[-1]) != end:
                    raise ValueError(f'{name}: endpoints must lie inside {start!r} and {end!r}')
                if orientation(frame_start, frame_end, points[0]) * orientation(
                        frame_start, frame_end, points[-1]) >= 0 or not intersects(
                            points[0], points[-1], frame_start, frame_end):
                    raise ValueError(f'{name}: trajectory must cross its marked door frame')
                self.outgoing[start].append(Door(name, start, end, points, line.yaw))
                used.add(name)

    @classmethod
    def load(cls, filename, map_yaml):
        path = Path(filename).expanduser()
        try:
            data = json.loads(path.read_text(encoding='utf-8'))
            annotation = data['meta']
            occupancy = read_yaml(map_yaml)
            annotation_origin = tuple(map(float, annotation['origin']))
            map_origin = tuple(map(float, occupancy['origin']))
            if (len(annotation_origin) != 3 or len(map_origin) != 3 or
                    not math.isclose(float(annotation['resolution']),
                                     float(occupancy['resolution']), abs_tol=1e-8) or
                    not all(math.isclose(a, b, abs_tol=1e-8)
                            for a, b in zip(annotation_origin, map_origin)) or
                    not math.isclose(map_origin[2], 0.0, abs_tol=1e-8) or
                    Path(annotation['map_pgm']).name != Path(occupancy['image']).name):
                raise ValueError('annotation image name, resolution or origin does not match '
                                 'the selected map, or the map has a rotated origin')
            return cls(data)
        except (OSError, KeyError, AttributeError, TypeError, ValueError) as error:
            raise ValueError(f'invalid room annotation {path}: {error}') from error

    def room_at(self, point):
        rooms = [name for name, polygon in self.rooms.items() if contains(polygon, point)]
        if len(rooms) != 1:
            raise ValueError(f'{point} must be inside exactly one marked room, found {rooms}')
        return rooms[0]

    def next_door(self, start, target):
        """Find the first edge on a route with the fewest crossings."""
        pending = deque([(start, None)])
        visited = {start}
        while pending:
            room, first = pending.popleft()
            if room == target:
                return first
            for door in self.outgoing[room]:
                if door.destination not in visited:
                    visited.add(door.destination)
                    pending.append((door.destination, first or door))
        raise ValueError(f'no marked door route from {start!r} to {target!r}')

    def check_approach(self, room, positions):
        """Reject a planned approach if any segment touches the source boundary."""
        polygon = self.rooms[room]
        if any(self.room_at(point) != room for point in positions) or any(
                intersects(a, b, c, d)
                for a, b in zip(positions, positions[1:]) for c, d in edges(polygon)):
            raise ValueError(f'approach to the door leaves source room {room!r}')
