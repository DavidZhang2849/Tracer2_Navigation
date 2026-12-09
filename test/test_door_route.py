import asyncio
import json
from types import SimpleNamespace
from unittest.mock import AsyncMock, Mock

from geometry_msgs.msg import PoseStamped
import numpy as np
import pytest

from tracer_navigation.door_route import DoorLine, RoomMap
from tracer_navigation.region_navigation import RegionNavigation


def polygon(*points):
    return [{'x': x, 'y': y} for x, y in points]


@pytest.fixture
def annotation():
    return {
        'meta': {'map_pgm': '/robot/site.pgm', 'resolution': 0.05, 'origin': [-10, -10, 0]},
        'rooms': {
            'A': polygon((-2, -2), (1, -2), (1, 2), (-2, 2)),
            'B': polygon((1, -2), (2, -2), (2, 2), (1, 2)),
            'C': polygon((2, -2), (4, -2), (4, 2), (2, 2)),
        },
        'connectors': [
            {'from': 'A', 'to': 'B', 'trajectory_name': 'AB', 'reverse_trajectory_name': 'BA',
             'door_points': polygon((1, -0.5), (1, 0.5))},
            {'from': 'B', 'to': 'C', 'trajectory_name': 'BC',
             'door_points': polygon((2, -0.5), (2, 0.5))},
        ],
        'trajectories': {
            'AB': polygon((0.5, 0), (1, 0), (1.5, 0)),
            'BA': polygon((1.5, 0), (1, 0), (0.5, 0)),
            'BC': polygon((1.5, 0), (2.5, 0)),
        },
    }


@pytest.mark.parametrize('goal_xy', [(3.0, 0.0), (np.float64(3.0), np.float64(0.0))],
                         ids=['map-goal', 'transformed-goal'])
def test_routing_uses_directed_doors_and_rechecks_after_each_exit(annotation, goal_xy):
    rooms = RoomMap(annotation)
    destination = rooms.room_at(goal_xy)
    first = rooms.next_door(rooms.room_at((0, 0)), destination)
    assert first.name == 'AB'
    after_first = rooms.room_at(first.points[-1])
    last = rooms.next_door(after_first, destination)
    assert last.name == 'BC'
    assert rooms.next_door(rooms.room_at(last.points[-1]), destination) is None
    assert rooms.next_door('B', 'A').name == 'BA'
    with pytest.raises(ValueError, match='no marked door route'):
        rooms.next_door('C', 'A')


def test_unmarked_boundary_and_overlapping_regions_are_rejected(annotation):
    rooms = RoomMap(annotation)
    with pytest.raises(ValueError, match='exactly one'):
        rooms.room_at((1, 0))
    with pytest.raises(ValueError, match='exactly one'):
        rooms.room_at((-3, 0))
    annotation['rooms']['overlap'] = polygon((-0.2, -0.2), (0.2, -0.2),
                                             (0.2, 0.2), (-0.2, 0.2))
    with pytest.raises(ValueError, match='exactly one'):
        RoomMap(annotation).room_at((0, 0))


@pytest.mark.parametrize('recovers', [True, False])
def test_door_waits_for_xy_to_recover_after_entry_rotation(annotation, recovers):
    rooms = RoomMap(annotation)
    door = rooms.next_door('B', 'A')
    aligned = (*door.points[0], door.yaw)
    drifted = (aligned[0] - 0.114, aligned[1], aligned[2] + 0.018)
    poses = [aligned, aligned, drifted] + ([aligned, aligned] if recovers else [drifted, drifted])
    node = SimpleNamespace(
        rooms=rooms, position='position', align='align', cross='cross', run_child=AsyncMock(),
        get_logger=Mock(), stamped_pose=Mock(side_effect=lambda *_: PoseStamped()),
        robot_pose=Mock(side_effect=poses),
    )

    crossing = RegionNavigation.cross_door(node, object(), aligned, door)
    if recovers:
        asyncio.run(crossing)
    else:
        with pytest.raises(ValueError, match='0.114 m.*after 3 alignment attempts'):
            asyncio.run(crossing)
    assert [call.args[1] for call in node.run_child.await_args_list] == (
        ['position', 'align', 'position', 'align', 'cross'] if recovers else
        ['position', 'align', 'position', 'position'])


def test_approach_cannot_shortcut_across_concave_boundary():
    room = polygon((0, 0), (4, 0), (4, 1), (1, 1), (1, 3), (0, 3))
    rooms = RoomMap({'rooms': {'A': room}, 'connectors': [], 'trajectories': {}})
    rooms.check_approach('A', [(3, 0.5), (0.5, 0.5), (0.5, 2)])
    with pytest.raises(ValueError, match='leaves source room'):
        rooms.check_approach('A', [(3, 0.5), (0.5, 2)])


def test_door_requires_ordered_centerline_and_correct_entry(annotation):
    with pytest.raises(ValueError, match='ordered straight line'):
        DoorLine.from_points([(0, 0), (0.5, 0.2), (1, 0)])
    with pytest.raises(ValueError, match='ordered straight line'):
        DoorLine.from_points([(0, 0), (0.7, 0), (0.6, 0), (1, 0)])
    annotation['trajectories']['AB'].reverse()
    with pytest.raises(ValueError, match='endpoints'):
        RoomMap(annotation)


def test_door_centerline_must_cross_marked_opening(annotation):
    annotation['connectors'][0]['door_points'] = polygon((1, 1), (1, 2))
    with pytest.raises(ValueError, match='must cross'):
        RoomMap(annotation)


def test_map_metadata_accepts_relocated_map_but_rejects_different_origin(annotation, tmp_path):
    annotation_path = tmp_path / 'annotation.json'
    annotation_path.write_text(json.dumps(annotation))
    map_yaml = tmp_path / 'site.yaml'
    map_yaml.write_text('image: site.pgm\nresolution: 0.05\norigin: [-10, -10, 0]\n')
    assert RoomMap.load(annotation_path, map_yaml).room_at((0, 0)) == 'A'
    map_yaml.write_text('image: site.pgm\nresolution: 0.05\norigin: [-10, -10, 0.3]\n')
    with pytest.raises(ValueError, match='rotated origin'):
        RoomMap.load(annotation_path, map_yaml)
