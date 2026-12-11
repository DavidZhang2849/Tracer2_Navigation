import math
from pathlib import Path
import tempfile
import unittest
from unittest.mock import patch

import yaml

from tracer_navigation.map_room_trajectory_annotator import (
    MapRoomTrajectoryAnnotator,
    load_waypoints,
)


class WaypointAnnotationTest(unittest.TestCase):
    def setUp(self):
        directory = tempfile.TemporaryDirectory()
        self.addCleanup(directory.cleanup)
        self.root = Path(directory.name)
        target = self.root / "config" / "waypoints.yaml"
        target.parent.mkdir()
        self.link = self.root / "waypoints.yaml"
        self.link.symlink_to(target)
        self.tool = MapRoomTrajectoryAnnotator(
            None, self.root / "map.yaml", self.root / "regions.json", self.link
        )
        self.target = target
        self.tool.waypoints_data = load_waypoints(target, None)

    def mark(self, name, aliases, points):
        with (
            patch("builtins.input", side_effect=[name, aliases]),
            patch.object(self.tool, "_collect_n_points", return_value=points),
            patch.object(self.tool, "_redraw_overlays"),
        ):
            self.tool._cmd_set_waypoint()

    def test_two_clicks_export_one_gpsr_pose_at_map_origin(self):
        self.mark("kitchen", "厨房，cooking area", [(0.0, 0.0), (0.0, 1.0)])
        self.assertEqual(
            yaml.safe_load(self.link.read_text(encoding="utf-8")),
            {
                "frame_id": "map",
                "leave_waypoint": "exit",
                "waypoints": {
                    "kitchen": {
                        "aliases": ["厨房", "cooking area"],
                        "pose": {"x": 0.0, "y": 0.0, "yaw": math.pi / 2},
                    }
                },
            },
        )
        self.assertTrue(self.link.is_symlink())
        self.assertFalse(self.tool.out_json.exists())

        self.mark("0", "", [(1.2, -0.4), (2.0, -0.4)])
        kitchen = load_waypoints(self.target, None)["waypoints"]["kitchen"]
        self.assertEqual(kitchen["aliases"], ["厨房", "cooking area"])
        self.assertEqual(kitchen["pose"], {"x": 1.2, "y": -0.4, "yaw": 0.0})

    def test_conflicting_name_and_missing_heading_do_not_change_gpsr_file(self):
        self.mark("living_room", "客厅", [(1.0, 1.0), (2.0, 1.0)])
        original = self.target.read_bytes()
        self.mark("other", "LIVING room", [(2.0, 1.0), (3.0, 1.0)])
        self.mark("exit", "出口", [(1.0, 1.0), (1.0, 1.0)])
        self.assertEqual(self.target.read_bytes(), original)
        self.assertEqual(list(self.tool.waypoints_data["waypoints"]), ["living_room"])

    def test_load_legacy_uses_only_pid_pose(self):
        def old_pose(x, y, yaw):
            return {
                "position": {"x": x, "y": y, "z": 0.0},
                "orientation": {"x": 0.0, "y": 0.0,
                                "z": math.sin(yaw / 2), "w": math.cos(yaw / 2)},
            }

        placeholder = old_pose(0.0, 0.0, 0.0)
        original = {
            "frame_id": "site",
            "leave_waypoint": "back_exit",
            "waypoints": {
                "kitchen": {"nav_pose": old_pose(1.0, 1.0, 0.0),
                            "pid_pose": old_pose(2.0, 1.0, math.pi / 2), "aliases": ["厨房"]},
                "back_exit": {"nav_pose": old_pose(-1.0, 2.0, 0.0), "pid_pose": placeholder},
                "uncalibrated": {"nav_pose": old_pose(1.0, 2.0, 0.0)},
            },
        }
        self.target.write_text(yaml.safe_dump(original), encoding="utf-8")
        migrated = load_waypoints(self.target, "site")
        self.assertEqual(migrated["leave_waypoint"], "back_exit")
        self.assertEqual(set(migrated["waypoints"]["kitchen"]), {"aliases", "pose"})
        precise = migrated["waypoints"]["kitchen"]["pose"]
        self.assertEqual((precise["x"], precise["y"]), (2.0, 1.0))
        self.assertAlmostEqual(precise["yaw"], math.pi / 2)
        self.assertEqual(migrated["waypoints"]["back_exit"], {"aliases": [], "pose": None})
        self.assertIsNone(migrated["waypoints"]["uncalibrated"]["pose"])
        self.assertEqual(yaml.safe_load(self.target.read_text(encoding="utf-8")), original)
        with self.assertRaisesRegex(ValueError, "does not match"):
            load_waypoints(self.target, "map")

        self.tool.waypoints_data = migrated
        self.tool.save_waypoints_yaml(migrated)
        self.assertEqual(yaml.safe_load(self.target.read_text(encoding="utf-8")), migrated)

    def test_seat_shortcut_updates_the_same_single_pose(self):
        self.mark("Seat-1", "餐椅", [(1.0, 1.0), (1.0, 2.0)])
        with (
            patch("builtins.input", return_value="0"),
            patch.object(self.tool, "_collect_n_points", return_value=[(2.0, 3.0)]) as pick,
            patch.object(self.tool, "_redraw_overlays"),
        ):
            self.tool._cmd_set_seat_pid()

        pick.assert_called_once_with(1)
        self.assertEqual(
            yaml.safe_load(self.target.read_text(encoding="utf-8"))["waypoints"]["Seat-1"],
            {"aliases": ["餐椅"], "pose": {"x": 2.0, "y": 3.0, "yaw": 0.0}},
        )

    def test_external_edit_is_preserved(self):
        self.mark("kitchen", "厨房", [(1.0, 0.0), (2.0, 0.0)])
        latest = load_waypoints(self.target, None)
        latest["waypoints"]["exit"] = {"aliases": ["出口"], "pose": {"x": 2, "y": 0, "yaw": 0}}
        self.target.write_text(yaml.safe_dump(latest), encoding="utf-8")

        self.mark("kitchen", "", [(3.0, 0.0), (4.0, 0.0)])
        self.assertEqual(load_waypoints(self.target, None), latest)
