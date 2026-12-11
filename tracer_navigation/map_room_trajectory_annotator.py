#!/usr/bin/env python3
# -*- coding: utf-8 -*-

"""
离线地图标注工具（Matplotlib 交互版）

功能：
1. 读取 .pgm + map.yaml 并显示地图。
2. 标注多个房间边界（多边形）。
3. 标注房间连接门：门框两点 + 中垂线上的两端点。
4. 根据中垂线两端点生成示教轨迹（可自动生成正向和反向）。
5. 将 rooms / connectors / trajectories 保存为 JSON。
6. 标注 GPSR 航点的最终停靠位姿并保存为 YAML。

说明：
- Matplotlib 交互提示使用英文（按用户要求）。
- 代码注释使用中文，尽量直白易懂。
"""

import argparse
import json
import math
import os
from pathlib import Path
import stat
import tempfile

import matplotlib.pyplot as plt
import numpy as np
import yaml
from matplotlib.patches import Circle, Polygon


def waypoint_key(name):
    key = " ".join(name.casefold().replace("_", " ").split()) if isinstance(name, str) else ""
    if not key:
        raise ValueError("Waypoint names and aliases must be nonempty strings.")
    return key


def validate_waypoints(data):
    if not isinstance(data.get("frame_id"), str) or not data["frame_id"].strip():
        raise ValueError("frame_id must be a nonempty string.")
    waypoint_key(data["leave_waypoint"])
    names = {}
    for name, waypoint in data["waypoints"].items():
        aliases = waypoint.get("aliases", [])
        if not isinstance(aliases, list):
            raise ValueError(f"{name}: aliases must be a list of strings.")
        for label in [name, *aliases]:
            owner = names.setdefault(waypoint_key(label), name)
            if owner != name:
                raise ValueError(f"{name}: {label!r} is already used by waypoint {owner!r}.")
        pose = waypoint["pose"]
        if pose is not None and (
            not isinstance(pose, dict)
            or any(type(pose.get(key)) not in (int, float) or not math.isfinite(pose[key])
                   for key in ("x", "y", "yaw"))
        ):
            raise ValueError(f"{name}: pose must contain finite numeric x, y and yaw, or be null.")


def legacy_pose(record):
    """Convert a calibrated legacy pose. The old tool used the identity at zero as a placeholder."""
    if record is None:
        return None
    position, orientation = record["position"], record["orientation"]
    x, y, z = (float(position[axis]) for axis in ("x", "y", "z"))
    qx, qy, qz, qw = (float(orientation[axis]) for axis in ("x", "y", "z", "w"))
    norm = math.hypot(qx, qy, qz, qw)
    if not all(map(math.isfinite, (x, y, z, norm))) or not norm:
        raise ValueError("Invalid legacy waypoint pose.")
    if x == y == z == qx == qy == qz == 0.0:
        return None
    qx, qy, qz, qw = (value / norm for value in (qx, qy, qz, qw))
    yaw = math.atan2(2 * (qw * qz + qx * qy), 1 - 2 * (qy * qy + qz * qz))
    return {"x": x, "y": y, "yaw": yaw}


def load_waypoints(path, frame_id):
    raw = None
    if path is not None and path.exists():
        with path.open(encoding="utf-8") as stream:
            raw = yaml.safe_load(stream)
    if raw is not None and not isinstance(raw, dict):
        raise ValueError("Waypoint YAML must be a mapping.")
    data = dict(raw or {})
    data.setdefault("frame_id", frame_id or "map")
    data.setdefault("leave_waypoint", "exit")
    if frame_id is not None and data["frame_id"] != frame_id:
        raise ValueError(f"Waypoint frame {data['frame_id']!r} does not match {frame_id!r}.")

    waypoints = data.get("waypoints", {})
    if not isinstance(waypoints, dict):
        raise ValueError("waypoints must be a mapping keyed by name.")
    data["waypoints"] = {}
    for name, record in waypoints.items():
        if not isinstance(record, dict):
            raise ValueError(f"{name}: a waypoint must be a mapping.")
        entry = dict(record)
        precise = entry.pop("pid_pose", None)
        entry.pop("nav_pose", None)
        if "pose" not in entry:
            entry["pose"] = legacy_pose(precise)
        entry.setdefault("aliases", [])
        data["waypoints"][name] = entry
    validate_waypoints(data)
    return data


class MapRoomTrajectoryAnnotator:
    def __init__(
        self,
        map_pgm,
        map_yaml,
        out_json,
        waypoints_yaml,
        global_costmap_yaml=None,
        local_costmap_yaml=None,
        sample_step=0.05,
        no_reverse=False,
        frame_id=None,
    ):
        self.map_yaml = Path(map_yaml).expanduser().resolve()
        self.map_pgm = Path(map_pgm).expanduser().resolve() if map_pgm else None
        self.out_json = Path(out_json).expanduser().resolve()
        self.waypoints_yaml = Path(waypoints_yaml).expanduser().resolve() if waypoints_yaml else None
        self.frame_id = frame_id
        self.global_costmap_yaml = global_costmap_yaml
        self.local_costmap_yaml = local_costmap_yaml
        self.sample_step = float(sample_step)
        if not math.isfinite(self.sample_step) or self.sample_step <= 0:
            raise ValueError("Trajectory sample step must be finite and positive.")
        self.generate_reverse = not no_reverse

        # 地图元信息
        self.resolution = None
        self.origin_x = None
        self.origin_y = None

        # 标注数据
        self.rooms = {}         # {room_name: [{"x":..,"y":..}, ...]}
        self.connectors = []    # [{from,to,door_points,bisector_segment,trajectory_name,...}, ...]
        self.trajectories = {}  # 与 trajectory_nav_server 兼容
        self.waypoints_data = {"waypoints": {}}
        self.global_costmap_info = {}
        self.local_costmap_info = {}

        # Matplotlib 对象
        self.fig = None
        self.ax = None
        self._overlay_artists = []

        # 中间结果缓存（供交互使用）
        self._click_points = []
        self._key_pressed = None

    def run(self):
        self._load_map_info()
        self._load_map_image()
        self._load_existing_json_if_any()
        self.waypoints_data = load_waypoints(self.waypoints_yaml, self.frame_id)
        self._load_costmap_infos()
        self._init_plot()

        while True:
            if not plt.fignum_exists(self.fig.number):
                print("Plot window closed. Exit.")
                break

            self._print_command_menu()
            cmd = input("\nInput command [1-7]: ").strip().lower()

            if cmd in {"1", "add_room", "room"}:
                self._cmd_add_room()
            elif cmd in {"2", "add_connector", "connector"}:
                self._cmd_add_connector()
            elif cmd in {"3", "set_waypoint", "waypoint", "wp"}:
                self._cmd_set_waypoint()
            elif cmd in {"4", "set_seat_pid", "seat_pid", "sp"}:
                self._cmd_set_seat_pid()
            elif cmd in {"5", "list", "ls"}:
                self._cmd_list()
            elif cmd in {"6", "save", "s"}:
                self.save_all()
            elif cmd in {"7", "quit", "q"}:
                break
            else:
                print("Unknown command.")

        print("Bye.")

    @staticmethod
    def _print_command_menu():
        print("\n=== Offline Map Annotator ===")
        print("Commands:")
        print("  1) add_room")
        print("  2) add_connector")
        print("  3) set_waypoint")
        print("  4) set_seat_pid")
        print("  5) list")
        print("  6) save")
        print("  7) quit")

    def _load_map_info(self):
        with open(self.map_yaml, "r", encoding="utf-8") as f:
            data = yaml.safe_load(f)

        self.resolution = float(data["resolution"])
        origin = data["origin"]
        self.origin_x = float(origin[0])
        self.origin_y = float(origin[1])
        yaw = float(origin[2])
        if (not all(map(math.isfinite, (self.resolution, self.origin_x, self.origin_y, yaw)))
                or self.resolution <= 0 or abs(yaw) > 1e-8):
            raise ValueError("Expected a positive map resolution and a finite, unrotated origin.")
        if self.map_pgm is None:
            self.map_pgm = (self.map_yaml.parent / str(data["image"])).resolve()
        paths = [self.map_yaml, self.map_pgm, self.out_json]
        if self.waypoints_yaml is not None:
            paths.append(self.waypoints_yaml)
        if len(set(paths)) != len(paths):
            raise ValueError("Use distinct paths for map inputs and annotation outputs.")

    def _load_map_image(self):
        # 直接读取 pgm 灰度图
        img = plt.imread(self.map_pgm)

        # 统一成 2D 灰度
        if img.ndim == 3:
            img = img[:, :, 0]

        # 为了和 map 坐标一致（y 向上），做上下翻转并用 origin='lower' 显示
        self.map_img = np.flipud(img)
        self.map_h, self.map_w = self.map_img.shape[:2]

    def _load_existing_json_if_any(self):
        if not os.path.exists(self.out_json):
            return

        try:
            with open(self.out_json, "r", encoding="utf-8") as f:
                data = json.load(f)

            self.rooms = data.get("rooms", {})
            self.connectors = data.get("connectors", [])
            self.trajectories = data.get("trajectories", {})
            print(f"Loaded existing annotation: {self.out_json}")
        except Exception as exc:
            print(f"Warning: failed to load existing json: {exc}")

    def _load_costmap_infos(self):
        self.global_costmap_info = self._load_costmap_info(self.global_costmap_yaml, "global_costmap")
        self.local_costmap_info = self._load_costmap_info(self.local_costmap_yaml, "local_costmap")

    @staticmethod
    def _load_costmap_info(path, root_key):
        if not path or not os.path.exists(path):
            return {}

        try:
            with open(path, "r", encoding="utf-8") as f:
                raw = yaml.safe_load(f) or {}
        except Exception as exc:
            print(f"Warning: failed to load costmap yaml {path}: {exc}")
            return {}

        data = raw.get(root_key, raw)
        footprint = data.get("footprint", []) or []
        footprint_points = []
        for point in footprint:
            if isinstance(point, (list, tuple)) and len(point) >= 2:
                footprint_points.append((float(point[0]), float(point[1])))

        inflation_layer = data.get("inflation_layer", {}) or {}
        inflation_radius = float(inflation_layer.get("inflation_radius", 0.0) or 0.0)

        circumscribed_radius = 0.0
        if footprint_points:
            circumscribed_radius = max(math.hypot(px, py) for px, py in footprint_points)

        return {
            "path": path,
            "footprint": footprint_points,
            "inflation_radius": inflation_radius,
            "circumscribed_radius": circumscribed_radius,
        }

    def _init_plot(self):
        self.fig, self.ax = plt.subplots(figsize=(10, 8))

        extent = [
            self.origin_x,
            self.origin_x + self.map_w * self.resolution,
            self.origin_y,
            self.origin_y + self.map_h * self.resolution,
        ]

        self.ax.imshow(self.map_img, cmap="gray", origin="lower", extent=extent)
        self.ax.set_title("Map Annotation Tool")
        self.ax.set_xlabel("map x (m)")
        self.ax.set_ylabel("map y (m)")
        self.ax.set_aspect("equal", adjustable="box")

        self._redraw_overlays()
        plt.tight_layout()
        plt.show(block=False)

    def _redraw_overlays(self):
        self._clear_overlay_artists()

        # 画房间多边形
        for room_name, points in self.rooms.items():
            if len(points) < 3:
                continue
            xs = [p["x"] for p in points] + [points[0]["x"]]
            ys = [p["y"] for p in points] + [points[0]["y"]]
            line, = self.ax.plot(xs, ys, color="deepskyblue", linewidth=2)
            self._overlay_artists.append(line)

            cx = sum(p["x"] for p in points) / len(points)
            cy = sum(p["y"] for p in points) / len(points)
            text = self.ax.text(cx, cy, room_name, color="yellow", fontsize=10, weight="bold")
            self._overlay_artists.append(text)

        # 画连接信息（门线 + 中垂线段）
        for conn in self.connectors:
            dp = conn["door_points"]
            bp = conn["bisector_segment"]

            line1, = self.ax.plot(
                [dp[0]["x"], dp[1]["x"]],
                [dp[0]["y"], dp[1]["y"]],
                color="orange",
                linewidth=2,
            )
            line2, = self.ax.plot(
                [bp[0]["x"], bp[1]["x"]],
                [bp[0]["y"], bp[1]["y"]],
                color="lime",
                linewidth=2,
            )
            self._overlay_artists.extend([line1, line2])

            mx = (dp[0]["x"] + dp[1]["x"]) / 2.0
            my = (dp[0]["y"] + dp[1]["y"]) / 2.0
            text = self.ax.text(mx, my, f"{conn['from']}->{conn['to']}", color="red", fontsize=8)
            self._overlay_artists.append(text)

        for name, waypoint in sorted(self.waypoints_data["waypoints"].items()):
            if waypoint["pose"] is not None:
                self._draw_waypoint(name, waypoint["pose"])

        self._draw_costmap_legend()
        self.fig.canvas.draw_idle()

    def _clear_overlay_artists(self):
        for artist in self._overlay_artists:
            try:
                artist.remove()
            except Exception:
                pass
        self._overlay_artists = []

    def _draw_waypoint(self, name, pose):
        x, y, yaw = (pose[key] for key in ("x", "y", "yaw"))
        arrow_len = max(0.25, self.resolution * 8.0)
        dx = arrow_len * math.cos(yaw)
        dy = arrow_len * math.sin(yaw)

        ann = self.ax.annotate(
            "",
            xy=(x + dx, y + dy),
            xytext=(x, y),
            arrowprops=dict(arrowstyle="->", color="cyan", linewidth=2.0),
        )
        self._overlay_artists.append(ann)

        dot = self.ax.scatter([x], [y], c="cyan", s=18)
        self._overlay_artists.append(dot)

        label = self.ax.text(
            x,
            y + 0.06,
            name,
            color="cyan",
            fontsize=8,
        )
        self._overlay_artists.append(label)

        self._draw_footprint_and_inflation(x, y, yaw)

    def _draw_footprint_and_inflation(self, x, y, yaw):
        for info, edge_color, fill_color, alpha, suffix in [
            (self.global_costmap_info, "dodgerblue", "dodgerblue", 0.05, "global"),
            (self.local_costmap_info, "springgreen", "springgreen", 0.08, "local"),
        ]:
            if not info:
                continue

            footprint = info.get("footprint", [])
            if footprint:
                poly_points = self._transform_polygon(footprint, x, y, yaw)
                polygon = Polygon(
                    poly_points,
                    closed=True,
                    fill=False,
                    edgecolor=edge_color,
                    linewidth=1.0,
                    linestyle="--",
                    alpha=0.8,
                )
                self.ax.add_patch(polygon)
                self._overlay_artists.append(polygon)

            inflated_radius = info.get("circumscribed_radius", 0.0) + info.get("inflation_radius", 0.0)
            if inflated_radius > 0.0:
                circle = Circle(
                    (x, y),
                    inflated_radius,
                    facecolor=fill_color,
                    edgecolor=edge_color,
                    linewidth=1.0,
                    alpha=alpha,
                )
                self.ax.add_patch(circle)
                self._overlay_artists.append(circle)

    def _draw_costmap_legend(self):
        lines = []
        if self.global_costmap_info:
            lines.append(
                f"global inflation={self.global_costmap_info.get('inflation_radius', 0.0):.2f}m"
            )
        if self.local_costmap_info:
            lines.append(
                f"local inflation={self.local_costmap_info.get('inflation_radius', 0.0):.2f}m"
            )

        if not lines:
            return

        text = self.ax.text(
            0.01,
            0.99,
            "\n".join(lines),
            transform=self.ax.transAxes,
            ha="left",
            va="top",
            fontsize=9,
            color="white",
            bbox=dict(facecolor="black", alpha=0.45, edgecolor="none", pad=4),
        )
        self._overlay_artists.append(text)

    def _cmd_add_room(self):
        room_name = input("Room name (e.g., A): ").strip()
        if not room_name:
            print("Empty room name.")
            return

        if room_name in self.rooms:
            overwrite = input(f"Room '{room_name}' exists. Overwrite? [y/N]: ").strip().lower()
            if overwrite != "y":
                print("Canceled.")
                return

        print("\n[Room polygon picking]")
        print("Left click: add point")
        print("Right click: undo last point")
        print("Press Enter: finish polygon")
        points = self._collect_polygon_points()

        if len(points) < 3:
            print("Need at least 3 points.")
            return

        self.rooms[room_name] = [{"x": float(x), "y": float(y)} for x, y in points]
        self._redraw_overlays()
        print(f"Room '{room_name}' added with {len(points)} points.")

    def _cmd_add_connector(self):
        if len(self.rooms) < 2:
            print("Need at least 2 rooms before adding connector.")
            return

        print(f"Current rooms: {', '.join(sorted(self.rooms.keys()))}")
        room_from = input("From room: ").strip()
        room_to = input("To room: ").strip()

        if room_from not in self.rooms or room_to not in self.rooms or room_from == room_to:
            print("Invalid from/to room.")
            return

        print("\n[Door frame picking]")
        print("Pick TWO points for door frame (left click).")
        door_points = self._collect_n_points(2)
        if len(door_points) < 2:
            print("Canceled.")
            return

        d1 = np.array(door_points[0], dtype=float)
        d2 = np.array(door_points[1], dtype=float)

        # 门中点
        mid = (d1 + d2) / 2.0

        # 门方向向量与中垂线方向向量
        v = d2 - d1
        norm_v = np.linalg.norm(v)
        if norm_v < 1e-9:
            print("Door points are too close.")
            return

        # 中垂线方向：将门方向旋转 90 度
        n = np.array([-v[1], v[0]], dtype=float)
        n = n / np.linalg.norm(n)

        # 先在图上画一条较长的中垂线，帮助用户选端点
        line_len = 2.0
        tmp_p1 = mid - n * line_len
        tmp_p2 = mid + n * line_len
        temp_line, = self.ax.plot([tmp_p1[0], tmp_p2[0]], [tmp_p1[1], tmp_p2[1]], "g--", linewidth=1.5)
        self.fig.canvas.draw_idle()

        print("\n[Bisector segment picking]")
        print("Pick TWO points near the green dashed bisector line.")
        raw_seg_points = self._collect_n_points(2)
        temp_line.remove()
        self.fig.canvas.draw_idle()

        if len(raw_seg_points) < 2:
            print("Canceled.")
            return

        # 将用户点击点正交投影到中垂线上，保证两点共线
        b1 = self._project_point_to_line(np.array(raw_seg_points[0], dtype=float), mid, n)
        b2 = self._project_point_to_line(np.array(raw_seg_points[1], dtype=float), mid, n)

        if np.linalg.norm(b2 - b1) < 1e-6:
            print("Bisector segment too short.")
            return

        traj_name = f"cross_{room_from}_to_{room_to}"
        traj_forward = self._build_line_trajectory(b1, b2)
        self.trajectories[traj_name] = traj_forward

        # 自动生成反向轨迹，便于后续双向穿门
        reverse_name = None
        if self.generate_reverse:
            reverse_name = f"cross_{room_to}_to_{room_from}"
            traj_reverse = self._build_line_trajectory(b2, b1)
            self.trajectories[reverse_name] = traj_reverse

        conn = {
            "from": room_from,
            "to": room_to,
            "door_points": [
                {"x": float(d1[0]), "y": float(d1[1])},
                {"x": float(d2[0]), "y": float(d2[1])},
            ],
            "bisector_segment": [
                {"x": float(b1[0]), "y": float(b1[1])},
                {"x": float(b2[0]), "y": float(b2[1])},
            ],
            "trajectory_name": traj_name,
            "reverse_trajectory_name": reverse_name,
        }
        self.connectors.append(conn)

        self._redraw_overlays()
        print(f"Connector added: {room_from} -> {room_to}, trajectory='{traj_name}'")
        if reverse_name is not None:
            print(f"Reverse trajectory auto-added: '{reverse_name}'")

    def _cmd_list(self):
        print("\nRooms:")
        if not self.rooms:
            print("  (empty)")
        else:
            for name, pts in self.rooms.items():
                print(f"  - {name}: {len(pts)} vertices")

        print("\nConnectors:")
        if not self.connectors:
            print("  (empty)")
        else:
            for idx, c in enumerate(self.connectors):
                print(f"  - [{idx}] {c['from']} -> {c['to']} ({c['trajectory_name']})")

        print("\nTrajectories:")
        if not self.trajectories:
            print("  (empty)")
        else:
            for name, pts in self.trajectories.items():
                print(f"  - {name}: {len(pts)} points")

        print("\nWaypoints:")
        waypoints = self.waypoints_data["waypoints"]
        if not waypoints:
            print("  (empty)")
        for name, waypoint in sorted(waypoints.items()):
            pose = waypoint["pose"]
            if pose is None:
                print(f"  - {name}: uncalibrated")
            else:
                print(f"  - {name}: ({pose['x']:.3f}, {pose['y']:.3f}), yaw={pose['yaw']:.3f} rad")

        print("\nCostmap inflation:")
        if self.global_costmap_info:
            print(
                f"  - global: inflation_radius={self.global_costmap_info.get('inflation_radius', 0.0):.3f}m"
            )
        if self.local_costmap_info:
            print(
                f"  - local: inflation_radius={self.local_costmap_info.get('inflation_radius', 0.0):.3f}m"
            )

    def _cmd_set_waypoint(self):
        if self.waypoints_yaml is None:
            print("Set --waypoints-yaml to edit GPSR waypoints.")
            return

        waypoints = self.waypoints_data["waypoints"]
        names = sorted(waypoints)
        for index, name in enumerate(names):
            print(f"  [{index}] {name}")
        name = input("Waypoint name or index (blank cancels): ").strip()
        if not name:
            return
        if name not in waypoints and name.isdecimal() and int(name) < len(names):
            name = names[int(name)]

        old = waypoints.get(name, {})
        labels = input("Aliases, separated by commas (blank keeps them, '-' clears): ").strip()
        if not labels:
            aliases = old.get("aliases", [])
        elif labels == "-":
            aliases = []
        else:
            aliases = [label.strip() for label in labels.replace("，", ",").split(",") if label.strip()]

        print("Pick two points: final position, then a point in the heading direction.")
        picked = self._collect_n_points(2)
        if len(picked) != 2:
            print("Canceled.")
            return
        (x, y), (heading_x, heading_y) = picked
        dx, dy = heading_x - x, heading_y - y
        if math.hypot(dx, dy) < 1e-6:
            print("Direction point is too close to the final position.")
            return
        pose = {"x": float(x), "y": float(y), "yaw": math.atan2(dy, dx)}
        self._save_waypoint_pose(name, aliases, pose)

    def _save_waypoint_pose(self, name, aliases, pose):
        waypoints = self.waypoints_data["waypoints"]
        old = waypoints.get(name, {})
        updated = {
            **self.waypoints_data,
            "waypoints": {**waypoints, name: {**old, "aliases": aliases, "pose": pose}},
        }
        try:
            self.save_waypoints_yaml(updated)
        except (OSError, ValueError, KeyError, TypeError, yaml.YAMLError) as error:
            print(f"Could not save waypoint: {error}")
            return
        self.waypoints_data = updated
        self._redraw_overlays()
        print(f"Saved {name}: ({pose['x']:.3f}, {pose['y']:.3f}), yaw={pose['yaw']:.3f} rad")

    def _cmd_set_seat_pid(self):
        if self.waypoints_yaml is None:
            print("Set --waypoints-yaml to edit GPSR waypoints.")
            return

        waypoints = self.waypoints_data["waypoints"]
        existing_seats = sorted(name for name in waypoints if self._is_supported_seat_name(name))
        if existing_seats:
            for idx, seat_name in enumerate(existing_seats):
                print(f"  [{idx}] {seat_name}")
        else:
            print("No existing Seat-*/Sofa-* waypoint found in waypoints yaml.")
            print("Create a seat waypoint with set_waypoint first.")
            return

        seat_name = self._select_waypoint_name(existing_seats, "Seat [index/name]: ")
        if not seat_name:
            print("Empty seat waypoint name.")
            return

        if not self._is_supported_seat_name(seat_name):
            print("Only Seat-* or Sofa-* waypoint names are supported here.")
            return

        if seat_name not in waypoints:
            print(f"Seat waypoint '{seat_name}' does not exist in {self.waypoints_yaml}.")
            print("Create it with set_waypoint first.")
            return

        print("Left click one point for the final position. Heading is fixed at 0 rad.")
        picked = self._collect_n_points(1)
        if not picked:
            print("Canceled.")
            return

        x, y = picked[0]
        self._save_waypoint_pose(
            seat_name, waypoints[seat_name]["aliases"], {"x": float(x), "y": float(y), "yaw": 0.0}
        )

    @staticmethod
    def _select_waypoint_name(names, prompt):
        raw = input(prompt).strip()
        if not raw:
            return ""
        if raw.isdigit():
            idx = int(raw)
            if 0 <= idx < len(names):
                return names[idx]
            return raw
        return raw

    def _collect_polygon_points(self):
        """
        采集多边形点：
        - 左键新增
        - 右键撤销
        - Enter 完成
        """
        self._click_points = []
        self._key_pressed = None

        temp_poly_line, = self.ax.plot([], [], "c.-", linewidth=1.5)

        def on_click(event):
            if event.inaxes != self.ax:
                return
            if event.xdata is None or event.ydata is None:
                return

            # 1=左键，3=右键
            if event.button == 1:
                self._click_points.append((event.xdata, event.ydata))
            elif event.button == 3:
                if self._click_points:
                    self._click_points.pop()

            xs = [p[0] for p in self._click_points]
            ys = [p[1] for p in self._click_points]
            temp_poly_line.set_data(xs, ys)
            self.fig.canvas.draw_idle()

        def on_key(event):
            self._key_pressed = event.key

        cid_click = self.fig.canvas.mpl_connect("button_press_event", on_click)
        cid_key = self.fig.canvas.mpl_connect("key_press_event", on_key)

        try:
            while plt.fignum_exists(self.fig.number):
                plt.pause(0.05)
                if self._key_pressed == "enter":
                    break
        finally:
            self.fig.canvas.mpl_disconnect(cid_click)
            self.fig.canvas.mpl_disconnect(cid_key)
            temp_poly_line.remove()
            self.fig.canvas.draw_idle()

        return list(self._click_points)

    def _collect_n_points(self, n):
        """采集固定数量点：左键添加，右键撤销。"""
        self._click_points = []

        temp_scatter = self.ax.scatter([], [], c="r", s=30)

        def on_click(event):
            if event.inaxes != self.ax:
                return
            if event.xdata is None or event.ydata is None:
                return

            if event.button == 1:
                if len(self._click_points) < n:
                    self._click_points.append((event.xdata, event.ydata))
            elif event.button == 3:
                if self._click_points:
                    self._click_points.pop()

            if self._click_points:
                arr = np.array(self._click_points)
                temp_scatter.set_offsets(arr)
            else:
                temp_scatter.set_offsets(np.empty((0, 2)))
            self.fig.canvas.draw_idle()

        cid_click = self.fig.canvas.mpl_connect("button_press_event", on_click)

        try:
            while plt.fignum_exists(self.fig.number):
                plt.pause(0.05)
                if len(self._click_points) >= n:
                    break
        finally:
            self.fig.canvas.mpl_disconnect(cid_click)
            temp_scatter.remove()
            self.fig.canvas.draw_idle()

        return list(self._click_points)

    @staticmethod
    def _project_point_to_line(p, line_point, line_dir_unit):
        """将点 p 投影到直线 (line_point + t * line_dir_unit) 上。"""
        t = np.dot(p - line_point, line_dir_unit)
        return line_point + t * line_dir_unit

    @staticmethod
    def _transform_polygon(points, tx, ty, yaw):
        cos_yaw = math.cos(yaw)
        sin_yaw = math.sin(yaw)
        transformed = []
        for px, py in points:
            x = tx + px * cos_yaw - py * sin_yaw
            y = ty + px * sin_yaw + py * cos_yaw
            transformed.append((x, y))
        return transformed

    @staticmethod
    def _is_supported_seat_name(name):
        normalized = str(name or "").lower()
        return normalized.startswith("seat-") or normalized.startswith("sofa-")

    def _build_line_trajectory(self, p_start, p_end):
        """
        根据线段均匀采样轨迹点，并生成与 trajectory_nav_server 兼容的 pose 数组。
        这里使用平面轨迹：z=0，朝向沿线段方向。
        """
        length = float(np.linalg.norm(p_end - p_start))
        if length < 1e-6:
            return []

        # 根据采样间隔确定采样点数量，至少 2 个点
        num_points = max(2, int(math.ceil(length / self.sample_step)) + 1)

        yaw = math.atan2(float(p_end[1] - p_start[1]), float(p_end[0] - p_start[0]))
        qz = math.sin(yaw / 2.0)
        qw = math.cos(yaw / 2.0)

        poses = []
        for i in range(num_points):
            t = i / float(num_points - 1)
            p = p_start + (p_end - p_start) * t
            poses.append(
                {
                    "x": float(p[0]),
                    "y": float(p[1]),
                    "z": 0.0,
                    "qx": 0.0,
                    "qy": 0.0,
                    "qz": float(qz),
                    "qw": float(qw),
                }
            )
        return poses

    def save_json(self):
        out_dir = os.path.dirname(self.out_json)
        if out_dir and not os.path.exists(out_dir):
            os.makedirs(out_dir, exist_ok=True)

        data = {
            "meta": {
                "map_pgm": os.path.abspath(self.map_pgm),
                "map_yaml": os.path.abspath(self.map_yaml),
                "resolution": self.resolution,
                "origin": [self.origin_x, self.origin_y, 0.0],
                "sample_step": self.sample_step,
                "auto_reverse": self.generate_reverse,
            },
            "rooms": self.rooms,
            "connectors": self.connectors,
            # 与现有 trajectory_nav_server.py 兼容的关键字段
            "trajectories": self.trajectories,
        }

        with open(self.out_json, "w", encoding="utf-8") as f:
            json.dump(data, f, ensure_ascii=False, indent=2)

        print(f"Saved to: {self.out_json}")

    def save_waypoints_yaml(self, data):
        validate_waypoints(data)
        path = self.waypoints_yaml
        path.parent.mkdir(parents=True, exist_ok=True)
        with tempfile.NamedTemporaryFile(
            mode="w", encoding="utf-8", dir=path.parent, prefix=f".{path.name}.", delete=False
        ) as stream:
            temporary = Path(stream.name)
            try:
                yaml.safe_dump(data, stream, sort_keys=False, allow_unicode=True)
                stream.close()
                if load_waypoints(path, self.frame_id) != self.waypoints_data:
                    raise ValueError("Waypoint file changed on disk. Reopen it before editing.")
                if path.exists():
                    temporary.chmod(stat.S_IMODE(path.stat().st_mode))
                temporary.replace(path)
            finally:
                temporary.unlink(missing_ok=True)

    def save_all(self):
        self.save_json()
        if self.waypoints_yaml is not None:
            self.save_waypoints_yaml(self.waypoints_data)


def build_arg_parser():
    parser = argparse.ArgumentParser(description="Annotate rooms, doors and GPSR waypoints")
    parser.add_argument("--map-yaml", required=True, help="Nav2 occupancy map YAML")
    parser.add_argument("--map-pgm", help="Map image override (default: image from the map YAML)")
    parser.add_argument("--out-json", default="map_annotation.json", help="Room and door JSON")
    parser.add_argument("--waypoints-yaml", default=os.environ.get("GPSR_WAYPOINTS_FILE"),
                        help="GPSR waypoint YAML (or use GPSR_WAYPOINTS_FILE)")
    parser.add_argument("--frame-id", help="GPSR map frame (existing frame or map by default)")
    parser.add_argument("--global-costmap-yaml", help="Optional global footprint overlay")
    parser.add_argument("--local-costmap-yaml", help="Optional local footprint overlay")
    parser.add_argument("--sample-step", type=float, default=0.05, help="Door path spacing in meters")
    parser.add_argument("--no-reverse", action="store_true", help="Only mark forward door paths")
    return parser


def main():
    parser = build_arg_parser()
    args = parser.parse_args()

    try:
        MapRoomTrajectoryAnnotator(
            map_pgm=args.map_pgm,
            map_yaml=args.map_yaml,
            out_json=args.out_json,
            waypoints_yaml=args.waypoints_yaml,
            global_costmap_yaml=args.global_costmap_yaml,
            local_costmap_yaml=args.local_costmap_yaml,
            sample_step=args.sample_step,
            no_reverse=args.no_reverse,
            frame_id=args.frame_id,
        ).run()
    except (OSError, ValueError, KeyError, TypeError, yaml.YAMLError) as error:
        parser.exit(1, f"Map annotation error: {error}\n")


if __name__ == "__main__":
    main()
