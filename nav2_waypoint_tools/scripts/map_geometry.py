"""Occupancy grid and footprint geometry utilities."""

from __future__ import annotations

import math
from dataclasses import dataclass
from pathlib import Path
from typing import Optional

import yaml


Footprint = tuple[tuple[float, float], ...]


def distance_to_polygon(x: float, y: float, polygon: Footprint) -> float:
    """Distance to a filled convex polygon, including its boundary."""
    positive = negative = False
    minimum_sq = math.inf
    for index, (ax, ay) in enumerate(polygon):
        bx, by = polygon[(index + 1) % len(polygon)]
        dx, dy = bx - ax, by - ay
        cross = dx * (y - ay) - dy * (x - ax)
        positive = positive or cross > 1.0e-12
        negative = negative or cross < -1.0e-12
        fraction = max(0.0, min(1.0, (
            (x - ax) * dx + (y - ay) * dy
        ) / (dx * dx + dy * dy)))
        minimum_sq = min(
            minimum_sq,
            (x - ax - fraction * dx) ** 2 + (y - ay - fraction * dy) ** 2,
        )
    if not (positive and negative):
        return 0.0
    return math.sqrt(minimum_sq)


def validate_footprint(points) -> Footprint:
    """Reject malformed, degenerate, or non-convex footprints."""
    try:
        if not isinstance(points, (list, tuple)) or len(points) < 3:
            raise ValueError
        if any(not isinstance(p, (list, tuple)) or len(p) != 2 for p in points):
            raise ValueError
        polygon = tuple((float(p[0]), float(p[1])) for p in points)
        if not all(math.isfinite(v) for p in polygon for v in p):
            raise ValueError
        if len(set(polygon)) != len(polygon):
            raise ValueError
        area = sum(
            ax * polygon[(i + 1) % len(polygon)][1]
            - ay * polygon[(i + 1) % len(polygon)][0]
            for i, (ax, ay) in enumerate(polygon)
        )
        if abs(area) < 1.0e-12:
            raise ValueError
        orientation = 1.0 if area > 0.0 else -1.0
        for i, (ax, ay) in enumerate(polygon):
            bx, by = polygon[(i + 1) % len(polygon)]
            if any(
                orientation * ((bx - ax) * (py - ay) - (by - ay) * (px - ax))
                < -1.0e-12 for px, py in polygon
            ):
                raise ValueError
    except (TypeError, ValueError, OverflowError) as error:
        raise ValueError("footprintは有限な座標を持つ凸多角形にしてください") from error
    return polygon


def load_footprint(params_path: Path) -> Footprint:
    """Read the local costmap footprint, including Nav2's axis-wise padding."""
    with params_path.expanduser().resolve().open(encoding="utf-8") as file:
        config = yaml.safe_load(file)
    try:
        params = config["local_costmap"]["local_costmap"]["ros__parameters"]
        points = params["footprint"]
        if isinstance(points, str):
            points = yaml.safe_load(points)
        polygon = validate_footprint(points)
        # Nav2 Humble defaults to 0.01 m and pads each signed coordinate.
        padding = float(params.get("footprint_padding", 0.01))
        if not math.isfinite(padding) or padding < 0.0:
            raise ValueError("footprint_paddingは有限な0以上の値にしてください")
        padded = tuple(
            tuple(value + padding * ((value > 0) - (value < 0)) for value in point)
            for point in polygon
        )
        return validate_footprint(padded)
    except (KeyError, TypeError) as error:
        raise ValueError(
            "Nav2設定にlocal_costmap.local_costmap.ros__parameters.footprintが必要です"
        ) from error


@dataclass(frozen=True)
class GridMap:
    yaml_path: Path
    image_path: Path
    width: int
    height: int
    resolution: float
    origin_x: float
    origin_y: float
    origin_yaw: float
    occupied_thresh: float
    free_thresh: float
    negate: bool
    pixels: bytes

    def world_to_local(self, x: float, y: float) -> tuple[float, float]:
        """Coordinates relative to the occupancy grid's translated/rotated origin."""
        dx = x - self.origin_x
        dy = y - self.origin_y

        c = math.cos(self.origin_yaw)
        s = math.sin(self.origin_yaw)

        # R(-yaw) * [dx, dy]
        return c * dx + s * dy, -s * dx + c * dy

    def world_to_image(self, x: float, y: float) -> Optional[tuple[int, int]]:
        """Convert map-frame coordinates to PGM row/column."""
        local_x, local_y = self.world_to_local(x, y)

        map_x = math.floor(local_x / self.resolution)
        map_y = math.floor(local_y / self.resolution)

        if (
            map_x < 0
            or map_x >= self.width
            or map_y < 0
            or map_y >= self.height
        ):
            return None

        row = self.height - 1 - map_y
        col = map_x
        return row, col

    def cell_state(self, row: int, col: int) -> str:
        pixel = self.pixels[row * self.width + col]
        occupancy = (
            pixel / 255.0 if self.negate else (255 - pixel) / 255.0
        )

        if occupancy > self.occupied_thresh:
            return "occupied"
        if occupancy < self.free_thresh:
            return "free"
        return "unknown"

    def clearance_check(
        self,
        x: float,
        y: float,
        yaw: float,
        footprint: Footprint,
        clearance: float,
        unknown_is_obstacle: bool,
    ) -> tuple[bool, str]:
        """Check the filled, oriented footprint and an extra exterior margin.

        Obstacle cells are conservatively enclosed by their circumscribed circles
        so a cell touching an edge or corner cannot slip between sampled points.
        """
        if not all(math.isfinite(v) for v in (x, y, yaw, clearance)) or clearance < 0:
            raise ValueError("位置・yaw・clearanceは有限値、clearanceは0以上が必要です")
        c, s = math.cos(yaw), math.sin(yaw)
        polygon = tuple(
            self.world_to_local(x + c * px - s * py, y + s * px + c * py)
            for px, py in footprint
        )
        min_x = min(px for px, _ in polygon) - clearance
        max_x = max(px for px, _ in polygon) + clearance
        min_y = min(py for _, py in polygon) - clearance
        max_y = max(py for _, py in polygon) + clearance
        if (min_x < 0 or min_y < 0 or max_x >= self.width * self.resolution
                or max_y >= self.height * self.resolution):
            return False, "車体または追加余裕が地図範囲外"

        cell_margin = self.resolution / math.sqrt(2.0)
        limit = clearance + cell_margin
        for map_y in range(
            max(0, math.floor(min_y / self.resolution) - 1),
            min(self.height, math.floor(max_y / self.resolution) + 2),
        ):
            row = self.height - 1 - map_y
            for col in range(
                max(0, math.floor(min_x / self.resolution) - 1),
                min(self.width, math.floor(max_x / self.resolution) + 2),
            ):
                state = self.cell_state(row, col)
                if state == "free" or (state == "unknown" and not unknown_is_obstacle):
                    continue
                if distance_to_polygon(
                    (col + 0.5) * self.resolution,
                    (map_y + 0.5) * self.resolution,
                    polygon,
                ) > limit + 1.0e-12:
                    continue
                if state == "occupied":
                    return False, "車体または追加余裕が障害物に接触"
                return False, "車体または追加余裕が未知領域に接触"

        return True, "free"


def read_pgm(path: Path) -> tuple[int, int, int, bytes]:
    path = path.expanduser().resolve()

    with path.open("rb") as file:
        tokens: list[bytes] = []
        while len(tokens) < 4:
            line = file.readline()
            if not line:
                raise RuntimeError(f"PGMヘッダが不完全です: {path}")
            line = line.split(b"#", 1)[0]
            tokens.extend(line.split())

        magic = tokens[0]
        width = int(tokens[1])
        height = int(tokens[2])
        max_value = int(tokens[3])

        if magic == b"P5":
            if max_value > 255:
                raise RuntimeError("16-bit PGMには未対応です")
            pixels = file.read()
        elif magic == b"P2":
            remaining = b" ".join(tokens[4:]) + b" " + file.read()
            values = [int(token) for token in remaining.split()]
            pixels = bytes(values)
        else:
            raise RuntimeError(
                f"対応していないPGM形式です: {magic.decode(errors='replace')}"
            )

    expected = width * height
    if len(pixels) != expected:
        raise RuntimeError(
            f"PGM画素数不一致: expected={expected}, actual={len(pixels)}"
        )

    return width, height, max_value, pixels


def load_grid_map(yaml_path: Path) -> GridMap:
    yaml_path = yaml_path.expanduser().resolve()
    if not yaml_path.is_file():
        raise FileNotFoundError(f"地図YAMLが見つかりません: {yaml_path}")

    with yaml_path.open("r", encoding="utf-8") as file:
        config = yaml.safe_load(file)

    required = (
        "image",
        "resolution",
        "origin",
        "negate",
        "occupied_thresh",
        "free_thresh",
    )
    missing = [name for name in required if name not in config]
    if missing:
        raise RuntimeError(
            "地図YAMLに必要な項目がありません: " + ", ".join(missing)
        )

    image_path = Path(str(config["image"])).expanduser()
    if not image_path.is_absolute():
        image_path = yaml_path.parent / image_path
    image_path = image_path.resolve()

    width, height, max_value, pixels = read_pgm(image_path)
    if max_value != 255:
        # Convert the supported 8-bit range to Nav2's expected 0..255 scale.
        pixels = bytes(round(value * 255 / max_value) for value in pixels)

    origin = config["origin"]
    if not isinstance(origin, list) or len(origin) < 3:
        raise RuntimeError("地図YAMLのoriginは[x, y, yaw]にしてください")

    occupied_thresh = float(config["occupied_thresh"])
    free_thresh = float(config["free_thresh"])
    if not (0.0 <= free_thresh < occupied_thresh <= 1.0):
        raise RuntimeError("地図YAMLのfree/occupied閾値が不正です")

    resolution = float(config["resolution"])
    if not math.isfinite(resolution) or resolution <= 0.0:
        raise RuntimeError("地図YAMLのresolutionは有限な正の値にしてください")
    if not all(math.isfinite(float(value)) for value in origin[:3]):
        raise RuntimeError("地図YAMLのoriginは有限値にしてください")

    return GridMap(
        yaml_path=yaml_path,
        image_path=image_path,
        width=width,
        height=height,
        resolution=resolution,
        origin_x=float(origin[0]),
        origin_y=float(origin[1]),
        origin_yaw=float(origin[2]),
        occupied_thresh=occupied_thresh,
        free_thresh=free_thresh,
        negate=bool(int(config["negate"])),
        pixels=pixels,
    )
