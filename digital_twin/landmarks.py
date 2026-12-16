"""Геометрическая модель известных ориентиров и стереокамеры БПЛА."""

from dataclasses import dataclass
from math import cos, pi, sin, tan

import numpy as np


@dataclass(frozen=True)
class Landmark:
    """Известный объект и координаты его визуальных точек в локальной системе."""

    number: int
    name: str
    kind: str
    center_enu: np.ndarray
    rotation_local_to_enu: np.ndarray
    points_local: np.ndarray

    def points_enu(self) -> np.ndarray:
        return self.center_enu + self.points_local @ self.rotation_local_to_enu.T


class LandmarkMap:
    """Строит визуальные признаки из геометрии препятствий миссии."""

    def __init__(self, mission):
        self.landmarks = [self._from_obstacle(mission, obstacle) for obstacle in mission.obstacles]
        landing = mission.waypoints[-1]
        number = max((landmark.number for landmark in self.landmarks), default=0) + 1
        self.landmarks.append(Landmark(
            number,
            "Посадочная площадка",
            "landing_pad",
            np.array([
                landing.x,
                landing.y,
                float(mission.terrain.height(landing.x, landing.y)) + 0.1,
            ]),
            np.eye(3),
            self._box_points(12.0, 12.0, -0.05, 0.05),
        ))

    @staticmethod
    def _box_points(width: float, depth: float, lower_z: float, upper_z: float) -> np.ndarray:
        return np.array([
            [x, y, z]
            for x in (-width / 2.0, width / 2.0)
            for y in (-depth / 2.0, depth / 2.0)
            for z in (lower_z, upper_z)
        ])

    @classmethod
    def _from_obstacle(cls, mission, obstacle) -> Landmark:
        angle = obstacle.angle_deg * pi / 180.0
        rotation = np.array([
            [cos(angle), -sin(angle), 0.0],
            [sin(angle), cos(angle), 0.0],
            [0.0, 0.0, 1.0],
        ])
        ground = float(mission.terrain.height(obstacle.x, obstacle.y))
        if obstacle.kind == "bridge":
            center = np.array([obstacle.x, obstacle.y, ground])
            points = []
            for along in (-obstacle.length_m * 0.28, obstacle.length_m * 0.28):
                for across in (-obstacle.width_m / 2.0 + 8.0, obstacle.width_m / 2.0 - 8.0):
                    for z in (4.0, obstacle.deck_agl_m - 2.0):
                        points.append([along, across, z])
            points_local = np.array(points)
        elif obstacle.kind == "no_fly":
            center = np.array([obstacle.x, obstacle.y, ground + 20.0])
            points_local = cls._box_points(8.0, 8.0, -5.0, 5.0)
        else:
            center = np.array([obstacle.x, obstacle.y, ground + obstacle.height_m * 0.55])
            points_local = cls._box_points(
                obstacle.radius_m * 1.2,
                obstacle.radius_m * 1.2,
                -obstacle.height_m * 0.20,
                obstacle.height_m * 0.20,
            )
        return Landmark(
            obstacle.number,
            obstacle.name,
            obstacle.kind,
            center,
            rotation,
            points_local,
        )


@dataclass(frozen=True)
class LandmarkMeasurement:
    """Относительное положение ориентира в осях корпуса и его неопределённость."""

    landmark: Landmark
    relative_position_body: np.ndarray
    covariance: np.ndarray
    delay_s: float
    quality: float
    visible_points: int
    reprojection_error_m: float
    range_m: float


class StereoLandmarkCamera:
    """Проецирует известные точки и восстанавливает их по шумной стереопаре."""

    max_range_m = 160.0

    def __init__(self, rng: np.random.Generator):
        self.rng = rng
        self.width_px = 1280
        self.height_px = 720
        self.focal_x_px = self.width_px / (2.0 * tan(90.0 * pi / 360.0))
        self.focal_y_px = self.height_px / (2.0 * tan(103.0 * pi / 360.0))
        self.center_px = np.array([self.width_px / 2.0, self.height_px / 2.0])
        self.baseline_m = 0.35
        self.offset_body = np.array([0.12, 0.0, 0.04])

    @staticmethod
    def _align_points(local_points: np.ndarray, measured_points: np.ndarray) -> tuple[np.ndarray, np.ndarray, float]:
        local_mean = local_points.mean(axis=0)
        measured_mean = measured_points.mean(axis=0)
        local_centered = local_points - local_mean
        measured_centered = measured_points - measured_mean
        u, _, vt = np.linalg.svd(local_centered.T @ measured_centered)
        rotation = vt.T @ u.T
        if np.linalg.det(rotation) < 0.0:
            vt[-1] *= -1.0
            rotation = vt.T @ u.T
        translation = measured_mean - rotation @ local_mean
        residual = (local_points @ rotation.T + translation) - measured_points
        rms = float(np.sqrt(np.mean(np.sum(residual**2, axis=1))))
        return rotation, translation, rms

    def read(
        self,
        landmark: Landmark,
        true_position: np.ndarray,
        rotation_body_to_enu: np.ndarray,
        angular_rate_body: np.ndarray,
    ) -> LandmarkMeasurement | None:
        """Возвращает измерение только при достаточной видимой геометрии объекта."""
        points_enu = landmark.points_enu()
        camera_position = true_position + rotation_body_to_enu @ self.offset_body
        points_body = (points_enu - camera_position) @ rotation_body_to_enu
        ranges = np.linalg.norm(points_body, axis=1)
        depth = points_body[:, 0]
        valid = (
            (depth > 0.5)
            & (ranges <= self.max_range_m)
            & (np.abs(points_body[:, 1] / np.maximum(depth, 1e-6)) <= (self.width_px / 2.0 - 5.0) / self.focal_x_px)
            & (np.abs(points_body[:, 2] / np.maximum(depth, 1e-6)) <= (self.height_px / 2.0 - 5.0) / self.focal_y_px)
        )
        indices = np.flatnonzero(valid)
        if indices.size < 4:
            return None

        range_quality = float(np.clip(1.0 - 0.45 * float(np.median(ranges[indices])) / self.max_range_m, 0.45, 1.0))
        light_quality = 0.68 if landmark.kind == "bridge" else 0.92
        blur_quality = 1.0 - 0.55 * np.clip(float(np.linalg.norm(angular_rate_body)) / 3.0, 0.0, 1.0)
        quality = range_quality * light_quality * blur_quality
        detection_probability = min(0.985, 0.70 + 0.30 * quality)
        detected = self.rng.random(indices.size) < detection_probability
        indices = indices[detected]
        if indices.size < 4:
            return None

        true_disparity = self.focal_x_px * self.baseline_m / depth[indices]
        pixel_sigma = 0.25 + 0.75 * (1.0 - quality)
        disparity_sigma = 0.08 + 0.20 * (1.0 - quality)
        measured_u = (
            self.center_px[0]
            + self.focal_x_px * points_body[indices, 1] / depth[indices]
            + self.rng.normal(0.0, pixel_sigma, indices.size)
        )
        measured_v = (
            self.center_px[1]
            + self.focal_y_px * points_body[indices, 2] / depth[indices]
            + self.rng.normal(0.0, pixel_sigma, indices.size)
        )
        measured_disparity = true_disparity + self.rng.normal(0.0, disparity_sigma, indices.size)
        if np.any(measured_disparity <= 0.02):
            return None

        measured_depth = self.focal_x_px * self.baseline_m / measured_disparity
        measured_points = np.column_stack((
            measured_depth,
            (measured_u - self.center_px[0]) * measured_depth / self.focal_x_px,
            (measured_v - self.center_px[1]) * measured_depth / self.focal_y_px,
        ))
        try:
            _, relative_position, reprojection_error = self._align_points(
                landmark.points_local[indices],
                measured_points,
            )
        except np.linalg.LinAlgError:
            return None
        if not np.all(np.isfinite(relative_position)):
            return None

        median_depth = float(np.median(depth[indices]))
        depth_sigma = median_depth**2 * disparity_sigma / (self.focal_x_px * self.baseline_m)
        lateral_sigma = median_depth * pixel_sigma / self.focal_x_px
        sigma = np.sqrt(
            depth_sigma**2 / max(indices.size / 2.0, 1.0)
            + lateral_sigma**2
            + reprojection_error**2
        )
        sigma = float(np.clip(1.2 * sigma + 0.25, 0.35, 60.0))
        delay_s = 0.06 + 0.10 * (1.0 - quality) + self.rng.uniform(0.0, 0.03)
        return LandmarkMeasurement(
            landmark,
            relative_position,
            np.eye(3) * sigma**2,
            delay_s,
            quality,
            int(indices.size),
            reprojection_error,
            float(np.median(ranges[indices])),
        )
