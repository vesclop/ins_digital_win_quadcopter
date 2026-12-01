"""Карта местности, контрольные точки и безопасная геометрия маршрута.

Файл содержит демонстрационный полигон по ТЗ, проверку пользовательских JSON,
аналитический рельеф и построители манёвров. Запретные зоны и горизонтальные
препятствия обходятся касательными и дугами с явным запасом, вертикальные объекты —
подъёмом, мосты — снижением под пролёт. Готовый маршрут используется и физическим
расчётом, и 2D-редактором, и 3D-воспроизведением, поэтому геометрия едина везде.
"""

from __future__ import annotations

from copy import deepcopy
from dataclasses import dataclass
from math import acos, atan2, hypot, pi, sqrt
from typing import Any

import numpy as np

from sensors import distance_2d


@dataclass(frozen=True)
class Obstacle:
    """Геометрия препятствия, требуемое удлинение и предпочтительная сторона обхода."""
    number: int
    name: str
    kind: str
    x: float
    y: float
    extra_path_fraction: float
    radius_m: float = 0.0
    height_m: float = 0.0
    deck_agl_m: float = 35.0
    side: str = "auto"
    length_m: float = 340.0
    width_m: float = 70.0
    angle_deg: float = 0.0


@dataclass(frozen=True)
class Waypoint:
    """Узел сглаженного маршрута: абсолютная позиция ENU, скорость и связанное препятствие."""
    x: float
    y: float
    z: float
    speed_m_s: float
    label: str
    obstacle_number: int = 0


@dataclass(frozen=True)
class RouteEvent:
    """Связывает препятствие с прямым и фактическим участками для проверки удлинения."""
    obstacle: Obstacle
    direct_length_m: float
    detour_length_m: float
    waypoint_indices: tuple[int, int, int]

    @property
    def actual_extra_fraction(self) -> float:
        """Возвращает относительное удлинение обхода относительно прямого участка."""
        return self.detour_length_m / self.direct_length_m - 1.0


DEFAULT_MISSION_CONFIG: dict[str, Any] = {
    "version": 1,
    "scenario": "assignment",
    "name": "Полигон по ТЗ: 7 препятствий и мост",
    "terrain": {
        "base_height_m": 105.0,
        "relief_amplitude_m": 10.0,
        "detail_amplitude_m": 6.0,
        "slope_m_per_m": 0.002,
    },
    "settings": {
        "cruise_agl_m": 60.0,
        "cruise_speed_m_s": 12.0,
        "maneuver_speed_m_s": 6.0,
        "clearance_m": 12.0,
        "initial_soc_pct": 100.0,
        "reserve_pct": 20.0,
        "critical_soc_pct": 8.0,
    },
    "bounds": {"x_min": -150.0, "x_max": 5600.0, "y_min": -420.0, "y_max": 420.0},
    "waypoints": [
        {"x": 0.0, "y": 0.0, "agl": 2.0, "speed": 0.0, "label": "Старт"},
        {"x": 5450.0, "y": 0.0, "agl": 2.0, "speed": 2.5, "label": "Посадка"},
    ],
    "obstacles": [
        {"number": 1, "name": "Запретная зона", "kind": "no_fly", "x": 600.0, "y": 0.0, "radius_m": 65.0, "height_m": 130.0, "extra_path_fraction": 0.20, "side": "left"},
        {"number": 2, "name": "Вертикальный облёт 1", "kind": "vertical", "x": 1200.0, "y": 0.0, "radius_m": 35.0, "height_m": 70.0, "extra_path_fraction": 0.04},
        {"number": 3, "name": "Вертикальный облёт 2", "kind": "vertical", "x": 1800.0, "y": 0.0, "radius_m": 35.0, "height_m": 70.0, "extra_path_fraction": 0.04},
        {"number": 4, "name": "Вертикальный облёт 3", "kind": "vertical", "x": 2400.0, "y": 0.0, "radius_m": 35.0, "height_m": 70.0, "extra_path_fraction": 0.04},
        {"number": 5, "name": "Поворот на 4 %", "kind": "horizontal", "x": 3000.0, "y": 0.0, "radius_m": 30.0, "height_m": 110.0, "extra_path_fraction": 0.04, "side": "left"},
        {"number": 6, "name": "Поворот на 5 %", "kind": "horizontal", "x": 3600.0, "y": 0.0, "radius_m": 30.0, "height_m": 110.0, "extra_path_fraction": 0.05, "side": "right"},
        {"number": 7, "name": "Поворот на 6 %", "kind": "horizontal", "x": 4200.0, "y": 0.0, "radius_m": 30.0, "height_m": 110.0, "extra_path_fraction": 0.06, "side": "right"},
        {"number": 8, "name": "Стальной мост", "kind": "bridge", "x": 4800.0, "y": 0.0, "radius_m": 45.0, "height_m": 45.0, "deck_agl_m": 45.0, "length_m": 340.0, "width_m": 70.0, "angle_deg": 90.0, "extra_path_fraction": 0.04},
    ],
}


def default_mission_config() -> dict[str, Any]:
    """Возвращает независимую копию демонстрационного полигона, безопасную для редактирования."""
    return deepcopy(DEFAULT_MISSION_CONFIG)


def _finite_number(value: Any, name: str, minimum: float, maximum: float) -> float:
    """Преобразует параметр в конечное число и проверяет допустимый диапазон."""
    try:
        result = float(value)
    except (TypeError, ValueError) as exc:
        raise ValueError(f"Параметр {name} должен быть числом") from exc
    if not np.isfinite(result) or not minimum <= result <= maximum:
        raise ValueError(f"Параметр {name} должен быть в диапазоне {minimum}…{maximum}")
    return result


def bridge_coordinates(obstacle: Obstacle, x: Any, y: Any) -> tuple[Any, Any]:
    """Переводит ENU в оси моста: вдоль проезжей части и поперёк неё."""
    angle = obstacle.angle_deg * pi / 180.0
    dx = np.asarray(x) - obstacle.x
    dy = np.asarray(y) - obstacle.y
    along = dx * np.cos(angle) + dy * np.sin(angle)
    across = -dx * np.sin(angle) + dy * np.cos(angle)
    return along, across


class Terrain:
    """Высотная модель в метрах; оси X и Y направлены на восток и север."""

    def __init__(self, config: dict[str, Any] | None = None, obstacles: list[Obstacle] | None = None):
        """Сохраняет параметры рельефа и препятствия, влияющие на холмы, долины и помехи."""
        self.config = config or default_mission_config()["terrain"]
        self.assignment = config is None
        self.obstacles = obstacles or []

    def height(self, x, y):
        """Вычисляет истинную высоту рельефа в одной точке или на массивах координат."""
        x_array = np.asarray(x)
        y_array = np.asarray(y)
        cfg = self.config
        base = float(cfg.get("base_height_m", 105.0))
        relief = float(cfg.get("relief_amplitude_m", 10.0))
        detail = float(cfg.get("detail_amplitude_m", 6.0))
        slope = float(cfg.get("slope_m_per_m", 0.0))
        height = base + relief * np.sin(x_array / 450.0) + detail * np.cos(y_array / 180.0) + slope * x_array
        if self.assignment:
            height = height + (
                16.0 * np.exp(-((x_array - 1200.0) / 120.0) ** 2 - (y_array / 150.0) ** 2)
                + 20.0 * np.exp(-((x_array - 1800.0) / 130.0) ** 2 - (y_array / 170.0) ** 2)
                + 13.0 * np.exp(-((x_array - 2400.0) / 110.0) ** 2 - (y_array / 140.0) ** 2)
                - 28.0 * np.exp(-((x_array - 4800.0) / 850.0) ** 2 - (y_array / 105.0) ** 2)
            )
        else:
            for obstacle in self.obstacles:
                if obstacle.kind == "vertical":
                    height = height + obstacle.height_m * 0.45 * np.exp(
                        -((x_array - obstacle.x) / max(obstacle.radius_m * 3.0, 60.0)) ** 2
                        -((y_array - obstacle.y) / max(obstacle.radius_m * 3.0, 60.0)) ** 2
                    )
            for obstacle in self.obstacles:
                if obstacle.kind == "bridge":
                    along, across = bridge_coordinates(obstacle, x_array, y_array)
                    height = height - 28.0 * np.exp(-(along / 105.0) ** 2 - (across / 850.0) ** 2)
        return float(height) if height.ndim == 0 else height

    def map_height(self, x, y):
        """Возвращает неточную картографическую высоту для радиовысотомера."""
        x_array = np.asarray(x)
        y_array = np.asarray(y)
        error = 1.4 * np.sin(x_array / 370.0) + 0.8 * np.cos(y_array / 120.0)
        return self.height(x, y) + error

    def vio_available(self, x: float, y: float) -> bool:
        """Определяет доступность VIO по слаботекстурированному полю и тени моста."""
        low_texture_field = 2550.0 < x < 2750.0 if self.assignment else False
        bridge_shadow = False
        for obstacle in self.obstacles:
            if obstacle.kind != "bridge":
                continue
            along, across = bridge_coordinates(obstacle, x, y)
            if abs(along) < obstacle.length_m / 2.0 + 10.0 and abs(across) < obstacle.width_m / 2.0 + 10.0:
                bridge_shadow = True
                break
        return not (low_texture_field or bridge_shadow)

    def magnetic_disturbance_enu_ut(self, x: float, y: float) -> np.ndarray:
        """Суммирует магнитные помехи стальных мостов в координатах ENU, мкТл."""
        disturbance = np.zeros(3)
        for obstacle in self.obstacles:
            if obstacle.kind != "bridge":
                continue
            distance = distance_2d(x, y, obstacle.x, obstacle.y)
            amplitude = 42.0 * np.exp(-0.5 * (distance / 70.0) ** 2)
            disturbance += np.array([amplitude, -0.25 * amplitude, 0.0])
        return disturbance


class Mission:
    """Проверенная карта, аналитический рельеф и безопасный сглаженный маршрут полёта."""
    def __init__(self, config: dict[str, Any] | None = None):
        """Проверяет JSON, строит препятствия, расчётные узлы, сплайны и безопасный профиль."""
        self.config = self._validate_config(config or default_mission_config())
        self.settings = self.config["settings"]
        self.cruise_agl_m = self.settings["cruise_agl_m"]
        self.bridge_agl_m = 25.0
        self.bridge_deck_agl_m = 35.0
        self.obstacles = [self._make_obstacle(item, index) for index, item in enumerate(self.config["obstacles"])]
        self.terrain = Terrain(self.config["terrain"], self.obstacles)
        self.terrain.assignment = self.config.get("scenario") == "assignment"
        design_waypoints, self.events = self._build_route()
        self.design_waypoints = design_waypoints
        self.design_route_array = np.array([[p.x, p.y, p.z] for p in design_waypoints])
        self.design_ideal_length_m = self._polyline_length(self.design_route_array)
        self.waypoints = self._smooth_route(design_waypoints)
        self.route_array = np.array([[p.x, p.y, p.z] for p in self.waypoints])
        self._enforce_route_clearance()
        self.route_array = np.array([[p.x, p.y, p.z] for p in self.waypoints])

    @staticmethod
    def _validate_config(config: dict[str, Any]) -> dict[str, Any]:
        """Нормализует пользовательский JSON и отклоняет опасные или неполные параметры."""
        if not isinstance(config, dict):
            raise ValueError("Миссия должна быть JSON-объектом")
        result = deepcopy(config)
        result["version"] = 1
        result["name"] = str(result.get("name", "Миссия без названия"))[:100]
        result["scenario"] = str(result.get("scenario", "custom"))
        terrain = result.setdefault("terrain", {})
        for key, default, lo, hi in [
            ("base_height_m", 105.0, -500.0, 5000.0),
            ("relief_amplitude_m", 10.0, 0.0, 300.0),
            ("detail_amplitude_m", 6.0, 0.0, 100.0),
            ("slope_m_per_m", 0.0 if result["scenario"] != "assignment" else 0.002, -0.05, 0.05),
        ]:
            terrain[key] = _finite_number(terrain.get(key, default), key, lo, hi)
        settings = result.setdefault("settings", {})
        for key, default, lo, hi in [
            ("cruise_agl_m", 60.0, 5.0, 500.0),
            ("cruise_speed_m_s", 12.0, 1.0, 25.0),
            ("maneuver_speed_m_s", 6.0, 1.0, 15.0),
            ("clearance_m", 12.0, 5.0, 80.0),
            ("initial_soc_pct", 100.0, 1.0, 100.0),
            ("reserve_pct", 20.0, 5.0, 50.0),
            ("critical_soc_pct", 8.0, 1.0, 20.0),
        ]:
            settings[key] = _finite_number(settings.get(key, default), key, lo, hi)
        if settings["critical_soc_pct"] >= settings["reserve_pct"]:
            raise ValueError("Критический заряд должен быть меньше резерва")
        bounds = result.setdefault("bounds", {})
        for key, default in [("x_min", -150.0), ("x_max", 5600.0), ("y_min", -420.0), ("y_max", 420.0)]:
            bounds[key] = _finite_number(bounds.get(key, default), key, -100000.0, 100000.0)
        if bounds["x_max"] - bounds["x_min"] < 100.0 or bounds["y_max"] - bounds["y_min"] < 100.0:
            raise ValueError("Размер карты должен быть не меньше 100 × 100 м")
        points = result.get("waypoints")
        if not isinstance(points, list) or not 2 <= len(points) <= 100:
            raise ValueError("Миссия должна содержать от 2 до 100 контрольных точек")
        for index, point in enumerate(points):
            point["x"] = _finite_number(point.get("x"), f"КТ {index + 1}: X", bounds["x_min"], bounds["x_max"])
            point["y"] = _finite_number(point.get("y"), f"КТ {index + 1}: Y", bounds["y_min"], bounds["y_max"])
            point["agl"] = _finite_number(point.get("agl", settings["cruise_agl_m"]), f"КТ {index + 1}: высота", 0.5, 1000.0)
            point["speed"] = _finite_number(point.get("speed", settings["cruise_speed_m_s"]), f"КТ {index + 1}: скорость", 0.0, 25.0)
            point["label"] = str(point.get("label", f"КТ {index + 1}"))[:80]
        obstacles = result.setdefault("obstacles", [])
        if not isinstance(obstacles, list) or len(obstacles) > 100:
            raise ValueError("На карте может быть не больше 100 препятствий")
        for index, obstacle in enumerate(obstacles):
            obstacle["number"] = index + 1
            obstacle["name"] = str(obstacle.get("name", f"Препятствие {index + 1}"))[:80]
            obstacle["kind"] = str(obstacle.get("kind", "horizontal"))
            if obstacle["kind"] not in {"no_fly", "vertical", "horizontal", "bridge"}:
                raise ValueError(f"Неизвестный тип препятствия: {obstacle['kind']}")
            obstacle["x"] = _finite_number(obstacle.get("x"), f"Препятствие {index + 1}: X", bounds["x_min"], bounds["x_max"])
            obstacle["y"] = _finite_number(obstacle.get("y"), f"Препятствие {index + 1}: Y", bounds["y_min"], bounds["y_max"])
            obstacle["radius_m"] = _finite_number(obstacle.get("radius_m", 35.0), "радиус", 5.0, 1000.0)
            obstacle["height_m"] = _finite_number(obstacle.get("height_m", 40.0), "высота", 1.0, 1000.0)
            obstacle["extra_path_fraction"] = _finite_number(obstacle.get("extra_path_fraction", 0.05), "удлинение", 0.0, 1.0)
            obstacle["deck_agl_m"] = _finite_number(obstacle.get("deck_agl_m", 35.0), "высота моста", 10.0, 200.0)
            obstacle["length_m"] = _finite_number(obstacle.get("length_m", 340.0), "длина моста", 40.0, 1000.0)
            obstacle["width_m"] = _finite_number(obstacle.get("width_m", 70.0), "ширина моста", 10.0, 200.0)
            obstacle["angle_deg"] = _finite_number(obstacle.get("angle_deg", 0.0), "поворот моста", -180.0, 180.0)
            obstacle["side"] = obstacle.get("side", "auto") if obstacle.get("side", "auto") in {"left", "right", "auto"} else "auto"
        return result

    @staticmethod
    def _make_obstacle(item: dict[str, Any], index: int) -> Obstacle:
        """Преобразует проверенный словарь в неизменяемый объект Obstacle с порядковым номером."""
        return Obstacle(
            index + 1,
            item["name"],
            item["kind"],
            item["x"],
            item["y"],
            item["extra_path_fraction"],
            item["radius_m"],
            item["height_m"],
            item["deck_agl_m"],
            item["side"],
            item["length_m"],
            item["width_m"],
            item["angle_deg"],
        )

    def to_dict(self) -> dict[str, Any]:
        """Возвращает копию исходной конфигурации для сохранения без побочных изменений."""
        return deepcopy(self.config)

    @property
    def bridge_deck_m(self) -> float:
        """Возвращает абсолютную высоту нижнего пролёта первого моста или NaN."""
        bridge = next((o for o in self.obstacles if o.kind == "bridge"), None)
        if bridge is None:
            return float("nan")
        return self.terrain.height(bridge.x, bridge.y) + bridge.deck_agl_m

    @staticmethod
    def is_under_bridge_footprint(obstacle: Obstacle, x: float, y: float, margin_m: float = 0.0) -> bool:
        """Проверяет только реальный прямоугольник деки с учётом её поворота."""
        along, across = bridge_coordinates(obstacle, x, y)
        return (
            abs(float(along)) <= obstacle.length_m / 2.0 + margin_m
            and abs(float(across)) <= obstacle.width_m / 2.0 + margin_m
        )

    def is_over_water(self, x: float, y: float) -> bool:
        """Определяет реку поперёк каждого моста, а не произвольный квадрат вокруг него."""
        for obstacle in self.obstacles:
            if obstacle.kind != "bridge":
                continue
            along, across = bridge_coordinates(obstacle, x, y)
            if abs(float(along)) < 140.0 and abs(float(across)) < 420.0:
                return True
        return False

    @staticmethod
    def _polyline_length(points: np.ndarray) -> float:
        """Суммирует евклидовы длины соседних сегментов трёхмерной ломаной."""
        return float(np.linalg.norm(np.diff(points, axis=0), axis=1).sum()) if len(points) > 1 else 0.0

    @property
    def ideal_length_m(self) -> float:
        """Возвращает полную длину итогового сглаженного маршрута в метрах."""
        return self._polyline_length(self.route_array)

    def _point(self, x: float, y: float, agl: float, speed: float, label: str, obstacle: int = 0) -> Waypoint:
        """Создаёт узел из координат и высоты AGL, переводя высоту в абсолютную Z."""
        return Waypoint(x, y, self.terrain.height(x, y) + agl, speed, label, obstacle)

    def _build_route(self) -> tuple[list[Waypoint], list[RouteEvent]]:
        """Выбирает построитель демонстрационного или пользовательского маршрута."""
        if self.config.get("scenario") == "assignment":
            return self._build_assignment_route()
        return self._build_custom_route()

    def _build_assignment_route(self) -> tuple[list[Waypoint], list[RouteEvent]]:
        """Строит полигон по ТЗ с восемью манёврами и точно заданными удлинениями."""
        start_z = self.terrain.height(0.0, 0.0) + 2.0
        waypoints = [Waypoint(0.0, 0.0, start_z, 0.0, "Старт")]
        waypoints.append(self._point(100.0, 0.0, self.cruise_agl_m, 12.0, "Набор высоты"))
        events: list[RouteEvent] = []
        for obstacle in self.obstacles:
            if obstacle.kind in {"vertical", "bridge"}:
                height_change = self.cruise_agl_m * 0.5 if obstacle.kind == "vertical" else self.cruise_agl_m - self.bridge_agl_m
                direct_length = 2.0 * height_change / sqrt((1.0 + obstacle.extra_path_fraction) ** 2 - 1.0)
            else:
                direct_length = 300.0
            half_length = direct_length / 2.0
            base_z = self.terrain.height(obstacle.x, obstacle.y) + self.cruise_agl_m
            entry = Waypoint(obstacle.x - half_length, 0.0, base_z, 7.0 if obstacle.kind != "bridge" else 5.0, f"Вход: {obstacle.name}", obstacle.number)
            lateral_offset = 0.0
            if obstacle.kind not in {"vertical", "bridge"}:
                lateral_offset = half_length * sqrt((1.0 + obstacle.extra_path_fraction) ** 2 - 1.0)
                if obstacle.side == "right":
                    lateral_offset *= -1.0
            if obstacle.kind == "vertical":
                middle_z = base_z + self.cruise_agl_m * 0.5
                speed = 5.0
            elif obstacle.kind == "bridge":
                middle_z = self.terrain.height(obstacle.x, obstacle.y) + self.bridge_agl_m
                speed = 4.0
            else:
                middle_z = base_z
                speed = 6.0 if obstacle.kind == "no_fly" else 7.0
            middle = Waypoint(obstacle.x, lateral_offset, middle_z, speed, f"Манёвр: {obstacle.name}", obstacle.number)
            exit_point = Waypoint(obstacle.x + half_length, 0.0, base_z, 12.0, f"Выход: {obstacle.name}", obstacle.number)
            first_index = len(waypoints)
            waypoints.extend([entry, middle, exit_point])
            detour_length = hypot(half_length, lateral_offset)
            if obstacle.kind in {"vertical", "bridge"}:
                detour_length = hypot(detour_length, abs(middle_z - base_z))
            events.append(RouteEvent(obstacle, direct_length, 2.0 * detour_length, (first_index, first_index + 1, first_index + 2)))
        waypoints.append(self._point(5350.0, 0.0, self.cruise_agl_m, 12.0, "Точка начала посадки"))
        waypoints.append(self._point(5450.0, 0.0, 2.0, 2.5, "Посадка"))
        return waypoints, events

    def _build_custom_route(self) -> tuple[list[Waypoint], list[RouteEvent]]:
        """Соединяет КТ пользователя, добавляет набор/посадку и последовательно обходит препятствия."""
        source = self.config["waypoints"]
        control = [self._point(p["x"], p["y"], p["agl"], p["speed"], p["label"]) for p in source]
        first_leg_m = hypot(control[1].x - control[0].x, control[1].y - control[0].y)
        if control[0].z - self.terrain.height(control[0].x, control[0].y) < 5.0 and first_leg_m > 200.0:
            fraction = min(0.2, 100.0 / max(first_leg_m, 1.0))
            x = control[0].x + fraction * (control[1].x - control[0].x)
            y = control[0].y + fraction * (control[1].y - control[0].y)
            control.insert(1, self._point(x, y, self.cruise_agl_m, self.settings["cruise_speed_m_s"], "Набор высоты"))
        if control[-1].z - self.terrain.height(control[-1].x, control[-1].y) < 5.0:
            previous, last = control[-2], control[-1]
            distance = hypot(last.x - previous.x, last.y - previous.y)
            if distance > 200.0:
                fraction = max(0.0, 1.0 - 100.0 / distance)
                x = previous.x + fraction * (last.x - previous.x)
                y = previous.y + fraction * (last.y - previous.y)
                control.insert(-1, self._point(x, y, self.cruise_agl_m, self.settings["cruise_speed_m_s"], "Начало посадки"))
        waypoints = [control[0]]
        events: list[RouteEvent] = []
        handled: set[int] = set()
        for start, end in zip(control[:-1], control[1:]):
            a = np.array([start.x, start.y, start.z])
            b = np.array([end.x, end.y, end.z])
            horizontal = b[:2] - a[:2]
            length = float(np.linalg.norm(horizontal))
            if length < 1e-6:
                waypoints.append(end)
                continue
            direction = horizontal / length
            crossings = []
            for obstacle in self.obstacles:
                if obstacle.number in handled:
                    continue
                relative = np.array([obstacle.x, obstacle.y]) - a[:2]
                along = float(relative @ direction)
                closest = a[:2] + np.clip(along, 0.0, length) * direction
                distance = float(np.linalg.norm(closest - np.array([obstacle.x, obstacle.y])))
                if 0.0 < along < length and distance <= obstacle.radius_m + self.settings["clearance_m"]:
                    crossings.append((along, obstacle))
            crossings.sort(key=lambda item: item[0])
            for crossing_index, (along, obstacle) in enumerate(crossings):
                handled.add(obstacle.number)
                current = waypoints[-1]
                current_a = np.array([current.x, current.y, current.z])
                if crossing_index + 1 < len(crossings):
                    next_along = crossings[crossing_index + 1][0]
                    safe_length = 2.0 * (obstacle.radius_m + self.settings["clearance_m"]) + 60.0
                    local_along = min(along + safe_length, (along + next_along) / 2.0)
                    local_b = a + np.array([direction[0], direction[1], 0.0]) * local_along
                    local_b[2] = a[2] + local_along / length * (b[2] - a[2])
                else:
                    local_b = b
                if np.linalg.norm(local_b[:2] - current_a[:2]) < 1e-6:
                    continue
                if obstacle.kind in {"no_fly", "horizontal"}:
                    detour, direct_length, detour_length = self._tangent_detour(current_a, local_b, obstacle)
                    first_index = len(waypoints) - 1
                    waypoints.extend(detour)
                    events.append(RouteEvent(
                        obstacle,
                        direct_length,
                        detour_length,
                        (first_index, first_index + len(detour) // 2, first_index + len(detour) - 1),
                    ))
                    continue
                entry, middle, exit_point, event = self._detour_for_obstacle(current_a, local_b, obstacle)
                if np.linalg.norm(np.array([entry.x, entry.y, entry.z]) - np.array([waypoints[-1].x, waypoints[-1].y, waypoints[-1].z])) > 0.1:
                    waypoints.append(entry)
                first_index = len(waypoints) - 1
                waypoints.extend([middle, exit_point])
                events.append(RouteEvent(obstacle, event[0], event[1], (first_index, first_index + 1, first_index + 2)))
            waypoints.append(end)
        return waypoints, events

    @staticmethod
    def _circle_tangents(point: np.ndarray, center: np.ndarray, radius: float) -> list[np.ndarray]:
        """Находит обе точки касания окружности безопасного радиуса из внешней точки."""
        relative = point - center
        distance = float(np.linalg.norm(relative))
        if distance <= radius + 1e-6:
            raise ValueError("Контрольная точка находится внутри зоны безопасности препятствия")
        center_angle = atan2(float(relative[1]), float(relative[0]))
        tangent_angle = acos(radius / distance)
        return [
            center + radius * np.array([np.cos(center_angle + sign * tangent_angle), np.sin(center_angle + sign * tangent_angle)])
            for sign in (1.0, -1.0)
        ]

    def _detour_is_clear(self, coordinates: np.ndarray, obstacle_number: int) -> bool:
        """Проверяет все прямые и дуговые сегменты кандидата на пересечение соседних зон."""
        for other in self.obstacles:
            if other.number == obstacle_number or other.kind not in {"no_fly", "horizontal"}:
                continue
            center = np.array([other.x, other.y])
            safe_radius = other.radius_m + self.settings["clearance_m"]
            for start, end in zip(coordinates[:-1], coordinates[1:]):
                segment = end - start
                denominator = float(segment @ segment)
                if denominator < 1e-9:
                    continue
                fraction = float(np.clip((center - start) @ segment / denominator, 0.0, 1.0))
                if np.linalg.norm(center - (start + fraction * segment)) < safe_radius - 0.2:
                    return False
        return True

    def _tangent_detour(self, a: np.ndarray, b: np.ndarray, obstacle: Obstacle) -> tuple[list[Waypoint], float, float]:
        """Выбирает кратчайший путь «касательная—дуга—касательная» с нужной стороной и запасом."""
        center = np.array([obstacle.x, obstacle.y])
        safe_radius = obstacle.radius_m + self.settings["clearance_m"]
        direction = b[:2] - a[:2]
        length = float(np.linalg.norm(direction))
        direction /= length
        entries = self._circle_tangents(a[:2], center, safe_radius)
        exits = self._circle_tangents(b[:2], center, safe_radius)
        candidates = []
        for entry in entries:
            entry_angle = atan2(float(entry[1] - center[1]), float(entry[0] - center[0]))
            for exit_point in exits:
                exit_angle = atan2(float(exit_point[1] - center[1]), float(exit_point[0] - center[0]))
                for arc_direction in (1.0, -1.0):
                    if arc_direction > 0.0:
                        arc_angle = (exit_angle - entry_angle) % (2.0 * pi)
                    else:
                        arc_angle = -((entry_angle - exit_angle) % (2.0 * pi))
                    samples = max(3, int(np.ceil(safe_radius * abs(arc_angle) / 5.0)))
                    angles = np.linspace(entry_angle, entry_angle + arc_angle, samples + 1)
                    arc = center + safe_radius * np.column_stack((np.cos(angles), np.sin(angles)))
                    coordinates = np.vstack((entry, arc[1:-1], exit_point))
                    full_path = np.vstack((a[:2], coordinates, b[:2]))
                    if not self._detour_is_clear(full_path, obstacle.number):
                        continue
                    middle = arc[len(arc) // 2] - center
                    cross = direction[0] * middle[1] - direction[1] * middle[0]
                    if obstacle.side == "left" and cross <= 0.0 or obstacle.side == "right" and cross >= 0.0:
                        continue
                    detour_length = float(np.linalg.norm(a[:2] - entry) + np.linalg.norm(b[:2] - exit_point) + safe_radius * abs(arc_angle))
                    candidates.append((detour_length, coordinates))
        if not candidates:
            raise ValueError(
                f"Не удалось обойти «{obstacle.name}» с выбранной стороны. "
                "Уберите КТ из зоны безопасности или измените сторону облёта"
            )
        _, coordinates = min(candidates, key=lambda item: item[0])
        fractions = np.clip(((coordinates - a[:2]) @ direction) / length, 0.0, 1.0)
        speed = self.settings["maneuver_speed_m_s"]
        points = []
        for index, (xy, fraction) in enumerate(zip(coordinates, fractions)):
            z = float(a[2] + fraction * (b[2] - a[2]))
            if index == 0:
                label = f"Касательная: {obstacle.name}"
            elif index == len(coordinates) - 1:
                label = f"Выход: {obstacle.name}"
            else:
                label = f"Дуга облёта: {obstacle.name}"
            points.append(Waypoint(float(xy[0]), float(xy[1]), z, speed, label, obstacle.number))
        direct_length = float(np.linalg.norm(b - a))
        detour_length = float(np.linalg.norm(a[:2] - coordinates[0]) + np.linalg.norm(b[:2] - coordinates[-1]))
        detour_length += sum(
            float(np.linalg.norm(end - start))
            for start, end in zip(coordinates[:-1], coordinates[1:])
        )
        return points, direct_length, detour_length

    def _detour_for_obstacle(self, a: np.ndarray, b: np.ndarray, obstacle: Obstacle) -> tuple[Waypoint, Waypoint, Waypoint, tuple[float, float]]:
        """Строит вход, центральный манёвр и выход для вертикального препятствия или моста."""
        horizontal = b[:2] - a[:2]
        length = float(np.linalg.norm(horizontal))
        direction = horizontal / length
        center = np.array([obstacle.x, obstacle.y])
        fraction = float(np.clip(((center - a[:2]) @ direction) / length, 0.05, 0.95))
        base_z = float(a[2] + fraction * (b[2] - a[2]))
        clearance = self.settings["clearance_m"]
        if obstacle.kind in {"vertical", "bridge"}:
            height_change = self.cruise_agl_m * 0.5 if obstacle.kind == "vertical" else max(10.0, base_z - (self.terrain.height(obstacle.x, obstacle.y) + self.bridge_agl_m))
            extra = max(obstacle.extra_path_fraction, 0.015)
            direct_length = 2.0 * height_change / sqrt((1.0 + extra) ** 2 - 1.0)
        else:
            direct_length = max(160.0, 2.0 * (obstacle.radius_m + 50.0))
        center_along = float((center - a[:2]) @ direction)
        available_before = max(5.0, center_along - 5.0)
        available_after = max(5.0, length - center_along - 5.0)
        half_length = min(direct_length / 2.0, length * 0.42, available_before, available_after)
        direct_length = half_length * 2.0
        entry_xy = center - direction * half_length
        exit_xy = center + direction * half_length
        middle_xy = center.copy()
        lateral_offset = 0.0
        speed = self.settings["maneuver_speed_m_s"]
        if obstacle.kind == "vertical":
            middle_z = max(base_z + self.cruise_agl_m * 0.5, self.terrain.height(obstacle.x, obstacle.y) + obstacle.height_m + clearance)
            speed = min(speed, 5.0)
        elif obstacle.kind == "bridge":
            middle_z = self.terrain.height(obstacle.x, obstacle.y) + min(self.bridge_agl_m, obstacle.deck_agl_m - 5.0)
            speed = min(speed, 4.0)
        else:
            middle_z = base_z
            lateral_offset = obstacle.radius_m + clearance + 20.0
            if obstacle.extra_path_fraction > 0.0:
                required = half_length * sqrt((1.0 + obstacle.extra_path_fraction) ** 2 - 1.0)
                lateral_offset = max(lateral_offset, required)
            perpendicular = np.array([-direction[1], direction[0]])
            sign = -1.0 if obstacle.side == "right" or obstacle.side == "auto" and obstacle.number % 2 == 0 else 1.0
            middle_xy = center + sign * perpendicular * lateral_offset
        entry = Waypoint(float(entry_xy[0]), float(entry_xy[1]), base_z, speed, f"Вход: {obstacle.name}", obstacle.number)
        middle = Waypoint(float(middle_xy[0]), float(middle_xy[1]), middle_z, speed, f"Манёвр: {obstacle.name}", obstacle.number)
        exit_point = Waypoint(float(exit_xy[0]), float(exit_xy[1]), base_z, self.settings["cruise_speed_m_s"], f"Выход: {obstacle.name}", obstacle.number)
        detour_leg = hypot(half_length, lateral_offset)
        if obstacle.kind in {"vertical", "bridge"}:
            detour_leg = hypot(detour_leg, abs(middle_z - base_z))
        return entry, middle, exit_point, (direct_length, 2.0 * detour_leg)

    def _smooth_route(self, points: list[Waypoint]) -> list[Waypoint]:
        """Сглаживает обычные сегменты centripetal Catmull–Rom, сохраняя дуги облёта неизменными."""
        if len(points) < 3:
            return points
        coordinates = np.array([[p.x, p.y, p.z] for p in points])
        circular_obstacles = {
            obstacle.number for obstacle in self.obstacles
            if obstacle.kind in {"no_fly", "horizontal"}
        }
        result = [points[0]]
        for index in range(len(points) - 1):
            obstacle_number = points[index + 1].obstacle_number
            if (
                points[index].obstacle_number == obstacle_number
                and obstacle_number in circular_obstacles
            ):
                result.append(points[index + 1])
                continue
            p0 = coordinates[max(0, index - 1)]
            p1 = coordinates[index]
            p2 = coordinates[index + 1]
            p3 = coordinates[min(len(points) - 1, index + 2)]
            t0 = 0.0
            t1 = t0 + max(float(np.linalg.norm(p1 - p0)) ** 0.5, 1e-3)
            t2 = t1 + max(float(np.linalg.norm(p2 - p1)) ** 0.5, 1e-3)
            t3 = t2 + max(float(np.linalg.norm(p3 - p2)) ** 0.5, 1e-3)
            steps = max(2, int(np.linalg.norm(p2 - p1) / 8.0))
            for sample in range(1, steps):
                ratio = sample / steps
                t = t1 + (t2 - t1) * ratio
                a1 = (t1 - t) / (t1 - t0) * p0 + (t - t0) / (t1 - t0) * p1
                a2 = (t2 - t) / (t2 - t1) * p1 + (t - t1) / (t2 - t1) * p2
                a3 = (t3 - t) / (t3 - t2) * p2 + (t - t2) / (t3 - t2) * p3
                b1 = (t2 - t) / (t2 - t0) * a1 + (t - t0) / (t2 - t0) * a2
                b2 = (t3 - t) / (t3 - t1) * a2 + (t - t1) / (t3 - t1) * a3
                position = (t2 - t) / (t2 - t1) * b1 + (t - t1) / (t2 - t1) * b2
                result.append(Waypoint(
                    float(position[0]), float(position[1]), float(position[2]),
                    points[index].speed_m_s + ratio * (points[index + 1].speed_m_s - points[index].speed_m_s),
                    points[index].label,
                    obstacle_number,
                ))
            result.append(points[index + 1])
        return result

    def _enforce_route_clearance(self) -> None:
        """Корректирует высоту и горизонтальные координаты для гарантированного запаса безопасности."""
        adjusted = []
        last = len(self.waypoints) - 1
        for index, point in enumerate(self.waypoints):
            x, y, z = point.x, point.y, point.z
            ground = self.terrain.height(x, y)
            minimum_agl = 0.4 if index in {0, last} else 1.0
            z = max(z, ground + minimum_agl)
            for obstacle in self.obstacles:
                dx, dy = x - obstacle.x, y - obstacle.y
                distance = hypot(dx, dy)
                if obstacle.kind in {"no_fly", "horizontal"} and distance < obstacle.radius_m + self.settings["clearance_m"]:
                    safe_radius = obstacle.radius_m + self.settings["clearance_m"]
                    if distance < 1e-6:
                        dx, dy, distance = 0.0, safe_radius, safe_radius
                    x = obstacle.x + dx / distance * safe_radius
                    y = obstacle.y + dy / distance * safe_radius
                    z = max(z, self.terrain.height(x, y) + minimum_agl)
                elif obstacle.kind == "vertical" and distance < obstacle.radius_m + 4.0:
                    z = max(z, self.terrain.height(x, y) + obstacle.height_m + self.settings["clearance_m"])
                elif obstacle.kind == "bridge":
                    along, across = bridge_coordinates(obstacle, x, y)
                    along_limit = obstacle.length_m / 2.0
                    across_limit = obstacle.width_m / 2.0
                    if abs(along) < along_limit + 100.0 and abs(across) < across_limit + 80.0:
                        deck = self.terrain.height(obstacle.x, obstacle.y) + obstacle.deck_agl_m
                        along_transition = min(1.0, max(0.0, (along_limit + 100.0 - abs(along)) / 100.0))
                        across_transition = min(1.0, max(0.0, (across_limit + 80.0 - abs(across)) / 80.0))
                        transition = min(along_transition, across_transition)
                        ceiling = deck - 12.0 + (1.0 - transition) * 60.0
                        if self.is_under_bridge_footprint(obstacle, x, y) and ground + minimum_agl > deck - 1.5:
                            raise ValueError(f"У моста «{obstacle.name}» недостаточно высоты между рельефом и декой")
                        bridge_floor_agl = min(5.0, max(minimum_agl, deck - ground - 2.0))
                        ceiling = min(deck - 1.5, max(ceiling, ground + bridge_floor_agl))
                        z = min(z, ceiling)
            z = max(z, self.terrain.height(x, y) + minimum_agl)
            adjusted.append(Waypoint(x, y, z, point.speed_m_s, point.label, point.obstacle_number))
        self.waypoints = adjusted

    def is_in_no_fly_zone(self, x: float, y: float) -> bool:
        """Проверяет попадание горизонтальной позиции внутрь любой запретной зоны."""
        return any(o.kind == "no_fly" and distance_2d(x, y, o.x, o.y) < o.radius_m for o in self.obstacles)

    def obstacle_collision(self, position: np.ndarray) -> str | None:
        """Возвращает название препятствия при столкновении либо None при безопасной позиции."""
        x, y, z = map(float, position)
        for obstacle in self.obstacles:
            distance = distance_2d(x, y, obstacle.x, obstacle.y)
            ground = self.terrain.height(obstacle.x, obstacle.y)
            if obstacle.kind == "no_fly" and distance < obstacle.radius_m:
                return obstacle.name
            if obstacle.kind in {"vertical", "horizontal"} and distance < obstacle.radius_m and z < ground + obstacle.height_m:
                return obstacle.name
            if obstacle.kind == "bridge":
                deck = ground + obstacle.deck_agl_m
                if self.is_under_bridge_footprint(obstacle, x, y) and deck <= z <= deck + 12.0:
                    return obstacle.name
                along, across = bridge_coordinates(obstacle, x, y)
                for pier_along in (-obstacle.length_m * 0.28, obstacle.length_m * 0.28):
                    for pier_across in (-obstacle.width_m / 2.0 + 8.0, obstacle.width_m / 2.0 - 8.0):
                        if abs(along - pier_along) < 5.0 and abs(across - pier_across) < 5.0 and z < deck:
                            return obstacle.name
                for abutment_along in (-obstacle.length_m / 2.0 + 7.0, obstacle.length_m / 2.0 - 7.0):
                    if abs(along - abutment_along) < 7.0 and abs(across) < obstacle.width_m / 2.0 and z < deck:
                        return obstacle.name
        return None
