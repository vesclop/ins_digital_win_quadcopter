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
from math import acos, atan2, cos, hypot, pi, sin, sqrt
from typing import Any

import numpy as np

from sensors import distance_2d


@dataclass(frozen=True)
class Obstacle:
    """Геометрия препятствия, требуемое удлинение и предпочтительная сторона обхода.

    Атрибуты:
        number: Порядковый номер препятствия (начиная с 1).
        name: Отображаемое название объекта.
        kind: Тип препятствия ('no_fly', 'vertical', 'horizontal', 'bridge').
        x, y: Координаты центра в системе ENU (м).
        extra_path_fraction: Требуемое/расчётное относительное удлинение пути (например, 0.20 = +20%).
        radius_m: Радиус зоны/препятствия в плане (м).
        height_m: Высота препятствия над рельефом (м).
        deck_agl_m: Высота нижней плоскости (деки) моста над рельефом в его центре (м).
        side: Сторона горизонтального обхода ('auto', 'left', 'right').
        length_m, width_m, angle_deg: Габариты и угол поворота деки моста в плане.
    """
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
    """Узел сглаженного маршрута: абсолютная позиция ENU, скорость и связанное препятствие.

    Атрибуты:
        x, y, z: Координаты в ENU (восток, север, абсолютная высота над условным нулём, м).
        speed_m_s: Целевая скорость движения к этому узлу (м/с).
        label: Текстовая метка этапа или манёвра.
        obstacle_number: Номер препятствия, к манёвру которого относится узел (0 — обычный участок).
    """
    x: float
    y: float
    z: float
    speed_m_s: float
    label: str
    obstacle_number: int = 0


@dataclass(frozen=True)
class RouteEvent:
    """Связывает препятствие с прямым и фактическим участками для проверки удлинения.

    Используется в итоговом отчёте для сравнения расчётного обхода с требованием ТЗ.
    """
    obstacle: Obstacle
    direct_length_m: float
    detour_length_m: float
    waypoint_indices: tuple[int, int, int]

    @property
    def actual_extra_fraction(self) -> float:
        """Возвращает относительное удлинение обхода относительно прямого участка."""
        return self.detour_length_m / self.direct_length_m - 1.0


# Базовая конфигурация демонстрационного полигона, соответствующая заданию (docs/задание.md):
# старт, набор крейсерской высоты, запретная зона (+20%), 3 вертикальных облёта (+4%),
# 3 горизонтальных манёвра (+4%, +5%, +6%), пролёт под стальным мостом (+4%) и посадка.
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
    """Переводит ENU в оси моста: вдоль проезжей части и поперёк неё.

    Применяется матрица поворота на угол ``-obstacle.angle_deg``, чтобы проверять
    попадание под прямоугольник деки и формировать речную долину независимо от ориентации моста.
    """
    angle = obstacle.angle_deg * pi / 180.0
    dx = np.asarray(x) - obstacle.x
    dy = np.asarray(y) - obstacle.y
    along = dx * np.cos(angle) + dy * np.sin(angle)
    across = -dx * np.sin(angle) + dy * np.cos(angle)
    return along, across


class Terrain:
    """Высотная модель в метрах; оси X и Y направлены на восток и север.

    Кроме истинного рельефа ``height``, предоставляет вспомогательные поля среды
    для бортовых датчиков: неточную карту высот (для радиовысотомера), карту
    текстуры (для VIO) и магнитные аномалии у стальных мостов (для магнитометра).
    """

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

        # Базовая волнообразная поверхность с общим уклоном вдоль оси X
        height = base + relief * np.sin(x_array / 450.0) + detail * np.cos(y_array / 180.0) + slope * x_array

        if self.assignment:
            # Для полигона по ТЗ добавляем три фиксированных холма (X = 1200, 1800, 2400 м)
            # и глубокую речную долину под стальным мостом (X = 4800 м)
            height = height + (
                16.0 * np.exp(-((x_array - 1200.0) / 120.0) ** 2 - (y_array / 150.0) ** 2)
                + 20.0 * np.exp(-((x_array - 1800.0) / 130.0) ** 2 - (y_array / 170.0) ** 2)
                + 13.0 * np.exp(-((x_array - 2400.0) / 110.0) ** 2 - (y_array / 140.0) ** 2)
                - 28.0 * np.exp(-((x_array - 4800.0) / 850.0) ** 2 - (y_array / 105.0) ** 2)
            )
        else:
            # На пользовательских картах формируем холмы под каждым вертикальным препятствием
            for obstacle in self.obstacles:
                if obstacle.kind == "vertical":
                    height = height + obstacle.height_m * 0.45 * np.exp(
                        -((x_array - obstacle.x) / max(obstacle.radius_m * 3.0, 60.0)) ** 2
                        -((y_array - obstacle.y) / max(obstacle.radius_m * 3.0, 60.0)) ** 2
                    )
            # И прорезаем речную долину поперёк каждого моста с учётом его угла поворота
            for obstacle in self.obstacles:
                if obstacle.kind == "bridge":
                    along, across = bridge_coordinates(obstacle, x_array, y_array)
                    height = height - 28.0 * np.exp(-(along / 105.0) ** 2 - (across / 850.0) ** 2)
        return float(height) if height.ndim == 0 else height

    def map_height(self, x, y):
        """Возвращает неточную картографическую высоту для радиовысотомера.

        Имитирует расхождение между реальным рельефом и бортовой цифровой моделью местности.
        """
        x_array = np.asarray(x)
        y_array = np.asarray(y)
        error = 1.4 * np.sin(x_array / 370.0) + 0.8 * np.cos(y_array / 120.0)
        return self.height(x, y) + error

    def vio_quality(self, x: float, y: float) -> float:
        """Возвращает качество нижней VIO от 0 до 1 с плавными зонами деградации."""
        quality = 1.0
        if self.assignment:
            field_distance = max(2550.0 - x, 0.0, x - 2750.0)
            quality = min(quality, 0.05 + 0.95 * np.clip(field_distance / 90.0, 0.0, 1.0))
        for obstacle in self.obstacles:
            if obstacle.kind != "bridge":
                continue
            along, across = bridge_coordinates(obstacle, x, y)
            outside_along = max(abs(float(along)) - (obstacle.length_m / 2.0 + 10.0), 0.0)
            outside_across = max(abs(float(across)) - (obstacle.width_m / 2.0 + 10.0), 0.0)
            shadow_distance = hypot(outside_along, outside_across)
            quality = min(quality, 0.05 + 0.95 * np.clip(shadow_distance / 45.0, 0.0, 1.0))
        return float(np.clip(quality, 0.0, 1.0))

    def vio_available(self, x: float, y: float) -> bool:
        """Сохраняет бинарную проверку доступности для внешних вызовов."""
        return self.vio_quality(x, y) >= 0.18

    def magnetic_disturbance_enu_ut(self, x: float, y: float) -> np.ndarray:
        """Суммирует магнитные помехи стальных мостов в координатах ENU, мкТл.

        Создаёт локальную гауссову аномалию поля радиусом ~70 м вокруг центра каждого моста.
        """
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
        # 1. Валидация и нормализация входного словаря конфигурации
        self.config = self._validate_config(config or default_mission_config())
        self.settings = self.config["settings"]
        self.cruise_agl_m = self.settings["cruise_agl_m"]
        self.bridge_agl_m = 25.0
        self.bridge_deck_agl_m = 35.0

        # 2. Создание объектов препятствий и аналитической модели рельефа
        self.obstacles = [self._make_obstacle(item, index) for index, item in enumerate(self.config["obstacles"])]
        self.terrain = Terrain(self.config["terrain"], self.obstacles)
        self.terrain.assignment = self.config.get("scenario") == "assignment"

        # 3. Построение опорной ломаной траектории (расчётных узлов манёвров) и списка событий
        design_waypoints, self.events = self._build_route()
        self.design_waypoints = design_waypoints
        self.design_route_array = np.array([[p.x, p.y, p.z] for p in design_waypoints])
        self.design_ideal_length_m = self._polyline_length(self.design_route_array)

        # 4. Сплайн-сглаживание прямых участков и финальная проверка безопасного клиренса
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

        # Проверка параметров рельефа
        terrain = result.setdefault("terrain", {})
        for key, default, lo, hi in [
            ("base_height_m", 105.0, -500.0, 5000.0),
            ("relief_amplitude_m", 10.0, 0.0, 300.0),
            ("detail_amplitude_m", 6.0, 0.0, 100.0),
            ("slope_m_per_m", 0.0 if result["scenario"] != "assignment" else 0.002, -0.05, 0.05),
        ]:
            terrain[key] = _finite_number(terrain.get(key, default), key, lo, hi)

        # Проверка лётных и энергетических настроек (крейсерская высота/скорость, запас, пороги АКБ)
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

        # Проверка границ карты (минимум 100 x 100 м)
        bounds = result.setdefault("bounds", {})
        for key, default in [("x_min", -150.0), ("x_max", 5600.0), ("y_min", -420.0), ("y_max", 420.0)]:
            bounds[key] = _finite_number(bounds.get(key, default), key, -100000.0, 100000.0)
        if bounds["x_max"] - bounds["x_min"] < 100.0 or bounds["y_max"] - bounds["y_min"] < 100.0:
            raise ValueError("Размер карты должен быть не меньше 100 × 100 м")

        # Проверка списка контрольных точек (от 2 до 100, строго в пределах bounds)
        points = result.get("waypoints")
        if not isinstance(points, list) or not 2 <= len(points) <= 100:
            raise ValueError("Миссия должна содержать от 2 до 100 контрольных точек")
        for index, point in enumerate(points):
            point["x"] = _finite_number(point.get("x"), f"КТ {index + 1}: X", bounds["x_min"], bounds["x_max"])
            point["y"] = _finite_number(point.get("y"), f"КТ {index + 1}: Y", bounds["y_min"], bounds["y_max"])
            point["agl"] = _finite_number(point.get("agl", settings["cruise_agl_m"]), f"КТ {index + 1}: высота", 0.5, 1000.0)
            point["speed"] = _finite_number(point.get("speed", settings["cruise_speed_m_s"]), f"КТ {index + 1}: скорость", 0.0, 25.0)
            point["label"] = str(point.get("label", f"КТ {index + 1}"))[:80]

        # Проверка препятствий (до 100 штук, допустимые типы, размеры и сторона обхода)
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
        return self.is_near_water(x, y, margin_m=0.0)

    def is_near_water(self, x: float, y: float, margin_m: float = 0.0) -> bool:
        """Проверяет попадание в акваторию реки с учётом безопасного отступа ``margin_m``."""
        for obstacle in self.obstacles:
            if obstacle.kind != "bridge":
                continue
            along, across = bridge_coordinates(obstacle, x, y)
            if abs(float(along)) < 140.0 + margin_m and abs(float(across)) < 420.0 + margin_m:
                return True
        return False

    def _terrain_slope(self, x: float, y: float, step_m: float = 4.0) -> float:
        """Оценивает максимальный локальный уклон рельефа вокруг точки (x, y)."""
        z0 = float(self.terrain.height(x, y))
        neighbors = [
            float(self.terrain.height(x + step_m, y)),
            float(self.terrain.height(x - step_m, y)),
            float(self.terrain.height(x, y + step_m)),
            float(self.terrain.height(x, y - step_m)),
        ]
        return max(abs(zi - z0) / step_m for zi in neighbors)

    def is_safe_landing_spot(
        self,
        x: float,
        y: float,
        margin_m: float = 12.0,
        max_slope: float = 0.35,
    ) -> tuple[bool, str]:
        """Проверяет пригодность точки (x, y) для безопасной аварийной посадки."""
        bounds = self.config["bounds"]
        if not (
            bounds["x_min"] + 5.0 <= x <= bounds["x_max"] - 5.0
            and bounds["y_min"] + 5.0 <= y <= bounds["y_max"] - 5.0
        ):
            return False, "вне границ карты"
        if self.is_near_water(x, y, margin_m=margin_m):
            return False, "вода"
        for obstacle in self.obstacles:
            dist = distance_2d(x, y, obstacle.x, obstacle.y)
            if obstacle.kind == "no_fly" and dist < obstacle.radius_m + margin_m:
                return False, f"запретная зона «{obstacle.name}»"
            if obstacle.kind in {"vertical", "horizontal"} and dist < obstacle.radius_m + margin_m:
                return False, f"препятствие «{obstacle.name}»"
            if obstacle.kind == "bridge" and self.is_under_bridge_footprint(obstacle, x, y, margin_m=margin_m):
                return False, f"зона моста «{obstacle.name}»"
        if self._terrain_slope(x, y) > max_slope:
            return False, "крутой склон"
        return True, "безопасная площадка"

    def _point_collides_with_margin(
        self,
        x: float,
        y: float,
        z: float,
        margin_m: float = 18.0,
    ) -> bool:
        """Проверяет столкновение с препятствиями, опорами и декой моста с горизонтальным запасом."""
        for obstacle in self.obstacles:
            distance = distance_2d(x, y, obstacle.x, obstacle.y)
            ground = float(self.terrain.height(obstacle.x, obstacle.y))
            if obstacle.kind == "no_fly" and distance < obstacle.radius_m + margin_m:
                return True
            if (
                obstacle.kind in {"vertical", "horizontal"}
                and distance < obstacle.radius_m + margin_m
                and z < ground + obstacle.height_m + 5.0
            ):
                return True
            if obstacle.kind == "bridge":
                deck = ground + obstacle.deck_agl_m
                if self.is_under_bridge_footprint(obstacle, x, y, margin_m=margin_m) and deck - 2.0 <= z <= deck + 12.0:
                    return True
                along, across = bridge_coordinates(obstacle, x, y)
                for pier_along in (-obstacle.length_m * 0.28, obstacle.length_m * 0.28):
                    for pier_across in (-obstacle.width_m / 2.0 + 8.0, obstacle.width_m / 2.0 - 8.0):
                        if (
                            abs(float(along) - pier_along) < 5.0 + margin_m
                            and abs(float(across) - pier_across) < 5.0 + margin_m
                            and z < deck
                        ):
                            return True
                for abutment_along in (-obstacle.length_m / 2.0 + 7.0, obstacle.length_m / 2.0 - 7.0):
                    if (
                        abs(float(along) - abutment_along) < 7.0 + margin_m
                        and abs(float(across)) < obstacle.width_m / 2.0 + margin_m
                        and z < deck
                    ):
                        return True
        return False

    def _transit_path_is_clear(
        self,
        start_xy: np.ndarray,
        end_xy: np.ndarray,
        transit_z: float,
        margin_m: float = 18.0,
    ) -> bool:
        """Проверяет отсутствие столкновений с препятствиями и опорами на горизонтальном перелёте."""
        dx = float(end_xy[0] - start_xy[0])
        dy = float(end_xy[1] - start_xy[1])
        dist = hypot(dx, dy)
        steps = max(8, int(np.ceil(dist / 4.0)))
        for step in range(1, steps + 1):
            frac = step / steps
            px = float(start_xy[0] + frac * dx)
            py = float(start_xy[1] + frac * dy)
            pz = max(transit_z, float(self.terrain.height(px, py)) + 5.0)
            if self._point_collides_with_margin(px, py, pz, margin_m=margin_m):
                return False
        return True

    def _bridge_exit_points(self, x: float, y: float) -> list[np.ndarray]:
        """Возвращает точки безопасного выхода поперёк моста, если аппарат под ним или рядом."""
        exits: list[np.ndarray] = []
        for obstacle in self.obstacles:
            if obstacle.kind != "bridge":
                continue
            along, across = bridge_coordinates(obstacle, x, y)
            along_f = float(along)
            across_f = float(across)
            if abs(along_f) < obstacle.length_m / 2.0 + 30.0 and abs(across_f) < obstacle.width_m / 2.0 + 35.0:
                pier_along = obstacle.length_m * 0.28
                safe_along = along_f
                if abs(abs(safe_along) - pier_along) < 28.0:
                    safe_along = (1.0 if safe_along >= 0.0 else -1.0) * max(0.0, pier_along - 30.0)
                exit_offset = obstacle.width_m / 2.0 + 38.0
                angle = obstacle.angle_deg * pi / 180.0
                for target_across in (exit_offset, -exit_offset):
                    ex = obstacle.x + safe_along * cos(angle) - target_across * sin(angle)
                    ey = obstacle.y + safe_along * sin(angle) + target_across * cos(angle)
                    exits.append(np.array([ex, ey], dtype=float))
        exits.sort(key=lambda pt: hypot(float(pt[0]) - x, float(pt[1]) - y))
        return exits

    def _search_landing_ring(
        self,
        origin_xy: np.ndarray,
        start_xy: np.ndarray,
        current_z: float,
        search_margin: float,
        transit_margin: float,
        check_transit: bool,
        max_radius_m: float,
    ) -> np.ndarray | None:
        """Ищет ближайшую безопасную площадку концентрическими кольцами вокруг ``origin_xy``."""
        ox, oy = float(origin_xy[0]), float(origin_xy[1])
        radii: list[float] = list(range(12, min(int(max_radius_m), 240) + 1, 12))
        if max_radius_m > 240:
            radii.extend(range(264, int(max_radius_m) + 1, 24))
        angles = [2.0 * pi * i / 24.0 for i in range(24)]

        for radius in radii:
            candidates: list[tuple[float, float, np.ndarray, float]] = []
            for angle in angles:
                cx = ox + radius * cos(angle)
                cy = oy + radius * sin(angle)
                ok, _ = self.is_safe_landing_spot(cx, cy, margin_m=search_margin)
                if not ok:
                    continue
                cand_xy = np.array([cx, cy], dtype=float)
                if check_transit and not self._transit_path_is_clear(
                    start_xy, cand_xy, current_z, margin_m=transit_margin
                ):
                    continue
                slope = self._terrain_slope(cx, cy)
                candidates.append((float(radius), slope, cand_xy, angle))
            if candidates:
                _, _, best_xy, best_angle = min(candidates, key=lambda item: (item[0], item[1]))
                best_r = float(radius)
                for step_back in (4.0, 8.0):
                    r_near = best_r - step_back
                    if r_near <= 0.0:
                        break
                    nx = ox + r_near * cos(best_angle)
                    ny = oy + r_near * sin(best_angle)
                    ok_near, _ = self.is_safe_landing_spot(nx, ny, margin_m=search_margin)
                    near_xy = np.array([nx, ny], dtype=float)
                    if ok_near and (
                        not check_transit
                        or self._transit_path_is_clear(start_xy, near_xy, current_z, margin_m=transit_margin)
                    ):
                        best_xy = near_xy
                return best_xy
        return None

    def plan_emergency_landing(
        self,
        x: float,
        y: float,
        current_z: float,
        margin_m: float = 15.0,
        max_radius_m: float = 600.0,
    ) -> tuple[list[np.ndarray], bool, str, float]:
        """Строит безопасный маршрут (1 или 2 участка) к ближайшей пригодной площадке посадки."""
        start_xy = np.array([x, y], dtype=float)
        safe_here, reason = self.is_safe_landing_spot(x, y, margin_m=margin_m)
        if safe_here:
            return [start_xy], False, "", 0.0

        exits = self._bridge_exit_points(x, y)
        configs = [
            (margin_m, 18.0, True),
            (min(margin_m, 10.0), 10.0, True),
            (4.0, 4.0, True),
            (4.0, 0.0, False),
        ]

        if exits:
            for spot_margin, transit_margin, check_transit in configs:
                best_plan: tuple[float, list[np.ndarray]] | None = None
                for exit_xy in exits:
                    if check_transit and not self._transit_path_is_clear(
                        start_xy, exit_xy, current_z, margin_m=transit_margin
                    ):
                        continue
                    bank_xy = self._search_landing_ring(
                        exit_xy, exit_xy, current_z, spot_margin, transit_margin, check_transit, max_radius_m
                    )
                    if bank_xy is None:
                        continue
                    total_len = (
                        hypot(float(exit_xy[0]) - x, float(exit_xy[1]) - y)
                        + hypot(float(bank_xy[0] - exit_xy[0]), float(bank_xy[1] - exit_xy[1]))
                    )
                    if best_plan is None or total_len < best_plan[0]:
                        best_plan = (total_len, [exit_xy, bank_xy])
                if best_plan is not None:
                    return best_plan[1], True, reason, best_plan[0]

        for spot_margin, transit_margin, check_transit in configs:
            spot = self._search_landing_ring(
                start_xy, start_xy, current_z, spot_margin, transit_margin, check_transit, max_radius_m
            )
            if spot is not None:
                shift_m = float(hypot(float(spot[0]) - x, float(spot[1]) - y))
                return [spot], True, reason, shift_m

        return [start_xy], False, reason, 0.0

    def find_nearest_safe_landing_spot(
        self,
        x: float,
        y: float,
        current_z: float,
        margin_m: float = 15.0,
        max_radius_m: float = 600.0,
    ) -> tuple[np.ndarray, bool, str, float]:
        """Возвращает ближайшую безопасную площадку (совместимость со старым интерфейсом)."""
        waypoints, relocated, reason, shift_m = self.plan_emergency_landing(
            x, y, current_z, margin_m=margin_m, max_radius_m=max_radius_m
        )
        return waypoints[-1], relocated, reason, shift_m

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
        """Строит полигон по ТЗ с восемью манёврами и точно заданными удлинениями.

        Для каждого препятствия вычисляются три опорных узла (вход, середина манёвра,
        выход) так, чтобы отношение длины обхода к прямому участку точно равнялось
        ``1 + obstacle.extra_path_fraction``.
        """
        # Начальный взлёт: старт с высоты 2 м AGL и набор крейсерской высоты на X = 100 м
        start_z = self.terrain.height(0.0, 0.0) + 2.0
        waypoints = [Waypoint(0.0, 0.0, start_z, 0.0, "Старт")]
        waypoints.append(self._point(100.0, 0.0, self.cruise_agl_m, 12.0, "Набор высоты"))
        events: list[RouteEvent] = []

        for obstacle in self.obstacles:
            # Для вертикальных манёвров и моста длина базового прямого участка подбирается из
            # требуемого перепада высот и заданного удлинения: L_direct = 2 * dZ / sqrt((1+e)^2 - 1)
            if obstacle.kind in {"vertical", "bridge"}:
                height_change = self.cruise_agl_m * 0.5 if obstacle.kind == "vertical" else self.cruise_agl_m - self.bridge_agl_m
                direct_length = 2.0 * height_change / sqrt((1.0 + obstacle.extra_path_fraction) ** 2 - 1.0)
            else:
                direct_length = 300.0
            half_length = direct_length / 2.0

            # Базовая абсолютная высота крейсерского пролёта над центром препятствия
            base_z = self.terrain.height(obstacle.x, obstacle.y) + self.cruise_agl_m
            entry = Waypoint(obstacle.x - half_length, 0.0, base_z, 7.0 if obstacle.kind != "bridge" else 5.0, f"Вход: {obstacle.name}", obstacle.number)

            # Для горизонтальных облётов и запретной зоны вычисляем боковое смещение Y по теореме Пифагора
            lateral_offset = 0.0
            if obstacle.kind not in {"vertical", "bridge"}:
                lateral_offset = half_length * sqrt((1.0 + obstacle.extra_path_fraction) ** 2 - 1.0)
                if obstacle.side == "right":
                    lateral_offset *= -1.0

            # Задаём высоту и скорость в средней точке манёвра в зависимости от типа препятствия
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

            # Фиксируем фактическую длину плеча обхода для отчёта соответствия ТЗ
            detour_length = hypot(half_length, lateral_offset)
            if obstacle.kind in {"vertical", "bridge"}:
                detour_length = hypot(detour_length, abs(middle_z - base_z))
            events.append(RouteEvent(obstacle, direct_length, 2.0 * detour_length, (first_index, first_index + 1, first_index + 2)))

        # Финишный участок: подход к точке посадки и вертикальное снижение на 2 м AGL
        waypoints.append(self._point(5350.0, 0.0, self.cruise_agl_m, 12.0, "Точка начала посадки"))
        waypoints.append(self._point(5450.0, 0.0, 2.0, 2.5, "Посадка"))
        return waypoints, events

    def _build_custom_route(self) -> tuple[list[Waypoint], list[RouteEvent]]:
        """Соединяет КТ пользователя, добавляет набор/посадку и последовательно обходит препятствия."""
        source = self.config["waypoints"]
        control = [self._point(p["x"], p["y"], p["agl"], p["speed"], p["label"]) for p in source]

        # Если старт задан у земли (< 5 м AGL), автоматически вставляем точку набора крейсерской высоты
        first_leg_m = hypot(control[1].x - control[0].x, control[1].y - control[0].y)
        if control[0].z - self.terrain.height(control[0].x, control[0].y) < 5.0 and first_leg_m > 200.0:
            fraction = min(0.2, 100.0 / max(first_leg_m, 1.0))
            x = control[0].x + fraction * (control[1].x - control[0].x)
            y = control[0].y + fraction * (control[1].y - control[0].y)
            control.insert(1, self._point(x, y, self.cruise_agl_m, self.settings["cruise_speed_m_s"], "Набор высоты"))

        # Если финиш задан у земли (< 5 м AGL), вставляем перед ним точку начала снижения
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

        # Последовательно обрабатываем каждый прямолинейный сегмент между контрольными точками
        for start, end in zip(control[:-1], control[1:]):
            a = np.array([start.x, start.y, start.z])
            b = np.array([end.x, end.y, end.z])
            horizontal = b[:2] - a[:2]
            length = float(np.linalg.norm(horizontal))
            if length < 1e-6:
                waypoints.append(end)
                continue
            direction = horizontal / length

            # Находим все ещё не пройденные препятствия, чья зона безопасности пересекает текущий сегмент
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

            # Сортируем пересечения по ходу движения от старта к концу сегмента
            crossings.sort(key=lambda item: item[0])

            for crossing_index, (along, obstacle) in enumerate(crossings):
                handled.add(obstacle.number)
                current = waypoints[-1]
                current_a = np.array([current.x, current.y, current.z])

                # Если на том же сегменте впереди есть ещё препятствия, обрываем локальную цель посередине до следующего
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

                # Запретные зоны и горизонтальные препятствия обходим по касательным и дуге окружности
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

                # Вертикальные препятствия и мосты обходим по профилю «вход — манёвр по высоте — выход»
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
        """Находит обе точки касания окружности безопасного радиуса из внешней точки.

        Выбрасывает ``ValueError``, если точка ``point`` находится внутри или на границе
        окружности радиуса ``radius``.
        """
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
                # Проецируем центр соседней зоны на отрезок [start, end] и проверяем минимальное расстояние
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

        # Находим пары касательных точек входа (из a) и выхода (к b) на окружности безопасного радиуса
        entries = self._circle_tangents(a[:2], center, safe_radius)
        exits = self._circle_tangents(b[:2], center, safe_radius)
        candidates = []

        # Перебираем все 8 комбинаций (2 точки входа × 2 точки выхода × 2 направления дуги)
        for entry in entries:
            entry_angle = atan2(float(entry[1] - center[1]), float(entry[0] - center[0]))
            for exit_point in exits:
                exit_angle = atan2(float(exit_point[1] - center[1]), float(exit_point[0] - center[0]))
                for arc_direction in (1.0, -1.0):
                    if arc_direction > 0.0:
                        arc_angle = (exit_angle - entry_angle) % (2.0 * pi)
                    else:
                        arc_angle = -((entry_angle - exit_angle) % (2.0 * pi))

                    # Дискретизируем дугу с шагом не более ~5 м
                    samples = max(3, int(np.ceil(safe_radius * abs(arc_angle) / 5.0)))
                    angles = np.linspace(entry_angle, entry_angle + arc_angle, samples + 1)
                    arc = center + safe_radius * np.column_stack((np.cos(angles), np.sin(angles)))
                    coordinates = np.vstack((entry, arc[1:-1], exit_point))
                    full_path = np.vstack((a[:2], coordinates, b[:2]))

                    # Отбрасываем кандидатов, задевающих соседние зоны
                    if not self._detour_is_clear(full_path, obstacle.number):
                        continue

                    # Фильтруем по требуемой стороне обхода ('left' / 'right') через знак векторного произведения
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

        # Выбираем допустимый обход минимальной длины и линейно интерполируем высоту Z вдоль сегмента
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

        # Считаем прямую и фактическую длину полилинии для отчёта RouteEvent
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

        # Определяем длину прямого участка манёвра и ограничиваем её доступным местом до краёв сегмента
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

        # Точки входа и выхода располагаются симметрично относительно центра препятствия вдоль сегмента
        entry_xy = center - direction * half_length
        exit_xy = center + direction * half_length
        middle_xy = center.copy()
        lateral_offset = 0.0
        speed = self.settings["maneuver_speed_m_s"]

        # Вычисляем целевую высоту или боковое смещение центральной точки манёвра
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
        """Сглаживает обычные сегменты centripetal Catmull–Rom, сохраняя дуги облёта неизменными.

        Центростремительная (centripetal, alpha = 0.5) параметризация предотвращает
        образование петель и самопересечений на участках разной длины.
        """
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
            # Дуги вокруг круглых препятствий не сглаживаем, чтобы не задеть зону безопасности
            if (
                points[index].obstacle_number == obstacle_number
                and obstacle_number in circular_obstacles
            ):
                result.append(points[index + 1])
                continue

            # Четыре опорные точки сплайна [p0, p1, p2, p3] и узлы параметризации по sqrt(расстояния)
            p0 = coordinates[max(0, index - 1)]
            p1 = coordinates[index]
            p2 = coordinates[index + 1]
            p3 = coordinates[min(len(points) - 1, index + 2)]
            t0 = 0.0
            t1 = t0 + max(float(np.linalg.norm(p1 - p0)) ** 0.5, 1e-3)
            t2 = t1 + max(float(np.linalg.norm(p2 - p1)) ** 0.5, 1e-3)
            t3 = t2 + max(float(np.linalg.norm(p3 - p2)) ** 0.5, 1e-3)

            # Разбиваем сегмент на шаги ~8 м и вычисляем промежуточные точки по схеме Барри–Голдмана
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
        """Корректирует высоту и горизонтальные координаты для гарантированного запаса безопасности.

        Финальный проход по всем узлам: удерживает минимальный AGL над рельефом,
        выталкивает узлы из круговых зон безопасности, поднимает над вертикальными
        препятствиями и ограничивает потолок для безопасного пролёта под декой моста.
        """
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
                    # Выталкиваем точку радиально на границу безопасного радиуса
                    safe_radius = obstacle.radius_m + self.settings["clearance_m"]
                    if distance < 1e-6:
                        dx, dy, distance = 0.0, safe_radius, safe_radius
                    x = obstacle.x + dx / distance * safe_radius
                    y = obstacle.y + dy / distance * safe_radius
                    z = max(z, self.terrain.height(x, y) + minimum_agl)
                elif obstacle.kind == "vertical" and distance < obstacle.radius_m + 4.0:
                    # Поднимаем высоту выше вершины препятствия на величину clearance_m
                    z = max(z, self.terrain.height(x, y) + obstacle.height_m + self.settings["clearance_m"])
                elif obstacle.kind == "bridge":
                    # В окрестности моста плавно ограничиваем потолок, чтобы гарантированно пройти под декой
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
        """Возвращает название препятствия при столкновении либо None при безопасной позиции.

        Проверяются: цилиндры запретных зон, вертикальные/горизонтальные препятствия
        по высоте, а также дека, опоры и береговые устои мостов.
        """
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
                # Проверка столкновения с пролётным строением (декой)
                if self.is_under_bridge_footprint(obstacle, x, y) and deck <= z <= deck + 12.0:
                    return obstacle.name
                along, across = bridge_coordinates(obstacle, x, y)
                # Проверка столкновения с четырьмя промежуточными опорами моста
                for pier_along in (-obstacle.length_m * 0.28, obstacle.length_m * 0.28):
                    for pier_across in (-obstacle.width_m / 2.0 + 8.0, obstacle.width_m / 2.0 - 8.0):
                        if abs(along - pier_along) < 5.0 and abs(across - pier_across) < 5.0 and z < deck:
                            return obstacle.name
                # Проверка столкновения с береговыми устоями по краям моста
                for abutment_along in (-obstacle.length_m / 2.0 + 7.0, obstacle.length_m / 2.0 - 7.0):
                    if abs(along - abutment_along) < 7.0 and abs(across) < obstacle.width_m / 2.0 and z < deck:
                        return obstacle.name
        return None
