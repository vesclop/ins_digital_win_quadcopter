"""Локальный сервер миссий, фонового расчёта, архива и 3D-воспроизведения БПЛА.

Запуск сервера и выбор миссии не выполняют физику. Полный расчёт стартует явно и
сохраняется вместе с кадрами, журналом и статистикой. Повторное открытие записи,
воспроизведение и перемотка используют только сохранённые данные.
"""

from __future__ import annotations

import copy
import json
import math
import sys
import threading
import time
import webbrowser
from http import HTTPStatus
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from typing import Any
from urllib.parse import urlsplit

import numpy as np

BASE_DIR = Path(__file__).resolve().parent
if str(BASE_DIR) not in sys.path:
    sys.path.insert(0, str(BASE_DIR))

from configuration import SimulationFeatures
from mission import Mission, default_mission_config
from navigation import rotation_matrix_from_quaternion
from recording import Recording, RecordingStore, recording_key
from sensors import angle_error_deg
from uav import FlightSimulation


def safe_float(value: Any) -> float | None:
    """Преобразует значение в JSON-совместимое число, заменяя NaN, бесконечность и ошибки на None."""
    try:
        f = float(value)
    except (TypeError, ValueError):
        return None
    if math.isnan(f) or math.isinf(f):
        return None
    return round(f, 5)


def euler_from_quaternion_frd_to_enu(q: np.ndarray) -> tuple[float, float, float]:
    """Извлекает (roll_deg, pitch_deg, yaw_deg) из матрицы Body(FRD) -> ENU."""
    R = rotation_matrix_from_quaternion(q)
    pitch = math.degrees(math.asin(max(-1.0, min(1.0, float(R[2, 0])))))
    roll = math.degrees(math.atan2(float(-R[2, 1]), float(-R[2, 2])))
    yaw = math.degrees(math.atan2(float(R[0, 0]), float(R[1, 0]))) % 360.0
    return roll, pitch, yaw


class LiveTwinSimulation(FlightSimulation):
    """Расширение FlightSimulation для формирования записи телеметрии и событий.

    Класс меняет только сбор данных, не математику полёта. Все его шаги выполняются
    на этапе предрасчёта; готовые пакеты затем используются без повторного расчёта.
    """

    def __init__(
        self,
        seed: int = 42,
        dt: float = 0.005,
        features: SimulationFeatures | None = None,
        mission: Mission | None = None,
    ):
        """Создаёт физический расчёт и дополнительные накопители телеметрии, событий и метрик записи."""
        self.last_imu_reading = None
        self.pending_events: list[dict[str, Any]] = []
        self.event_history: list[dict[str, Any]] = []

        # Накопительные метрики, вычисляемые один раз при формировании записи.
        self._err_sq_sum = 0.0
        self._route_err_sq_sum = 0.0
        self._err_samples = 0
        self.nav_err_max_m = 0.0
        self.route_err_max_m = 0.0
        self.actual_distance_m = 0.0
        self.no_fly_violations = 0
        self._no_fly_inside: set[int] = set()
        self.max_ground_speed_m_s = 0.0
        self.min_en_route_agl = float("inf")
        self.bridge_crossed = False
        self.bridge_clearance_m: float | None = None
        self._bridge_was_inside = False

        self._prev_label = ""
        self._prev_mag_valid = True
        self._prev_vio_avail = True
        self._prev_shoreline_active = False
        self._prev_fixes = 0
        self._prev_failed_fixes = 0
        self._prev_pos = None

        super().__init__(seed=seed, dt=dt, features=features, mission=mission)
        self._prev_pos = self.true_position.copy()
        self._prev_label = self.mission.waypoints[self.target_index].label

        self._push_event("info", "Система БИНС/EKF15 инициализирована. ГНСС отключена. Взлёт!")

    def _push_event(self, level: str, text: str) -> None:
        """Добавляет событие и в очередь текущего кадра, и в полную историю для перемотки."""
        event = {
            "t": round(self.time_s, 1),
            "level": level,
            "text": text,
        }
        self.pending_events.append(event)
        self.event_history.append(event)

    def _point_route_error(self, pos: np.ndarray) -> float:
        """Находит трёхмерное расстояние от позиции до ближайшего сегмента идеального маршрута."""
        route = self.mission.route_array
        starts = route[:-1]
        segments = route[1:] - starts
        denominators = np.einsum("ij,ij->i", segments, segments)
        valid = denominators > 1e-9
        if not np.any(valid):
            return 0.0
        starts = starts[valid]
        segments = segments[valid]
        denominators = denominators[valid]
        fractions = np.clip(((pos - starts) * segments).sum(axis=1) / denominators, 0.0, 1.0)
        closest = starts + fractions[:, None] * segments
        return float(np.linalg.norm(pos - closest, axis=1).min())

    def step(self) -> bool:
        """Выполняет физический шаг при предрасчёте и регистрирует этапы, аномалии, мост и результат."""
        if self.completed:
            return False

        prev_pos = self.true_position.copy()
        alive = super().step()

        self.actual_distance_m += float(np.linalg.norm(self.true_position - prev_pos))
        self.max_ground_speed_m_s = max(
            self.max_ground_speed_m_s,
            float(np.linalg.norm(self.true_ground_velocity)),
        )
        for event in self.flight_events:
            self.pending_events.append(event)
            self.event_history.append(event)
        self.flight_events.clear()

        # Проверка событий в реальном времени
        bridge = next((o for o in self.mission.obstacles if o.kind == "bridge"), None)
        if bridge is not None:
            inside = self.mission.is_under_bridge_footprint(
                bridge, float(self.true_position[0]), float(self.true_position[1])
            )
            if inside and not self._bridge_was_inside and not self.bridge_crossed:
                self.bridge_crossed = True
                deck = self.mission.terrain.height(bridge.x, bridge.y) + bridge.deck_agl_m
                self.bridge_clearance_m = float(deck - self.true_position[2])
                lvl = "ok" if self.bridge_clearance_m > 0 else "err"
                self._push_event(
                    lvl,
                    f"Вход под пролёт моста. Запас до деки: {self.bridge_clearance_m:.2f} м",
                )
            self._bridge_was_inside = inside

        wp_idx = min(self.target_index, len(self.mission.waypoints) - 1)
        cur_label = self.mission.waypoints[wp_idx].label
        if cur_label != self._prev_label:
            self._push_event("info", f"Новый этап маршрута → {cur_label}")
            self._prev_label = cur_label

        if self.features.magnetometer:
            mag_ok = bool(self.magnetic_accepted)
            if mag_ok != self._prev_mag_valid:
                if not mag_ok:
                    self._push_event(
                        "warn",
                        f"IST8310 отбракован: магнитная аномалия |B|={self.last_magnetometer.field_magnitude_ut:.1f} мкТл (курс ведёт гироскоп)",
                    )
                else:
                    self._push_event("ok", "Магнитное поле в норме — коррекция курса IST8310 восстановлена")
                self._prev_mag_valid = mag_ok

        if self.features.vio and self.vio_available != self._prev_vio_avail:
            if not self.vio_available:
                self._push_event("warn", "VIO: потеря визуальной текстуры / тень моста")
            else:
                self._push_event("ok", "VIO: визуальный трекинг восстановлен")
            self._prev_vio_avail = self.vio_available

        if self.features.vio and self.shoreline_active != self._prev_shoreline_active:
            if self.shoreline_active:
                self._push_event(
                    "ok",
                    "Видна линия берега: горизонт корректирует наклоны, берег — курс и поперечную позицию",
                )
            else:
                self._push_event("info", "Линия берега скрыта: визуальная привязка у моста завершена")
            self._prev_shoreline_active = self.shoreline_active

        if self.successful_fixes > self._prev_fixes:
            self._prev_fixes = self.successful_fixes
            self._push_event("ok", f"Ориентир распознан: выполнена горизонтальная коррекция EKF15 (#{self.successful_fixes})")
        if self.failed_fixes > self._prev_failed_fixes:
            self._prev_failed_fixes = self.failed_fixes
            self._push_event("warn", "Попытка привязки по ориентиру не прошла валидацию")

        if self.completed:
            if self.failed:
                self._push_event("err", self.completion_reason)
            else:
                self._push_event("ok", f"Миссия успешно завершена за {self.time_s / 60.0:.2f} мин")

        return alive

    def update_live_stats(self) -> tuple[float, float]:
        """Накапливает ошибки, нарушения и предельные значения для отображаемого кадра записи."""
        nav_err = float(np.linalg.norm(self.ins.solution.position - self.true_position))
        route_err = self._point_route_error(self.true_position)
        self._err_sq_sum += nav_err * nav_err
        self._route_err_sq_sum += route_err * route_err
        self._err_samples += 1
        if nav_err > self.nav_err_max_m:
            self.nav_err_max_m = nav_err
        if route_err > self.route_err_max_m:
            self.route_err_max_m = route_err
        x, y = float(self.true_position[0]), float(self.true_position[1])
        inside_now = {
            obstacle.number
            for obstacle in self.mission.obstacles
            if obstacle.kind == "no_fly" and np.hypot(x - obstacle.x, y - obstacle.y) < obstacle.radius_m
        }
        self.no_fly_violations += len(inside_now - self._no_fly_inside)
        self._no_fly_inside = inside_now
        true_agl = float(self.true_position[2] - self.mission.terrain.height(self.true_position[0], self.true_position[1]))
        en_route = self.target_index < len(self.mission.waypoints) - 1
        if self.time_s > 2.0 and not self.failsafe_active and en_route and true_agl < self.min_en_route_agl:
            self.min_en_route_agl = true_agl
        return nav_err, route_err

    def telemetry_packet(self) -> dict[str, Any]:
        """Сериализует истину, оценку EKF, все датчики, АКБ, среду и статистику текущего состояния."""
        nav_err, route_err = self.update_live_stats()
        state = self.ins.solution
        R_true = rotation_matrix_from_quaternion(self.true_attitude)
        roll, pitch, yaw = euler_from_quaternion_frd_to_enu(self.true_attitude)
        est_roll, est_pitch, est_yaw = euler_from_quaternion_frd_to_enu(state.attitude)

        true_agl = float(
            self.true_position[2]
            - self.mission.terrain.height(self.true_position[0], self.true_position[1])
        )
        over_water = self.mission.is_over_water(float(self.true_position[0]), float(self.true_position[1]))
        wp_idx = min(self.target_index, len(self.mission.waypoints) - 1)
        wp = self.mission.waypoints[wp_idx]

        # Ковариация EKF15 (1-сигма)
        sig = np.sqrt(np.maximum(np.diag(state.covariance), 0.0))

        # Сырые датчики
        if self.last_imu_reading is not None:
            gyro_deg = np.rad2deg(self.last_imu_reading.gyro_rad_s)
            sf = self.last_imu_reading.specific_force_m_s2
        else:
            gyro_deg = np.zeros(3)
            sf = np.array([0.0, 0.0, -9.80665])

        if self.last_doppler_reading is not None:
            dv = self.last_doppler_reading.velocity_enu_m_s
            d_spd = float(np.linalg.norm(dv))
            beams = (
                self.last_doppler_reading.radial_speeds_m_s.tolist()
                if self.last_doppler_reading.radial_speeds_m_s is not None
                else [0.0, 0.0, 0.0]
            )
            freqs = (
                self.last_doppler_reading.doppler_frequencies_hz.tolist()
                if self.last_doppler_reading.doppler_frequencies_hz is not None
                else [0.0, 0.0, 0.0]
            )
            mean_f = float(np.mean(np.abs(freqs)))
        else:
            dv = np.zeros(3)
            d_spd = 0.0
            beams = [0.0, 0.0, 0.0]
            freqs = [0.0, 0.0, 0.0]
            mean_f = 0.0

        total_wind = self.wind_enu_m_s + self.gust_enu_m_s
        events = list(self.pending_events)
        self.pending_events.clear()

        rms_nav = math.sqrt(self._err_sq_sum / max(self._err_samples, 1))
        rms_route = math.sqrt(self._route_err_sq_sum / max(self._err_samples, 1))

        return {
            "t": round(self.time_s, 3),
            "completed": self.completed,
            "failed": self.failed,
            "completion_reason": self.completion_reason,
            "failsafe_active": self.failsafe_active,
            "stage": "АВАРИЙНАЯ ПОСАДКА" if self.failsafe_active and not self.completed else wp.label,
            "wp_index": wp_idx,
            "wp_total": len(self.mission.waypoints),
            "features": self.features.as_dict(),
            "true": {
                "x": safe_float(self.true_position[0]),
                "y": safe_float(self.true_position[1]),
                "z": safe_float(self.true_position[2]),
                "agl": safe_float(true_agl),
                "vx": safe_float(self.true_ground_velocity[0]),
                "vy": safe_float(self.true_ground_velocity[1]),
                "vz": safe_float(self.true_ground_velocity[2]),
                "speed": safe_float(np.linalg.norm(self.true_ground_velocity)),
                "roll": safe_float(roll),
                "pitch": safe_float(pitch),
                "yaw": safe_float(yaw),
                "R": [[round(float(v), 5) for v in row] for row in R_true],
            },
            "est": {
                "x": safe_float(state.position[0]),
                "y": safe_float(state.position[1]),
                "z": safe_float(state.position[2]),
                "vx": safe_float(state.velocity[0]),
                "vy": safe_float(state.velocity[1]),
                "vz": safe_float(state.velocity[2]),
                "roll": safe_float(est_roll),
                "pitch": safe_float(est_pitch),
                "yaw": safe_float(est_yaw),
                "sigma_x": safe_float(sig[0]),
                "sigma_y": safe_float(sig[1]),
                "sigma_z": safe_float(sig[2]),
                "sigma_yaw_deg": safe_float(math.degrees(sig[8])),
                "gyro_bias_deg_s": safe_float(np.linalg.norm(np.rad2deg(state.gyro_bias))),
                "accel_bias_m_s2": safe_float(np.linalg.norm(state.accelerometer_bias)),
            },
            "errors": {
                "nav_3d": safe_float(nav_err),
                "nav_x": safe_float(state.position[0] - self.true_position[0]),
                "nav_y": safe_float(state.position[1] - self.true_position[1]),
                "nav_z": safe_float(state.position[2] - self.true_position[2]),
                "nav_rms": safe_float(rms_nav),
                "nav_max": safe_float(self.nav_err_max_m),
                "route_3d": safe_float(route_err),
                "route_rms": safe_float(rms_route),
                "route_max": safe_float(self.route_err_max_m),
                "heading_deg": safe_float(angle_error_deg(est_yaw, yaw)),
            },
            "sensors": {
                "imu": {
                    "gx": safe_float(gyro_deg[0]),
                    "gy": safe_float(gyro_deg[1]),
                    "gz": safe_float(gyro_deg[2]),
                    "fx": safe_float(sf[0]),
                    "fy": safe_float(sf[1]),
                    "fz": safe_float(sf[2]),
                },
                "baro": {
                    "alt_m": safe_float(self.last_barometer.altitude_m),
                    "err_m": safe_float(self.last_barometer.altitude_m - self.true_position[2]),
                    "pressure_pa": safe_float(self.last_barometer.pressure_pa),
                    "temp_c": safe_float(self.last_barometer.temperature_c),
                },
                "mag": {
                    "heading_deg": safe_float(self.last_magnetometer.heading_deg),
                    "field_ut": safe_float(self.last_magnetometer.field_magnitude_ut),
                    "bx": safe_float(self.last_magnetometer.field_body_ut[0]),
                    "by": safe_float(self.last_magnetometer.field_body_ut[1]),
                    "bz": safe_float(self.last_magnetometer.field_body_ut[2]),
                    "valid": bool(self.last_magnetometer.valid),
                    "accepted": bool(self.magnetic_accepted),
                    "rejections": int(self.magnetic_rejections),
                },
                "radar": {
                    "speed_m_s": safe_float(d_spd),
                    "vx": safe_float(dv[0]),
                    "vy": safe_float(dv[1]),
                    "vz": safe_float(dv[2]),
                    "beams": [safe_float(v) for v in beams],
                    "freqs": [safe_float(v) for v in freqs],
                    "mean_freq_hz": safe_float(mean_f),
                    "over_water": over_water,
                    "updates": int(self.velocity_updates),
                },
                "opt": {
                    "vio_available": bool(self.vio_available),
                    "vio_quality": safe_float(self.vio.quality),
                    "vio_status": self.vio.tracking_status,
                    "vio_updates": int(self.vio_updates),
                    "vio_rejections": int(self.vio_rejections),
                    "vio_outage_s": safe_float(self.vio_outage_s),
                    "shoreline_active": bool(self.shoreline_active),
                    "horizon_accepted": bool(self.horizon_accepted),
                    "shore_heading_accepted": bool(self.shore_heading_accepted),
                    "shore_position_accepted": bool(self.shore_position_accepted),
                    "radar_agl_m": safe_float(self.last_radar_agl_m),
                    "fixes_ok": int(self.successful_fixes),
                    "fixes_fail": int(self.failed_fixes),
                },
            },
            "env": {
                "wind_x": safe_float(total_wind[0]),
                "wind_y": safe_float(total_wind[1]),
                "wind_z": safe_float(total_wind[2]),
                "wind_speed": safe_float(np.linalg.norm(total_wind)),
                "over_water": over_water,
            },
            "battery": self.battery.as_dict(),
            "mission_stats": {
                "distance_m": round(self.actual_distance_m, 1),
                "max_speed_m_s": round(self.max_ground_speed_m_s, 2),
                "no_fly_violations": self.no_fly_violations,
                "min_agl": safe_float(self.min_en_route_agl) if math.isfinite(self.min_en_route_agl) else safe_float(true_agl),
                "bridge_clearance_m": safe_float(self.bridge_clearance_m),
            },
            "events": events,
        }


class CalculationCancelledError(Exception):
    """Внутреннее исключение для прерывания фонового расчёта по запросу пользователя."""


class SimulationManager:
    """Сначала рассчитывает полный полёт, затем выдаёт записанные кадры для 3D.

    Физика, датчики и фильтр выполняются только в ``_calculate_recording``. Методы
    ``step``, ``seek`` и ``jump_to_obstacle`` лишь выбирают готовые кадры и участки
    журнала, поэтому перемотка не изменяет результаты и не запускает симуляцию заново.
    """

    def __init__(self) -> None:
        """Создаёт пустую станцию: выбор миссии и чтение архива не запускают физику."""
        self.lock = threading.RLock()
        self.calculation_lock = threading.Lock()
        self._cancel_event = threading.Event()
        self.seed = 42
        self.features = SimulationFeatures()
        self.mission_config = default_mission_config()
        self.missions_dir = BASE_DIR / "missions"
        self.store = RecordingStore(BASE_DIR / "results")
        self.recording: Recording | None = None
        self.playback_index = 0
        self._calculation: dict[str, Any] = {
            "status": "idle",
            "progress": 0.0,
            "stage": "Расчёт не запущен",
            "elapsed_s": 0.0,
            "run_id": None,
            "error": None,
        }

    @staticmethod
    def _build_scene_payload(mission: Mission) -> dict[str, Any]:
        """Готовит рельеф, маршрут, КТ, препятствия и воду в компактном JSON для Three.js."""
        bounds = mission.config["bounds"]
        nx, ny = 180, 70
        x_vals = np.linspace(bounds["x_min"], bounds["x_max"], nx)
        y_vals = np.linspace(bounds["y_min"], bounds["y_max"], ny)
        xx, yy = np.meshgrid(x_vals, y_vals)
        zz = mission.terrain.height(xx, yy)
        bridges = [o for o in mission.obstacles if o.kind == "bridge"]
        return {
            "name": mission.config["name"],
            "bounds": bounds,
            "terrain": {
                "nx": nx,
                "ny": ny,
                "x": [round(float(v), 2) for v in x_vals],
                "y": [round(float(v), 2) for v in y_vals],
                "z": [round(float(v), 2) for v in zz.ravel()],
            },
            "route": [
                {
                    "x": round(p.x, 2),
                    "y": round(p.y, 2),
                    "z": round(p.z, 2),
                    "speed": round(p.speed_m_s, 2),
                    "label": p.label,
                    "obstacle": p.obstacle_number,
                }
                for p in mission.waypoints
            ],
            "control_points": [
                {
                    **point,
                    "z": round(float(mission.terrain.height(point["x"], point["y"]) + point["agl"]), 2),
                }
                for point in mission.config["waypoints"]
            ],
            "obstacles": [
                {
                    "number": o.number,
                    "name": o.name,
                    "kind": o.kind,
                    "x": o.x,
                    "y": o.y,
                    "radius_m": o.radius_m,
                    "height_m": o.height_m,
                    "deck_agl_m": o.deck_agl_m,
                    "length_m": o.length_m,
                    "width_m": o.width_m,
                    "angle_deg": o.angle_deg,
                    "terrain_z": round(float(mission.terrain.height(o.x, o.y)), 2),
                    "extra_pct": round(o.extra_path_fraction * 100.0, 1),
                }
                for o in mission.obstacles
            ],
            "bridge_deck_m": safe_float(mission.bridge_deck_m),
            "bridge_terrain_z": safe_float(mission.terrain.height(bridges[0].x, bridges[0].y)) if bridges else None,
            "water": [
                {
                    "x": o.x,
                    "y": o.y,
                    "z": safe_float(mission.terrain.height(o.x, o.y) + 5.5),
                    "width_m": 280.0,
                    "length_m": 840.0,
                    "angle_deg": o.angle_deg,
                }
                for o in bridges
            ],
            "ideal_length_m": round(mission.ideal_length_m, 1),
            "design_length_m": round(mission.design_ideal_length_m, 1),
            "estimated_duration_min": round(mission.ideal_length_m / mission.settings["cruise_speed_m_s"] / 60.0 * 1.15, 1),
            "events": [
                {
                    "number": event.obstacle.number,
                    "name": event.obstacle.name,
                    "required_pct": round(event.obstacle.extra_path_fraction * 100.0, 2),
                    "actual_pct": round(event.actual_extra_fraction * 100.0, 2),
                }
                for event in mission.events
            ],
        }

    def _calculate_recording(
        self,
        config: dict[str, Any],
        seed: int,
        features: SimulationFeatures,
        cancel_event: threading.Event | None = None,
    ) -> Recording:
        """Выполняет физику в рабочем потоке и сообщает пройденную долю маршрута."""
        started = time.perf_counter()
        frame_period_s = 0.05
        sim = LiveTwinSimulation(seed=seed, features=features, mission=Mission(config))
        frames = [sim.telemetry_packet()]
        next_frame_s = frame_period_s
        route = sim.mission.route_array
        cumulative = np.concatenate(([0.0], np.cumsum(np.linalg.norm(np.diff(route, axis=0), axis=1))))
        total = max(float(cumulative[-1]), 1.0)
        last_index = len(route) - 1
        while not sim.completed and sim.time_s < 1800.0:
            if cancel_event is not None and cancel_event.is_set():
                raise CalculationCancelledError("Расчёт отменён пользователем")
            sim.step()
            if sim.time_s + 1e-9 >= next_frame_s or sim.completed:
                frames.append(sim.telemetry_packet())
                next_frame_s += frame_period_s
                target_index = min(sim.target_index, last_index)
                previous_index = max(0, target_index - 1)
                start = route[previous_index]
                segment = route[target_index] - start
                denominator = float(segment @ segment)
                fraction = 0.0 if denominator < 1e-9 else float(np.clip(
                    (sim.true_position - start) @ segment / denominator, 0.0, 1.0
                ))
                distance = cumulative[previous_index] + fraction * math.sqrt(denominator)
                with self.lock:
                    if self._calculation["status"] == "running":
                        self._calculation.update(
                            progress=max(self._calculation["progress"], min(0.99, distance / total)),
                            elapsed_s=time.perf_counter() - started,
                        )
        if not sim.completed:
            raise RuntimeError("Маршрут не завершён за 1800 с")
        if frames[-1]["t"] < sim.time_s - 1e-9:
            frames.append(sim.telemetry_packet())
        scene = self._build_scene_payload(sim.mission)
        scene["estimated_duration_min"] = sim.time_s / 60.0
        scene["duration_s"] = sim.time_s
        if sim.failsafe_active and sim.emergency_landing_xy is not None:
            landing_x = float(sim.emergency_landing_xy[0])
            landing_y = float(sim.emergency_landing_xy[1])
            landing_z = float(sim.mission.terrain.height(landing_x, landing_y))
            path_points: list[dict[str, float]] = []
            if sim.emergency_start_pos is not None:
                p = sim.emergency_start_pos
                path_points.append({
                    "x": round(float(p[0]), 2),
                    "y": round(float(p[1]), 2),
                    "z": round(float(p[2]), 2),
                })
            for wp in sim.emergency_waypoints:
                wx, wy = float(wp[0]), float(wp[1])
                wz = sim._clamp_bridge_transit_z(
                    wx,
                    wy,
                    max(float(sim.emergency_transit_z), float(sim.mission.terrain.height(wx, wy)) + 8.0),
                )
                path_points.append({
                    "x": round(wx, 2),
                    "y": round(wy, 2),
                    "z": round(wz, 2),
                })
            path_points.append({
                "x": round(landing_x, 2),
                "y": round(landing_y, 2),
                "z": round(landing_z + 0.4, 2),
            })
            scene["emergency_landing"] = {
                "started_s": round(float(getattr(sim, "emergency_started_s", 0.0)), 2),
                "relocated": bool(sim.emergency_landing_relocated),
                "shift_m": round(float(sim.emergency_landing_shift_m), 1),
                "spot": {"x": round(landing_x, 2), "y": round(landing_y, 2), "z": round(landing_z, 2)},
                "path": path_points,
            }
        return Recording.from_simulation(
            sim,
            scene,
            sim.statistics(),
            time.perf_counter() - started,
            frame_period_s,
            frames,
        )

    def _require_recording(self) -> Recording:
        """Возвращает открытую запись либо сообщает, что сначала нужно выбрать результат."""
        if self.recording is None:
            raise ValueError("Сначала рассчитайте миссию или откройте сохранённый результат")
        return self.recording

    def _session_payload(self) -> dict[str, Any]:
        """Возвращает начальный кадр, итоговый отчёт и параметры готовой записи."""
        recording = self._require_recording()
        return {
            "run_id": recording.run_id,
            "created_at": recording.created_at,
            "scene": copy.deepcopy(recording.scene),
            "seed": recording.seed,
            "mission": recording.mission.to_dict(),
            "telemetry": copy.deepcopy(recording.frames[0]),
            "statistics": copy.deepcopy(recording.statistics),
            "duration_s": recording.frames[-1]["t"],
            "frame_period_s": recording.frame_period_s,
            "frames_count": len(recording.frames),
            "calculation_time_s": round(recording.calculation_time_s, 3),
        }

    def get_bootstrap(self) -> dict[str, Any]:
        """Отдаёт только лёгкие карточки и настройки, без чтения всех архивов и расчёта."""
        with self.lock:
            return {
                "mission": copy.deepcopy(self.mission_config),
                "default_mission": default_mission_config(),
                "saved_missions": self.list_missions(),
                "results": self.store.list(),
                "calculation": copy.deepcopy(self._calculation),
                "current_run_id": self.recording.run_id if self.recording else None,
            }

    def load_result(self, run_id: str) -> dict[str, Any]:
        """Открывает ранее сохранённые кадры без создания FlightSimulation."""
        recording = self.store.load(run_id)
        with self.lock:
            self.recording = recording
            self.mission_config = recording.mission.to_dict()
            self.seed = recording.seed
            self.features = recording.features
            self.playback_index = 0
            return self._session_payload()

    def delete_result(self, run_id: str) -> dict[str, Any]:
        """Удаляет сохранённый расчёт и сбрасывает активную запись, если она удалена."""
        with self.lock:
            self.store.delete(run_id)
            if self.recording is not None and self.recording.run_id == run_id:
                self.recording = None
                self.playback_index = 0
            if self._calculation.get("run_id") == run_id:
                self._calculation["run_id"] = None
                if self._calculation.get("status") == "ready":
                    self._calculation.update(status="idle", progress=0.0, stage="Расчёт не запущен")
            return {"ok": True, "deleted_id": run_id, "results": self.store.list()}

    def get_result_summary(self, run_id: str) -> dict[str, Any]:
        """Возвращает статистику сохранённого расчёта для сравнения без смены активной 3D-записи."""
        recording = self.store.load(run_id)
        return {
            "run_id": recording.run_id,
            "created_at": recording.created_at,
            "name": recording.mission.config["name"],
            "seed": recording.seed,
            "frames_count": len(recording.frames),
            "frame_period_s": recording.frame_period_s,
            "calculation_time_s": round(recording.calculation_time_s, 3),
            "statistics": copy.deepcopy(recording.statistics),
        }

    def start_calculation(self, config: dict[str, Any], seed: int, features: SimulationFeatures) -> dict[str, Any]:
        """Проверяет параметры и запускает единственный фоновый расчёт."""
        mission = Mission(config)
        seed = int(seed)
        if not 0 <= seed <= 99999:
            raise ValueError("Seed должен быть в диапазоне 0…99999")
        key = recording_key(mission.to_dict(), seed, features)
        if not self.calculation_lock.acquire(blocking=False):
            raise ValueError("Другой расчёт уже выполняется")
        self._cancel_event.clear()
        with self.lock:
            self.mission_config = mission.to_dict()
            self.seed = seed
            self.features = features
            self._calculation = {
                "status": "running",
                "progress": 0.0,
                "stage": "Динамика, датчики и БИНС/EKF15",
                "elapsed_s": 0.0,
                "run_id": None,
                "error": None,
                "key": key,
            }

        def worker() -> None:
            try:
                recording = self._calculate_recording(
                    mission.to_dict(), seed, features, cancel_event=self._cancel_event
                )
                if self._cancel_event.is_set():
                    raise CalculationCancelledError("Расчёт отменён пользователем")
                with self.lock:
                    self._calculation.update(stage="Сохранение записи", progress=0.995)
                metadata = self.store.save(recording)
                with self.lock:
                    self.recording = recording
                    self.playback_index = 0
                    self._calculation.update(
                        status="ready",
                        progress=1.0,
                        stage="Расчёт сохранён и готов к просмотру",
                        run_id=recording.run_id,
                        result=metadata,
                    )
            except CalculationCancelledError:
                with self.lock:
                    self._calculation.update(
                        status="cancelled",
                        stage="Расчёт отменён",
                        error=None,
                    )
            except Exception as exc:
                with self.lock:
                    self._calculation.update(
                        status="error",
                        stage="Расчёт не выполнен",
                        error=str(exc),
                    )
            finally:
                self.calculation_lock.release()

        threading.Thread(target=worker, name="flight-calculation", daemon=True).start()
        return copy.deepcopy(self._calculation)

    def cancel_calculation(self) -> dict[str, Any]:
        """Запрашивает остановку текущего фонового расчёта."""
        with self.lock:
            if self._calculation.get("status") != "running":
                return copy.deepcopy(self._calculation)
            self._cancel_event.set()
            self._calculation.update(stage="Отмена расчёта…")
            return copy.deepcopy(self._calculation)

    def calculation_status(self) -> dict[str, Any]:
        """Возвращает прогресс без ожидания завершения физического расчёта."""
        with self.lock:
            return copy.deepcopy(self._calculation)

    def matching_result(self, config: dict[str, Any], seed: int, features: SimulationFeatures) -> dict[str, Any]:
        """Возвращает карточку существующего идентичного расчёта, если он есть."""
        key = recording_key(config, int(seed), features)
        return {"match": self.store.find_match(key)}

    def preview_mission(self, config: dict[str, Any]) -> dict[str, Any]:
        """Проверяет геометрию редактора без запуска дорогой полётной симуляции."""
        mission = Mission(config)
        return {"scene": self._build_scene_payload(mission)}

    def apply_mission(self, config: dict[str, Any]) -> dict[str, Any]:
        """Выбирает миссию и строит только геометрический предпросмотр."""
        mission = Mission(config)
        with self.lock:
            self.mission_config = mission.to_dict()
            return {"ok": True, "mission": mission.to_dict(), "scene": self._build_scene_payload(mission)}

    def list_missions(self) -> list[dict[str, str]]:
        """Перечисляет корректные JSON-файлы пользовательских карт и миссий."""
        if not self.missions_dir.exists():
            return []
        missions = []
        for path in sorted(self.missions_dir.glob("*.json")):
            try:
                with path.open(encoding="utf-8") as file:
                    data = json.load(file)
                missions.append({"filename": path.name, "name": str(data.get("name", path.stem))})
            except (OSError, ValueError, TypeError):
                continue
        return missions

    def save_mission(self, config: dict[str, Any]) -> dict[str, Any]:
        """Проверяет и сохраняет миссию под безопасным именем без запуска расчёта."""
        mission = Mission(config)
        safe_name = "".join(
            char if char.isalnum() or char in {" ", "-", "_"} else "_"
            for char in mission.config["name"]
        ).strip().replace(" ", "_")[:70]
        filename = f"{safe_name or 'mission'}.json"
        self.missions_dir.mkdir(parents=True, exist_ok=True)
        path = self.missions_dir / filename
        with path.open("w", encoding="utf-8") as file:
            json.dump(mission.to_dict(), file, ensure_ascii=False, indent=2)
        return {"ok": True, "filename": filename, "name": mission.config["name"]}

    def load_mission(self, filename: str) -> dict[str, Any]:
        """Загружает только исходную миссию; физический расчёт запускается отдельно."""
        if Path(filename).name != filename or not filename.endswith(".json"):
            raise ValueError("Некорректное имя файла миссии")
        path = self.missions_dir / filename
        if not path.exists():
            raise ValueError("Сохранённая миссия не найдена")
        with path.open(encoding="utf-8") as file:
            return self.apply_mission(json.load(file))

    def _packet_at(self, index: int) -> dict[str, Any]:
        """Возвращает независимую копию записанного кадра без изменения симуляции."""
        recording = self._require_recording()
        self.playback_index = max(0, min(index, len(recording.frames) - 1))
        return copy.deepcopy(recording.frames[self.playback_index])

    def step(self, steps: int) -> dict[str, Any]:
        """Сдвигает позицию воспроизведения; физические шаги здесь не вычисляются."""
        steps = max(1, min(int(steps), 600))
        with self.lock:
            recording = self._require_recording()
            old_time = recording.frames[self.playback_index]["t"]
            frame_step = max(1, round(steps * recording.dt / recording.frame_period_s))
            pkt = self._packet_at(self.playback_index + frame_step)
            new_time = pkt["t"]
            new_logs = [
                row for row in recording.logs
                if old_time + 1e-9 < row["time_s"] <= new_time + 1e-9
            ]
            pkt["trail_true"] = [
                [round(r["true_x_m"], 2), round(r["true_y_m"], 2), round(r["true_z_m"], 2)]
                for r in new_logs
            ]
            pkt["trail_est"] = [
                [round(r["estimated_x_m"], 2), round(r["estimated_y_m"], 2), round(r["estimated_z_m"], 2)]
                for r in new_logs
            ]
            return pkt

    def _with_full_trail(self, pkt: dict[str, Any]) -> dict[str, Any]:
        """Добавляет историю только до выбранного момента для мгновенной перемотки."""
        recording = self._require_recording()
        end = 0
        for index, row in enumerate(recording.logs):
            if row["time_s"] > pkt["t"] + 1e-9:
                break
            end = index + 1
        logs = recording.logs[:max(1, end)]
        stride = max(1, len(logs) // 700)
        selected = logs[::stride]
        if selected[-1] is not logs[-1]:
            selected.append(logs[-1])
        pkt["all_events"] = [
            event for event in recording.event_history if event["t"] <= pkt["t"] + 1e-9
        ]
        pkt["full_trail_true"] = [
            [round(r["true_x_m"], 2), round(r["true_y_m"], 2), round(r["true_z_m"], 2)]
            for r in selected
        ]
        pkt["full_trail_est"] = [
            [round(r["estimated_x_m"], 2), round(r["estimated_y_m"], 2), round(r["estimated_z_m"], 2)]
            for r in selected
        ]
        return pkt

    def seek(self, target_time_s: float) -> dict[str, Any]:
        """Мгновенно выбирает ближайший записанный кадр в пределах длительности."""
        target_time_s = float(target_time_s)
        if not math.isfinite(target_time_s) or target_time_s < 0:
            raise ValueError("Время на таймлайне должно быть неотрицательным числом")
        with self.lock:
            recording = self._require_recording()
            index = round(target_time_s / recording.frame_period_s)
            return self._with_full_trail(self._packet_at(index))

    def jump_to_obstacle(self, obstacle_number: int) -> dict[str, Any]:
        """Находит в журнале подход к препятствию и переводит туда воспроизведение."""
        with self.lock:
            recording = self._require_recording()
            obs = next((o for o in recording.mission.obstacles if o.number == obstacle_number), None)
            if obs is None:
                return self._packet_at(self.playback_index)
            threshold = max(190.0, obs.radius_m + 80.0)
            candidates = [
                row for row in recording.logs
                if np.hypot(row["true_x_m"] - obs.x, row["true_y_m"] - obs.y) < threshold
            ]
            row = candidates[0] if candidates else min(
                recording.logs,
                key=lambda item: np.hypot(item["true_x_m"] - obs.x, item["true_y_m"] - obs.y),
            )
            return self.seek(row["time_s"])


MANAGER = SimulationManager()


class GCSHandler(BaseHTTPRequestHandler):
    """HTTP-адаптер между браузером и менеджером записи; не содержит физических вычислений."""
    def log_message(self, format: str, *args: Any) -> None:
        """Отключает частые служебные сообщения HTTP, чтобы консоль оставалась читаемой."""
        return  # Не засоряем консоль частыми тиками телеметрии

    def _send_json(self, data: dict[str, Any], status: int = HTTPStatus.OK) -> None:
        """Сериализует ответ в UTF-8, запрещает NaN и кэширование телеметрии."""
        raw = json.dumps(data, ensure_ascii=False, allow_nan=False).encode("utf-8")
        self.send_response(status)
        self.send_header("Content-Type", "application/json; charset=utf-8")
        self.send_header("Content-Length", str(len(raw)))
        self.send_header("Cache-Control", "no-store")
        self.end_headers()
        self.wfile.write(raw)

    def _send_file(self, path: Path, content_type: str) -> None:
        """Отдаёт статический HTML или JavaScript с явным MIME-типом и проверкой существования."""
        if not path.exists():
            self.send_error(HTTPStatus.NOT_FOUND, f"File not found: {path.name}")
            return
        raw = path.read_bytes()
        self.send_response(HTTPStatus.OK)
        self.send_header("Content-Type", content_type)
        self.send_header("Content-Length", str(len(raw)))
        self.end_headers()
        self.wfile.write(raw)

    def _read_body(self) -> dict[str, Any]:
        """Читает ограниченный по размеру JSON-запрос и отсекает слишком большие файлы миссии."""
        length = int(self.headers.get("Content-Length", "0"))
        if length <= 0:
            return {}
        if length > 2_000_000:
            raise ValueError("Слишком большой файл миссии")
        return json.loads(self.rfile.read(length).decode("utf-8"))

    def do_GET(self) -> None:
        """Отдаёт статику и лёгкие состояния; ни один GET не запускает физический расчёт."""
        path = urlsplit(self.path).path
        try:
            if path in ("/", "/index.html"):
                self._send_file(BASE_DIR / "gcs_ui.html", "text/html; charset=utf-8")
            elif path == "/three.min.js":
                self._send_file(BASE_DIR / "three.min.js", "application/javascript; charset=utf-8")
            elif path in {"/mission_editor.js", "/gcs_app.js", "/gcs_visualization.js"}:
                self._send_file(BASE_DIR / path.lstrip("/"), "application/javascript; charset=utf-8")
            elif path in {"/api/init", "/api/bootstrap"}:
                self._send_json(MANAGER.get_bootstrap())
            elif path == "/api/missions":
                self._send_json({"missions": MANAGER.list_missions()})
            elif path == "/api/results":
                self._send_json({"results": MANAGER.store.list()})
            elif path == "/api/calculation/status":
                self._send_json(MANAGER.calculation_status())
            else:
                self.send_error(HTTPStatus.NOT_FOUND)
        except ValueError as exc:
            self._send_json({"error": str(exc)}, status=HTTPStatus.BAD_REQUEST)
        except Exception as exc:
            self._send_json({"error": str(exc)}, status=HTTPStatus.INTERNAL_SERVER_ERROR)

    def do_POST(self) -> None:
        """Маршрутизирует пересчёт, воспроизведение, перемотку, редактор и сохранения с понятными ошибками."""
        try:
            body = self._read_body()
            path = urlsplit(self.path).path
            if path == "/api/step":
                self._send_json(MANAGER.step(body.get("steps", 10)))
            elif path in {"/api/calculate", "/api/reset"}:
                self._send_json(MANAGER.start_calculation(
                    body.get("mission", MANAGER.mission_config),
                    body.get("seed", 42),
                    SimulationFeatures.from_dict(body),
                ), status=HTTPStatus.ACCEPTED)
            elif path == "/api/calculation/cancel":
                self._send_json(MANAGER.cancel_calculation())
            elif path == "/api/results/match":
                self._send_json(MANAGER.matching_result(
                    body.get("mission", MANAGER.mission_config),
                    body.get("seed", 42),
                    SimulationFeatures.from_dict(body),
                ))
            elif path == "/api/results/load":
                self._send_json(MANAGER.load_result(str(body.get("run_id", ""))))
            elif path == "/api/results/summary":
                self._send_json(MANAGER.get_result_summary(str(body.get("run_id", ""))))
            elif path == "/api/results/delete":
                self._send_json(MANAGER.delete_result(str(body.get("run_id", ""))))
            elif path == "/api/jump":
                self._send_json(MANAGER.jump_to_obstacle(int(body.get("obstacle_number", 1))))
            elif path == "/api/seek":
                self._send_json(MANAGER.seek(body.get("time_s", 0)))
            elif path == "/api/mission":
                self._send_json(MANAGER.apply_mission(body.get("mission", body)))
            elif path == "/api/preview":
                self._send_json(MANAGER.preview_mission(body.get("mission", body)))
            elif path == "/api/missions/save":
                self._send_json(MANAGER.save_mission(body.get("mission", body)))
            elif path == "/api/missions/load":
                self._send_json(MANAGER.load_mission(str(body.get("filename", ""))))
            else:
                self.send_error(HTTPStatus.NOT_FOUND)
        except ValueError as exc:
            self._send_json({"error": str(exc)}, status=HTTPStatus.BAD_REQUEST)
        except Exception as exc:
            self._send_json({"error": str(exc)}, status=HTTPStatus.INTERNAL_SERVER_ERROR)


def main() -> None:
    """Запускает локальный HTTP-сервер и открывает браузер; расчёт начинается при первом API-запросе."""
    host = "127.0.0.1"
    port = 8080
    server = ThreadingHTTPServer((host, port), GCSHandler)
    url = f"http://{host}:{port}"
    print("=" * 62)
    print(f"  3D-станция цифрового двойника БПЛА запущена: {url}")
    print("  Для остановки нажмите Ctrl+C в этом окне.")
    print("=" * 62)
    threading.Timer(0.6, lambda: webbrowser.open(url)).start()
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        print("\nСервер остановлен.")
    finally:
        server.server_close()


if __name__ == "__main__":
    main()