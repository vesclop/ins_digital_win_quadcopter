"""Полный расчёт полёта квадрокоптера, БИНС/EKF15 и итоговых отчётов.

Модуль связывает маршрут, датчики, навигационный фильтр, динамику управления и
батарею. Он используется двумя способами: CLI выполняет расчёт и пишет CSV/JSON/PNG,
а сервер станции заранее создаёт запись телеметрии для последующего воспроизведения.
Во время 3D-просмотра методы физического шага не вызываются. Также реализованы
аварийная посадка по критическому заряду и серия независимых прогонов Монте-Карло.
"""

import argparse
from collections import deque
import csv
import json
import math
import sys
from pathlib import Path

import numpy as np

from battery import BatteryModel
from configuration import SimulationFeatures
from mission import Mission
from navigation import (
    GRAVITY_ENU,
    ErrorStateINS,
    quaternion_conjugate,
    quaternion_from_rotation_matrix,
    quaternion_from_rotation_vector,
    quaternion_multiply,
    rotation_from_specific_force,
    rotation_matrix_from_quaternion,
    rotation_vector_from_quaternion,
)
from sensors import (
    BMP390Barometer,
    ICM42688P,
    IWR6843AOPDopplerRadar,
    IST8310Magnetometer,
    RadarAltimeter,
    VisualOdometry,
    angle_error_deg,
)


class UAV:
    """Динамика канала управления скоростью квадрокоптера с ограничениями ускорения и рывка."""
    def __init__(self):
        """Задаёт инерцию регулятора и предельные ускорение, рывок и вертикальную скорость."""
        self.commanded_velocity = np.zeros(3)
        self.commanded_acceleration = np.zeros(3)
        self.response_s = 0.55
        self.max_horizontal_acceleration_m_s2 = 3.2
        self.max_vertical_acceleration_m_s2 = 2.2
        self.max_jerk_m_s3 = 5.0

    def compute_velocity(
        self,
        estimated_position: np.ndarray,
        target: np.ndarray,
        speed_limit: float,
        dt: float,
    ) -> np.ndarray:
        """Вычисляет командную скорость к узлу с плавным торможением и ограничением динамики."""
        error = target - estimated_position
        distance = float(np.linalg.norm(error))
        desired = error * 1.15
        desired_speed = float(np.linalg.norm(desired))
        arrival_speed = math.sqrt(2.0 * self.max_horizontal_acceleration_m_s2 * distance)
        speed_limit = max(0.4, min(speed_limit, arrival_speed))
        if desired_speed > speed_limit:
            desired *= speed_limit / desired_speed
        desired[2] = float(np.clip(desired[2], -3.0, 4.0))
        acceleration = (desired - self.commanded_velocity) / self.response_s
        horizontal_acceleration = float(np.linalg.norm(acceleration[:2]))
        if horizontal_acceleration > self.max_horizontal_acceleration_m_s2:
            acceleration[:2] *= self.max_horizontal_acceleration_m_s2 / horizontal_acceleration
        acceleration[2] = float(np.clip(
            acceleration[2],
            -self.max_vertical_acceleration_m_s2,
            self.max_vertical_acceleration_m_s2,
        ))
        jerk = (acceleration - self.commanded_acceleration) / dt
        jerk_norm = float(np.linalg.norm(jerk))
        if jerk_norm > self.max_jerk_m_s3:
            acceleration = self.commanded_acceleration + jerk * (self.max_jerk_m_s3 / jerk_norm) * dt
        self.commanded_acceleration = acceleration
        self.commanded_velocity += acceleration * dt
        horizontal_speed = float(np.linalg.norm(self.commanded_velocity[:2]))
        if horizontal_speed > 18.0:
            self.commanded_velocity[:2] *= 18.0 / horizontal_speed
        self.commanded_velocity[2] = float(np.clip(self.commanded_velocity[2], -4.0, 5.0))
        return self.commanded_velocity.copy()


class FlightSimulation:
    """Полная физическая, навигационная и энергетическая симуляция одной миссии без ГНСС."""
    def __init__(
        self,
        seed: int = 42,
        dt: float = 0.005,
        features: SimulationFeatures | None = None,
        mission: Mission | None = None,
    ):
        """Создаёт истинное состояние, ошибки выставки, датчики, EKF15, батарею и журнал."""
        self.mission = mission or Mission()
        self.features = features or SimulationFeatures()
        settings = self.mission.settings
        self.battery = BatteryModel(
            settings["initial_soc_pct"],
            settings["reserve_pct"],
            settings["critical_soc_pct"],
        )
        self.dt = dt
        self.seed = int(seed)
        self.rng = np.random.default_rng(self.seed)
        self.drone = UAV()
        self.true_position = self.mission.route_array[0].copy()
        first_leg = self.mission.route_array[1] - self.mission.route_array[0]
        self.true_heading_deg = math.degrees(math.atan2(first_leg[0], first_leg[1])) % 360.0
        self.true_ground_velocity = np.zeros(3)
        initial_specific_force = -GRAVITY_ENU
        initial_rotation = rotation_from_specific_force(initial_specific_force, self.true_heading_deg)
        self.true_attitude = quaternion_from_rotation_matrix(initial_rotation)
        self.true_omega_rad_s = np.zeros(3)
        self.true_specific_force_body = initial_rotation.T @ initial_specific_force

        alignment_error = np.deg2rad(self.rng.normal(0.0, [0.3, 0.3, 1.0]))
        initial_attitude = quaternion_multiply(
            quaternion_from_rotation_vector(alignment_error), self.true_attitude
        )
        self.ins = ErrorStateINS(
            self.true_position + self.rng.normal(0.0, 0.3, 3), initial_attitude
        )
        self.imu = ICM42688P(self.rng)
        self.barometer = BMP390Barometer(self.true_position[2], self.rng)
        self.magnetometer = IST8310Magnetometer(self.rng)
        self.vio = VisualOdometry(self.rng)
        self.doppler_radar = IWR6843AOPDopplerRadar(self.rng)
        self.radar_altimeter = RadarAltimeter(self.rng)

        self.wind_enu_m_s = np.array([0.45, -0.3, 0.0])
        self.gust_enu_m_s = np.zeros(3)
        self.time_s = 0.0
        self.target_index = 1
        self.next_barometer_s = 0.0
        self.next_magnetometer_s = 0.0
        self.next_vio_s = 0.0
        self.next_doppler_s = 0.0
        self.next_radar_altimeter_s = 0.0
        self.next_log_s = 0.0
        self.pending_velocity_updates: list[tuple[float, float, object]] = []
        self.last_barometer = self.barometer.read(self.true_position[2], 15.0, 0.0)
        self.last_magnetometer = self.magnetometer.read(self.true_heading_deg, np.zeros(3), 15.0)
        self.magnetic_accepted = bool(self.last_magnetometer.valid)
        self._gyro_yaw_deg = self.ins.solution.heading_deg
        self._mag_consistency_history: deque[tuple[float, float, float]] = deque()
        self._mag_reject_until_s = 0.0
        self.last_radar_agl_m = 2.0 if self.features.radar_altimeter else float("nan")
        self.last_doppler_reading = None
        self.vio_available = False
        self.last_fix_accepted = False
        self.attempted_obstacles: set[int] = set()
        self.successful_fixes = 0
        self.failed_fixes = 0
        self.magnetic_rejections = 0
        self.velocity_updates = 0
        self.vio_outage_s = 0.0
        self.logs: list[dict] = []
        self.completed = False
        self.failed = False
        self.completion_reason = ""
        self.failsafe_active = False
        self.emergency_landing_xy: np.ndarray | None = None
        self.emergency_start_pos: np.ndarray | None = None
        self.emergency_waypoints: list[np.ndarray] = []
        self.emergency_wp_index: int = 0
        self.emergency_landing_relocated: bool = False
        self.emergency_landing_unsafe_reason: str = ""
        self.emergency_landing_shift_m: float = 0.0
        self.emergency_transit_z: float = 0.0
        self.flight_events: list[dict] = []
        self._record_log()

    @property
    def estimated_heading_deg(self) -> float:
        """Возвращает курс, оценённый БИНС, а не истинный курс модели."""
        return self.ins.solution.heading_deg

    def _update_disturbance(self) -> None:
        """Обновляет случайные порывы ветра через коррелированный процесс Орнштейна—Уленбека."""
        tau_s = 2.5
        diffusion = 0.25 * math.sqrt(2.0 * self.dt / tau_s)
        self.gust_enu_m_s += (
            -self.gust_enu_m_s * self.dt / tau_s
            + self.rng.normal(0.0, diffusion, 3)
        )
        self.gust_enu_m_s[2] *= 0.2

    def _update_navigation(self, temperature_c: float) -> None:
        """Получает измерения разрешённых датчиков и выполняет прогноз и коррекции EKF15."""
        imu_reading = self.imu.read(
            self.true_omega_rad_s,
            self.true_specific_force_body,
            temperature_c,
        )
        self.last_imu_reading = imu_reading
        self.ins.predict(
            imu_reading.gyro_rad_s,
            imu_reading.specific_force_m_s2,
            self.dt,
            time_s=self.time_s,
        )
        rot_est = rotation_matrix_from_quaternion(self.ins.solution.attitude)
        omega_enu = rot_est @ (imu_reading.gyro_rad_s - self.ins.solution.gyro_bias)
        # В ENU +Z направлен вверх (против часовой), а курс отсчитывается по часовой от севера (-Z)
        self._gyro_yaw_deg = (self._gyro_yaw_deg - math.degrees(float(omega_enu[2])) * self.dt) % 360.0

        over_water = self.mission.is_over_water(float(self.true_position[0]), float(self.true_position[1]))
        if self.features.vio:
            self.vio_available = self.mission.terrain.vio_available(
                self.true_position[0], self.true_position[1]
            )
            if not self.vio_available:
                self.vio_outage_s += self.dt

            if self.time_s + 1e-9 >= self.next_vio_s:
                reading = self.vio.read(self.true_ground_velocity, self.vio_available)
                self.next_vio_s += 1.0 / self.vio.sample_rate_hz
                if reading is not None:
                    self.pending_velocity_updates.append((self.time_s + 0.12, self.time_s, reading))

        if self.features.doppler_radar and self.time_s + 1e-9 >= self.next_doppler_s:
            reading = self.doppler_radar.read(
                self.true_ground_velocity,
                rotation_matrix_from_quaternion(self.true_attitude),
                over_water,
            )
            self.last_doppler_reading = reading
            self.next_doppler_s += 1.0 / self.doppler_radar.sample_rate_hz
            self.pending_velocity_updates.append(
                (self.time_s + self.doppler_radar.delay_s, self.time_s, reading)
            )

        ready = [item for item in self.pending_velocity_updates if item[0] <= self.time_s]
        self.pending_velocity_updates = [
            item for item in self.pending_velocity_updates if item[0] > self.time_s
        ]
        for _, sample_time_s, reading in ready:
            effective_sigma = np.maximum(reading.sigma_m_s, 0.25)
            if self.ins.update_velocity(
                reading.velocity_enu_m_s,
                effective_sigma,
                sample_time_s=sample_time_s,
            ):
                self.velocity_updates += 1

        if self.features.barometer and self.time_s + 1e-9 >= self.next_barometer_s:
            self.last_barometer = self.barometer.read(
                self.true_position[2], temperature_c, self.time_s
            )
            self.next_barometer_s += self.barometer.period_s
            self.ins.update_altitude(self.last_barometer.altitude_m, 0.45)

        true_agl = self.true_position[2] - self.mission.terrain.height(
            self.true_position[0], self.true_position[1]
        )
        if (
            self.features.radar_altimeter
            and self.time_s + 1e-9 >= self.next_radar_altimeter_s
        ):
            self.last_radar_agl_m = self.radar_altimeter.read(true_agl, over_water)
            self.next_radar_altimeter_s += 1.0 / self.radar_altimeter.sample_rate_hz
            radar_absolute_z = self.mission.terrain.map_height(
                self.ins.solution.position[0], self.ins.solution.position[1]
            ) + self.last_radar_agl_m
            self.ins.update_altitude(radar_absolute_z, 1.8)

        if self.features.magnetometer and self.time_s + 1e-9 >= self.next_magnetometer_s:
            disturbance = self.mission.terrain.magnetic_disturbance_enu_ut(
                self.true_position[0], self.true_position[1]
            )
            self.last_magnetometer = self.magnetometer.read(
                self.true_heading_deg, disturbance, temperature_c
            )
            self.next_magnetometer_s += self.magnetometer.period_s
            self.magnetic_accepted = False
            field_ok = bool(self.last_magnetometer.valid)

            rate_consistent = True
            if field_ok:
                ref_entry = None
                for entry in self._mag_consistency_history:
                    if entry[0] <= self.time_s - 1.5:
                        ref_entry = entry
                    else:
                        break
                if ref_entry is not None:
                    delta_mag = angle_error_deg(self.last_magnetometer.heading_deg, ref_entry[1])
                    delta_gyro = angle_error_deg(self._gyro_yaw_deg, ref_entry[2])
                    rate_consistent = abs(angle_error_deg(delta_mag, delta_gyro)) <= 2.5

            if not field_ok or not rate_consistent:
                self._mag_reject_until_s = max(self._mag_reject_until_s, self.time_s + 1.5)
                self._mag_consistency_history.clear()
            elif self.time_s >= self._mag_reject_until_s:
                self.magnetic_accepted = self.ins.update_heading(
                    self.last_magnetometer.heading_deg,
                    self.last_magnetometer.adaptive_sigma_deg,
                    apply_gate=True,
                )
                if self.magnetic_accepted:
                    self._mag_consistency_history.append(
                        (self.time_s, self.last_magnetometer.heading_deg, self._gyro_yaw_deg)
                    )
                    while (
                        self._mag_consistency_history
                        and self._mag_consistency_history[0][0] < self.time_s - 2.2
                    ):
                        self._mag_consistency_history.popleft()
                else:
                    self._mag_reject_until_s = max(self._mag_reject_until_s, self.time_s + 1.0)
                    self._mag_consistency_history.clear()

            if not self.magnetic_accepted:
                self.magnetic_rejections += 1

        self.last_fix_accepted = False
        if self.features.landmark_correction:
            for obstacle in self.mission.obstacles:
                if obstacle.number in self.attempted_obstacles:
                    continue
                distance = np.linalg.norm(
                    self.true_position[:2] - np.array([obstacle.x, obstacle.y])
                )
                if distance <= 120.0:
                    self.attempted_obstacles.add(obstacle.number)
                    if self.rng.random() < 0.70:
                        measured_xy = self.true_position[:2] + self.rng.normal(0.0, 2.0, 2)
                        self.last_fix_accepted = self.ins.update_horizontal_position(
                            measured_xy, 2.5
                        )
                        if self.last_fix_accepted:
                            self.successful_fixes += 1
                        else:
                            self.failed_fixes += 1
                    else:
                        self.failed_fixes += 1

    def _update_true_attitude(self, commanded_acceleration: np.ndarray) -> None:
        """Переводит командное ускорение в истинные ориентацию, угловую скорость и удельную силу."""
        specific_force_enu = commanded_acceleration - GRAVITY_ENU
        rotation = rotation_from_specific_force(specific_force_enu, self.true_heading_deg)
        new_attitude = quaternion_from_rotation_matrix(rotation)
        relative = quaternion_multiply(
            quaternion_conjugate(self.true_attitude), new_attitude
        )
        self.true_omega_rad_s = rotation_vector_from_quaternion(relative) / self.dt
        self.true_attitude = new_attitude
        self.true_specific_force_body = rotation.T @ specific_force_enu

    def _record_log(self) -> None:
        """Добавляет в CSV-журнал полный снимок истины, оценки, датчиков, АКБ и цели."""
        target = self.mission.route_array[min(self.target_index, len(self.mission.waypoints) - 1)]
        true_agl = self.true_position[2] - self.mission.terrain.height(
            self.true_position[0], self.true_position[1]
        )
        state = self.ins.solution
        doppler_velocity = (
            self.last_doppler_reading.velocity_enu_m_s
            if self.last_doppler_reading is not None
            else np.full(3, np.nan)
        )
        mean_doppler_frequency = (
            float(np.mean(np.abs(self.last_doppler_reading.doppler_frequencies_hz)))
            if self.last_doppler_reading is not None
            else float("nan")
        )
        self.logs.append({
            "time_s": self.time_s,
            "true_x_m": self.true_position[0],
            "true_y_m": self.true_position[1],
            "true_z_m": self.true_position[2],
            "estimated_x_m": state.position[0],
            "estimated_y_m": state.position[1],
            "estimated_z_m": state.position[2],
            "estimated_vx_m_s": state.velocity[0],
            "estimated_vy_m_s": state.velocity[1],
            "estimated_vz_m_s": state.velocity[2],
            "target_x_m": target[0],
            "target_y_m": target[1],
            "target_z_m": target[2],
            "ground_speed_m_s": float(np.linalg.norm(self.true_ground_velocity)),
            "doppler_vx_m_s": doppler_velocity[0],
            "doppler_vy_m_s": doppler_velocity[1],
            "doppler_vz_m_s": doppler_velocity[2],
            "doppler_mean_abs_frequency_hz": mean_doppler_frequency,
            "true_agl_m": true_agl,
            "radar_agl_m": self.last_radar_agl_m,
            "barometer_altitude_m": self.last_barometer.altitude_m,
            "pressure_pa": self.last_barometer.pressure_pa,
            "temperature_c": self.last_barometer.temperature_c,
            "true_heading_deg": self.true_heading_deg,
            "magnetic_heading_deg": self.last_magnetometer.heading_deg,
            "estimated_heading_deg": self.estimated_heading_deg,
            "magnetic_valid": int(self.last_magnetometer.valid),
            "magnetic_accepted": int(self.magnetic_accepted),
            "magnetic_field_ut": self.last_magnetometer.field_magnitude_ut,
            "vio_available": int(self.vio_available),
            "position_fix_accepted": int(self.last_fix_accepted),
            "gyro_bias_estimate_deg_s": float(np.linalg.norm(np.rad2deg(state.gyro_bias))),
            "accel_bias_estimate_m_s2": float(np.linalg.norm(state.accelerometer_bias)),
            "battery_soc_pct": self.battery.soc_pct,
            "battery_voltage_v": self.battery.voltage_v,
            "battery_power_w": self.battery.power_w,
            "battery_status": self.battery.status,
            "commanded_acceleration_m_s2": float(np.linalg.norm(self.drone.commanded_acceleration)),
            "failsafe_active": int(self.failsafe_active),
            "target_label": self.mission.waypoints[min(
                self.target_index, len(self.mission.waypoints) - 1
            )].label,
        })

    def _emit_flight_event(self, level: str, text: str) -> None:
        """Сохраняет текстовое событие с меткой времени для бортового журнала."""
        self.flight_events.append({"t": round(self.time_s, 1), "level": level, "text": text})

    def _clamp_bridge_transit_z(self, x: float, y: float, desired_z: float) -> float:
        """Удерживает высоту перелёта под декой моста, если аппарат находится ниже его пролёта."""
        ground_z = float(self.mission.terrain.height(x, y))
        z = max(desired_z, ground_z + 5.0)
        for obstacle in self.mission.obstacles:
            if obstacle.kind != "bridge":
                continue
            if self.mission.is_under_bridge_footprint(obstacle, x, y, margin_m=30.0):
                deck = float(self.mission.terrain.height(obstacle.x, obstacle.y)) + obstacle.deck_agl_m
                if float(self.ins.solution.position[2]) < deck:
                    z = min(z, max(ground_z + 4.0, deck - 6.0))
        return z

    def _begin_emergency_landing(self) -> None:
        """Ищет ближайшую безопасную площадку и переводит аппарат в режим аварийной посадки."""
        if self.failsafe_active or self.completed:
            return
        self.failsafe_active = True
        self.emergency_started_s = self.time_s
        self.emergency_start_pos = self.true_position.copy()
        est_pos = self.ins.solution.position
        est_x, est_y, est_z = float(est_pos[0]), float(est_pos[1]), float(est_pos[2])
        self.emergency_transit_z = self._clamp_bridge_transit_z(
            est_x, est_y, max(est_z, float(self.mission.terrain.height(est_x, est_y)) + 12.0)
        )
        waypoints, relocated, reason, shift_m = self.mission.plan_emergency_landing(
            est_x, est_y, self.emergency_transit_z
        )
        self.emergency_waypoints = waypoints
        self.emergency_wp_index = 0
        self.emergency_landing_xy = waypoints[-1]
        self.emergency_landing_relocated = relocated
        self.emergency_landing_unsafe_reason = reason
        self.emergency_landing_shift_m = shift_m
        if relocated:
            self._emit_flight_event(
                "err",
                f"Критический заряд {self.battery.soc_pct:.1f}%: под дроном {reason}, "
                f"перелёт к ближайшей безопасной площадке ({shift_m:.0f} м)",
            )
        else:
            self._emit_flight_event(
                "err",
                f"Критический заряд {self.battery.soc_pct:.1f}%: маршрут прекращён, автоматическая посадка на месте",
            )

    def _finish_mission(self, failed: bool, reason: str) -> None:
        """Фиксирует признак завершения, успех или отказ и человекочитаемую причину."""
        self.completed = True
        self.failed = failed
        self.completion_reason = reason

    def step(self) -> bool:
        """Выполняет один шаг 0,005 с: ветер, БИНС, управление, динамика, АКБ и проверки безопасности."""
        if self.completed:
            return False
        if self.battery.status in {"critical", "depleted"}:
            self._begin_emergency_landing()
        if self.failsafe_active:
            est_pos = self.ins.solution.position
            if not self.emergency_waypoints:
                self.emergency_waypoints = [self.emergency_landing_xy]
            active_xy = self.emergency_waypoints[min(self.emergency_wp_index, len(self.emergency_waypoints) - 1)]
            is_final_leg = self.emergency_wp_index >= len(self.emergency_waypoints) - 1
            if not is_final_leg and self.battery.status != "depleted":
                if float(np.linalg.norm(est_pos[:2] - active_xy)) <= 8.0:
                    self.emergency_wp_index += 1
                    active_xy = self.emergency_waypoints[self.emergency_wp_index]
                    is_final_leg = self.emergency_wp_index >= len(self.emergency_waypoints) - 1
            dist_xy = float(np.linalg.norm(est_pos[:2] - self.emergency_landing_xy))
            if (not is_final_leg or dist_xy > 4.0) and self.battery.status != "depleted":
                transit_z = self._clamp_bridge_transit_z(
                    float(est_pos[0]),
                    float(est_pos[1]),
                    max(
                        self.emergency_transit_z,
                        float(self.mission.terrain.height(float(est_pos[0]), float(est_pos[1]))) + 8.0,
                    ),
                )
                target = np.array([active_xy[0], active_xy[1], transit_z])
                target_speed = 6.0
            else:
                landing_z = float(self.mission.terrain.height(*self.emergency_landing_xy)) - 5.0
                target = np.array([*self.emergency_landing_xy, landing_z])
                target_speed = 1.8
        else:
            target_waypoint = self.mission.waypoints[self.target_index]
            target = self.mission.route_array[self.target_index]
            target_speed = target_waypoint.speed_m_s
        self._update_disturbance()
        temperature_c = 15.0 + 4.0 * (1.0 - math.exp(-self.time_s / 300.0))
        self._update_navigation(temperature_c)

        self.drone.compute_velocity(self.ins.solution.position, target, target_speed, self.dt)
        commanded_acceleration = self.drone.commanded_acceleration.copy()
        self.true_ground_velocity = self.drone.commanded_velocity + self.wind_enu_m_s + self.gust_enu_m_s
        self.true_position += self.true_ground_velocity * self.dt
        ground_z = self.mission.terrain.height(self.true_position[0], self.true_position[1])
        if self.true_position[2] < ground_z + 0.15:
            self.true_position[2] = ground_z + 0.15
            if self.true_ground_velocity[2] < 0.0:
                self.true_ground_velocity[2] = 0.0
                self.drone.commanded_velocity[2] = 0.0

        horizontal_speed = float(np.linalg.norm(self.true_ground_velocity[:2]))
        if horizontal_speed > 0.7:
            desired_heading = math.degrees(math.atan2(
                self.true_ground_velocity[0], self.true_ground_velocity[1]
            )) % 360.0
            heading_change = angle_error_deg(desired_heading, self.true_heading_deg)
            maximum_change = 95.0 * self.dt
            heading_change = float(np.clip(heading_change, -maximum_change, maximum_change))
            self.true_heading_deg = (self.true_heading_deg + heading_change) % 360.0
        self._update_true_attitude(commanded_acceleration)

        previous_battery_status = self.battery.status
        total_wind = self.wind_enu_m_s + self.gust_enu_m_s
        self.battery.update(self.true_ground_velocity, total_wind, self.dt, temperature_c)
        self.time_s += self.dt
        if self.battery.status != previous_battery_status:
            if self.battery.status == "warning":
                self._emit_flight_event("warn", f"Заряд {self.battery.soc_pct:.1f}%: приближение к резерву")
            elif self.battery.status == "reserve":
                self._emit_flight_event("warn", f"Резерв АКБ {self.battery.reserve_pct:.0f}% достигнут; продолжение небезопасно")
            elif self.battery.status in {"critical", "depleted"}:
                self._begin_emergency_landing()

        true_agl = self.true_position[2] - ground_z
        if self.failsafe_active:
            collision = self.mission.obstacle_collision(self.true_position)
            dist_xy = float(np.linalg.norm(self.ins.solution.position[:2] - self.emergency_landing_xy))
            if collision is not None:
                self._finish_mission(True, f"Столкновение при аварийной посадке: {collision}")
            elif (
                true_agl <= 0.35
                and (dist_xy <= 8.0 or self.battery.status == "depleted")
                and self.time_s - self.emergency_started_s > 2.0
            ):
                if (
                    self.emergency_landing_relocated
                    and not self.mission.is_over_water(float(self.true_position[0]), float(self.true_position[1]))
                ):
                    self._finish_mission(
                        True,
                        f"Аварийная посадка на ближайшую безопасную площадку (смещение {self.emergency_landing_shift_m:.0f} м)",
                    )
                else:
                    self._finish_mission(True, "Аварийная посадка из-за критического заряда")
        else:
            collision = self.mission.obstacle_collision(self.true_position)
            if collision is not None:
                self._finish_mission(True, f"Столкновение: {collision}")
            else:
                estimated_position = self.ins.solution.position
                distance_to_target = float(np.linalg.norm(target - estimated_position))
                final_point = self.target_index == len(self.mission.waypoints) - 1
                reach_radius = 2.5 if final_point else max(3.5, min(9.0, target_speed * 0.75))
                passed_target = False
                if not final_point and distance_to_target < 18.0:
                    next_target = self.mission.route_array[self.target_index + 1]
                    tangent = next_target - target
                    passed_target = float((estimated_position - target) @ tangent) > 0.0
                if distance_to_target < reach_radius or passed_target:
                    self.target_index += 1
                    if self.target_index >= len(self.mission.waypoints):
                        self._finish_mission(False, "Маршрут завершён")

        if self.time_s + 1e-9 >= self.next_log_s or self.completed:
            self._record_log()
            self.next_log_s += 0.1
        return not self.completed

    def run(self, maximum_time_s: float = 1800.0) -> None:
        """Рассчитывает миссию целиком до завершения или заданного ограничения времени."""
        while not self.completed and self.time_s < maximum_time_s:
            self.step()
        if not self.completed:
            raise RuntimeError("Маршрут не завершён за отведённое время")
        self._record_log()

    def _distance_to_ideal_route(self, positions: np.ndarray, dimensions: int) -> np.ndarray:
        """Вычисляет минимальное расстояние от каждой позиции до сегментов маршрута в 2D или 3D."""
        route = self.mission.route_array[:, :dimensions]
        points = positions[:, :dimensions]
        minimum = np.full(len(points), np.inf)
        for start, end in zip(route[:-1], route[1:]):
            segment = end - start
            denominator = float(segment @ segment)
            if denominator == 0.0:
                continue
            fraction = np.clip(((points - start) @ segment) / denominator, 0.0, 1.0)
            closest = start + fraction[:, None] * segment
            minimum = np.minimum(minimum, np.linalg.norm(points - closest, axis=1))
        return minimum

    def statistics(self) -> dict:
        """Сводит весь журнал в подробные итоговые метрики маршрута, БИНС, датчиков и батареи."""
        true_positions = np.array([[row["true_x_m"], row["true_y_m"], row["true_z_m"]] for row in self.logs])
        estimated_positions = np.array([
            [row["estimated_x_m"], row["estimated_y_m"], row["estimated_z_m"]]
            for row in self.logs
        ])
        route_error = self._distance_to_ideal_route(true_positions, 3)
        horizontal_route_error = self._distance_to_ideal_route(true_positions, 2)
        navigation_error = np.linalg.norm(true_positions - estimated_positions, axis=1)
        speeds = np.array([row["ground_speed_m_s"] for row in self.logs])
        barometer_error = np.array([
            row["barometer_altitude_m"] - row["true_z_m"] for row in self.logs
        ])
        heading_error = np.array([
            angle_error_deg(row["estimated_heading_deg"], row["true_heading_deg"])
            for row in self.logs
        ])
        agl = np.array([row["true_agl_m"] for row in self.logs])
        final_label = self.mission.waypoints[-1].label
        cruise_agl = np.array([
            row["true_agl_m"] for row in self.logs
            if row["time_s"] > 2.0 and not row["failsafe_active"] and row["target_label"] != final_label
        ])
        if cruise_agl.size == 0:
            cruise_agl = agl
        no_fly_violations = 0
        for obstacle in self.mission.obstacles:
            if obstacle.kind != "no_fly":
                continue
            was_inside = False
            for row in self.logs:
                inside = bool(np.hypot(row["true_x_m"] - obstacle.x, row["true_y_m"] - obstacle.y) < obstacle.radius_m)
                if inside and not was_inside:
                    no_fly_violations += 1
                was_inside = inside
        bridge = next((o for o in self.mission.obstacles if o.kind == "bridge"), None)
        bridge_clearance = None
        if bridge is not None:
            clearances = [
                self.mission.bridge_deck_m - row["true_z_m"]
                for row in self.logs
                if self.mission.is_under_bridge_footprint(bridge, row["true_x_m"], row["true_y_m"])
            ]
            if clearances:
                bridge_clearance = float(min(clearances))
        event_statistics = [
            {
                "number": event.obstacle.number,
                "name": event.obstacle.name,
                "required_extra_percent": event.obstacle.extra_path_fraction * 100.0,
                "route_extra_percent": event.actual_extra_fraction * 100.0,
                "direct_length_m": event.direct_length_m,
                "detour_length_m": event.detour_length_m,
            }
            for event in self.mission.events
        ]
        return {
            "completed": self.completed,
            "failed": self.failed,
            "completion_reason": self.completion_reason,
            "failsafe_active": self.failsafe_active,
            "emergency_landing_relocated": self.emergency_landing_relocated,
            "emergency_landing_shift_m": round(self.emergency_landing_shift_m, 1),
            "emergency_landing_over_water": bool(
                self.failsafe_active
                and self.mission.is_over_water(float(self.true_position[0]), float(self.true_position[1]))
            ),
            "enabled_features": self.features.as_dict(),
            "flight_time_s": self.time_s,
            "ideal_route_length_m": self.mission.ideal_length_m,
            "actual_route_length_m": float(np.linalg.norm(np.diff(true_positions, axis=0), axis=1).sum()),
            "mean_ground_speed_m_s": float(np.mean(speeds)),
            "max_ground_speed_m_s": float(np.max(speeds)),
            "route_error_rms_m": float(np.sqrt(np.mean(route_error**2))),
            "route_error_max_m": float(np.max(route_error)),
            "horizontal_route_error_rms_m": float(np.sqrt(np.mean(horizontal_route_error**2))),
            "navigation_error_rms_m": float(np.sqrt(np.mean(navigation_error**2))),
            "navigation_error_max_m": float(np.max(navigation_error)),
            "final_navigation_error_m": float(navigation_error[-1]),
            "barometer_error_rms_m": float(np.sqrt(np.mean(barometer_error**2))) if self.features.barometer else None,
            "heading_error_rms_deg": float(np.sqrt(np.mean(heading_error**2))),
            "heading_error_max_abs_deg": float(np.max(np.abs(heading_error))),
            "minimum_agl_m": float(np.min(agl)),
            "minimum_en_route_agl_m": float(np.min(cruise_agl)),
            "map_fix_attempts": len(self.attempted_obstacles),
            "map_corrections": self.successful_fixes,
            "failed_map_fixes": self.failed_fixes,
            "magnetic_rejections": self.magnetic_rejections,
            "velocity_updates": self.velocity_updates,
            "vio_outage_s": self.vio_outage_s,
            "final_gyro_bias_estimate_deg_s": float(np.linalg.norm(np.rad2deg(self.ins.solution.gyro_bias))),
            "final_accel_bias_estimate_m_s2": float(np.linalg.norm(self.ins.solution.accelerometer_bias)),
            "no_fly_zone_violations": no_fly_violations,
            "bridge_deck_clearance_m": bridge_clearance,
            "bridge_passed_under_deck": bool(bridge_clearance is not None and bridge_clearance > 0.0),
            "battery": self.battery.as_dict(),
            "max_commanded_acceleration_m_s2": float(max(
                row["commanded_acceleration_m_s2"] for row in self.logs
            )),
            "events": event_statistics,
        }

    def write_outputs(self, output_dir: Path, with_figure: bool = True) -> dict:
        """Сохраняет route.csv, flight_log.csv, summary.json и при необходимости графический отчёт."""
        output_dir.mkdir(parents=True, exist_ok=True)
        with (output_dir / "route.csv").open("w", newline="", encoding="utf-8-sig") as file:
            writer = csv.writer(file)
            writer.writerow(["number", "label", "x_m", "y_m", "z_m", "speed_m_s", "obstacle"])
            for index, point in enumerate(self.mission.waypoints):
                writer.writerow([
                    index, point.label, point.x, point.y, point.z,
                    point.speed_m_s, point.obstacle_number,
                ])

        with (output_dir / "flight_log.csv").open("w", newline="", encoding="utf-8-sig") as file:
            writer = csv.DictWriter(file, fieldnames=list(self.logs[0]))
            writer.writeheader()
            writer.writerows(self.logs)

        statistics = self.statistics()
        with (output_dir / "summary.json").open("w", encoding="utf-8") as file:
            json.dump(statistics, file, ensure_ascii=False, indent=2)

        if with_figure:
            from visualization import plot_results

            plot_results(self.mission, self.logs, statistics, output_dir / "simulation_result.png")
        return statistics


def _print_summary(statistics: dict) -> None:
    """Печатает основные итоги одиночного расчёта и состояние дополнительных каналов."""
    features = statistics["enabled_features"]
    print("Дополнительные модули: VIO={0}, радиовысотомер={1}, ориентиры={2}".format(
        features["vio"], features["radar_altimeter"], features["landmark_correction"]
    ))
    print(f"Время полёта: {statistics['flight_time_s'] / 60.0:.2f} мин")
    print(f"Идеальный / фактический путь: {statistics['ideal_route_length_m']:.1f} / "
          f"{statistics['actual_route_length_m']:.1f} м")
    print(f"СКО / максимум ошибки навигации: {statistics['navigation_error_rms_m']:.2f} / "
          f"{statistics['navigation_error_max_m']:.2f} м")
    print(f"СКО отклонения от маршрута: {statistics['route_error_rms_m']:.2f} м")
    if features["landmark_correction"]:
        print(f"Привязки по карте: {statistics['map_corrections']} успешных из "
              f"{statistics['map_fix_attempts']}")
    else:
        print("Привязка по ориентирам отключена")
    if features["vio"]:
        print(f"VIO недоступна {statistics['vio_outage_s']:.1f} с")
    else:
        print("VIO отключена")
    print(f"Минимальная высота на маршруте: {statistics['minimum_en_route_agl_m']:.2f} м")
    print(f"Нарушений запретной зоны: {statistics['no_fly_zone_violations']}")
    if statistics["bridge_deck_clearance_m"] is not None:
        print(f"Запас под мостом: {statistics['bridge_deck_clearance_m']:.2f} м")
    print(f"Остаток батареи: {statistics['battery']['soc_pct']:.1f}%")
    print(f"Итог: {statistics['completion_reason']}")


def main() -> None:
    """Разбирает аргументы CLI, выполняет одиночный прогон или серию Монте-Карло и сохраняет результаты."""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--seed", type=int, default=42)
    parser.add_argument("--monte-carlo", type=int, default=1, metavar="N")
    parser.add_argument("--enable-vio", action="store_true")
    parser.add_argument("--enable-radar-altimeter", action="store_true")
    parser.add_argument("--enable-landmarks", action="store_true")
    parser.add_argument("--disable-barometer", action="store_true")
    parser.add_argument("--disable-magnetometer", action="store_true")
    parser.add_argument("--disable-doppler", action="store_true")
    parser.add_argument("--mission", type=Path, help="JSON-файл карты и миссии из редактора")
    parser.add_argument(
        "--output-dir",
        type=Path,
        default=Path(__file__).resolve().parent / "results",
    )
    args = parser.parse_args()
    if hasattr(sys.stdout, "reconfigure"):
        sys.stdout.reconfigure(encoding="utf-8")
    if args.monte_carlo < 1:
        parser.error("--monte-carlo должен быть не меньше 1")
    features = SimulationFeatures(
        barometer=not args.disable_barometer,
        magnetometer=not args.disable_magnetometer,
        doppler_radar=not args.disable_doppler,
        vio=args.enable_vio,
        radar_altimeter=args.enable_radar_altimeter,
        landmark_correction=args.enable_landmarks,
    )
    mission = None
    if args.mission:
        with args.mission.open(encoding="utf-8") as file:
            mission = Mission(json.load(file))

    all_statistics = []
    for run_index in range(args.monte_carlo):
        simulation = FlightSimulation(seed=args.seed + run_index, features=features, mission=mission)
        simulation.run()
        run_directory = args.output_dir if run_index == 0 else args.output_dir / f"run_{run_index + 1:03d}"
        statistics = simulation.write_outputs(run_directory, with_figure=run_index == 0)
        all_statistics.append(statistics)
        if args.monte_carlo > 1:
            print(f"Прогон {run_index + 1}/{args.monte_carlo}: "
                  f"СКО {statistics['navigation_error_rms_m']:.2f} м, "
                  f"максимум {statistics['navigation_error_max_m']:.2f} м")

    _print_summary(all_statistics[0])
    if args.monte_carlo > 1:
        rms_values = np.array([item["navigation_error_rms_m"] for item in all_statistics])
        max_values = np.array([item["navigation_error_max_m"] for item in all_statistics])
        aggregate = {
            "runs": args.monte_carlo,
            "navigation_error_rms_mean_m": float(np.mean(rms_values)),
            "navigation_error_rms_p95_m": float(np.percentile(rms_values, 95)),
            "navigation_error_max_p95_m": float(np.percentile(max_values, 95)),
            "completed_runs": sum(item["completed"] for item in all_statistics),
            "no_fly_violation_runs": sum(item["no_fly_zone_violations"] > 0 for item in all_statistics),
            "runs_detail": all_statistics,
        }
        with (args.output_dir / "monte_carlo.json").open("w", encoding="utf-8") as file:
            json.dump(aggregate, file, ensure_ascii=False, indent=2)
        print(f"Монте-Карло: среднее СКО {np.mean(rms_values):.2f} м, "
              f"95-й процентиль максимальной ошибки {np.percentile(max_values, 95):.2f} м")
    print(f"Результаты: {args.output_dir.resolve()}")


if __name__ == "__main__":
    main()
