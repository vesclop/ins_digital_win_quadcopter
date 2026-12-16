"""Модели авионики: IMU, барометр, магнитометр, радар, VIO и высотомер.

Каждый класс получает истинное состояние только на этапе физического расчёта и
возвращает измерение с характерными для прибора шумами и искажениями. Навигационный
фильтр видит уже эти измерения, а не истинное состояние. Общий генератор NumPy
обеспечивает воспроизводимость полного прогона по одному seed.
"""

from dataclasses import dataclass
from math import atan2, cos, degrees, hypot, sin

import numpy as np

SEA_LEVEL_PRESSURE_PA = 101_325.0
SEA_LEVEL_TEMPERATURE_K = 288.15
TEMPERATURE_LAPSE_K_M = 0.0065
BAROMETRIC_EXPONENT = 5.25588


def pressure_from_altitude(altitude_m: float) -> float:
    """Переводит высоту в давление по стандартной барометрической формуле."""
    return SEA_LEVEL_PRESSURE_PA * (
        1.0 - TEMPERATURE_LAPSE_K_M * altitude_m / SEA_LEVEL_TEMPERATURE_K
    ) ** BAROMETRIC_EXPONENT


def altitude_from_pressure(pressure_pa: float) -> float:
    """Обращает барометрическую формулу и возвращает высоту в метрах."""
    return SEA_LEVEL_TEMPERATURE_K / TEMPERATURE_LAPSE_K_M * (
        1.0 - (pressure_pa / SEA_LEVEL_PRESSURE_PA) ** (1.0 / BAROMETRIC_EXPONENT)
    )


@dataclass(frozen=True)
class BarometerReading:
    """Одно измерение BMP390: давление, вычисленная высота и температура."""

    pressure_pa: float
    altitude_m: float
    temperature_c: float


class BMP390Barometer:
    """Моделирует относительную высоту с шумом, ветром винтов и погодным дрейфом."""

    sample_rate_hz = 25.0

    def __init__(self, reference_altitude_m: float, rng: np.random.Generator):
        """Запоминает опорную высоту, давление и параметры погрешностей."""
        self.reference_altitude_m = reference_altitude_m
        self.reference_pressure_pa = pressure_from_altitude(reference_altitude_m)
        self.rng = rng
        self.noise_pa = 0.9
        self.rotor_noise_pa = 1.2
        self.weather_drift_pa_s = 0.003
        self.temperature_coefficient_pa_k = 0.6
        self.reference_temperature_c = 15.0

    @property
    def period_s(self) -> float:
        """Возвращает период измерений 25 Гц для планировщика симуляции."""
        return 1.0 / self.sample_rate_hz

    def read(self, true_altitude_m: float, temperature_c: float, time_s: float) -> BarometerReading:
        """Формирует давление и высоту с шумом, дрейфом и температурной поправкой."""
        true_pressure = pressure_from_altitude(true_altitude_m)
        measured_pressure = (
            true_pressure
            + self.rng.normal(0.0, self.noise_pa)
            + self.rng.normal(0.0, self.rotor_noise_pa)
            + self.weather_drift_pa_s * time_s
            + self.temperature_coefficient_pa_k
            * (temperature_c - self.reference_temperature_c)
        )
        measured_altitude = altitude_from_pressure(measured_pressure)
        return BarometerReading(measured_pressure, measured_altitude, temperature_c)


@dataclass(frozen=True)
class MagnetometerReading:
    """Вектор поля в осях корпуса, курс, признак валидности, модуль, наклонение и СКО."""

    field_body_ut: np.ndarray
    heading_deg: float
    valid: bool
    field_magnitude_ut: float
    horizontal_magnitude_ut: float = 0.0
    dip_angle_deg: float = 0.0
    adaptive_sigma_deg: float = 2.5


class IST8310Magnetometer:
    """Трёхосный AMR-магнитометр; курс отсчитывается по часовой от севера."""

    sample_rate_hz = 50.0

    def __init__(self, rng: np.random.Generator):
        """Задаёт шум, квантование, жёсткое железо и модель магнитного поля Земли."""
        self.rng = rng
        self.noise_ut = 0.12
        self.quantization_ut = 100.0 / 1320.0
        self.offset_drift_ut_c = 0.024
        self.reference_temperature_c = 25.0
        self.hard_iron_bias_ut = np.array([0.35, -0.25, 0.2])
        self.earth_field_enu_ut = np.array([0.0, 20.0, -45.0])
        self.valid_field_tolerance_ut = 3.5
        self.valid_horizontal_tolerance_ut = 2.5
        self.valid_dip_tolerance_deg = 3.5
        self.base_heading_sigma_deg = 2.5

    @property
    def period_s(self) -> float:
        """Возвращает период измерений 50 Гц."""
        return 1.0 / self.sample_rate_hz

    def read(
        self,
        true_heading_deg: float,
        disturbance_enu_ut: np.ndarray,
        temperature_c: float,
    ) -> MagnetometerReading:
        """Измеряет поле с учётом курса, помех моста, температуры и квантования.

        Признак ``valid`` проверяет отклонения 3D-модуля, горизонтальной составляющей
        и угла магнитного наклонения (dip angle), а также плавно увеличивает СКО при
        приближении к порогу аномалии.
        """
        heading = np.deg2rad(true_heading_deg)
        field_enu = self.earth_field_enu_ut + disturbance_enu_ut
        east, north, up = field_enu
        field_body = np.array([
            north * cos(heading) + east * sin(heading),
            -north * sin(heading) + east * cos(heading),
            -up,
        ])
        thermal_offset = self.offset_drift_ut_c * (
            temperature_c - self.reference_temperature_c
        )
        measured = (
            field_body
            + self.hard_iron_bias_ut
            + thermal_offset
            + self.rng.normal(0.0, self.noise_ut, 3)
        )
        measured = np.round(measured / self.quantization_ut) * self.quantization_ut
        magnitude = float(np.linalg.norm(measured))
        horizontal_mag = hypot(float(measured[0]), float(measured[1]))
        dip_deg = degrees(atan2(float(measured[2]), max(horizontal_mag, 1e-6)))

        expected_magnitude = float(np.linalg.norm(self.earth_field_enu_ut))
        expected_horizontal = float(np.hypot(self.earth_field_enu_ut[0], self.earth_field_enu_ut[1]))
        expected_dip_deg = degrees(atan2(-self.earth_field_enu_ut[2], max(expected_horizontal, 1e-6)))

        mag_ratio = abs(magnitude - expected_magnitude) / self.valid_field_tolerance_ut
        horiz_ratio = abs(horizontal_mag - expected_horizontal) / self.valid_horizontal_tolerance_ut
        dip_ratio = abs(dip_deg - expected_dip_deg) / self.valid_dip_tolerance_deg
        disturbance_score = max(mag_ratio, horiz_ratio, dip_ratio)

        valid = disturbance_score <= 1.0
        if disturbance_score <= 0.35:
            adaptive_sigma = self.base_heading_sigma_deg
        else:
            adaptive_sigma = self.base_heading_sigma_deg * (
                1.0 + 4.0 * max(0.0, disturbance_score - 0.35) ** 2
            )

        heading_deg = degrees(atan2(-measured[1], measured[0])) % 360.0
        return MagnetometerReading(
            measured,
            heading_deg,
            valid,
            magnitude,
            horizontal_mag,
            dip_deg,
            adaptive_sigma,
        )


def angle_error_deg(estimated_deg: float, true_deg: float) -> float:
    """Возвращает кратчайшую знаковую ошибку угла строго в интервале [-180; 180)."""
    return (estimated_deg - true_deg + 180.0) % 360.0 - 180.0


def distance_2d(x: float, y: float, center_x: float, center_y: float) -> float:
    """Вычисляет горизонтальное расстояние между точкой и центром препятствия."""
    return hypot(x - center_x, y - center_y)


@dataclass(frozen=True)
class IMUReading:
    """Угловая скорость и удельная сила IMU в связанных осях корпуса."""

    gyro_rad_s: np.ndarray
    specific_force_m_s2: np.ndarray


class ICM42688P:
    """ICM-42688-P: остаточные смещения, шум, дрейф, перекрёстные оси и насыщение."""

    sample_rate_hz = 200.0

    def __init__(self, rng: np.random.Generator):
        """Случайно выставляет остаточные погрешности после начальной калибровки."""
        self.rng = rng
        self.gyro_bias_rad_s = rng.normal(0.0, np.deg2rad(0.03), 3)
        self.accel_bias_m_s2 = rng.normal(0.0, 0.04, 3)
        self.gyro_noise_density = np.deg2rad(0.0028)
        self.accel_noise_density = 70e-6 * 9.80665
        self.gyro_scale = np.diag(1.0 + rng.normal(0.0, 0.0025, 3))
        self.accel_scale = np.diag(1.0 + rng.normal(0.0, 0.0025, 3))
        self.gyro_cross_axis = self._cross_axis_matrix(rng, 0.004)
        self.accel_cross_axis = self._cross_axis_matrix(rng, 0.003)
        self.reference_temperature_c = 25.0

    @staticmethod
    def _cross_axis_matrix(rng: np.random.Generator, sigma: float) -> np.ndarray:
        """Создаёт матрицу перекрёстной чувствительности с нулевой диагональю."""
        matrix = rng.normal(0.0, sigma, (3, 3))
        np.fill_diagonal(matrix, 0.0)
        return matrix

    def read(
        self,
        true_omega_rad_s: np.ndarray,
        true_specific_force_m_s2: np.ndarray,
        temperature_c: float,
    ) -> IMUReading:
        """Возвращает измерения 200 Гц со случайным блужданием и температурным дрейфом.

        После масштабных и перекрёстных искажений добавляются смещения и белый шум,
        а выход ограничивается паспортными диапазонами гироскопа и акселерометра.
        """
        dt = 1.0 / self.sample_rate_hz
        self.gyro_bias_rad_s += self.rng.normal(0.0, np.deg2rad(0.00005) * np.sqrt(dt), 3)
        self.accel_bias_m_s2 += self.rng.normal(0.0, 0.00008 * np.sqrt(dt), 3)
        delta_temperature = temperature_c - self.reference_temperature_c
        gyro_thermal_bias = np.deg2rad(0.005) * delta_temperature
        accel_thermal_bias = 0.15e-3 * 9.80665 * delta_temperature
        gyro_noise = self.rng.normal(
            0.0, self.gyro_noise_density * np.sqrt(self.sample_rate_hz / 2.0), 3
        )
        accel_noise = self.rng.normal(
            0.0, self.accel_noise_density * np.sqrt(self.sample_rate_hz / 2.0), 3
        )
        gyro = (
            (self.gyro_scale + self.gyro_cross_axis) @ true_omega_rad_s
            + self.gyro_bias_rad_s
            + gyro_thermal_bias
            + gyro_noise
        )
        accel = (
            (self.accel_scale + self.accel_cross_axis) @ true_specific_force_m_s2
            + self.accel_bias_m_s2
            + accel_thermal_bias
            + accel_noise
        )
        return IMUReading(
            np.clip(gyro, -np.deg2rad(2000.0), np.deg2rad(2000.0)),
            np.clip(accel, -16.0 * 9.80665, 16.0 * 9.80665),
        )


@dataclass(frozen=True)
class VelocityReading:
    """Скорость ENU, её СКО и необязательные исходные проекции радарных лучей."""

    velocity_enu_m_s: np.ndarray
    sigma_m_s: np.ndarray
    radial_speeds_m_s: np.ndarray | None = None
    doppler_frequencies_hz: np.ndarray | None = None


@dataclass(frozen=True)
class VioReading:
    """Скорость в осях корпуса, качество трекинга и задержка обработки кадра."""

    velocity_body_m_s: np.ndarray
    sigma_m_s: np.ndarray
    delay_s: float
    quality: float
    tracking_status: str


class VisualOdometry:
    """Стерео-VIO с коррелированными ошибками, деградацией и повторным захватом."""

    sample_rate_hz = 20.0

    def __init__(self, rng: np.random.Generator):
        """Создаёт начальные ошибки масштаба и смещения в осях корпуса."""
        self.rng = rng
        self.scale_error = rng.normal(0.0, 0.006)
        self.bias_body_m_s = rng.normal(0.0, 0.025, 3)
        self.quality = 1.0
        self.tracking_status = "tracking"
        self.dropped_frames = 0
        self._low_quality_s = 0.0
        self._recovery_remaining_s = 0.0

    @property
    def tracking_available(self) -> bool:
        """Показывает, формирует ли VIO измерения в текущем состоянии трекинга."""
        return (
            self.tracking_status in {"tracking", "degraded"}
            and self.quality >= 0.18
        )

    def _update_tracking(self) -> None:
        dt = 1.0 / self.sample_rate_hz
        self._low_quality_s = self._low_quality_s + dt if self.quality < 0.12 else 0.0
        if self.tracking_status != "lost" and self._low_quality_s >= 0.25:
            self.tracking_status = "lost"

        if self.tracking_status == "lost":
            if self.quality >= 0.50:
                self.tracking_status = "recovery"
                self._recovery_remaining_s = 0.75
                self.bias_body_m_s = self.rng.normal(0.0, 0.04, 3)
                self.scale_error = 0.5 * self.scale_error + self.rng.normal(0.0, 0.004)
        elif self.tracking_status == "recovery":
            if self.quality < 0.30:
                self.tracking_status = "lost"
            else:
                self._recovery_remaining_s -= dt
                if self._recovery_remaining_s <= 0.0:
                    self.tracking_status = "tracking"
        else:
            self.tracking_status = "degraded" if self.quality < 0.55 else "tracking"

    def read(
        self,
        ground_velocity_enu: np.ndarray,
        rotation_body_to_enu: np.ndarray,
        quality: float,
    ) -> VioReading | None:
        """Возвращает скорость в осях корпуса либо ``None`` при потере/пропуске кадра."""
        self.quality = float(np.clip(quality, 0.0, 1.0))
        self._update_tracking()
        if not self.tracking_available:
            return None
        if self.rng.random() < 0.03 + 0.35 * (1.0 - self.quality):
            self.dropped_frames += 1
            return None

        dt = 1.0 / self.sample_rate_hz
        self.scale_error += self.rng.normal(0.0, 0.00002 * np.sqrt(dt))
        self.bias_body_m_s += (
            -self.bias_body_m_s / 12.0 * dt
            + self.rng.normal(0.0, 0.004 * np.sqrt(dt), 3)
        )
        velocity_body = rotation_body_to_enu.T @ ground_velocity_enu
        noise_sigma = np.array([0.07, 0.07, 0.10]) * (1.0 + 2.0 * (1.0 - self.quality))
        measured = (
            velocity_body * (1.0 + self.scale_error)
            + self.bias_body_m_s
            + self.rng.normal(0.0, noise_sigma, 3)
        )
        speed_m_s = float(np.linalg.norm(ground_velocity_enu))
        sigma = np.sqrt(noise_sigma**2 + (abs(self.scale_error) * speed_m_s) ** 2)
        delay_s = 0.07 + 0.06 * (1.0 - self.quality) + self.rng.uniform(0.0, 0.025)
        return VioReading(
            measured,
            sigma,
            delay_s,
            self.quality,
            self.tracking_status,
        )


@dataclass(frozen=True)
class ShorelineReading:
    """Горизонт и направленная ось берега в локальных координатах моста."""

    up_body: np.ndarray
    shore_axis_heading_deg: float
    along_offset_m: float
    along_axis_enu: np.ndarray
    bridge_center_xy: np.ndarray
    sigma_tilt_deg: float
    sigma_heading_deg: float
    sigma_along_m: float
    quality: float


class ShorelineVision:
    """Модель передних/боковых камер, видящих горизонт и берег под мостом."""

    sample_rate_hz = 10.0

    def __init__(self, rng: np.random.Generator):
        self.rng = rng

    def read(
        self,
        position: np.ndarray,
        rotation_body_to_enu: np.ndarray,
        heading_deg: float,
        obstacle,
    ) -> ShorelineReading | None:
        """Формирует измерения, если берег виден из области пролёта моста."""
        angle = obstacle.angle_deg * np.pi / 180.0
        along_axis = np.array([np.cos(angle), np.sin(angle)])
        dx = float(position[0] - obstacle.x)
        dy = float(position[1] - obstacle.y)
        along = dx * along_axis[0] + dy * along_axis[1]
        across = -dx * along_axis[1] + dy * along_axis[0]
        if (
            abs(along) >= obstacle.length_m / 2.0 + 10.0
            or abs(across) >= obstacle.width_m / 2.0 + 10.0
        ):
            return None

        river_axis_heading = degrees(atan2(-along_axis[1], along_axis[0])) % 360.0
        axis_error = abs((heading_deg - river_axis_heading + 90.0) % 180.0 - 90.0)
        if axis_error > 70.0:
            return None
        quality = float(np.clip(1.0 - axis_error / 100.0, 0.35, 1.0))

        shore_half_distance_m = min(140.0, max(30.0, obstacle.length_m / 2.0 - 30.0))
        nearest_bank_distance_m = max(5.0, shore_half_distance_m - abs(along))
        sigma_tilt_deg = 0.25 + 0.45 * (1.0 - quality)
        sigma_heading_deg = 1.2 + 1.8 * (1.0 - quality)
        sigma_along_m = (2.5 + 0.05 * nearest_bank_distance_m) / (0.7 + 0.3 * quality)

        up_body = rotation_body_to_enu.T @ np.array([0.0, 0.0, 1.0])
        up_body[:2] += self.rng.normal(0.0, np.tan(np.deg2rad(sigma_tilt_deg)), 2)
        up_body /= np.linalg.norm(up_body)
        measured_axis = (river_axis_heading + self.rng.normal(0.0, sigma_heading_deg)) % 180.0
        measured_along = along + self.rng.normal(0.0, sigma_along_m)
        return ShorelineReading(
            up_body,
            measured_axis,
            measured_along,
            along_axis,
            np.array([obstacle.x, obstacle.y]),
            sigma_tilt_deg,
            sigma_heading_deg,
            sigma_along_m,
            quality,
        )


class IWR6843AOPDopplerRadar:
    """Трёхлучевой FMCW-радар 62 ГГц с квантованием доплеровской скорости."""

    sample_rate_hz = 20.0
    carrier_frequency_hz = 62e9
    delay_s = 0.06

    def __init__(self, rng: np.random.Generator):
        """Строит геометрию трёх лучей и выбирает ошибку масштаба радара."""
        self.rng = rng
        self.scale_error = rng.normal(0.0, 0.003)
        self.maximum_radial_speed_m_s = 30.0
        self.doppler_bins = 256
        self.velocity_quantum_m_s = (
            2.0 * self.maximum_radial_speed_m_s / self.doppler_bins
        )
        azimuths = np.deg2rad([0.0, 120.0, 240.0])
        elevation = np.deg2rad(45.0)
        self.beams_body = np.array([
            [np.sin(elevation) * np.cos(azimuth),
             np.sin(elevation) * np.sin(azimuth),
             -np.cos(elevation)]
            for azimuth in azimuths
        ])

    def read(
        self,
        ground_velocity_enu: np.ndarray,
        rotation_body_to_enu: np.ndarray,
        over_water: bool,
    ) -> VelocityReading:
        """Измеряет три радиальные скорости и восстанавливает вектор скорости ENU.

        Над водой увеличивается шум отражения. Измерения ограничиваются, квантуются
        по 256 доплеровским ячейкам, затем методом наименьших квадратов превращаются
        в вектор; также возвращаются частоты Доплера и СКО для EKF.
        """
        velocity_body = rotation_body_to_enu.T @ ground_velocity_enu
        radial_true = self.beams_body @ velocity_body
        surface_noise = 0.25 if over_water else 0.08
        radial_measured = (
            radial_true * (1.0 + self.scale_error)
            + self.rng.normal(0.0, surface_noise, 3)
        )
        radial_measured = np.clip(
            radial_measured,
            -self.maximum_radial_speed_m_s,
            self.maximum_radial_speed_m_s,
        )
        radial_quantized = np.round(
            radial_measured / self.velocity_quantum_m_s
        ) * self.velocity_quantum_m_s
        velocity_body_measured = np.linalg.lstsq(
            self.beams_body, radial_quantized, rcond=None
        )[0]
        velocity_enu = rotation_body_to_enu @ velocity_body_measured
        wavelength_m = 299_792_458.0 / self.carrier_frequency_hz
        doppler_frequencies = 2.0 * radial_quantized / wavelength_m
        sigma = np.sqrt(surface_noise**2 + (self.velocity_quantum_m_s**2 / 12.0))
        return VelocityReading(
            velocity_enu,
            np.full(3, sigma),
            radial_quantized,
            doppler_frequencies,
        )


class RadarAltimeter:
    """Радиовысотомер 50 Гц с повышенным шумом отражения над водной поверхностью."""

    sample_rate_hz = 50.0

    def __init__(self, rng: np.random.Generator):
        """Сохраняет общий генератор случайных чисел для воспроизводимых измерений."""
        self.rng = rng

    def read(self, true_agl_m: float, over_water: bool) -> float:
        """Возвращает истинную высоту AGL с нормальным шумом выбранной поверхности."""
        sigma = 0.3 if over_water else 0.16
        return true_agl_m + self.rng.normal(0.0, sigma)
