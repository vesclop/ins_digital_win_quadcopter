"""Кватернионная механизация БИНС и 15-компонентный error-state EKF.

Модуль не знает о маршруте и графическом интерфейсе. Он содержит операции с
ориентацией, текущее навигационное решение и фильтр ошибок. Состояние EKF включает
ошибки позиции, скорости, ориентации, смещения гироскопов и акселерометров. ГНСС
здесь отсутствует: коррекции поступают только от моделей разрешённых датчиков.
"""

from collections import deque
from dataclasses import dataclass
from math import atan2, cos, sin

import numpy as np

GRAVITY_ENU = np.array([0.0, 0.0, -9.80665])


def normalize_quaternion(q: np.ndarray) -> np.ndarray:
    """Возвращает единичный кватернион, устраняя накопленную ошибку нормы."""
    return q / np.linalg.norm(q)


def quaternion_multiply(left: np.ndarray, right: np.ndarray) -> np.ndarray:
    """Перемножает кватернионы ``[w, x, y, z]`` без изменения их порядка."""
    w1, x1, y1, z1 = left
    w2, x2, y2, z2 = right
    return np.array([
        w1 * w2 - x1 * x2 - y1 * y2 - z1 * z2,
        w1 * x2 + x1 * w2 + y1 * z2 - z1 * y2,
        w1 * y2 - x1 * z2 + y1 * w2 + z1 * x2,
        w1 * z2 + x1 * y2 - y1 * x2 + z1 * w2,
    ])


def quaternion_conjugate(q: np.ndarray) -> np.ndarray:
    """Возвращает сопряжение, то есть обратный поворот для единичного кватерниона."""
    return np.array([q[0], -q[1], -q[2], -q[3]])


def rotation_vector_from_quaternion(q: np.ndarray) -> np.ndarray:
    """Переводит кватернион в вектор малого поворота «ось × угол».

    Знак скалярной части нормализуется для выбора короткого поворота, а предельный
    случай нулевого угла обрабатывается без деления на нулевую норму.
    """
    q = normalize_quaternion(q)
    if q[0] < 0.0:
        q = -q
    vector_norm = float(np.linalg.norm(q[1:]))
    if vector_norm < 1e-12:
        return 2.0 * q[1:]
    angle = 2.0 * np.arctan2(vector_norm, q[0])
    return q[1:] / vector_norm * angle


def quaternion_from_rotation_vector(vector: np.ndarray) -> np.ndarray:
    """Создаёт единичный кватернион из вектора «ось × угол» в радианах."""
    angle = float(np.linalg.norm(vector))
    if angle < 1e-12:
        return normalize_quaternion(np.concatenate(([1.0], vector * 0.5)))
    return np.concatenate(([cos(angle / 2.0)], vector / angle * sin(angle / 2.0)))


def rotation_matrix_from_quaternion(q: np.ndarray) -> np.ndarray:
    """Строит матрицу поворота 3×3 из связанных осей в навигационные ENU."""
    w, x, y, z = normalize_quaternion(q)
    return np.array([
        [1.0 - 2.0 * (y * y + z * z), 2.0 * (x * y - w * z), 2.0 * (x * z + w * y)],
        [2.0 * (x * y + w * z), 1.0 - 2.0 * (x * x + z * z), 2.0 * (y * z - w * x)],
        [2.0 * (x * z - w * y), 2.0 * (y * z + w * x), 1.0 - 2.0 * (x * x + y * y)],
    ])


def quaternion_from_rotation_matrix(matrix: np.ndarray) -> np.ndarray:
    """Преобразует матрицу поворота в кватернион численно устойчивым способом.

    Выбирается одна из четырёх формул по наибольшему знаменателю, что предотвращает
    потерю точности при поворотах, близких к 180 градусам.
    """
    trace = float(np.trace(matrix))
    if trace > 0.0:
        scale = np.sqrt(trace + 1.0) * 2.0
        q = np.array([
            0.25 * scale,
            (matrix[2, 1] - matrix[1, 2]) / scale,
            (matrix[0, 2] - matrix[2, 0]) / scale,
            (matrix[1, 0] - matrix[0, 1]) / scale,
        ])
    elif matrix[0, 0] > matrix[1, 1] and matrix[0, 0] > matrix[2, 2]:
        scale = np.sqrt(1.0 + matrix[0, 0] - matrix[1, 1] - matrix[2, 2]) * 2.0
        q = np.array([
            (matrix[2, 1] - matrix[1, 2]) / scale,
            0.25 * scale,
            (matrix[0, 1] + matrix[1, 0]) / scale,
            (matrix[0, 2] + matrix[2, 0]) / scale,
        ])
    elif matrix[1, 1] > matrix[2, 2]:
        scale = np.sqrt(1.0 + matrix[1, 1] - matrix[2, 2]) * 2.0
        q = np.array([
            (matrix[0, 2] - matrix[2, 0]) / scale,
            (matrix[0, 1] + matrix[1, 0]) / scale,
            0.25 * scale,
            (matrix[1, 2] + matrix[2, 1]) / scale,
        ])
    else:
        scale = np.sqrt(1.0 + matrix[2, 2] - matrix[0, 0] - matrix[1, 1]) * 2.0
        q = np.array([
            (matrix[1, 0] - matrix[0, 1]) / scale,
            (matrix[0, 2] + matrix[2, 0]) / scale,
            (matrix[1, 2] + matrix[2, 1]) / scale,
            0.25 * scale,
        ])
    return normalize_quaternion(q)


def rotation_from_specific_force(specific_force_enu: np.ndarray, heading_deg: float) -> np.ndarray:
    """Восстанавливает ориентацию корпуса FRD по ускорению и курсу.

    Вектор удельной силы задаёт вертикальную ось корпуса, а курс выбирает продольную
    ось в горизонтальной плоскости. Возвращается ортонормированный базис Body→ENU.
    """
    heading = np.deg2rad(heading_deg)
    forward = np.array([sin(heading), cos(heading), 0.0])
    body_z = -specific_force_enu / np.linalg.norm(specific_force_enu)
    body_y = np.cross(body_z, forward)
    body_y /= np.linalg.norm(body_y)
    body_x = np.cross(body_y, body_z)
    return np.column_stack((body_x, body_y, body_z))


def heading_from_quaternion(q: np.ndarray) -> float:
    """Извлекает курс в диапазоне 0…360° из текущей ориентации."""
    matrix = rotation_matrix_from_quaternion(q)
    return np.rad2deg(atan2(matrix[0, 0], matrix[1, 0])) % 360.0


def skew(vector: np.ndarray) -> np.ndarray:
    """Возвращает кососимметричную матрицу, эквивалентную векторному произведению."""
    x, y, z = vector
    return np.array([[0.0, -z, y], [z, 0.0, -x], [-y, x, 0.0]])


@dataclass
class NavigationSolution:
    """Полное решение БИНС и ковариация его пятнадцати компонентов ошибки."""

    position: np.ndarray
    velocity: np.ndarray
    attitude: np.ndarray
    gyro_bias: np.ndarray
    accelerometer_bias: np.ndarray
    covariance: np.ndarray

    @property
    def heading_deg(self) -> float:
        """Предоставляет текущий курс в градусах без повторного хранения состояния."""
        return heading_from_quaternion(self.attitude)


class ErrorStateINS:
    """Интегрирует IMU и корректирует ошибки измерениями остальных датчиков.

    Номинальное решение хранится напрямую, а фильтр оценивает малые отклонения от
    него. Такой подход сохраняет линейную модель EKF и естественно работает с
    кватернионной ориентацией без углов Эйлера в векторе состояния.
    """

    def __init__(self, position: np.ndarray, attitude: np.ndarray):
        """Задаёт начальные позицию, ориентацию и ковариации выставки БИНС."""
        self.solution = NavigationSolution(
            position.copy(),
            np.zeros(3),
            normalize_quaternion(attitude.copy()),
            np.zeros(3),
            np.zeros(3),
            np.eye(15),
        )
        covariance = self.solution.covariance
        covariance[0:3, 0:3] = np.eye(3) * 1.0**2
        covariance[3:6, 3:6] = np.eye(3) * 0.3**2
        covariance[6:9, 6:9] = np.diag(np.deg2rad([1.0, 1.0, 3.0]) ** 2)
        covariance[9:12, 9:12] = np.eye(3) * np.deg2rad(0.1) ** 2
        covariance[12:15, 12:15] = np.eye(3) * 0.15**2
        self._time_s: float = 0.0
        self._imu_dv_cumulative = np.zeros(3)
        self._imu_dv_history: deque[tuple[float, np.ndarray]] = deque(maxlen=80)
        self._imu_dv_history.append((0.0, np.zeros(3)))

    def predict(
        self,
        gyro_measurement: np.ndarray,
        accel_measurement: np.ndarray,
        dt: float,
        time_s: float | None = None,
    ) -> None:
        """Интегрирует измерения IMU и распространяет ковариацию на шаг ``dt``.

        Из измерений вычитаются текущие оценки смещений. Одновременно с позицией,
        скоростью и кватернионом строятся матрица перехода и модель процессного шума.
        """
        state = self.solution
        matrix = rotation_matrix_from_quaternion(state.attitude)
        omega = gyro_measurement - state.gyro_bias
        specific_force_body = accel_measurement - state.accelerometer_bias
        specific_force_enu = matrix @ specific_force_body
        acceleration_enu = specific_force_enu + GRAVITY_ENU

        state.position += state.velocity * dt + 0.5 * acceleration_enu * dt * dt
        state.velocity += acceleration_enu * dt
        state.attitude = normalize_quaternion(quaternion_multiply(
            state.attitude,
            quaternion_from_rotation_vector(omega * dt),
        ))

        self._time_s = self._time_s + dt if time_s is None else float(time_s)
        self._imu_dv_cumulative = self._imu_dv_cumulative + acceleration_enu * dt
        self._imu_dv_history.append((self._time_s, self._imu_dv_cumulative.copy()))

        transition = np.eye(15)
        transition[0:3, 3:6] = np.eye(3) * dt
        transition[3:6, 6:9] = skew(specific_force_enu) * dt
        transition[3:6, 12:15] = -matrix * dt
        transition[6:9, 9:12] = matrix * dt
        process_noise = np.zeros((15, 15))
        process_noise[3:6, 3:6] = np.eye(3) * (0.08**2 * dt)
        process_noise[6:9, 6:9] = np.eye(3) * (np.deg2rad(0.003)**2 * dt)
        process_noise[9:12, 9:12] = np.eye(3) * (np.deg2rad(0.00005)**2 * dt)
        process_noise[12:15, 12:15] = np.eye(3) * (0.00008**2 * dt)
        covariance = transition @ state.covariance @ transition.T + process_noise
        state.covariance = (covariance + covariance.T) * 0.5

    def _update(
        self,
        residual: np.ndarray,
        measurement_matrix: np.ndarray,
        noise: np.ndarray,
        apply_gate: bool = True,
    ) -> bool:
        """Выполняет общий шаг коррекции EKF и возвращает, было ли оно принято.

        Нормированная квадратичная невязка отбраковывает неправдоподобные измерения.
        Ковариация обновляется по форме Джозефа, которая лучше сохраняет симметрию и
        положительную определённость при последовательных коррекциях.
        """
        state = self.solution
        covariance = state.covariance
        innovation_covariance = measurement_matrix @ covariance @ measurement_matrix.T + noise
        normalized = float(residual.T @ np.linalg.solve(innovation_covariance, residual))
        gate = 9.0 if residual.size == 1 else 16.27
        if not np.isfinite(normalized) or (apply_gate and normalized > gate):
            return False
        gain = covariance @ measurement_matrix.T @ np.linalg.inv(innovation_covariance)
        correction = gain @ residual
        identity = np.eye(15)
        residual_matrix = identity - gain @ measurement_matrix
        state.covariance = (
            residual_matrix @ covariance @ residual_matrix.T
            + gain @ noise @ gain.T
        )
        state.covariance = (state.covariance + state.covariance.T) * 0.5

        state.position += correction[0:3]
        state.velocity += correction[3:6]
        state.attitude = normalize_quaternion(quaternion_multiply(
            quaternion_from_rotation_vector(-correction[6:9]),
            state.attitude,
        ))
        state.gyro_bias += correction[9:12]
        state.accelerometer_bias += correction[12:15]
        return True

    def update_position(self, measured_position: np.ndarray, sigma_m: np.ndarray) -> bool:
        """Корректирует три координаты с индивидуальными СКО в метрах."""
        matrix = np.zeros((3, 15))
        matrix[0:3, 0:3] = np.eye(3)
        return self._update(
            measured_position - self.solution.position,
            matrix,
            np.diag(sigma_m**2),
        )

    def update_horizontal_position(self, measured_position: np.ndarray, sigma_m: float) -> bool:
        """Корректирует только X/Y по ориентиру, оставляя высоту независимой."""
        matrix = np.zeros((2, 15))
        matrix[0:2, 0:2] = np.eye(2)
        return self._update(
            measured_position - self.solution.position[:2],
            matrix,
            np.eye(2) * sigma_m**2,
        )

    def _imu_dv_at(self, sample_time_s: float) -> np.ndarray | None:
        """Возвращает накопленное по IMU приращение скорости в момент ``sample_time_s``."""
        if not self._imu_dv_history:
            return None
        if sample_time_s <= self._imu_dv_history[0][0]:
            return self._imu_dv_history[0][1]
        if sample_time_s >= self._imu_dv_history[-1][0]:
            return self._imu_dv_history[-1][1]
        prev_t, prev_dv = self._imu_dv_history[0]
        for cur_t, cur_dv in self._imu_dv_history:
            if cur_t >= sample_time_s:
                span = cur_t - prev_t
                if span <= 1e-12:
                    return cur_dv
                alpha = (sample_time_s - prev_t) / span
                return prev_dv + alpha * (cur_dv - prev_dv)
            prev_t, prev_dv = cur_t, cur_dv
        return self._imu_dv_history[-1][1]

    def update_velocity(
        self,
        measured_velocity: np.ndarray,
        sigma_m_s: np.ndarray,
        sample_time_s: float | None = None,
        apply_gate: bool = False,
    ) -> bool:
        """Принимает трёхкомпонентную скорость радара или VIO с компенсацией задержки."""
        compensated_velocity = measured_velocity
        if sample_time_s is not None and sample_time_s < self._time_s - 1e-6:
            dv_sample = self._imu_dv_at(sample_time_s)
            if dv_sample is not None:
                delta_v_delay = self._imu_dv_cumulative - dv_sample
                compensated_velocity = measured_velocity + delta_v_delay
        matrix = np.zeros((3, 15))
        matrix[0:3, 3:6] = np.eye(3)
        return self._update(
            compensated_velocity - self.solution.velocity,
            matrix,
            np.diag(sigma_m_s**2),
            apply_gate=apply_gate,
        )

    def update_horizon(self, measured_up_body: np.ndarray, sigma_deg: float) -> bool:
        """Корректирует крен и тангаж по направлению местной вертикали, не меняя курс напрямую."""
        matrix = np.zeros((3, 15))
        rotation = rotation_matrix_from_quaternion(self.solution.attitude)
        up_enu = np.array([0.0, 0.0, 1.0])
        predicted_up_body = rotation.T @ up_enu
        matrix[:, 6:9] = -rotation.T @ skew(up_enu)
        return self._update(
            measured_up_body - predicted_up_body,
            matrix,
            np.eye(3) * np.deg2rad(sigma_deg) ** 2,
        )

    def update_lateral_position(
        self,
        axis_enu: np.ndarray,
        reference_xy: np.ndarray,
        measured_offset_m: float,
        sigma_m: float,
    ) -> bool:
        """Корректирует только проекцию позиции на известную горизонтальную ось."""
        matrix = np.zeros((1, 15))
        matrix[0, 0:2] = axis_enu
        predicted_offset = float(axis_enu @ (self.solution.position[:2] - reference_xy))
        return self._update(
            np.array([measured_offset_m - predicted_offset]),
            matrix,
            np.array([[sigma_m**2]]),
        )

    def update_landmark_relative(
        self,
        measured_relative_body: np.ndarray,
        landmark_position_enu: np.ndarray,
        camera_offset_body: np.ndarray,
        covariance: np.ndarray,
    ) -> bool:
        """Принимает относительное положение известного ориентира в осях корпуса."""
        rotation = rotation_matrix_from_quaternion(self.solution.attitude)
        relative_enu = landmark_position_enu - self.solution.position
        predicted_relative = rotation.T @ relative_enu - camera_offset_body
        matrix = np.zeros((3, 15))
        matrix[:, 0:3] = -rotation.T
        matrix[:, 6:9] = -rotation.T @ skew(relative_enu)
        return self._update(
            measured_relative_body - predicted_relative,
            matrix,
            covariance,
        )

    def update_altitude(self, measured_altitude: float, sigma_m: float) -> bool:
        """Корректирует абсолютную высоту Z скалярным барометрическим измерением."""
        matrix = np.zeros((1, 15))
        matrix[0, 2] = 1.0
        return self._update(
            np.array([measured_altitude - self.solution.position[2]]),
            matrix,
            np.array([[sigma_m**2]]),
        )

    def update_heading(
        self,
        measured_heading_deg: float,
        sigma_deg: float,
        apply_gate: bool = True,
    ) -> bool:
        """Корректирует курс с учётом кратчайшей угловой невязки через ±180°."""
        matrix = np.zeros((1, 15))
        matrix[0, 8] = 1.0
        residual_deg = (measured_heading_deg - self.solution.heading_deg + 180.0) % 360.0 - 180.0
        return self._update(
            np.array([np.deg2rad(residual_deg)]),
            matrix,
            np.array([[np.deg2rad(sigma_deg)**2]]),
            apply_gate=apply_gate,
        )
