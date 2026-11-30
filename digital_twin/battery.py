"""Энергетическая и тепловая модель аккумулятора квадрокоптера 4S LiPo.

Модель получает уже рассчитанную скорость и ветер, определяет аэродинамическую
составляющую мощности, работу при наборе или снижении и затраты на манёвры. Затем
по нагрузке вычисляются ток, просадка напряжения на внутреннем сопротивлении,
нагрев, расход энергии и ёмкости. Отдельные пороги формируют предупреждение,
резерв и команду на критическую посадку. Здесь нет управления маршрутом: решение
об аварийной посадке принимает ``FlightSimulation``.
"""

from __future__ import annotations

import math

import numpy as np


class BatteryModel:
    """Состояние и динамика батареи 5000 мА·ч с полезной энергией 77 Вт·ч."""

    def __init__(self, initial_soc_pct: float = 100.0, reserve_pct: float = 20.0, critical_soc_pct: float = 8.0):
        """Задаёт начальный заряд и пороги безопасности в процентах.

        Также инициализируются постоянные параметры массы, силового контура,
        авионики, внутреннего сопротивления и начальной температуры ячеек.
        """
        self.capacity_mah = 5000.0
        self.nominal_voltage_v = 15.4
        self.energy_wh_total = 77.0
        self.energy_j_total = self.energy_wh_total * 3600.0
        self.initial_soc_pct = float(initial_soc_pct)
        self.energy_j_remaining = self.energy_j_total * self.initial_soc_pct / 100.0
        self.reserve_pct = float(reserve_pct)
        self.critical_soc_pct = float(critical_soc_pct)
        self.used_mah = 0.0
        self.energy_used_j = 0.0
        self.total_mass_kg = 0.958
        self.gravity = 9.80665
        self.hover_power_w = 105.0
        self.avionics_power_w = 14.0
        self.internal_resistance_ohm = 0.045
        self.temp_c = 22.0
        self.power_w = self.hover_power_w + self.avionics_power_w
        self.voltage_v = 16.65 * self.initial_soc_pct / 100.0 + 13.8 * (1.0 - self.initial_soc_pct / 100.0)
        self.current_a = self.power_w / max(self.voltage_v, 1.0)
        self.avg_power_w = self.power_w
        self.prev_velocity = np.zeros(3)
        self.status = "normal"

    @staticmethod
    def _ocv_from_soc(soc: float) -> float:
        """Аппроксимирует напряжение разомкнутой цепи батареи по заряду 0…1.

        Нелинейная кривая сохраняет более высокое напряжение у полностью заряженной
        батареи и ускоренное снижение в конце разряда. Вход ограничивается диапазоном.
        """
        s = max(0.0, min(1.0, soc))
        return 13.2 + 2.25 * s ** 0.35 + 0.75 * s + 0.60 * s ** 4

    @property
    def soc_pct(self) -> float:
        """Возвращает текущий заряд в процентах от полной энергии батареи."""
        return 100.0 * self.energy_j_remaining / self.energy_j_total

    def update(self, ground_velocity: np.ndarray, wind_velocity: np.ndarray, dt: float, ambient_temp_c: float) -> None:
        """Продвигает энергетическую и тепловую модель на один шаг ``dt``.

        Путевая скорость переводится в воздушную вычитанием ветра. Положительная
        вертикальная скорость требует мощности подъёма, при снижении разрешена лишь
        ограниченная рекуперация. Далее рассчитываются потери Джоуля, фактический
        расход с учётом остатка, сглаженная средняя мощность и тепловая инерция.
        """
        airspeed_vec = ground_velocity - wind_velocity
        airspeed = float(np.linalg.norm(airspeed_vec))
        vz = float(ground_velocity[2])
        accel = float(np.linalg.norm((ground_velocity - self.prev_velocity) / max(dt, 1e-4)))
        self.prev_velocity = ground_velocity.copy()

        drag_power = 0.026 * airspeed ** 3 + 0.38 * airspeed
        if vz >= 0.0:
            climb_power = self.total_mass_kg * self.gravity * vz / 0.58
        else:
            climb_power = max(-0.28 * self.hover_power_w, 0.32 * self.total_mass_kg * self.gravity * vz)
        maneuver_power = min(32.0, 0.75 * accel ** 2)
        rotor_power = max(0.58 * self.hover_power_w, self.hover_power_w + drag_power + climb_power + maneuver_power)
        self.power_w = rotor_power + self.avionics_power_w
        if self.energy_j_remaining <= 0.0:
            self.power_w = self.avionics_power_w

        temperature_factor = max(0.72, min(1.0, 1.0 - max(0.0, 12.0 - self.temp_c) * 0.009))
        effective_resistance = self.internal_resistance_ohm * (1.0 + max(0.0, 10.0 - self.temp_c) * 0.018)
        soc = self.energy_j_remaining / self.energy_j_total
        v_ocv = self._ocv_from_soc(soc) * (0.97 + 0.03 * temperature_factor)
        disc = max(0.0, v_ocv * v_ocv - 4.0 * effective_resistance * self.power_w)
        self.current_a = (v_ocv - math.sqrt(disc)) / (2.0 * effective_resistance)
        self.voltage_v = max(11.8, v_ocv - self.current_a * effective_resistance)

        joule_loss_w = self.current_a ** 2 * effective_resistance
        consumed_j = max(0.0, (self.power_w + joule_loss_w) * dt)
        actual_consumed_j = min(self.energy_j_remaining, consumed_j)
        self.energy_j_remaining -= actual_consumed_j
        self.energy_used_j += actual_consumed_j
        self.used_mah += self.current_a * dt / 3.6

        alpha = min(1.0, dt / 5.0)
        self.avg_power_w += alpha * (self.power_w - self.avg_power_w)
        target_temp = ambient_temp_c + 4.5 + 1.8 * joule_loss_w
        self.temp_c += (target_temp - self.temp_c) * (dt / 65.0)
        soc_pct = self.soc_pct
        if self.energy_j_remaining <= 0.0:
            self.status = "depleted"
        elif soc_pct <= self.critical_soc_pct:
            self.status = "critical"
        elif soc_pct <= self.reserve_pct:
            self.status = "reserve"
        elif soc_pct <= self.reserve_pct + 10.0:
            self.status = "warning"
        else:
            self.status = "normal"

    def as_dict(self) -> dict[str, float | str]:
        """Формирует полный сериализуемый снимок АКБ для GUI и ``summary.json``.

        Прогнозы времени используют сглаженную среднюю мощность: один относится к
        полному остатку, второй — только к энергии выше критического порога.
        """
        rem_min = self.energy_j_remaining / max(self.avg_power_w, 1.0) / 60.0
        reserve_j = self.energy_j_total * self.critical_soc_pct / 100.0
        usable_min = max(0.0, self.energy_j_remaining - reserve_j) / max(self.avg_power_w, 1.0) / 60.0
        return {
            "soc_pct": round(self.soc_pct, 2),
            "initial_soc_pct": round(self.initial_soc_pct, 1),
            "voltage_v": round(self.voltage_v, 2),
            "current_a": round(self.current_a, 2),
            "power_w": round(self.power_w, 1),
            "used_mah": round(self.used_mah, 1),
            "capacity_mah": self.capacity_mah,
            "temp_c": round(self.temp_c, 1),
            "remaining_min": round(rem_min, 1),
            "usable_min": round(usable_min, 1),
            "energy_remaining_wh": round(self.energy_j_remaining / 3600.0, 2),
            "energy_used_wh": round(self.energy_used_j / 3600.0, 2),
            "reserve_pct": self.reserve_pct,
            "critical_soc_pct": self.critical_soc_pct,
            "status": self.status,
        }
