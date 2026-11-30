"""Конфигурация каналов навигации для одиночного расчёта и серии прогонов.

Класс из этого файла задаёт, какие измерения разрешено использовать фильтру EKF15.
IMU намеренно не входит в список переключателей: без гироскопа и акселерометра
бесплатформенная инерциальная система не может работать. Объект неизменяем, поэтому
одна и та же конфигурация безопасно используется при полном предрасчёте записи.
"""

from dataclasses import dataclass
from typing import Any


@dataclass(frozen=True)
class SimulationFeatures:
    """Набор независимых переключателей необязательных навигационных датчиков.

    BMP390 отвечает за барометрическую высоту, IST8310 — за магнитный курс,
    IWR6843AOP — за доплеровскую скорость. VIO, радиовысотомер и привязка по
    ориентирам по умолчанию отключены и могут включаться для сравнительных прогонов.
    """

    barometer: bool = True
    magnetometer: bool = True
    doppler_radar: bool = True
    vio: bool = False
    radar_altimeter: bool = False
    landmark_correction: bool = False

    @classmethod
    def from_dict(cls, data: dict[str, Any]) -> "SimulationFeatures":
        """Создаёт конфигурацию из JSON, подставляя значения по умолчанию.

        Отсутствующее поле не отключает датчик: берётся значение соответствующего
        атрибута класса. Приведение к ``bool`` делает вход API однозначным.
        """
        return cls(**{field: bool(data.get(field, getattr(cls, field))) for field in cls.__dataclass_fields__})

    def as_dict(self) -> dict[str, bool]:
        """Возвращает все переключатели для телеметрии, отчёта и сохранения результата."""
        return {field: getattr(self, field) for field in self.__dataclass_fields__}
