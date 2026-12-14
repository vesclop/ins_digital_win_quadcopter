"""Постоянное хранение полных записей расчёта для воспроизведения без физики."""

from __future__ import annotations

import gzip
import hashlib
import json
import math
import os
import shutil
import uuid
from datetime import datetime, timezone
from pathlib import Path
from typing import Any

from configuration import SimulationFeatures
from mission import Mission


RECORDING_FORMAT_VERSION = 1
SIMULATION_MODEL_VERSION = "2026.12-nav-accuracy-safe-landing-v5"


def _json_safe(value: Any) -> Any:
    """Преобразует NumPy-скаляры и отсутствующие измерения NaN в допустимый JSON."""
    if isinstance(value, dict):
        return {key: _json_safe(item) for key, item in value.items()}
    if isinstance(value, (list, tuple)):
        return [_json_safe(item) for item in value]
    if hasattr(value, "item") and callable(value.item):
        value = value.item()
    if isinstance(value, float) and not math.isfinite(value):
        return None
    return value


def recording_key(config: dict[str, Any], seed: int, features: SimulationFeatures) -> str:
    """Связывает запись с точными исходными данными и версией математической модели."""
    normalized = Mission(config).to_dict()
    payload = {
        "model": SIMULATION_MODEL_VERSION,
        "mission": normalized,
        "seed": int(seed),
        "features": features.as_dict(),
    }
    raw = json.dumps(payload, ensure_ascii=False, sort_keys=True, separators=(",", ":"))
    return hashlib.sha256(raw.encode("utf-8")).hexdigest()


class Recording:
    """Данные готового прогона, достаточные для отчёта, 3D, перемотки и журнала."""

    def __init__(
        self,
        *,
        run_id: str,
        created_at: str,
        mission: Mission,
        seed: int,
        features: SimulationFeatures,
        frames: list[dict[str, Any]],
        logs: list[dict[str, Any]],
        event_history: list[dict[str, Any]],
        scene: dict[str, Any],
        statistics: dict[str, Any],
        calculation_time_s: float,
        frame_period_s: float = 0.05,
        dt: float = 0.005,
        key: str = "",
    ) -> None:
        self.run_id = run_id
        self.created_at = created_at
        self.mission = mission
        self.seed = int(seed)
        self.features = features
        self.frames = frames
        self.logs = logs
        self.event_history = event_history
        self.scene = scene
        self.statistics = statistics
        self.calculation_time_s = float(calculation_time_s)
        self.frame_period_s = float(frame_period_s)
        self.dt = float(dt)
        self.key = key or recording_key(mission.to_dict(), self.seed, features)

    @classmethod
    def from_simulation(
        cls,
        sim: Any,
        scene: dict[str, Any],
        statistics: dict[str, Any],
        calculation_time_s: float,
        frame_period_s: float,
        frames: list[dict[str, Any]],
    ) -> "Recording":
        now = datetime.now(timezone.utc)
        run_id = now.strftime("%Y%m%d_%H%M%S_") + uuid.uuid4().hex[:8]
        return cls(
            run_id=run_id,
            created_at=now.isoformat(),
            mission=sim.mission,
            seed=sim.seed if hasattr(sim, "seed") else 0,
            features=sim.features,
            frames=frames,
            logs=sim.logs,
            event_history=sim.event_history,
            scene=scene,
            statistics=statistics,
            calculation_time_s=calculation_time_s,
            frame_period_s=frame_period_s,
            dt=sim.dt,
        )

    def metadata(self) -> dict[str, Any]:
        """Возвращает небольшую карточку для списка без чтения тяжёлого архива."""
        return {
            "id": self.run_id,
            "created_at": self.created_at,
            "name": self.mission.config["name"],
            "seed": self.seed,
            "features": self.features.as_dict(),
            "key": self.key,
            "model_version": SIMULATION_MODEL_VERSION,
            "completed": bool(self.statistics["completed"]),
            "failed": bool(self.statistics.get("failed", False)),
            "completion_reason": self.statistics.get("completion_reason", ""),
            "flight_time_s": self.statistics["flight_time_s"],
            "calculation_time_s": self.calculation_time_s,
            "frames_count": len(self.frames),
        }

    def to_dict(self) -> dict[str, Any]:
        """Сериализует запись в версионированный JSON-объект."""
        return _json_safe({
            "format_version": RECORDING_FORMAT_VERSION,
            "model_version": SIMULATION_MODEL_VERSION,
            "metadata": self.metadata(),
            "mission": self.mission.to_dict(),
            "frames": self.frames,
            "logs": self.logs,
            "event_history": self.event_history,
            "scene": self.scene,
            "statistics": self.statistics,
            "frame_period_s": self.frame_period_s,
            "dt": self.dt,
        })

    @classmethod
    def from_dict(cls, data: dict[str, Any]) -> "Recording":
        """Восстанавливает сеанс и отклоняет архивы неподдерживаемой версии."""
        if data.get("format_version") != RECORDING_FORMAT_VERSION:
            raise ValueError("Неподдерживаемая версия сохранённого расчёта")
        if data.get("model_version") != SIMULATION_MODEL_VERSION:
            raise ValueError("Расчёт создан другой версией модели; выполните пересчёт")
        metadata = data["metadata"]
        mission = Mission(data["mission"])
        features = SimulationFeatures.from_dict(metadata["features"])
        frames = data["frames"]
        if not frames:
            raise ValueError("В сохранённом расчёте нет кадров")
        return cls(
            run_id=str(metadata["id"]),
            created_at=str(metadata["created_at"]),
            mission=mission,
            seed=int(metadata["seed"]),
            features=features,
            frames=frames,
            logs=data["logs"],
            event_history=data["event_history"],
            scene=data["scene"],
            statistics=data["statistics"],
            calculation_time_s=float(metadata["calculation_time_s"]),
            frame_period_s=float(data["frame_period_s"]),
            dt=float(data["dt"]),
            key=str(metadata["key"]),
        )


class RecordingStore:
    """Читает карточки прогонов и атомарно сохраняет полные gzip-архивы."""

    def __init__(self, directory: Path) -> None:
        self.directory = directory

    def list(self) -> list[dict[str, Any]]:
        """Возвращает только корректные и полностью сохранённые результаты."""
        if not self.directory.exists():
            return []
        records = []
        for metadata_path in self.directory.glob("*/metadata.json"):
            run_dir = metadata_path.parent
            if not (run_dir / "recording.json.gz").is_file():
                continue
            try:
                with metadata_path.open(encoding="utf-8") as file:
                    metadata = json.load(file)
                if metadata.get("model_version") == SIMULATION_MODEL_VERSION:
                    records.append(metadata)
            except (OSError, ValueError, TypeError):
                continue
        return sorted(records, key=lambda item: item["created_at"], reverse=True)

    def find_match(self, key: str) -> dict[str, Any] | None:
        """Находит последний прогон с идентичной миссией, seed, датчиками и моделью."""
        return next((item for item in self.list() if item.get("key") == key), None)

    def save(self, recording: Recording) -> dict[str, Any]:
        """Сохраняет сначала архив, затем карточку; неполный каталог не попадает в список."""
        run_dir = self.directory / recording.run_id
        run_dir.mkdir(parents=True, exist_ok=False)
        archive_path = run_dir / "recording.json.gz"
        temporary = archive_path.with_suffix(archive_path.suffix + ".tmp")
        try:
            with gzip.open(temporary, "wt", encoding="utf-8", compresslevel=5) as file:
                json.dump(recording.to_dict(), file, ensure_ascii=False, allow_nan=False, separators=(",", ":"))
            os.replace(temporary, archive_path)
            metadata = recording.metadata()
            metadata_path = run_dir / "metadata.json"
            metadata_tmp = metadata_path.with_suffix(".json.tmp")
            with metadata_tmp.open("w", encoding="utf-8") as file:
                json.dump(metadata, file, ensure_ascii=False, indent=2, allow_nan=False)
            os.replace(metadata_tmp, metadata_path)
            return metadata
        finally:
            if temporary.exists():
                temporary.unlink()

    def load(self, run_id: str) -> Recording:
        """Загружает разрешённый каталог и проверяет целостность основных полей."""
        if Path(run_id).name != run_id or not run_id or any(char not in "0123456789_abcdef" for char in run_id):
            raise ValueError("Некорректный идентификатор расчёта")
        path = self.directory / run_id / "recording.json.gz"
        if not path.is_file():
            raise ValueError("Сохранённый расчёт не найден")
        with gzip.open(path, "rt", encoding="utf-8") as file:
            return Recording.from_dict(json.load(file))

    def delete(self, run_id: str) -> None:
        """Безопасно удаляет каталог сохранённого расчёта после проверки идентификатора."""
        if Path(run_id).name != run_id or not run_id or any(char not in "0123456789_abcdef" for char in run_id):
            raise ValueError("Некорректный идентификатор расчёта")
        run_dir = self.directory / run_id
        if not run_dir.is_dir() or not (
            (run_dir / "recording.json.gz").is_file() or (run_dir / "metadata.json").is_file()
        ):
            raise ValueError("Сохранённый расчёт не найден")
        shutil.rmtree(run_dir)
