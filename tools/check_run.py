#!/usr/bin/env python3
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "src/mobile_manipulator/scripts"))
from motion import AXES


def measure(path):
    data = np.genfromtxt(path, delimiter=",", names=True)
    if data.size < 50 or not all(np.isfinite(data[k]).all() for k in data.dtype.names):
        raise ValueError("Недостаточно корректных отсчётов")
    t = data["t"]
    dt = np.diff(t)
    if t[-1] < 12.9 or dt.min() <= 0 or dt.max() > 0.5:
        raise ValueError("Траектория прервана или потеряны отсчёты")
    dxy = np.hypot(np.diff(data["x"]), np.diff(data["y"]))
    angles = np.column_stack([data[k] for k in AXES])
    targets = np.column_stack([data["cmd_" + k] for k in AXES])
    moving = dxy > 0.025 * dt
    rotating = abs(np.diff(angles, axis=0)).max(axis=1) > 0.08 * dt
    overlap = dt[moving & rotating].sum()
    distance = dxy.sum()
    tilt = data["tilt_deg"].max()
    swing = np.ptp(angles, axis=0)
    error = np.sqrt(np.mean((angles - targets) ** 2))
    heading = np.ptp(np.unwrap(data["yaw"]))
    print(
        f"Путь {distance:.3f} м, диапазон курса {np.degrees(heading):.2f}°, "
        f"максимальный наклон {tilt:.2f}°"
    )
    print(f"Одновременное движение {overlap:.2f} с, СКО по осям {error:.4f} рад")
    print("Размах, рад", dict(zip(AXES, map(float, swing.round(3)))))
    if tilt > 10 or np.max(abs(data["z"])) > 0.04:
        raise ValueError("Потеря устойчивости базы")
    if distance < 0.5 or overlap < 4 or heading < 0.03:
        raise ValueError("Нет достаточного совместного движения с поворотом")
    if swing.min() < 0.3 or error > 0.18 or abs(angles[-1]).max() > 0.05:
        raise ValueError("Манипулятор не отработал траекторию")
    if dxy[t[1:] > 12.5].sum() > 0.04:
        raise ValueError("Платформа не остановилась")


if __name__ == "__main__":
    measure(sys.argv[1] if len(sys.argv) == 2 else "run/telemetry.csv")
