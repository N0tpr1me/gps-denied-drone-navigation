"""How hard a flight shook, from PX4's own numbers (docs/damaged-prop.md).

    python -m eval.vibration runs/<flight> [runs/<flight> ...]

Over the time the drone was in the air, one line per flight:

- ``shake_mps2``: how hard the frame shakes sideways, the amplitude of the raw accelerometer's
  x and y (``sensor_accel``; root two times their standard deviation).
- ``accel_mps2`` and ``gyro_radps``: the medians of PX4's own vibration levels
  (``vehicle_imu_status``, ``accel_vibration_metric`` and ``gyro_vibration_metric``). PX4 joins
  two or more samples before it takes them, and the simulated IMU gives one per 4 ms, so a shake
  of one turn per 8 ms mostly cancels in them there: compare ``shake_mps2`` instead.
- ``accel_clipped``: samples that hit the sensor's limit.
"""

from __future__ import annotations

import argparse
import json
from pathlib import Path

import numpy as np
from pyulog import ULog


def vibration(ulg: Path) -> dict[str, float]:
    log = ULog(str(ulg), ["vehicle_imu_status", "vehicle_land_detected", "sensor_accel"])
    topics = {d.name: d.data for d in log.data_list if d.multi_id == 0}
    imu, land = topics["vehicle_imu_status"], topics["vehicle_land_detected"]
    raw = topics["sensor_accel"]

    def in_air(topic: dict[str, np.ndarray]) -> np.ndarray:
        last = np.searchsorted(land["timestamp"], topic["timestamp"], side="right") - 1
        return (last >= 0) & (land["landed"][last.clip(min=0)] == 0)

    flying = in_air(imu)
    if not flying.any():
        raise ValueError(f"{ulg}: never in the air")
    clipped = sum(int(imu[f"accel_clipping[{k}]"][flying][-1])
                  - int(imu[f"accel_clipping[{k}]"][flying][0]) for k in range(3))
    shake = np.sqrt(np.var(raw["x"][in_air(raw)]) + np.var(raw["y"][in_air(raw)]))
    return {"shake_mps2": round(float(shake), 1),
            "accel_mps2": round(float(np.median(imu["accel_vibration_metric"][flying])), 2),
            "gyro_radps": round(float(np.median(imu["gyro_vibration_metric"][flying])), 4),
            "accel_clipped": clipped}


def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("runs", nargs="+", type=Path)
    for run in ap.parse_args(argv).runs:
        print(json.dumps({"run": run.name, **vibration(run / "flight.ulg")}))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
