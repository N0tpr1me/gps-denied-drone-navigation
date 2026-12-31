"""Run a flight script in a simulation that is slower than the wall clock.

    python3 slow_clock.py 0.25 sitl_test.py --out /out/summary.json ...

The flight scripts time everything (the hold, the settling, how often they speak to PX4) on
``time.monotonic``, which is the simulator's clock as long as Gazebo keeps real time. A flight with
the camera tracker in the loop (docs/camera-live.md) runs at a fixed fraction of it, so here
``time.monotonic`` and ``time.sleep`` run at that fraction too, and the script flies the same
flight. Time limits on a socket stay in wall time: they are how long to wait before looking again.
"""

from __future__ import annotations

import runpy
import sys
import time


def slow_down(speed: float) -> None:
    if not 0.0 < speed <= 1.0:
        raise ValueError("speed must be in (0, 1]")
    wall, sleep = time.monotonic, time.sleep
    time.monotonic = lambda: wall() * speed
    time.sleep = lambda s: sleep(s / speed)


def main() -> None:
    speed, script, *rest = sys.argv[1:]
    slow_down(float(speed))
    sys.argv = [script, *rest]
    sys.path.insert(0, script.rsplit("/", 1)[0])
    runpy.run_path(script, run_name="__main__")


if __name__ == "__main__":
    main()
