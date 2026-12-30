"""The Route Follow policy flying a route on real PX4 in Gazebo, over PX4's Offboard link.

Until 2026-12-25 the route policy had only flown in the mock, and Gazebo only knew the tuned PX4
Mission it is meant to beat. This is a test link, not the product: Structure Hold's policy is
compiled into a PX4 module, and a route policy that earns it would be too. Here a script does the
module's job from outside, so a new route can be flown by both before anything is built.

Runs inside the SITL image next to PX4, Gazebo and the estimate bridge, in place of
``mission_flight.py`` (``run_mission.py --policy ...`` starts it):

    python3 /repo/sim2real/route_follow/policy_flight.py --mission /out/mission.json \\
        --policy /out/policy.npz --out /out/summary.json

What it does, 83 times a second as in training: read PX4's own estimate (position, velocity,
attitude, body rates), work out where the target is on the route by now, run the network, send
body rates and thrust to PX4's stock rate controller (``SET_ATTITUDE_TARGET``). The rest is the
Mission flight's: take off from the floor to the first waypoint's height, settle, fly, hold on
the last waypoint for ``end_hold_s``, land.

- **The estimate is EKF2's**, on the same corrupted VIO the Mission flight has. The VIO's own
  messages reach this link too; when they stop for ``STALE_AFTER_S`` the policy is told so, as the
  module tells its own.
- **A position that leaps or freezes** is not believed (``envs/estimate/guard.py``), if the policy's
  settings switch the guard on: the camera's own messages and the accelerometer tell.
- **The rangefinders** are computed here, on Gazebo's true pose against the route's exact walls
  with the mock's noise (``observe.Beams``): the walls are drawn, not solid, so Gazebo has nothing
  for a sensor to hit. ``--no-ranges`` flies on the estimate alone.
- **Hover's throttle** is measured in the settle before the route, as the module reads PX4's.
- **Heights** are above the take-off floor as EKF2 sees it, exactly as a Mission's are.

What the link adds over a module is a few milliseconds of MAVLink each way; ``link`` in the
summary says how evenly the ticks came.
"""

from __future__ import annotations

import argparse
import json
import math
import os
import sys
import threading
import time
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[2]))
sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "px4"))

from gz.msgs10.pose_v_pb2 import Pose_V  # noqa: E402
from gz.transport13 import Node  # noqa: E402
from pymavlink.dialects.v20 import common as mavlink  # noqa: E402
from sitl_test import MAVLINK_URL, RtfSampler, Vehicle, mode_name  # noqa: E402

from envs.estimate import GuardConfig, PositionGuard  # noqa: E402
from envs.frames import (  # noqa: E402
    flu_to_frd,
    frd_to_flu,
    ned_frd_quat_to_enu_flu,
    ned_to_enu,
    quat_to_matrix,
)
from sim2real.route_follow import observe  # noqa: E402

MAIN_OFFBOARD = 6  # px4_custom_mode.h
STALE_AFTER_S = 0.1  # the module's SH_FIX_GAP
GRAVITY = np.array([0.0, 0.0, 9.80665])
PRESTREAM_S = 1.0  # PX4 takes Offboard only once setpoints already arrive
OFFBOARD_WAIT_S = 5.0
# How often PX4 sends what the policy reads (Hz), faster than the policy asks.
STREAMS = {mavlink.MAVLINK_MSG_ID_ATTITUDE_QUATERNION: 200.0,
           mavlink.MAVLINK_MSG_ID_LOCAL_POSITION_NED: 100.0,
           mavlink.MAVLINK_MSG_ID_ATTITUDE_TARGET: 50.0,
           mavlink.MAVLINK_MSG_ID_HIGHRES_IMU: 100.0,
           mavlink.MAVLINK_MSG_ID_HEARTBEAT: 20.0}


def parse_args(argv: list[str] | None = None) -> argparse.Namespace:
    p = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    p.add_argument("--mission", type=Path, required=True)
    p.add_argument("--policy", type=Path, required=True, help="the file observe.pack wrote")
    p.add_argument("--out", type=Path, required=True)
    p.add_argument("--no-ranges", action="store_true", help="fly without the rangefinders")
    p.add_argument("--seed", type=int, default=0, help="of the rangefinders' noise")
    p.add_argument("--model", default="x500_0")
    p.add_argument("--settle-s", type=float, default=3.0)
    p.add_argument("--ready-timeout-s", type=float, default=300.0)
    return p.parse_args(argv)


class RouteVehicle(Vehicle):
    """The flight script's vehicle with everything the policy reads."""

    def __init__(self, url: str) -> None:
        super().__init__(url, joystick=True)
        self.down0 = math.nan  # EKF2's height on the floor before the take-off
        self.pos = np.full(3, math.nan)
        self.vel = np.full(3, math.nan)
        self.quat = np.array([1.0, 0.0, 0.0, 0.0])
        self.ang_vel = np.zeros(3)
        self.thrust_cmd: list[float] = []  # PX4's own thrust setpoint
        self.last_vio = math.nan
        self.vio = np.zeros(3)  # the position it sent, as it came
        self.last_pos = math.nan  # when EKF2 last gave a position
        self.speed_gain = np.zeros(3)  # by the accelerometer since it was last taken, world
        self.acc = np.full(3, math.nan)  # body FLU, m/s^2, less EKF2's bias
        self.push: observe.PushFilter | None = None
        self.imu_s = math.nan

    def _handle(self, msg) -> None:
        super()._handle(msg)
        kind = msg.get_type()
        if kind == "LOCAL_POSITION_NED":
            self.pos = ned_to_enu(np.array([msg.x, msg.y, msg.z - self.down0]))
            self.vel = ned_to_enu(np.array([msg.vx, msg.vy, msg.vz]))
            self.last_pos = time.monotonic()
        elif kind == "ATTITUDE_QUATERNION":
            self.quat = ned_frd_quat_to_enu_flu(np.array([msg.q1, msg.q2, msg.q3, msg.q4]))
            self.ang_vel = frd_to_flu(np.array([msg.rollspeed, msg.pitchspeed, msg.yawspeed]))
        elif kind == "HIGHRES_IMU":
            self.acc = frd_to_flu(np.array([msg.xacc, msg.yacc, msg.zacc]))
            dt, self.imu_s = msg.time_usec * 1e-6 - self.imu_s, msg.time_usec * 1e-6
            if 0 < dt < 0.5:
                self.speed_gain += (quat_to_matrix(self.quat) @ self.acc - GRAVITY) * dt
                if self.push is not None:
                    self.push.update(self.acc, self.quat, dt)
        elif kind == "ATTITUDE_TARGET":
            self.thrust_cmd.append(float(msg.thrust))
        elif kind == "ODOMETRY" and msg.estimator_type == mavlink.MAV_ESTIMATOR_TYPE_VIO:
            self.last_vio = time.monotonic()  # the bridge's, forwarded by PX4
            self.vio = np.array([msg.x, msg.y, msg.z])

    def fix_gap(self) -> float:
        """Seconds since the VIO last sent a position."""
        return time.monotonic() - self.last_vio

    def read_until(self, when: float) -> None:
        """Take in everything PX4 has sent, then keep reading until ``when``. (``pump`` stops at
        its time even with messages waiting, so a loop that ran late would fly on old ones.)"""
        self._send_heartbeat()
        self._send_joystick()
        while True:
            msg = self.m.recv_match(blocking=False)
            if msg is None:
                left = when - time.monotonic()
                if left <= 0:
                    return
                msg = self.m.recv_match(blocking=True, timeout=left)
            if msg is not None:
                self._handle(msg)

    def send_rates(self, rates_flu: np.ndarray, thrust: float) -> None:
        r = flu_to_frd(rates_flu)
        self.m.mav.set_attitude_target_send(
            int(self.tel.boot_s * 1000) & 0xFFFFFFFF, self.m.target_system,
            self.m.target_component, mavlink.ATTITUDE_TARGET_TYPEMASK_ATTITUDE_IGNORE,
            [1.0, 0.0, 0.0, 0.0], float(r[0]), float(r[1]), float(r[2]), thrust)


class Truth:
    """Gazebo's true pose of the drone, for the rangefinders only."""

    def __init__(self, model: str) -> None:
        self.model, self.lock = model, threading.Lock()
        self.pose: tuple[np.ndarray, np.ndarray] | None = None
        self.node = Node()
        topic = f"/world/{os.environ['PX4_GZ_WORLD']}/pose/info"
        if not self.node.subscribe(Pose_V, topic, self._on_pose):
            raise RuntimeError(f"could not subscribe to {topic}")

    def _on_pose(self, msg: Pose_V) -> None:
        for pose in msg.pose:
            if pose.name == self.model:
                p, q = pose.position, pose.orientation
                with self.lock:
                    self.pose = (np.array([p.x, p.y, p.z]), np.array([q.w, q.x, q.y, q.z]))
                return

    def get(self) -> tuple[np.ndarray, np.ndarray]:
        with self.lock:
            if self.pose is None:
                raise RuntimeError("no true pose from Gazebo yet")
            return self.pose


TRACE = ("boot_s", "route_s", "pace", "stale", "gap_s", "ekf_x", "ekf_y", "ekf_z", "ekf_vx",
         "ekf_vy", "ekf_vz", "x", "y", "z", "vx", "vy", "vz", "qw", "qx", "qy", "qz", "off_x",
         "off_y", "off_z", "rate_x", "rate_y", "rate_z", "front", "left", "right", "down", "up",
         "cmd_wx", "cmd_wy", "cmd_wz", "cmd_thrust")


class Flyer:
    """One tick after another: observation, network, command."""

    def __init__(self, v: RouteVehicle, truth: Truth, policy_file: Path, seed: int,
                 ranges: bool) -> None:
        self.v, self.truth = v, truth
        self.walls, net, self.meta = observe.unpack(policy_file)
        self.env = self.meta["env_cfg"]
        self.policy = observe.Policy(net, self.meta["history"])
        push = self.env.get("push") or {}  # a policy older than the input has no such entry
        if push.get("enabled"):
            v.push = observe.PushFilter(push["tau_s"])
        self.beams = observe.Beams(self.walls, self.env["ranges"], seed, present=ranges,
                                   events=self.meta.get("events"))
        centre = self.env.get("centre") or {}
        self.centre = (observe.CentreFilter(centre) if centre.get("enabled") and ranges
                       else None)
        guard = self.env.get("guard") or {}
        self.guard = (PositionGuard(GuardConfig.from_dict(guard), 1, self.env["dt"], np)
                      if guard.get("enabled") else None)
        self.alone_ticks = 0
        self.clock = observe.Clock(self.env.get("wait"))  # the target's
        self.range_period = 1.0 / self.env["ranges"]["rate_hz"]
        self.last_range = -math.inf
        self.ranges = (np.zeros(observe.NUM_RANGES), np.zeros(observe.NUM_RANGES, dtype=bool))
        self.action = np.zeros(4)
        self.hover_cmd = math.nan
        self.ticks: list[float] = []
        self.worst_error = 0.0
        self.stale_ticks = 0
        self.trace: list[np.ndarray] = []  # what it flew on, tick by tick (TRACE)

    def tick(self, t: float) -> float:
        """One command ``t`` seconds after the route started; returns the distance from the
        target (m) as the policy sees it."""
        now = time.monotonic()
        dt = min(now - self.ticks[-1], 0.1) if self.ticks else self.env["dt"]
        self.ticks.append(now)
        gap = self.v.fix_gap()
        stale = gap > STALE_AFTER_S
        self.stale_ticks += stale
        pos, vel = self.v.pos, self.v.vel
        if self.guard is not None:
            p, u, alone, since = self.guard.step(
                pos[None], vel[None], self.v.vio[None], np.array([stale]),
                self.v.speed_gain[None], dt, np.array([now - self.v.last_pos > STALE_AFTER_S]))
            self.v.speed_gain = np.zeros(3)
            pos, vel = p[0], u[0]
            if alone[0]:
                stale, gap = True, max(gap, float(since[0]))
                self.alone_ticks += 1
        on_route = self.clock.step(t, bool(stale), gap)
        pace = self.clock.pace
        if now - self.last_range >= self.range_period - 1e-3:
            since = min(now - self.last_range, 3 * self.range_period)
            self.last_range = now
            self.ranges = self.beams.sample(*self.truth.get(), t)
            if self.centre is not None:
                s, speed = self.walls.target(on_route)
                self.centre.update(
                    since, float(speed) * pace * since, pos,
                    *self.walls.passage_at(pos + self.centre.offset, float(s)),
                    quat_to_matrix(self.v.quat), *self.ranges, bool(stale))
        if self.centre is not None:
            pos, vel = pos + self.centre.offset, vel + self.centre.rate
        obs = observe.observation(self.walls, self.env, on_route, pos, vel, self.v.quat,
                                  self.v.ang_vel, self.action, stale, gap, *self.ranges,
                                  push=None if self.v.push is None else self.v.push.world,
                                  pace=pace)
        self.action = self.policy(obs)
        self.v.send_rates(self.action[:3] * self.env["max_rate_rad_s"],
                          observe.thrust_command(float(self.action[3]), self.meta,
                                                 self.hover_cmd))
        error = float(np.linalg.norm(pos - self.walls.point_at(self.walls.target_s(on_route))))
        self.worst_error = max(self.worst_error, error)
        none = np.zeros(3)
        self.trace.append(np.concatenate([
            [self.v.boot_at(now), on_route, pace, stale, gap], self.v.pos, self.v.vel, pos, vel,
            self.v.quat, *((none, none) if self.centre is None
                           else (self.centre.offset, self.centre.rate)),
            np.where(self.ranges[1], self.ranges[0], math.nan), self.action]))
        return error


def fly(args: argparse.Namespace) -> dict:
    m = json.loads(args.mission.read_text())
    result: dict = {"px4_tag": os.environ.get("PX4_TAG", "unknown"), "passed": False,
                    "route": m.get("route"), "ranges": not args.no_ranges, "events": {}}
    ev = result["events"]
    v = RouteVehicle(MAVLINK_URL)
    truth = Truth(args.model)
    began = time.monotonic()
    v.m.wait_heartbeat(timeout=args.ready_timeout_s)
    for msg_id, hz in STREAMS.items():
        for left in (2, 1, 0):  # one lost packet here cost a whole flight (2026-12-28)
            try:
                v.command(mavlink.MAV_CMD_SET_MESSAGE_INTERVAL, msg_id, 1e6 / hz)
                break
            except TimeoutError:
                if not left:
                    raise
    v.wait_for(lambda: not math.isnan(v.tel.down), 60, "local position")
    v.set_param("MIS_TAKEOFF_ALT", m["takeoff_alt_m"])
    v.wait_for(lambda: v.command(mavlink.MAV_CMD_COMPONENT_ARM_DISARM, 1)
               == mavlink.MAV_RESULT_ACCEPTED, args.ready_timeout_s,
               "arming (vehicle never became armable)")
    result["ready_s"] = round(time.monotonic() - began, 1)
    v.down0 = v.tel.down
    nan = float("nan")
    if v.command(mavlink.MAV_CMD_NAV_TAKEOFF, nan, 0, 0, nan, nan, nan, nan) \
            != mavlink.MAV_RESULT_ACCEPTED:
        raise RuntimeError("take-off rejected")
    v.wait_for(lambda: v.down0 - v.tel.down >= m["takeoff_alt_m"] - 0.2, 60, "take-off height")
    v.pump(args.settle_s)
    hover = v.thrust_cmd[-int(50 * args.settle_s / 2):]
    flyer = Flyer(v, truth, args.policy, args.seed, ranges=not args.no_ranges)
    flyer.hover_cmd = result["hover_cmd"] = float(np.mean(hover))
    if not 0.2 < flyer.hover_cmd < 0.95:
        raise RuntimeError(f"hover throttle reads {flyer.hover_cmd:.2f}")

    dt = float(flyer.env["dt"])
    due = time.monotonic()

    def wait_tick() -> None:
        nonlocal due
        due = max(due + dt, time.monotonic() - 3 * dt)  # after a stall, no burst of ticks
        v.read_until(due)

    # The target rests on the first waypoint until PX4 says it is in Offboard. The commands
    # sent before that change nothing, but PX4 wants to see them first.
    asked = False
    t_pre = time.monotonic()
    while v.tel.main_mode != MAIN_OFFBOARD:
        flyer.tick(0.0)
        wait_tick()
        waited = time.monotonic() - t_pre
        if waited >= PRESTREAM_S and not asked:
            asked = True
            v.m.mav.command_long_send(
                v.m.target_system, v.m.target_component, mavlink.MAV_CMD_DO_SET_MODE, 0,
                mavlink.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED, MAIN_OFFBOARD, 0, 0, 0, 0, 0)
        if waited > PRESTREAM_S + OFFBOARD_WAIT_S:
            raise RuntimeError("PX4 did not take Offboard")

    boot0 = v.boot_at(time.monotonic())
    ev["route_start_boot_s"] = round(boot0, 3)
    end = m["planned_s"] + m["end_hold_s"]
    stopped = None
    first_tick = len(flyer.ticks)
    while stopped is None:
        t = v.boot_at(time.monotonic()) - boot0  # on PX4's clock: Gazebo's, not ours
        if flyer.clock.t >= end:
            break
        error = flyer.tick(max(t, 0.0))
        if error > flyer.env["max_track_error_m"]:
            stopped = "lost: too far from the target on its own estimate"
        elif v.tel.main_mode != MAIN_OFFBOARD:
            stopped = f"PX4 left Offboard for {mode_name(v)}"
        wait_tick()
    ev["route_end_boot_s"] = round(v.boot_at(time.monotonic()), 3)
    result["mission_finished"] = stopped is None
    result["stopped_by"] = stopped
    gaps = np.diff(flyer.ticks[first_tick:])
    result["link"] = {"ticks": len(gaps) + 1, "rate_hz": round(float(1 / np.mean(gaps)), 1),
                      "worst_gap_ms": round(float(gaps.max() * 1e3), 1),
                      "late_ticks": int(np.sum(gaps > 2 * dt)),
                      "stale_ticks": flyer.stale_ticks, "alone_ticks": flyer.alone_ticks}
    np.savez_compressed(args.out.with_name("policy_trace.npz"), names=np.array(TRACE),
                        trace=np.array(flyer.trace, dtype=np.float32))
    result["waited_s"] = round(flyer.clock.now - flyer.clock.t, 2)
    result["worst_error_on_estimate_m"] = round(flyer.worst_error, 3)
    v.command(mavlink.MAV_CMD_NAV_LAND, 0, 0, 0, nan, nan, nan, nan)
    result["land_s"] = round(v.wait_for(lambda: v.tel.landed, 120, "touchdown"), 1)
    v.wait_for(lambda: not v.tel.armed, 30, "auto-disarm")
    result["passed"] = bool(result["mission_finished"])
    return result


def main(argv: list[str] | None = None) -> int:
    args = parse_args(argv)
    rtf = RtfSampler()
    try:
        with rtf:
            summary = fly(args)
    except Exception as exc:  # report every failure in the summary, then fail the run
        summary = {"passed": False, "error": f"{type(exc).__name__}: {exc}"}
    if rtf.summary() is not None:
        summary["real_time_factor"] = rtf.summary()
    args.out.parent.mkdir(parents=True, exist_ok=True)
    args.out.write_text(json.dumps(summary, indent=2) + "\n")
    print(json.dumps(summary, indent=2), flush=True)
    return 0 if summary["passed"] else 1


if __name__ == "__main__":
    # os._exit: the Gazebo transport's threads otherwise keep the interpreter alive.
    os._exit(main())
