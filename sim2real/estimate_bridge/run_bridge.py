"""The bridge process: runs inside the SITL image next to PX4 and Gazebo.

    PYTHONPATH=/repo python3 -m sim2real.estimate_bridge.run_bridge \
        --profile /out/estimate_config.yaml --trace /out/estimate_trace.csv

Subscribes to Gazebo's ``/world/<world>/pose/info`` (50 Hz, the stream PX4's own gz bridge
turns into ``vehicle_local_position_groundtruth``), takes the vehicle model's pose, runs
it through :class:`bridge.EstimateBridge` and sends each published sample to PX4 as a
MAVLink ODOMETRY message (local NED position and velocity, no attitude, no covariance,
estimator type VIO) on PX4's second onboard link (local port 14030), leaving 14540 to the
flight script. PX4's mavlink receiver turns ODOMETRY into ``vehicle_visual_odometry``,
which EKF2 fuses with ``ekf2_ev.params``.

Global origin: with no GPS, PX4 has no global position, and its Hold mode (where the
commander sits when nothing else is selected, and where it goes after an auto takeoff)
requires one, so arming is refused and takeoff would fail over. As a VIO companion does,
the bridge sends SET_GPS_GLOBAL_ORIGIN once, which only tells EKF2 which latitude and
longitude its local origin corresponds to; every position still comes from the vision
stream (``--no-origin`` skips it, to see the refusal). A flow flight sends it only once EKF2
says it has a position: told earlier, EKF2 v1.17 takes the drone to be at 0 N 0 E, 5000 km from
that origin, and the magnetic field there spoils its heading.

Timing: PX4 stamps each sample on arrival (no TIMESYNC reply is sent, so its timesync
offset stays zero and ``sync_stamp`` falls back to the receive time). The corruptor's
delay therefore reaches the EKF as real latency, compensated only by the constant
``EKF2_EV_DELAY``, as on a VIO without clock sync. Dropouts send nothing at all.

The trace CSV (``bridge.TRACE_COLUMNS``) records every corruptor step; ``verify_trace``
replays it on the host.

Engage: the bridge reads PX4's HEARTBEAT on its own link (asked for at 20 Hz with
SET_MESSAGE_INTERVAL, so an engage is seen within about 50 ms) and marks each sample with
whether Structure Hold (external mode 1 under the auto main mode, as sitl_test.py decodes
it) is flying. A profile with ``fault_anchor: engage`` keys its fault schedule to the first
such sample (``bridge.py``). The mode only counts once the vehicle is airborne
(``heartbeat.airborne_engage``): the flight sequence first tries an engage on the ground,
which the module refuses, and the mode shows for a moment then. PX4's Offboard mode counts
as an engage too: the stock-PX4 pass flight (``sim2real/px4/pass_flight.py``) starts its
scored pass at that switch.

GPS: a profile with a ``gps`` block (``gps.py``) also gets a HIL_GPS message per receiver
tick on the same link: the truth in the world's latitude and longitude with the profile's
noise and scripted faults, which PX4 takes as a ``sensor_gps`` instance (``MAV_USEHILGPS``
1, ``gps_on.params``) and EKF2 fuses beside the vision stream. Nothing is sent while the
receiver is scripted quiet.

Heading error: a profile with a ``vision_yaw`` block (``vision_yaw.py``) also fills
ODOMETRY's attitude with the vehicle's true attitude turned about the vertical by the scripted
error, which EKF2 then fuses as its heading (``vision_yaw.params``). Without it the attitude
stays NaN and EKF2's heading comes from the compass.

Doors: a profile with a ``doors`` block (``doors.py``) also steps PX4's barometer height, by
setting ``SENS_BARO_QNH`` on the same link at ``DOOR_RATE_HZ`` while a step is on its way.

Flow: a profile with a ``flow`` block (``flow.py``) has no camera tracking. No ODOMETRY is sent;
OPTICAL_FLOW_RAD and a downward DISTANCE_SENSOR go out instead. The corruptor still runs for the
fault clock, and its trace is what a VIO would have said.

Rangefinder: a profile with a ``rangefinder`` entry (``run_gazebo --rangefinder``) also
gets a forward DISTANCE_SENSOR (MAV_SENSOR_ROTATION_NONE, i.e. forward facing) on the same
link, computed from the same truth pose against the scenario's wall (``bridge.Rangefinder``),
the input the module's wall guard reads. PX4 stamps it on arrival. Nothing is sent while
the beam misses the wall or the reading is out of range, as a real sensor reports no fix.
"""

from __future__ import annotations

import argparse
import dataclasses
import math
import os
import signal
import subprocess
import sys
import threading
import time
from pathlib import Path

from gz.msgs10.imu_pb2 import IMU
from gz.msgs10.pose_v_pb2 import Pose_V
from gz.transport13 import Node
from pymavlink import mavutil
from pymavlink.dialects.v20 import common as mavlink

from envs.frames import enu_to_ned
from sim2real.estimate_bridge.bridge import TraceWriter, odometry_ned
from sim2real.estimate_bridge.camera import CameraClient
from sim2real.estimate_bridge.config import load_profile
from sim2real.estimate_bridge.doors import QNH_PARAM, qnh_hpa
from sim2real.estimate_bridge.gps import SATELLITES, WORLD_ORIGIN, enu_to_lat_lon_alt
from sim2real.estimate_bridge.heartbeat import (
    airborne_engage,
    offboard_engaged,
    structure_hold_engaged,
)

NAN = float("nan")
NAN21 = [NAN] * 21
VIO_COMPONENT_ID = 197  # MAV_COMP_ID_VISUAL_INERTIAL_ODOMETRY
HEARTBEAT_INTERVAL_US = 50_000
ESTIMATOR_STATUS_INTERVAL_US = 500_000
DOOR_RATE_HZ = 5.0
DOOR_RESOLUTION_M = 0.005  # a smaller change of the barometer's height is not sent


class Bridge:
    def __init__(self, args: argparse.Namespace):
        self.profile = load_profile(args.profile)
        self.bridge = self.profile.bridge()
        self.engaged = False
        self.first_z: float | None = None  # where the first truth sample put the vehicle
        self.model = args.model
        self.trace = TraceWriter(args.trace)
        self.lock = threading.Lock()
        self.sent = self.dropped = self.received = 0
        self.rangefinder = self.profile.rangefinder
        self.glass = (None if self.profile.glass is None or self.rangefinder is None
                      else self.profile.glass.face(self.profile.seed))
        self.doors = (None if self.profile.doors is None
                      else self.profile.doors.building(self.profile.seed))
        self.door_error_m = 0.0  # what PX4's barometer was last told to read too high
        self.last_door_t = -1e9
        self.vision_yaw = self.profile.vision_yaw
        self.quat_enu_flu = (1.0, 0.0, 0.0, 0.0)  # Gazebo's latest true attitude
        self.flow = (None if self.profile.flow is None
                     else self.profile.flow.unit(self.profile.seed))
        self.camera = (None if self.profile.camera is None
                       else CameraClient(self.profile.camera, args.trace.parent))
        self.ranges_sent = 0
        self.gps_sent = 0
        self.origin = (args.origin_lat, args.origin_lon, args.origin_alt)
        self.last_range_t = -1e9
        self.last_log = time.monotonic()
        self.mav = mavutil.mavlink_connection(args.mavlink, source_system=args.sysid,
                                              source_component=VIO_COMPONENT_ID)
        print(f"bridge: profile {self.profile.name} seed {self.profile.seed} "
              f"{self.bridge.output_rate_hz:.0f} Hz, faults keyed to the "
              f"{self.profile.fault_anchor}; waiting for PX4 on {args.mavlink}", flush=True)
        if self.rangefinder is not None:
            print(f"bridge: forward rangefinder at {self.rangefinder.rate_hz:.0f} Hz against "
                  f"the wall at {self.rangefinder.wall_point}, normal "
                  f"{self.rangefinder.normal_toward}", flush=True)
        if self.glass is not None:
            print(f"bridge: the rangefinder faces glass: {self.glass.extra_m:.2f} m too far "
                  f"{self.glass.frac:.0%} of the time, stretches of "
                  f"{self.glass.glass.dwell_s:.1f} s", flush=True)
        if self.doors is not None:
            d = self.doors.doors
            print(f"bridge: doors move the barometer height by {d.step_m[0]:g} to "
                  f"{d.step_m[1]:g} m every {d.every_s:g} s from {d.first_s:g} s after the "
                  f"anchor", flush=True)
        if self.vision_yaw is not None:
            v = self.vision_yaw
            print(f"bridge: vision yaw sent, heading off by {v.offset_deg:+.1f} deg, drifting "
                  f"{v.drift_rate_deg_s:+.2f} deg/s up to {v.drift_max_deg:.1f} deg from "
                  f"{v.drift_at_s:.1f} s after the anchor", flush=True)
        if self.flow is not None:
            print(f"bridge: no vision; flow sensor at {self.flow.cfg.rate_hz:.0f} Hz, scale "
                  f"{self.flow.scale:.3f}, at rest {self.flow.bias.round(4).tolist()} rad/s, "
                  f"{len(self.flow.blank)} blank stretches of floor", flush=True)
        if self.profile.gps is not None:
            print(f"bridge: GPS at {self.profile.gps.rate_hz:.0f} Hz, {self.profile.gps.fix}, "
                  f"{len(self.profile.gps_faults)} scripted faults", flush=True)
        if self.mav.wait_heartbeat(timeout=args.heartbeat_timeout_s) is None:
            # recv_match returns None on a timeout; going on would send the origin to
            # system 0 and the flight would die later with an arming timeout blamed on PX4.
            raise TimeoutError(f"no PX4 heartbeat on {args.mavlink} within "
                               f"{args.heartbeat_timeout_s:g} s")
        print(f"bridge: PX4 heartbeat from system {self.mav.target_system}", flush=True)
        # Heartbeats at 20 Hz on this link, so the engage is seen within about 50 ms.
        self.mav.mav.command_long_send(
            self.mav.target_system, self.mav.target_component,
            mavlink.MAV_CMD_SET_MESSAGE_INTERVAL, 0,
            mavlink.MAVLINK_MSG_ID_HEARTBEAT, HEARTBEAT_INTERVAL_US, 0, 0, 0, 0, 0)
        self.origin_due = not args.no_origin
        if self.flow is None:
            self.send_origin()
        else:
            self.mav.mav.command_long_send(
                self.mav.target_system, self.mav.target_component,
                mavlink.MAV_CMD_SET_MESSAGE_INTERVAL, 0,
                mavlink.MAVLINK_MSG_ID_ESTIMATOR_STATUS, ESTIMATOR_STATUS_INTERVAL_US,
                0, 0, 0, 0, 0)
        self.node = Node()
        topic = f"/world/{args.world}/pose/info"
        if not self.node.subscribe(Pose_V, topic, self.on_pose):
            raise RuntimeError(f"could not subscribe to {topic}")
        print(f"bridge: subscribed to {topic}, model {self.model}", flush=True)
        if self.camera is not None:
            self.start_camera(args.world)

    def start_camera(self, world: str) -> None:
        """Slow the world down to the camera server's speed, and listen to the drone's IMU."""
        speed = self.camera.link.sim_speed
        # As PX4's own px4-rc.gzsim does it for PX4_SIM_SPEED_FACTOR, which also changes PX4's
        # time limits for its links; those stay the benchmark's here.
        said = subprocess.run(
            ["gz", "service", "-s", f"/world/{world}/set_physics", "--reqtype", "gz.msgs.Physics",
             "--reptype", "gz.msgs.Boolean", "--timeout", "5000",
             "--req", f"real_time_factor: {speed:g}"],
            capture_output=True, text=True, timeout=30)
        if "true" not in said.stdout:
            raise RuntimeError(f"Gazebo did not take a speed of {speed:g}: "
                               f"{said.stdout} {said.stderr}")
        # PX4's heartbeat goes by simulated time, and MAVSDK gives up after 3 s without one.
        px4 = Path(os.environ["PX4_DIR"]) / "build/px4_sitl_default/bin/px4-mavlink"
        subprocess.run([str(px4), "stream", "-u", "14580", "-s", "HEARTBEAT", "-r", "10"],
                       check=True, capture_output=True, timeout=30)
        topic = f"/world/{world}/model/{self.model}/link/base_link/sensor/imu_sensor/imu"
        if not self.node.subscribe(IMU, topic, self.on_imu):
            raise RuntimeError(f"could not subscribe to {topic}")
        print(f"bridge: live camera, scene {self.camera.link.condition['name']}, simulation at "
              f"{speed:g} of real time", flush=True)

    def on_imu(self, msg: IMU) -> None:
        w, a = msg.angular_velocity, msg.linear_acceleration
        self.camera.imu(msg.header.stamp.sec + msg.header.stamp.nsec * 1e-9,
                        (w.x, w.y, w.z), (a.x, a.y, a.z))

    def on_pose(self, msg: Pose_V) -> None:
        for pose in msg.pose:
            if pose.name == self.model:
                break
        else:
            return
        t = msg.header.stamp.sec + msg.header.stamp.nsec * 1e-9
        with self.lock:
            self.received += 1
            q = pose.orientation
            self.quat_enu_flu = (q.w, q.x, q.y, q.z)
            ahead = self.rangefinder is not None and self.send_range(t, pose)
            if self.doors is not None and self.bridge.anchored:
                self.send_doors(t)
            if self.flow is not None:
                self.send_flow(t, pose, with_range=not ahead)
            if self.camera is not None:
                self.camera.pose(t, (pose.position.x, pose.position.y, pose.position.z),
                                 (q.w, q.x, q.y, q.z))
            was_anchored = self.bridge.anchored
            if self.first_z is None:
                self.first_z = pose.position.z
            engaged = airborne_engage(self.engaged, pose.position.z, self.first_z)
            try:
                sample = self.bridge.update(
                    t, (pose.position.x, pose.position.y, pose.position.z), engaged)
            except ValueError as exc:  # a repeated stamp: skip, do not kill the stream
                print(f"bridge: skipped sample: {exc}", flush=True)
                return
            if sample is None:
                return
            if self.bridge.anchored and not was_anchored:
                why = ("Structure Hold engaged" if self.profile.fault_anchor == "engage"
                       else f"height {self.profile.fault_anchor_alt_m:.2f} m reached")
                print(f"bridge: {why} at t={sample.t:.2f} s, fault clock "
                      f"anchored at {self.profile.fault_anchor_s:.1f} s (step {sample.step})",
                      flush=True)
            self.trace.write(sample)
            if self.flow is not None:
                pass  # no camera: send_flow has spoken
            elif self.camera is not None:
                fix = self.camera.due(t, self.profile.dt)
                if fix is not None:
                    self.send(dataclasses.replace(sample, est_pos=fix[0], est_vel=fix[1]))
                    self.sent += 1
            elif sample.publish:
                self.send(sample)
                self.sent += 1
            else:
                self.dropped += 1
            if sample.gps.sent:
                self.send_gps(sample)
                self.gps_sent += 1
            now = time.monotonic()
            if now - self.last_log > 10:
                self.last_log = now
                print(f"bridge: t={sample.t:.1f} s received {self.received} sent {self.sent} "
                      f"withheld {self.dropped} ranges {self.ranges_sent} gps {self.gps_sent}",
                      flush=True)

    def send_origin(self) -> None:
        if not self.origin_due:
            return
        self.origin_due = False
        lat, lon, alt = self.origin
        self.mav.mav.set_gps_global_origin_send(
            self.mav.target_system, int(round(lat * 1e7)), int(round(lon * 1e7)),
            int(round(alt * 1e3)))
        print(f"bridge: global origin set to {lat}, {lon}, {alt} m", flush=True)

    def on_mavlink(self, msg) -> None:
        """PX4's traffic on the bridge link: the autopilot heartbeat, and on a flow flight the
        word that EKF2 has a position to pin the origin to."""
        if (msg.get_type() == "ESTIMATOR_STATUS"
                and msg.flags & mavlink.ESTIMATOR_POS_HORIZ_REL):
            self.send_origin()
        if msg.get_type() != "HEARTBEAT":
            return
        if msg.get_srcComponent() != mavlink.MAV_COMP_ID_AUTOPILOT1:
            return
        # Offboard is the stock-PX4 pass flight's engage (heartbeat.offboard_engaged).
        engaged = structure_hold_engaged(msg.custom_mode) or offboard_engaged(msg.custom_mode)
        with self.lock:
            if engaged != self.engaged:
                print(f"bridge: Structure Hold {'engaged' if engaged else 'not flying'}",
                      flush=True)
            self.engaged = engaged

    def send(self, sample) -> None:
        p, v = odometry_ned(sample, self.profile.frame_mistake)
        q = [NAN, NAN, NAN, NAN]
        if self.vision_yaw is not None:
            q = [float(c) for c in self.vision_yaw.attitude_ned(
                self.quat_enu_flu, self.bridge.t_rel(sample.t))]
        self.mav.mav.odometry_send(
            int(round(sample.t * 1e6)),
            mavlink.MAV_FRAME_LOCAL_NED, mavlink.MAV_FRAME_LOCAL_NED,
            float(p[0]), float(p[1]), float(p[2]), q,
            float(v[0]), float(v[1]), float(v[2]), NAN, NAN, NAN,
            NAN21, NAN21, sample.resets % 256, mavlink.MAV_ESTIMATOR_TYPE_VIO, 100,
        )

    def send_gps(self, sample) -> None:
        """The scripted receiver's tick as HIL_GPS (lat/lon 1e-7 deg, alt mm, accuracies cm,
        velocities cm/s, course centideg); PX4 stamps it on arrival."""
        g = sample.gps
        lat, lon, alt = enu_to_lat_lon_alt(g.pos, *self.origin)
        v = enu_to_ned(g.vel)
        cog = int(round(math.degrees(math.atan2(v[1], v[0])) % 360.0 * 100))
        self.mav.mav.hil_gps_send(
            int(round(sample.t * 1e6)), int(g.fix_type), int(round(lat * 1e7)),
            int(round(lon * 1e7)), int(round(alt * 1e3)),
            min(int(round(g.eph_m * 100)), 65535), min(int(round(g.epv_m * 100)), 65535),
            min(int(round(math.hypot(v[0], v[1]) * 100)), 65535),
            int(round(v[0] * 100)), int(round(v[1] * 100)), int(round(v[2] * 100)),
            cog, SATELLITES)

    def send_range(self, t: float, pose) -> bool:
        """Forward range from the truth pose, at the rangefinder's rate in sim time; whether
        one went out."""
        if t - self.last_range_t < 1.0 / self.rangefinder.rate_hz - 1e-6:
            return False
        self.last_range_t = t
        q = pose.orientation
        r = self.rangefinder.range_m((pose.position.x, pose.position.y, pose.position.z),
                                     (q.w, q.x, q.y, q.z))
        if self.glass is not None:  # through the glass: what is behind answers (glass.py)
            r = self.glass.reading(r, t, self.rangefinder.max_m)
        # A degrade fault (dust, fog) spoils the range too; before the anchor nothing applies.
        r = self.bridge.field_faults.range_reading(r, self.rangefinder.min_m,
                                                  self.bridge.t_rel(t))
        if r is None:
            return False
        self.mav.mav.distance_sensor_send(
            int(t * 1000) & 0xFFFFFFFF, int(round(self.rangefinder.min_m * 100)),
            int(round(self.rangefinder.max_m * 100)), int(round(r * 100)),
            mavlink.MAV_DISTANCE_SENSOR_LASER, 0, mavlink.MAV_SENSOR_ROTATION_NONE, 0)
        self.ranges_sent += 1
        return True

    def send_flow(self, t: float, pose, with_range: bool = True) -> None:
        """The flow sensor's reading and the range beside it, PX4 stamps both on arrival. PX4
        puts every rangefinder on one MAVLink link into one topic, so a downward reading sent
        with a forward one would hide it from the module: that step goes without."""
        q = pose.orientation
        f = self.flow.update(t, (pose.position.x, pose.position.y, pose.position.z),
                             (q.w, q.x, q.y, q.z), self.bridge.t_rel(t))
        if f is None:
            return
        if with_range and f.range_m is not None:
            self.mav.mav.distance_sensor_send(
                int(t * 1000) & 0xFFFFFFFF, int(round(self.flow.cfg.min_m * 100)),
                int(round(self.flow.cfg.max_m * 100)), int(round(f.range_m * 100)),
                mavlink.MAV_DISTANCE_SENSOR_LASER, 1, mavlink.MAV_SENSOR_ROTATION_PITCH_270, 0)
        self.mav.mav.optical_flow_rad_send(
            int(round(t * 1e6)), 0, int(round(f.dt * 1e6)), float(f.flow[0]), float(f.flow[1]),
            float(f.angle[0]), float(f.angle[1]), float(f.angle[2]), 0, f.quality, 0, -1.0)
        self.sent += 1

    def send_doors(self, t: float) -> None:
        """The barometer's height error now, as PX4's sea level pressure (doors.py)."""
        if t - self.last_door_t < 1.0 / DOOR_RATE_HZ - 1e-6:
            return
        self.last_door_t = t
        err = self.doors.height_error_m(self.bridge.t_rel(t))
        if abs(err - self.door_error_m) < DOOR_RESOLUTION_M:
            return
        self.door_error_m = err
        self.mav.mav.param_set_send(self.mav.target_system, self.mav.target_component,
                                    QNH_PARAM.encode(), qnh_hpa(err),
                                    mavlink.MAV_PARAM_TYPE_REAL32)

    def close(self) -> None:
        with self.lock:
            self.trace.close()
            if self.camera is not None:
                self.camera.close()
                print(f"bridge: camera fixes sent {self.camera.sent}, later than "
                      f"{self.camera.link.delay_s:g} s {self.camera.late}", flush=True)
        print(f"bridge: done, received {self.received} sent {self.sent} withheld "
              f"{self.dropped} ranges {self.ranges_sent} gps {self.gps_sent}", flush=True)


def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--profile", required=True)
    ap.add_argument("--trace", type=Path, required=True)
    ap.add_argument("--world", default=os.environ.get("PX4_GZ_WORLD", "default"))
    ap.add_argument("--model", default="x500_0")
    ap.add_argument("--mavlink", default="udpin:0.0.0.0:14030")
    ap.add_argument("--sysid", type=int, default=1)
    ap.add_argument("--heartbeat-timeout-s", type=float, default=120.0)
    # The world's spherical coordinates (gps.WORLD_ORIGIN), so PX4's ground-truth topic,
    # which it derives from them, shares the vision origin.
    ap.add_argument("--origin-lat", type=float, default=WORLD_ORIGIN[0])
    ap.add_argument("--origin-lon", type=float, default=WORLD_ORIGIN[1])
    ap.add_argument("--origin-alt", type=float, default=WORLD_ORIGIN[2])
    ap.add_argument("--no-origin", action="store_true", help="send no global origin")
    args = ap.parse_args(argv)

    bridge = Bridge(args)
    stop = threading.Event()
    for sig in (signal.SIGINT, signal.SIGTERM):
        signal.signal(sig, lambda *_: stop.set())
    while not stop.is_set():
        # Drain PX4's traffic so pymavlink's buffers never fill; only the heartbeat is read.
        msg = bridge.mav.recv_match(blocking=True, timeout=0.5)
        if msg is not None:
            bridge.on_mavlink(msg)
    bridge.close()
    return 0


if __name__ == "__main__":
    sys.exit(main())
