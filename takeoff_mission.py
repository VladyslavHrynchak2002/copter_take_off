#!/usr/bin/env python3
"""ArduPilot SITL (Copter) mission flown with SET_ATTITUDE_TARGET and PID controllers.

    1. arm
    2. switch to GUIDED
    3. climb to 15 m (thrust only, PID)
    4. hold the altitude for a few seconds
       + fly 10 m forward (roll/pitch from PID)
    5. descend to 10 m and hold it for a few seconds
    6. switch to LAND

GUID_OPTIONS = 8 makes ArduCopter treat the "thrust" field of
SET_ATTITUDE_TARGET as real thrust (0..1) instead of a climb rate.

Usage:
    source /opt/ros/jazzy/setup.bash
    export GZ_SIM_SYSTEM_PLUGIN_PATH=$HOME/copter_take_off/ardupilot_gazebo/build:$GZ_SIM_SYSTEM_PLUGIN_PATH
    export GZ_SIM_RESOURCE_PATH=$HOME/copter_take_off/ardupilot_gazebo/models:$HOME/copter_take_off/ardupilot_gazebo/worlds:$GZ_SIM_RESOURCE_PATH
    gz sim -v4 -r iris_runway.sdf

    Tools/autotest/sim_vehicle.py -v ArduCopter -f gazebo-iris --model JSON --console --map --out=udp:127.0.0.1:14560
    python3 takeoff_mission.py
"""

import math

import matplotlib.pyplot as plt
from pymavlink import mavextra, mavutil

mavlink = mavutil.mavlink

CONNECTION = "udpin:0.0.0.0:14560"
FIRST_ALTITUDE = 15.0       # m
SECOND_ALTITUDE = 10.0      # m
FORWARD_DISTANCE = 10.0     # m
HOLD_TIME = 5.0             # s
LAND_SPEED = 1.0            # m/s, descent rate in LAND (autopilot default is 0.5)
ALTITUDE_TOLERANCE = 0.2    # m
POSITION_TOLERANCE = 0.1    # m
SPEED_TOLERANCE = 0.1       # m/s, the copter must be this slow to count as "arrived"
HOVER_THRUST = 0.39         # SITL default MOT_THST_HOVER, the PID output is added to it
RATE_HZ = 50                # telemetry and control rate

# SET_ATTITUDE_TARGET type masks: which fields the autopilot must ignore.
IGNORE_RATES = (mavlink.ATTITUDE_TARGET_TYPEMASK_BODY_ROLL_RATE_IGNORE
                | mavlink.ATTITUDE_TARGET_TYPEMASK_BODY_PITCH_RATE_IGNORE
                | mavlink.ATTITUDE_TARGET_TYPEMASK_BODY_YAW_RATE_IGNORE)
THRUST_ONLY = IGNORE_RATES | mavlink.ATTITUDE_TARGET_TYPEMASK_ATTITUDE_IGNORE


def clamp(value, limit):
    return max(-limit, min(limit, value))


class PID:
    """PID controller with a symmetric output limit."""

    def __init__(self, kp, ki, kd, limit):
        self.kp, self.ki, self.kd, self.limit = kp, ki, kd, limit
        self.integral = 0.0
        self.previous = None

    def update(self, setpoint, measurement, dt):
        error = setpoint - measurement
        # Derivative of the measurement, so a setpoint step does not cause a spike.
        derivative = 0.0 if self.previous is None else -(measurement - self.previous) / dt
        self.previous = measurement
        output = self.kp * error + self.integral + self.kd * derivative
        if abs(output) < self.limit:    # anti-windup: do not integrate while saturated
            self.integral += self.ki * error * dt
        return clamp(output, self.limit)


class Cascade:
    """Two PID loops in series: position -> speed setpoint -> output."""

    def __init__(self, position_pid, speed_pid):
        self.position_pid = position_pid
        self.speed_pid = speed_pid

    def update(self, target, position, speed, dt):
        speed_setpoint = self.position_pid.update(target, position, dt)
        return self.speed_pid.update(speed_setpoint, speed, dt)


class Mission:
    def __init__(self, connection):
        self.master = mavutil.mavlink_connection(connection)
        self.master.wait_heartbeat()
        print(f"Connected to system {self.master.target_system}")

        # altitude -> climb rate (max 2 m/s) -> thrust correction
        self.altitude_ctrl = Cascade(PID(1.2, 0.0, 0.0, 2.0), PID(0.25, 0.15, 0.005, 0.3))
        # distance -> speed (max 2 m/s) -> lean angle (max 15 deg)
        self.forward_ctrl = Cascade(PID(0.5, 0.0, 0.0, 2.0), PID(0.18, 0.03, 0.01, math.radians(15)))
        self.right_ctrl = Cascade(PID(0.5, 0.0, 0.0, 2.0), PID(0.18, 0.03, 0.01, math.radians(15)))

        self.target_altitude = 0.0
        self.target_forward = None
        self.log_time, self.log_altitude, self.log_setpoint = [], [], []

    def run(self):
        self.prepare()
        self.arm()
        self.set_mode("GUIDED")
        self.fly_to_altitude(FIRST_ALTITUDE, HOLD_TIME)
        self.fly_forward(FORWARD_DISTANCE)
        self.fly_to_altitude(SECOND_ALTITUDE, HOLD_TIME)
        self.set_mode("LAND")
        self.wait_landed()
        self.plot()

    # ---- preparation, arming, modes ---------------------------------------

    def prepare(self):
        for message, hz in ((mavlink.MAVLINK_MSG_ID_LOCAL_POSITION_NED, RATE_HZ),
                            (mavlink.MAVLINK_MSG_ID_ATTITUDE, RATE_HZ),
                            (mavlink.MAVLINK_MSG_ID_EKF_STATUS_REPORT, 2)):
            self.master.mav.command_long_send(
                self.master.target_system, self.master.target_component,
                mavlink.MAV_CMD_SET_MESSAGE_INTERVAL, 0, message, 1e6 / hz, 0, 0, 0, 0, 0)

        self.set_param("GUID_OPTIONS", 8)       # thrust field = thrust, not climb rate
        # Precision landing (enabled by gazebo-iris.parm) pauses LAND for 7 s
        # looking for a beacon that the world does not have.
        self.set_param("PLND_ENABLED", 0)
        self.set_param("LAND_SPD_MS", LAND_SPEED)

        # GUIDED is refused until the EKF has a position estimate.
        print("Waiting for position estimate...")
        while not self.master.recv_match(type="EKF_STATUS_REPORT", blocking=True).flags & mavlink.EKF_POS_HORIZ_ABS:
            pass
        start = self.master.recv_match(type="LOCAL_POSITION_NED", blocking=True)
        self.ground_z = start.z                 # altitude is measured from the take-off point
        self.time = start.time_boot_ms / 1000

    def set_param(self, name, value):
        """Sets an autopilot parameter and waits until the autopilot confirms it."""
        confirmed = None
        while confirmed != value:
            self.master.param_set_send(name, value)
            reply = self.master.recv_match(type="PARAM_VALUE", blocking=True, timeout=2)
            if reply is not None and reply.param_id == name:
                confirmed = reply.param_value
        print(f"{name} = {value}")

    def arm(self):
        if self.master.flightmode == "LAND":    # left from a previous flight, cannot arm in LAND
            self.set_mode("STABILIZE")
        while not self.master.motors_armed():
            self.master.arducopter_arm()
            self.master.recv_match(type="HEARTBEAT", blocking=True, timeout=2)
        print("Armed")

    def set_mode(self, mode):
        while self.master.flightmode != mode:
            self.master.set_mode(mode)
            self.master.recv_match(type="HEARTBEAT", blocking=True, timeout=2)
        print(f"Mode: {mode}")

    # ---- flight phases ----------------------------------------------------

    def fly_to_altitude(self, altitude, hold_time):
        """Climbs or descends to the altitude, then holds it for hold_time seconds."""
        print(f"Altitude setpoint: {altitude} m")
        self.target_altitude = altitude
        reached_at = None
        while reached_at is None or self.time - reached_at < hold_time:
            self.control_step()
            if reached_at is None and abs(altitude - self.altitude) < ALTITUDE_TOLERANCE:
                reached_at = self.time
                print(f"  reached, holding for {hold_time} s")

    def fly_forward(self, distance):
        """Flies the distance along the current heading, keeping the altitude."""
        print(f"Forward: {distance} m")
        position = self.master.messages["LOCAL_POSITION_NED"]
        self.origin = (position.x, position.y)
        self.heading = self.master.messages["ATTITUDE"].yaw
        self.target_forward = distance          # roll/pitch are controlled during this leg
        self.forward, self.forward_speed = 0.0, 0.0
        while abs(distance - self.forward) > POSITION_TOLERANCE or abs(self.forward_speed) > SPEED_TOLERANCE:
            self.control_step()
        print(f"  reached {self.forward:.2f} m")

        # The next step is thrust only again. With the attitude ignored the autopilot
        # keeps its last attitude target, so level the copter before handing over.
        level_until = self.time + 1.0
        while self.time < level_until:
            self.control_step(level=True)
        self.target_forward = None

    def wait_landed(self):
        """Waits until the autopilot lands and disarms, logging the altitude meanwhile."""
        print("Landing...")
        while self.master.motors_armed():
            position = self.master.recv_match(type="LOCAL_POSITION_NED", blocking=True)
            self.log_time.append(position.time_boot_ms / 1000)
            self.log_altitude.append(self.ground_z - position.z)
            self.log_setpoint.append(math.nan)      # no setpoint of ours in LAND
        print("Landed and disarmed")

    # ---- control ----------------------------------------------------------

    def control_step(self, level=False):
        """One cycle: read telemetry, run the PIDs, send SET_ATTITUDE_TARGET."""
        position = self.master.recv_match(type="LOCAL_POSITION_NED", blocking=True)
        now = position.time_boot_ms / 1000
        dt, self.time = now - self.time, now
        if dt <= 0:
            return

        self.altitude = self.ground_z - position.z
        climb_rate = -position.vz
        thrust = HOVER_THRUST + self.altitude_ctrl.update(self.target_altitude, self.altitude, climb_rate, dt)

        if self.target_forward is None:
            self.send_attitude_target(thrust)               # thrust only
        elif level:
            self.send_attitude_target(thrust, 0.0, 0.0)     # zero roll/pitch
        else:
            self.forward, right = self.to_heading_frame(position.x - self.origin[0], position.y - self.origin[1])
            self.forward_speed, right_speed = self.to_heading_frame(position.vx, position.vy)
            pitch = -self.forward_ctrl.update(self.target_forward, self.forward, self.forward_speed, dt)  # nose down = forward
            roll = self.right_ctrl.update(0.0, right, right_speed, dt)
            self.send_attitude_target(thrust, roll, pitch)

        self.log_time.append(now)
        self.log_altitude.append(self.altitude)
        self.log_setpoint.append(self.target_altitude)

    def to_heading_frame(self, north, east):
        """Rotates a north/east vector into (forward, right) relative to the start heading."""
        cos, sin = math.cos(self.heading), math.sin(self.heading)
        return cos * north + sin * east, -sin * north + cos * east

    def send_attitude_target(self, thrust, roll=None, pitch=None):
        if roll is None:
            type_mask, quaternion = THRUST_ONLY, [1, 0, 0, 0]
        else:
            type_mask, quaternion = IGNORE_RATES, list(mavextra.euler_to_quat([roll, pitch, self.heading]))
        self.master.mav.set_attitude_target_send(
            0, self.master.target_system, self.master.target_component,
            type_mask, quaternion, 0, 0, 0, thrust)

    # ---- plot -------------------------------------------------------------

    def plot(self):
        time = [t - self.log_time[0] for t in self.log_time]
        plt.figure(figsize=(10, 5))
        plt.plot(time, self.log_setpoint, "--", color="#eb6834", linewidth=2, label="setpoint")
        plt.plot(time, self.log_altitude, color="#2a78d6", linewidth=2, label="altitude")
        plt.xlabel("Time, s")
        plt.ylabel("Altitude, m")
        plt.title("Altitude control with SET_ATTITUDE_TARGET thrust")
        plt.grid(alpha=0.3)
        plt.legend()
        plt.savefig("flight_plot.png", dpi=130)
        print("Plot saved to flight_plot.png")
        plt.show()


if __name__ == "__main__":
    Mission(CONNECTION).run()
