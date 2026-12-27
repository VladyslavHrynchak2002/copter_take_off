# copter_take_off

A Python script that flies an ArduPilot SITL copter through a short altitude
mission. The altitude is controlled by PID loops in the script itself, which
send raw thrust to the autopilot in `SET_ATTITUDE_TARGET` messages.

## What the flight looks like

1. Arm.
2. Switch to `GUIDED`.
3. Climb to 15 m.
4. Hold 15 m for 5 s.
5. Fly 10 m forward along the current heading.
6. Descend to 10 m and hold it for 5 s.
7. Switch to `LAND` and wait until the copter touches down and disarms.

At the end the script saves `flight_plot.png` with the altitude and its
setpoint, and opens it in a window.

![Altitude and setpoint over one flight](flight_plot.png)

https://github.com/user-attachments/assets/d87eea7a-d386-4f3f-9252-6573aef29099

## Requirements

- Python 3 with `pymavlink` and `matplotlib`
- ArduPilot SITL, ArduCopter 4.7 or newer (see [Limitations](#limitations))
- Optional: Gazebo Harmonic with the
  [ardupilot_gazebo](https://github.com/ArduPilot/ardupilot_gazebo) plugin

```bash
pip install pymavlink matplotlib
```

Tested with ArduCopter 4.7.3, Python 3.12, pymavlink 2.4.50 and
matplotlib 3.11, both with the built-in SITL physics and with Gazebo
Harmonic (`gz sim` 8.15).

## Running

The script listens for the vehicle on UDP port 14560.

### Built-in SITL physics

From the ArduPilot source directory:

```bash
Tools/autotest/sim_vehicle.py -v ArduCopter --console --map --out=udp:127.0.0.1:14560
```

Then, in another terminal:

```bash
python3 takeoff_mission.py
```

### Gazebo

Start Gazebo first. `ARDUPILOT_GAZEBO` is the path to a built checkout of
the plugin:

```bash
export GZ_SIM_SYSTEM_PLUGIN_PATH=$ARDUPILOT_GAZEBO/build:$GZ_SIM_SYSTEM_PLUGIN_PATH
export GZ_SIM_RESOURCE_PATH=$ARDUPILOT_GAZEBO/models:$ARDUPILOT_GAZEBO/worlds:$GZ_SIM_RESOURCE_PATH
gz sim -v4 -r iris_runway.sdf
```

Then start SITL with the Gazebo frame and the JSON backend, and run the
script as above:

```bash
Tools/autotest/sim_vehicle.py -v ArduCopter -f gazebo-iris --model JSON --console --map --out=udp:127.0.0.1:14560
```

## Configuration

The settings are constants at the top of `takeoff_mission.py`.

| Constant | Default | Meaning |
|---|---|---|
| `CONNECTION` | `udpin:0.0.0.0:14560` | pymavlink connection string |
| `FIRST_ALTITUDE` | 15.0 m | altitude of the first climb |
| `SECOND_ALTITUDE` | 10.0 m | altitude after the forward leg |
| `FORWARD_DISTANCE` | 10.0 m | length of the forward leg |
| `HOLD_TIME` | 5.0 s | how long each altitude is held |
| `LAND_SPEED` | 1.0 m/s | descent rate in `LAND` |
| `ALTITUDE_TOLERANCE` | 0.2 m | error at which an altitude counts as reached |
| `POSITION_TOLERANCE` | 0.1 m | error at which the forward leg counts as finished |
| `SPEED_TOLERANCE` | 0.1 m/s | speed below which the forward leg counts as finished |
| `HOVER_THRUST` | 0.39 | base thrust that the PID output is added to |
| `RATE_HZ` | 50 | telemetry and control rate |

## How it works

### Thrust instead of climb rate

By default ArduCopter reads the `thrust` field of `SET_ATTITUDE_TARGET` as a
climb rate and runs its own altitude controller. With `GUID_OPTIONS = 8` the
field is passed to the motors as thrust in the range 0..1, so holding an
altitude becomes the job of the sender. The script sets this parameter at
start-up.

### Altitude controller

Each control axis is a cascade of two PID controllers:

```
altitude error ──► PID ──► climb rate setpoint ──► PID ──► thrust correction
                           limited to ±2 m/s                limited to ±0.3
```

The correction is added to `HOVER_THRUST`. The outer loop is proportional
only, so the commanded climb rate shrinks as the copter approaches the target
and it arrives without overshoot. The integral term of the inner loop absorbs
the difference between `HOVER_THRUST` and the thrust the vehicle really needs
to hover.

The `PID` class takes the derivative from the measurement rather than from
the error, which avoids a spike when the setpoint steps, and stops
integrating while its output is saturated.

### What is sent to the autopilot

- **Climb, hold and descent.** The messages carry thrust only: the attitude
  and the body rates are flagged as ignored in `type_mask`.
- **Forward leg.** Two more cascades (distance → speed → lean angle) produce
  pitch and roll, which are sent as an attitude quaternion together with the
  thrust. Before the descent the copter is levelled for one second and the
  script goes back to thrust-only messages.
- **Landing.** In `LAND` the autopilot is in control and the script only
  waits for it to disarm.

The control loop runs once per `LOCAL_POSITION_NED` message and takes its
time step from the autopilot clock, so it also behaves correctly when the
simulation runs slower or faster than real time.

## Parameters the script changes

The script writes three parameters to the autopilot, and they stay set after
it exits:

| Parameter | Value | Why |
|---|---|---|
| `GUID_OPTIONS` | 8 | interpret the `thrust` field as thrust |
| `PLND_ENABLED` | 0 | the `gazebo-iris` defaults enable precision landing, which pauses `LAND` for 7 s when it finds no beacon |
| `LAND_SPD_MS` | `LAND_SPEED` | land faster than the default 0.5 m/s |

## Limitations

- **Horizontal drift.** While only thrust is sent nothing controls the
  horizontal position, so the copter drifts by roughly a metre during the
  climb and the first hold, and a little again during the descent. Only the
  forward leg holds a horizontal position.
- **ArduCopter 4.7 or newer.** `LAND_SPD_MS` was called `LAND_SPEED` in
  earlier versions. The script waits for every parameter to be confirmed, so
  on an older version it stops at start-up.
- **No timeouts.** If telemetry stops, or the vehicle never reaches a target,
  the script waits indefinitely. Stop it with Ctrl+C.
- **Simulation only.** There are no failsafes; do not run it against a real
  vehicle.
