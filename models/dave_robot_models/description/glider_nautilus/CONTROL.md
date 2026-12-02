# Glider Nautilus: simulation control reference

How to command and monitor the `glider_nautilus` Gazebo model, either
directly through Gazebo (`gz topic`) or through ROS 2 and the `nautilus_hal`
bridges (`ros2 topic`).

**Contents**

1. [Quick reference](#1-quick-reference)
2. [Starting the simulation](#2-starting-the-simulation)
3. [BCU through ROS 2 (bcu_sim_bridge)](#3-bcu-through-ros-2-bcu_sim_bridge)
4. [ACU through ROS 2 (acu_sim_bridge)](#4-acu-through-ros-2-acu_sim_bridge)
5. [Oil transfer mass](#5-oil-transfer-mass)
6. [Direct Gazebo commands (no bridge)](#6-direct-gazebo-commands-no-bridge)
7. [Monitoring](#7-monitoring)
8. [Model notes](#8-model-notes)
9. [Not available yet](#9-not-available-yet)
10. [Troubleshooting](#10-troubleshooting)

All commands assume a sourced workspace (see [Sourcing the workspace](#sourcing-the-workspace)).

### Sourcing the workspace

Every **new terminal** needs these two lines before any `ros2` or `gz`
command, in this order (ROS first, then the workspace on top of it):

```bash
source /opt/ros/jazzy/setup.bash
source ~/dave_ws/install/setup.bash
```

If you set the workspace up with the Python virtual environment from the
nautilus-ros README, activate it first: `source ~/dave_ws/.venv/bin/activate`
(adjust the path to where your `.venv` lives).

To do this automatically in every terminal, add the two `source` lines to
the end of `~/.bashrc`.

**When to rebuild.** The workspace is built with `--symlink-install`, so edits
to existing Python files and SDF/launch files take effect without a rebuild.
Rebuild after pulling changes that add new packages, new executables or new
files to install (for example, a new bridge in `setup.py`), then source again:

```bash
cd ~/dave_ws
colcon build --symlink-install                 # everything
colcon build --symlink-install --packages-select nautilus_hal   # just the HAL
source install/setup.bash
```

**Check that it worked:**

```bash
ros2 pkg prefix nautilus_hal           # prints .../install/nautilus_hal
ros2 pkg executables nautilus_hal      # should list bcu_sim_bridge and acu_sim_bridge
```

Notes:

- A `not found: ".../cpp_pkg/share/cpp_pkg/local_setup.bash"` line while
  sourcing is harmless (a leftover package entry).
- On a VPN, Gazebo's transport may pick the wrong network interface and
  topics won't connect. Set `export GZ_IP=127.0.0.1` in the terminal (or
  `~/.bashrc`) before starting anything.
- Running a launch file in one terminal and `ros2 topic` in another only
  works if **both** terminals are sourced the same way.

---

## 1. Quick reference

### Actuators

| What | Gazebo topic | Unit, range | Driven by |
|---|---|---|---|
| Bladder volume | `/model/glider_nautilus/buoyancy_engine` | m³, `0.0`–`0.0025` (bridge clamps `0.001`–`0.00245`) | `bcu_sim_bridge` while running |
| Oil transfer mass | `/model/glider_nautilus/joint/oil_transfer_joint/cmd_pos` | m, `0` (tank) – `0.376724037` (bladder) | `bcu_sim_bridge` while running ([section 5](#5-oil-transfer-mass)) |
| ACU pitch mass | `/model/glider_nautilus/joint/ACU_pitch_joint/cmd_pos` | m, `-0.05975` (aft) – `0.05975` (front) | `acu_sim_bridge`, on each `/acu/pitch` ([section 4](#4-acu-through-ros-2-acu_sim_bridge)) |
| ACU roll mass | `/model/glider_nautilus/joint/ACU_roll_joint/cmd_pos` | rad, `-0.5236`–`0.5236` (±30°) | `acu_sim_bridge`, on each `/acu/roll` |

All Gazebo command topics take `gz.msgs.Double`.

### Control-stack topics served by `bcu_sim_bridge`

| Topic | Direction | Type | Unit, meaning |
|---|---|---|---|
| `/bcu/rpm` | in | `std_msgs/Int16` | Pump RPM. `+` fills the bladder (rise), `-` drains it (sink). Held until the next message. |
| `/bcu/valves` | in | `std_msgs/UInt8` | Bitmask. **bit0 (`1`) = motor valve: must be set for oil to flow.** bit1 = free valve (not modelled). |
| `/bcu/volume` | out | `std_msgs/Int32` | Bladder volume in **mL**, as measured by Gazebo |
| `/bcu/pressure` | out | `std_msgs/Int32` | Tank pressure in **Pa** (synthesized from the fill, with noise; see [section 8](#8-model-notes)) |
| `/bcu/flow_rate` | out | `std_msgs/Float32` | Applied flow in **m³/s** (0 at a clamp) |
| `/bcu/feedback/rpm` | out | `std_msgs/Int16` | Actual shaft RPM, including dead time and ramp-up |
| `/bcu/feedback/valves` | out | `std_msgs/UInt8` | Echo of the valve bitmask |
| `/bcu/rpm/fault` | out | `std_msgs/Float32` | Pump effectiveness (1.0 = healthy; sim-only) |

### Control-stack topics served by `acu_sim_bridge`

| Topic | Direction | Type | Unit, meaning |
|---|---|---|---|
| `/acu/pitch` | in | `std_msgs/Int16` | Pitch mass travel in **mm**, `-119` (full front) … `0` (full aft); **more negative = further forward** (nose down). Neutral = `-60` (middle). |
| `/acu/roll` | in | `std_msgs/Int16` | Roll mass angle in **centidegrees**, `±3000` = ±30°. Neutral = `0`. |
| `/acu/feedback/offset` | out | `std_msgs/Float32` | Actual pitch travel in **m**, same convention as `/acu/pitch` (`-0.1195` front … `0` aft) |
| `/acu/feedback/angle` | out | `std_msgs/Float32` | Actual roll angle in **rad** |

### ROS ↔ Gazebo topics (from `dave_robot_models` robot config)

Carried by the `parameter_bridge` that `dave_robot.launch.py` starts with
the robot (`config/glider_nautilus/robot_config.py`).

| Topic | Direction | Type | Content |
|---|---|---|---|
| `/model/glider_nautilus/buoyancy_engine` | both | `std_msgs/Float64` | Bladder volume command, m³ |
| `/model/glider_nautilus/joint/oil_transfer_joint/cmd_pos` | ROS → Gazebo | `std_msgs/Float64` | Oil mass position command, m |
| `/model/glider_nautilus/joint/ACU_pitch_joint/cmd_pos` | ROS → Gazebo | `std_msgs/Float64` | ACU pitch joint target, m |
| `/model/glider_nautilus/joint/ACU_roll_joint/cmd_pos` | ROS → Gazebo | `std_msgs/Float64` | ACU roll joint target, rad |
| `/model/glider_nautilus/buoyancy_engine/current_volume` | Gazebo → ROS | `std_msgs/Float64` | Actual bladder volume, m³ |
| `/model/glider_nautilus/odometry` | Gazebo → ROS | `nav_msgs/Odometry` | Ground-truth pose/twist, 100 Hz (sim-only) |
| `/world/oceans_waves/model/glider_nautilus/joint_state` | Gazebo → ROS | `sensor_msgs/JointState` | All joint positions/velocities |

### Key numbers

| | |
|---|---|
| Neutral buoyancy | bladder at **2.0 L** (lake fit: 2.097 L) |
| Spawn volume | 1.0 L (≈1 kg heavy: sinks from spawn) |
| Bridge bladder range | 1000 mL to 2450 mL (an operating limit from the scenario, not a physical one; see [section 8](#bladder-floor-an-operating-limit-in-the-sim)) |
| Pump rate at 3000 rpm | ≈16 mL/s (1.0 → 2.45 L in ≈90 s) |
| BuoyancyEngine slew limit | 100 mL/s (never limits the pump) |
| Oil mass speed | follows the bladder (≈2.4 mm/s while pumping); 0.05 m/s max |
| ACU pitch, `acu_node` bang-bang | `-110` mm → joint `+0.05025` (front), `-10` mm → `-0.04975` (back) |
| ACU neutral | pitch `-60` mm → joint centre; roll `0` |

---

## 2. Starting the simulation

### Gazebo with the model

Starts Gazebo, spawns the model and starts the ROS↔Gazebo topic bridge from
the robot config. That bridge carries everything `bcu_sim_bridge` and
`acu_sim_bridge` need: the bladder command and volume, the oil mass and ACU
joint commands, and the joint states.

```bash
ros2 launch dave_demos dave_robot.launch.py \
  namespace:=glider_nautilus world_name:=dave_ocean_waves \
  z:=-5 roll:=3.141592653589793 yaw:=1.5707963267948966 \
  paused:=false
```

- Add `headless:=true` for no GUI.
- Without `paused:=false` the world starts paused. Unpause it with the play
  button in the GUI or with:

  ```bash
  gz service -s /world/oceans_waves/control \
    --reqtype gz.msgs.WorldControl --reptype gz.msgs.Boolean \
    --timeout 2000 --req 'pause: false'
  ```

### Add the BCU and ACU bridges

With Gazebo running, these are all you need: the first drives the bladder
**and** the oil mass, the second the ACU pitch and roll masses. Start only the
one you're testing if you like; they are independent.

```bash
ros2 run nautilus_hal bcu_sim_bridge
ros2 run nautilus_hal acu_sim_bridge
```

To start all HAL bridges instead (BCU, ACU, IMU, external sensors, anomaly
labels), with the scenario's parameters:

```bash
ros2 launch nautilus_hal bridge.launch.py
```

### Full closed loop (Gazebo + bridges + control stack)

```bash
ros2 launch nautilus_hal idle_sim.launch.py
```

This also runs the `sim_ready_gate`, which keeps the mission from starting
until every node is up and physics is stepping. Not yet tested with the
current SDF; the IMU and sea-pressure sensors are missing
([section 9](#9-not-available-yet)), so the estimator will get no data.

---

## 3. BCU through ROS 2 (bcu_sim_bridge)

Requires Gazebo and the BCU bridge from [section 2](#2-starting-the-simulation).
The bridge holds the last RPM command indefinitely, like the real STM, so a
single message keeps the pump running until you send another.

### Open the motor valve (needed before any pumping)

```bash
ros2 topic pub --once /bcu/valves std_msgs/msg/UInt8 '{data: 1}'
```

### Fill the bladder (vehicle rises)

```bash
ros2 topic pub --once /bcu/rpm std_msgs/msg/Int16 '{data: 3000}'
```

### Drain the bladder (vehicle sinks)

```bash
ros2 topic pub --once /bcu/rpm std_msgs/msg/Int16 '{data: -3000}'
```

### Stop the pump

```bash
ros2 topic pub --once /bcu/rpm std_msgs/msg/Int16 '{data: 0}'
```

### Close the motor valve (pump deadheads: shaft spins, no flow)

```bash
ros2 topic pub --once /bcu/valves std_msgs/msg/UInt8 '{data: 0}'
```

### Read BCU telemetry

```bash
ros2 topic echo /bcu/volume          # mL
ros2 topic echo /bcu/pressure        # Pa
ros2 topic echo /bcu/flow_rate       # m^3/s
ros2 topic echo /bcu/feedback/rpm    # actual shaft RPM
```

What to expect: after a `+3000` command, `/bcu/feedback/rpm` ramps up after
a short dead time, then `/bcu/volume` rises by about 16 mL/s and stops at
2450. Draining with `-3000` stops at 1000 mL, the bridge's floor
([section 8](#bladder-floor-an-operating-limit-in-the-sim)).
`/bcu/flow_rate` drops to 0 at either clamp.

### Set the bladder directly from ROS (bypassing the pump model)

```bash
ros2 topic pub --once /model/glider_nautilus/buoyancy_engine \
  std_msgs/msg/Float64 '{data: 0.002}'
```

Only useful when `bcu_sim_bridge` is **not** running: otherwise the bridge
overwrites it within 0.1 s.

### Go to neutral buoyancy (2.0 L) in one line

Neutral is a bladder volume of 2.0 L with the oil mass at its matching
position (`0.301379`). Which command to use depends on whether
`bcu_sim_bridge` is running.

**Without `bcu_sim_bridge`** (exact, takes about 10 s):

```bash
ros2 topic pub --once /model/glider_nautilus/buoyancy_engine std_msgs/msg/Float64 '{data: 0.002}' && ros2 topic pub --once /model/glider_nautilus/joint/oil_transfer_joint/cmd_pos std_msgs/msg/Float64 '{data: 0.301379}'
```

Sets the bladder and moves the oil to match. Tested: 2000.0 mL, oil at
0.3014.

**With `bcu_sim_bridge` running** (pumps there through the normal BCU path).
Needs `bcu_debug_node` running (`ros2 run py_pkg bcu_debug_node`). It opens
the motor valve and pumps at 1000 rpm until the tank pressure reads the
2.0 L value (114786 Pa), then stops. Filling, from below 2.0 L (for example
from the 1.0 L spawn):

```bash
ros2 topic pub --once --qos-reliability reliable --qos-durability transient_local /debug/bcu/valves std_msgs/msg/UInt8 '{data: 1}' && ros2 topic pub --once --qos-reliability reliable --qos-durability transient_local /debug/bcu/rpm_until_pressure nautilus_msgs/msg/BcuPumpUntilPressureCommand '{rpm: 1000, target_pressure_pa: 114786}'
```

From **above** 2.0 L, use `rpm: -1000` instead (draining).

- It lands within about ±20 mL of 2000 (tested: 1991 mL). The tank-pressure
  sensor is noisy (±0.35 kPa ≈ ±8 mL) and the pump runs on briefly after
  the stop. 10 mL off neutral is about 0.1 N, a very slow drift.
- From the 1.0 L spawn it takes about 3 minutes. `rpm: 3000` is three times
  faster but overshoots more: roughly 60 mL by estimate (the pump keeps
  running for its ~1 s dead time, then needs ~6 s to spin down).
- The `--qos-...` flags are required: the debug topics use reliable,
  transient-local QoS, and a plain `ros2 topic pub` never connects to them.
- Stop it early with `ros2 topic pub --once --qos-reliability reliable --qos-durability transient_local /debug/reset std_msgs/msg/Empty '{}'`.

---

## 4. ACU through ROS 2 (acu_sim_bridge)

Requires Gazebo and `acu_sim_bridge` from [section 2](#2-starting-the-simulation).

### What the bridge does

- **Relays commands, nothing more.** Each `/acu/pitch` or `/acu/roll`
  message is converted to the joint's frame and sent to Gazebo straight away.
  The joint's PID controller does the moving. Like the real CU board, a
  command stands until the next one.
- **Before the first command it sends nothing:** the joints stay where the
  SDF starts them (pitch centred, roll 0), which is also the neutral position.
- **Reports the actual joint positions** on `/acu/feedback/offset` and
  `/acu/feedback/angle` at 10 Hz. `liveness_node` watches these.

### Conversions

The control stack uses the hardware's wire convention; the SDF joints use
their own frame. The bridge converts between them:

| `/acu/pitch` (mm) | Meaning | Pitch joint (m) | Mass position |
|---|---|---|---|
| `-119` / `-119.5` | full front | `+0.0593` / `+0.05975` | front end stop |
| **`-110`** | `acu_node` "diving" | **`+0.05025`** | 9.5 mm from the front stop |
| **`-60`** | **neutral** | **`+0.00025`** | middle |
| **`-10`** | `acu_node` "climbing" | **`-0.04975`** | 10 mm from the aft stop |
| `0` | full aft | `-0.05975` | aft end stop |
| `> 0` or `< -119.5` | out of range | clamped to the nearest end | warning logged |

Pitch: `joint = -mm/1000 - 0.05975`. Roll: `joint (rad) = radians(cdeg / 100)`,
clamped to ±30°.

| `/acu/roll` (cdeg) | Roll joint (rad) |
|---|---|
| `-3000` / `0` / `3000` | `-0.5236` / `0` / `0.5236` |
| `1500` | `0.2618` (15°) |

**What the vehicle does:** pitch mass forward (more negative mm) → nose
down. A positive roll command swings the roll mass to the left → the vehicle
rolls left. That is the direction `acu_node`'s roll loop needs to correct a
right-side-down roll.

### Commands

```bash
ros2 topic pub --once /acu/pitch std_msgs/msg/Int16 '{data: -110}'   # front (nose down)
ros2 topic pub --once /acu/pitch std_msgs/msg/Int16 '{data: -10}'    # back (nose up)
ros2 topic pub --once /acu/pitch std_msgs/msg/Int16 '{data: -60}'    # neutral (middle)
ros2 topic pub --once /acu/roll  std_msgs/msg/Int16 '{data: 1500}'   # +15 deg
ros2 topic pub --once /acu/roll  std_msgs/msg/Int16 '{data: 0}'      # neutral
```

The operator path works too, with `acu_debug_node` running
(`ros2 run py_pkg acu_debug_node`): it holds a `/debug/acu/pitch` or
`/debug/acu/roll` setpoint until `/debug/reset`, which sends neutral
(pitch `-60`, roll `0`).

### Read the feedback

```bash
ros2 topic echo /acu/feedback/offset   # m: -0.1195 full front ... 0 full aft (neutral ≈ -0.06)
ros2 topic echo /acu/feedback/angle    # rad
```

### Pitch joint controller

The pitch joint stays a force PID (P 5000, I 500, D 240, `i_max` ±30 N,
`cmd_max` ±60 N, comments in `model.sdf`): stiff enough to hold the 2.78 kg
mass within a few millimetres against gravity when the vehicle pitches, and
critically damped so it doesn't ring. A front↔back flip takes about 0.4 s,
much faster than the real ACU; the sim doesn't model the actuator's speed.

### Known open point

`can_com_node` (the real hardware path) clamps pitch to `>= 0`, while
`acu_node` sends negative millimetres. Which encoding the CU firmware expects
is still open; the sim follows `acu_node`'s convention.

---

## 5. Oil transfer mass

### What it is

When the pump fills the bladder, oil leaves the tank (inside the hull) and
moves into the bladder (at the nose), which shifts the centre of gravity. The
model represents all movable oil (2.175 kg = 2.5 L) as **one yellow sphere**
that slides along a straight line from the tank to the bladder on
`oil_transfer_joint`:

```text
 joint position:  0 m ......................................... 0.3767 m
                  [tank] ─────── yellow sphere slides ───────▶ [bladder]
                  all oil in tank                    all oil in bladder
```

A fixed orange-brown sphere at the tank is the 0.435 kg of residual oil that
never moves.

### How it gets moved

The oil mass is **not** moved by the pump directly. It follows the bladder
volume through this chain:

```text
                        ┌──────────── bcu_sim_bridge ────────────┐
/bcu/rpm, /bcu/valves ─▶│ pump model ─▶ target volume V          │
                        │ oil position = V_measured/0.0025×0.3767│
                        └───────┬─────────────────────▲──────┬───┘
                     volume cmd │      current_volume │      │ oil position cmd
                                ▼                     │      ▼
                        ┌──────────── robot-config parameter_bridge ─────────────┐
                        │ (started with the robot by dave_robot.launch.py)       │
                        └───────┬─────────────────────▲──────┬───────────────────┘
                                ▼                     │      ▼
                        Gazebo BuoyancyEngine ────────┘    Gazebo oil_transfer_joint
```

One node (`bcu_sim_bridge`) decides both the bladder volume and the oil
position from the same measured volume, and one transport process (the
robot's `parameter_bridge`) carries both to Gazebo. So whenever the bladder
responds, the oil link is up too.

### Joint position vs. link position (don't mix them up)

The Gazebo GUI's component inspector shows the **link's** pose relative to
the model. That is **not** the joint position. The link starts at
x = 0.225 m (the tank), so:

`link x ≈ 0.225 + joint position`

| Bladder volume | Joint position | Link x in GUI |
|---|---|---|
| 0 L (all oil in tank) | 0.000 | 0.225 |
| **1.0 L (spawn, bridge floor)** | **0.151** | **0.375** |
| 2.0 L (neutral) | 0.301 | 0.525 |
| 2.45 L (bridge max) | 0.369 | 0.593 |
| 2.5 L (all oil in bladder) | 0.377 | 0.600 |

So a link x of about **0.375 right after spawn is correct**: that's the 1.0 L
spawn volume.

### How to check it is moving

Run these while the pump is filling or draining:

1. **Is it being commanded?** You should see values arriving about 10 times a
   second:

   ```bash
   gz topic -e -t /model/glider_nautilus/joint/oil_transfer_joint/cmd_pos
   ```

   Nothing printed means `bcu_sim_bridge` isn't running or hasn't had
   Gazebo's first volume reading yet (world paused?).

2. **Is the joint following?** This prints the joint position once a second:

   ```bash
   watch -n 1 "gz topic -e -n 1 -t /world/oceans_waves/model/glider_nautilus/joint_state \
     | awk '/name: \"oil_transfer_joint\"/{f=1} f&&/position:/{print \$2; exit}'"
   ```

   It should match the commanded value and the table above.

3. **Who is connected?** Expect one publisher (the robot's
   `parameter_bridge`) and one subscriber (the joint controller):

   ```bash
   gz topic -i -t /model/glider_nautilus/joint/oil_transfer_joint/cmd_pos
   ```

While pumping, the oil mass moves only about **2.4 mm/s** (≈22 cm over a full
fill), so in the GUI it can look like it's standing still. Use step 2.

### Behaviour

- The joint is driven in **velocity mode** (`use_velocity_commands`): it
  moves toward its target at up to **0.05 m/s** (`cmd_max`) and then holds it
  **exactly**, whatever the gravity or vehicle pitch.
- PID gains have no effect in this mode.
- Keep `cmd_max` well below the joint's 2.0 m/s `<velocity>` limit. Without a
  cap, the joint overshoots into its end stop and sticks there.

### Joint limits

| `oil_transfer_joint` | Value |
|---|---|
| Type | prismatic (slides along a line) |
| Axis | `(0.9954, 0, -0.0956)`: tank `(0.225, 0, 0.036)` → bladder `(0.6, 0, 0)` |
| Lower / upper limit | `-0.005` m (5 mm margin below the tank end, see below) / `0.376724037` m (all oil in bladder) |
| Range used by the bridge | `0.1507` m (1.0 L) to `0.3692` m (2.45 L) |
| Effort limit | 1000 N |
| Velocity limit (joint) / speed cap (controller) | 2.0 m/s / 0.05 m/s |
| Damping, friction | 0, 0 |

### If you edit the model

- `initial_position` (`0.150689615`) must match the bladder's `default_volume`
  (1 L): `position = (V / 0.0025) × 0.376724037`. **Change both together.**
- The stroke (`0.376724037`) also lives in `bcu_sim_bridge.py` as
  `OIL_TRANSFER_STROKE_M`. Keep it equal to the joint's `<upper>` limit.
- The lumped position gives the exact centre of gravity of the real
  tank/bladder split; only the small inertia about the centroid is
  approximated.

---

## 6. Direct Gazebo commands (no bridge)

These use Gazebo Transport only and work without any ROS node.
**If `bcu_sim_bridge` is running, it overwrites bladder and oil commands
within 0.1 s.** Stop it first. `acu_sim_bridge` only sends when an `/acu/*`
message arrives, so direct ACU commands hold until the next one (during a
mission, `acu_node` resends pitch 10 times a second and takes over almost at
once).

Command format:

```bash
gz topic -t TOPIC -m gz.msgs.Double -p 'data: VALUE'
```

`-p` publishes exactly **once**, after a short wait for subscribers. When the
machine is busy (several bridges and nodes running), that single message is
occasionally lost and nothing moves: just send it again. This `gz` version
has **no repeat option** (there is no `-r`); to publish continuously, loop it:

```bash
while true; do gz topic -t TOPIC -m gz.msgs.Double -p 'data: VALUE'; done   # Ctrl+C to stop
```

### Bladder volume (m³)

| Action | Command |
|---|---|
| Empty | `gz topic -t /model/glider_nautilus/buoyancy_engine -m gz.msgs.Double -p 'data: 0.0'` |
| Neutral (2.0 L) | `gz topic -t /model/glider_nautilus/buoyancy_engine -m gz.msgs.Double -p 'data: 0.002'` |
| Full | `gz topic -t /model/glider_nautilus/buoyancy_engine -m gz.msgs.Double -p 'data: 0.0025'` |

Changes slew at 100 mL/s (empty to full in ≈25 s). Without the bridge,
nothing moves the oil mass to match: set it too (next table).

### Oil transfer mass (joint position, m)

Moves at 0.05 m/s (full stroke ≈7.5 s), then holds exactly.

| Action | Command |
|---|---|
| All oil in tank | `gz topic -t /model/glider_nautilus/joint/oil_transfer_joint/cmd_pos -m gz.msgs.Double -p 'data: 0.0'` |
| Matches 2.0 L (neutral) | `gz topic -t /model/glider_nautilus/joint/oil_transfer_joint/cmd_pos -m gz.msgs.Double -p 'data: 0.301379'` |
| All oil in bladder | `gz topic -t /model/glider_nautilus/joint/oil_transfer_joint/cmd_pos -m gz.msgs.Double -p 'data: 0.376724037'` |

### ACU pitch (m)

| Action | Command |
|---|---|
| Aft limit | `gz topic -t /model/glider_nautilus/joint/ACU_pitch_joint/cmd_pos -m gz.msgs.Double -p 'data: -0.05975'` |
| Centre | `gz topic -t /model/glider_nautilus/joint/ACU_pitch_joint/cmd_pos -m gz.msgs.Double -p 'data: 0.0'` |
| Forward limit | `gz topic -t /model/glider_nautilus/joint/ACU_pitch_joint/cmd_pos -m gz.msgs.Double -p 'data: 0.05975'` |

### ACU roll (rad)

| Action | Command |
|---|---|
| −30° | `gz topic -t /model/glider_nautilus/joint/ACU_roll_joint/cmd_pos -m gz.msgs.Double -p 'data: -0.5236'` |
| Centre | `gz topic -t /model/glider_nautilus/joint/ACU_roll_joint/cmd_pos -m gz.msgs.Double -p 'data: 0.0'` |
| +30° | `gz topic -t /model/glider_nautilus/joint/ACU_roll_joint/cmd_pos -m gz.msgs.Double -p 'data: 0.5236'` |

---

## 7. Monitoring

| What | Gazebo | ROS 2 |
|---|---|---|
| Bladder volume | `gz topic -e -t /model/glider_nautilus/buoyancy_engine/current_volume` | `ros2 topic echo /model/glider_nautilus/buoyancy_engine/current_volume` |
| Depth (z, m, up is +) | `gz topic -e -t /model/glider_nautilus/odometry` | `ros2 topic echo /model/glider_nautilus/odometry --field pose.pose.position.z` |
| Full pose and twist | `gz topic -e -t /model/glider_nautilus/odometry` | `ros2 topic echo /model/glider_nautilus/odometry` |
| Joint states | `gz topic -e -t /world/oceans_waves/model/glider_nautilus/joint_state` | `ros2 topic echo /world/oceans_waves/model/glider_nautilus/joint_state` |
| Oil mass position | see [section 5](#how-to-check-it-is-moving), step 2 | `ros2 topic echo /world/oceans_waves/model/glider_nautilus/joint_state --field position` (order as in `name`) |
| ACU pitch / roll (actual, wire convention) | — | `ros2 topic echo /acu/feedback/offset` (m) / `ros2 topic echo /acu/feedback/angle` (rad) |
| ACU commands as sent by the control stack | — | `ros2 topic echo /acu/pitch` (mm) / `ros2 topic echo /acu/roll` (cdeg) |

The joint-state message covers: `ACU_pitch_joint`, `ACU_roll_joint`,
`oil_transfer_joint`, and the fixed joints `bladder_joint`, `LeftWing_joint`,
`RightWing_joint`, `oil_tank_mass_joint`, `forward_trim_weight_joint` and
`aft_trim_weight_joint`.

### Listing topics

```bash
gz topic -l | grep glider_nautilus          # Gazebo side
ros2 topic list | grep -E 'bcu|acu|glider'  # ROS side
gz topic -i -t TOPIC                        # who publishes/subscribes (Gazebo)
ros2 topic info -v TOPIC                    # who publishes/subscribes (ROS)
```

---

## 8. Model notes

### Buoyancy balance

The BuoyancyEngine adds `fluid_density * g * (V - neutral_volume)` of lift.
With `<neutral_volume>` at `0.001`, the bladder adds nothing at 1 L. The hull
(53.00 kg displaced) and all link masses (54.00 kg) are balanced so the
vehicle is neutral at **V = 2.0 L**. Over the bridge's 1000–2450 mL range,
the net vertical force runs from about −9.8 N (sinking) to +4.4 N (rising).
**If you change any mass or `neutral_volume`, re-check this balance.**

### Pitch trim

The vehicle is trimmed to sit **level at neutral**: bladder 2.0 L (oil at its
2.0 L position), ACU pitch and roll centred. That needs the centre of gravity
directly below the centre of buoyancy, which at neutral is at
x = (1 kg × 0.6 m) / 54 kg = 11.11 mm:

`sum(m_i * x_i) over all links = 0.6 kg·m`

The two trim weights set this, without changing the total mass (so neutral
stays at 2.0 L):

| Trim weight | Mass | Position x |
|---|---|---|
| Forward | 0.1 kg | +0.500 m |
| Aft | 1.4258 kg | −0.987184 m |

Measured in Gazebo at neutral:

| ACU pitch | Vehicle pitch |
|---|---|
| centred | 0.0° |
| back (`-10` mm) | +13.0° (nose up) |
| front (`-110` mm) | −13.2° (nose down) |

If you move or change any mass, solve the equation above for the aft trim
weight's x again (its comment in `model.sdf` says the same).

Two other things affect pitch:
- **Bladder volume.** Away from neutral the vehicle pitches: about −26° at
  1.0 L and +27° at 2.45 L with the ACU at the matching end.
- **Motion.** The wings and drag add pitching moments while the vehicle moves,
  so attitudes during a dive or climb differ from these static values.

### Why the oil joint's lower limit is -0.005

The oil joint spawns at 0 (all oil in the tank). With the limit at exactly 0,
the velocity-driven joint can stay stuck on that limit for the whole run.
After the re-trim this happened every time: the oil never left the tank and
the vehicle sat 45° nose-up. The 5 mm margin avoids it. Nothing commands
positions below 0, so the margin is never used.

### Bladder floor: an operating limit in the sim

> **Note:** the bridge never drains the bladder below **1.0 L**, even though
> the model physically allows 0 L. This floor is an *operating* limit, not a
> physical one: it is the deepest excursion seen in the 2026-06-24 lake test.
> Operating limits really belong to the control stack (`bcu_node`'s
> tank-limit guard), so while this floor is in place, a test cannot show
> whether the control stack stops draining on its own. It is kept at 1.0 L
> for now because it is the team-wide default in nautilus-ros.

Where it comes from: `rig.plant.bladder_min_m3`, set to `0.001` in the
`PlantSpec` default (`nautilus-ros/.../scenarios/spec/rig.py`) and in the
scenario YAMLs (`nominal.yaml`, `baseline.yaml`). Which one applies:

| How you start the bridge | Floor comes from |
|---|---|
| `ros2 run nautilus_hal bcu_sim_bridge` | `PlantSpec` default |
| `ros2 launch nautilus_hal bridge.launch.py` / `*_sim` launches | `nominal.yaml` (or the `scenario:=` you pass) |

To drain further for your own runs without changing the team default,
override the parameter (10 mL shown):

```bash
ros2 run nautilus_hal bcu_sim_bridge --ros-args -p bladder_min_m3:=0.00001
```

With a lower floor, the synthesized tank pressure (`/bcu/pressure`) is
unchanged above about 0.97 L and stays at the calibrated "tank full"
reading (190 kPa) below that. The bridge then logs a `gaslaw tank map ...
output clamped` warning at startup; that is expected.

### Topic names and ROS 2

Gazebo's default joint-controller topics contain a `/0/` segment. ROS 2
rejects names with a segment starting with a digit, so any joint that a ROS
bridge drives needs a `<sub_topic>` in its `JointPositionController`, as
`oil_transfer_joint` and both ACU joints have. That's why their topics have
no `/0/`.

---

## 9. Not available yet

| Item | Status |
|---|---|
| IMU sensor | Not in the current SDF; `/model/glider_nautilus/imu` and `/imu` stay silent |
| Sea-pressure sensor | Not in the current SDF; `/model/glider_nautilus/sea_pressure` and `/external/pressure` stay silent |
| `HeaveAugmentPlugin` | Not in the current SDF |

---

## 10. Troubleshooting

| Symptom | Likely cause |
|---|---|
| `/bcu/volume` doesn't change after an RPM command | Motor valve closed: publish `/bcu/valves` `1`. Or the bridge hasn't had Gazebo's first volume reading yet (world paused?) |
| `/bcu/volume` stuck at 1000 or 2450 | At the bridge's clamp; `/bcu/flow_rate` will read 0. To go below 1000, see [section 8](#bladder-floor-an-operating-limit-in-the-sim) |
| Oil mass sits at link x ≈ 0.375 and never moves | That's the correct spawn position. Either `bcu_sim_bridge` isn't running or the pump isn't moving oil (valve closed?). If the bladder *does* change, your Gazebo was started before the oil topic was added to `robot_config.py`: restart `dave_robot.launch.py` ([section 5](#how-to-check-it-is-moving), step 3) |
| Oil mass seems frozen while pumping | It only moves ≈2.4 mm/s; check the number ([section 5](#how-to-check-it-is-moving)) |
| Manual `gz topic` bladder/oil commands snap back | `bcu_sim_bridge` is running and owns those topics |
| ACU joint doesn't move on `/acu/pitch` / `/acu/roll` | `acu_sim_bridge` not running, or your Gazebo was started before the ACU topics were added to `robot_config.py`: restart `dave_robot.launch.py`. Check with `gz topic -i -t /model/glider_nautilus/joint/ACU_pitch_joint/cmd_pos` |
| ACU pitch stops at an end instead of the commanded spot | Command outside `-119.5 … 0` mm was clamped (see the bridge's warning), or a positive value was sent: positive mm means "past full aft" in this convention |
| A one-shot `gz topic -p` command does nothing | The single message was lost while the system was busy; send it again ([section 6](#6-direct-gazebo-commands-no-bridge)) |
| ACU moved to an unexpected position and stays there | A direct `gz topic` ACU command holds until the next `/acu/*` message ([section 6](#6-direct-gazebo-commands-no-bridge)) |
| `liveness_node` reports `acu_pitch` / `acu_roll` stale | `acu_sim_bridge` isn't running, or Gazebo's joint states aren't arriving |
| Nothing moves at all | World is paused: unpause it ([section 2](#2-starting-the-simulation)) |
| A ROS node crashes with `topic name token must not start with a number` | You used a `/0/` Gazebo topic from ROS; see [section 8](#8-model-notes) |
| `gaslaw tank map ... output clamped` warning at bridge startup | Expected if you lowered `bladder_min_m3` below 1.0 L ([section 8](#bladder-floor-an-operating-limit-in-the-sim)) |
| Joint states or odometry missing | Check that `JointStatePublisher` / `OdometryPublisher` are still in `model.sdf` |
