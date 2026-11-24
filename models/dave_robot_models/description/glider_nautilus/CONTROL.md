# Glider Nautilus: simulation control reference

How to command and monitor the `glider_nautilus` Gazebo model, either
directly through Gazebo (`gz topic`) or through ROS 2 and the `nautilus_hal`
bridges (`ros2 topic`).

**Contents**

1. [Quick reference](#1-quick-reference)
2. [Starting the simulation](#2-starting-the-simulation)
3. [BCU through ROS 2 (bcu_sim_bridge)](#3-bcu-through-ros-2-bcu_sim_bridge)
4. [Oil transfer mass](#4-oil-transfer-mass)
5. [Direct Gazebo commands (no bridge)](#5-direct-gazebo-commands-no-bridge)
6. [Monitoring](#6-monitoring)
7. [Model notes](#7-model-notes)
8. [Not available yet](#8-not-available-yet)
9. [Troubleshooting](#9-troubleshooting)

All commands assume a sourced workspace:

```bash
source /opt/ros/jazzy/setup.bash
source ~/dave_ws/install/setup.bash
```

---

## 1. Quick reference

### Actuators

| What | Gazebo topic | Unit, range | Driven by |
|---|---|---|---|
| Bladder volume | `/model/glider_nautilus/buoyancy_engine` | m³, `0.0`–`0.0025` (bridge clamps `0.00001`–`0.00245`) | `bcu_sim_bridge` while running |
| Oil transfer mass | `/model/glider_nautilus/joint/oil_transfer_joint/cmd_pos` | m, `0` (tank) – `0.376724037` (bladder) | `bcu_sim_bridge` while running ([section 4](#4-oil-transfer-mass)) |
| ACU pitch mass | `/model/glider_nautilus/joint/ACU_pitch_joint/0/cmd_pos` | m, `-0.05975`–`0.05975` | manual only (no bridge yet) |
| ACU roll mass | `/model/glider_nautilus/joint/ACU_roll_joint/0/cmd_pos` | rad, `-0.5236`–`0.5236` (±30°) | manual only (no bridge yet) |

All Gazebo command topics take `gz.msgs.Double`.

### Control-stack topics served by `bcu_sim_bridge`

| Topic | Direction | Type | Unit, meaning |
|---|---|---|---|
| `/bcu/rpm` | in | `std_msgs/Int16` | Pump RPM. `+` fills the bladder (rise), `-` drains it (sink). Held until the next message. |
| `/bcu/valves` | in | `std_msgs/UInt8` | Bitmask. **bit0 (`1`) = motor valve: must be set for oil to flow.** bit1 = free valve (not modelled). |
| `/bcu/volume` | out | `std_msgs/Int32` | Bladder volume in **mL**, as measured by Gazebo |
| `/bcu/pressure` | out | `std_msgs/Int32` | Tank pressure in **Pa** (synthesized from the fill, with noise; see [section 7](#7-model-notes)) |
| `/bcu/flow_rate` | out | `std_msgs/Float32` | Applied flow in **m³/s** (0 at a clamp) |
| `/bcu/feedback/rpm` | out | `std_msgs/Int16` | Actual shaft RPM, including dead time and ramp-up |
| `/bcu/feedback/valves` | out | `std_msgs/UInt8` | Echo of the valve bitmask |
| `/bcu/rpm/fault` | out | `std_msgs/Float32` | Pump effectiveness (1.0 = healthy; sim-only) |

### ROS ↔ Gazebo topics (from `dave_robot_models` robot config)

Carried by the `parameter_bridge` that `dave_robot.launch.py` starts with
the robot (`config/glider_nautilus/robot_config.py`).

| Topic | Direction | Type | Content |
|---|---|---|---|
| `/model/glider_nautilus/buoyancy_engine` | both | `std_msgs/Float64` | Bladder volume command, m³ |
| `/model/glider_nautilus/joint/oil_transfer_joint/cmd_pos` | ROS → Gazebo | `std_msgs/Float64` | Oil mass position command, m |
| `/model/glider_nautilus/buoyancy_engine/current_volume` | Gazebo → ROS | `std_msgs/Float64` | Actual bladder volume, m³ |
| `/model/glider_nautilus/odometry` | Gazebo → ROS | `nav_msgs/Odometry` | Ground-truth pose/twist, 100 Hz (sim-only) |
| `/world/oceans_waves/model/glider_nautilus/joint_state` | Gazebo → ROS | `sensor_msgs/JointState` | All joint positions/velocities |

### Key numbers

| | |
|---|---|
| Neutral buoyancy | bladder at **2.0 L** (lake fit: 2.097 L) |
| Spawn volume | 1.0 L (≈1 kg heavy: sinks from spawn) |
| Bridge bladder range | 10 mL to 2450 mL (the floor is not an operating limit; see [section 7](#7-model-notes)) |
| Pump rate at 3000 rpm | ≈16 mL/s (1.0 → 2.45 L in ≈90 s) |
| BuoyancyEngine slew limit | 100 mL/s (never limits the pump) |
| Oil mass speed | follows the bladder (≈2.4 mm/s while pumping); 0.05 m/s max |

---

## 2. Starting the simulation

### Gazebo with the model

Starts Gazebo, spawns the model and starts the ROS↔Gazebo topic bridge from
the robot config. That bridge carries everything `bcu_sim_bridge` needs:
the bladder command and volume, and the oil mass command.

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

### Add the BCU bridge

With Gazebo running, this is all you need for the bladder **and** the oil
mass:

```bash
ros2 run nautilus_hal bcu_sim_bridge
```

To start all HAL bridges instead (BCU, IMU, external sensors, anomaly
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
([section 8](#8-not-available-yet)), so the estimator will get no data.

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
2450. Draining with `-3000` goes all the way down to 10 mL: **the sim does
not stop at a safe level; the control stack must.** `/bcu/flow_rate` drops
to 0 at either clamp.

### Set the bladder directly from ROS (bypassing the pump model)

```bash
ros2 topic pub --once /model/glider_nautilus/buoyancy_engine \
  std_msgs/msg/Float64 '{data: 0.002}'
```

Only useful when `bcu_sim_bridge` is **not** running: otherwise the bridge
overwrites it within 0.1 s.

---

## 4. Oil transfer mass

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
| 10 mL (bridge floor) | 0.0015 | 0.227 |
| **1.0 L (spawn)** | **0.151** | **0.375** |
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
| Lower / upper limit | `0.0` m (all oil in tank) / `0.376724037` m (all oil in bladder) |
| Range used by the bridge | `0.0015` m (10 mL) to `0.3692` m (2.45 L) |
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

## 5. Direct Gazebo commands (no bridge)

These use Gazebo Transport only and work without any ROS node.
**If `bcu_sim_bridge` is running, it overwrites bladder and oil commands
within 0.1 s.** Stop it first.

Command format (one-shot; add `-r 10` to repeat at 10 Hz until `Ctrl+C`):

```bash
gz topic -t TOPIC -m gz.msgs.Double -p 'data: VALUE'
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
| Aft limit | `gz topic -t /model/glider_nautilus/joint/ACU_pitch_joint/0/cmd_pos -m gz.msgs.Double -p 'data: -0.05975'` |
| Centre | `gz topic -t /model/glider_nautilus/joint/ACU_pitch_joint/0/cmd_pos -m gz.msgs.Double -p 'data: 0.0'` |
| Forward limit | `gz topic -t /model/glider_nautilus/joint/ACU_pitch_joint/0/cmd_pos -m gz.msgs.Double -p 'data: 0.05975'` |

### ACU roll (rad)

| Action | Command |
|---|---|
| −30° | `gz topic -t /model/glider_nautilus/joint/ACU_roll_joint/0/cmd_pos -m gz.msgs.Double -p 'data: -0.5236'` |
| Centre | `gz topic -t /model/glider_nautilus/joint/ACU_roll_joint/0/cmd_pos -m gz.msgs.Double -p 'data: 0.0'` |
| +30° | `gz topic -t /model/glider_nautilus/joint/ACU_roll_joint/0/cmd_pos -m gz.msgs.Double -p 'data: 0.5236'` |

---

## 6. Monitoring

| What | Gazebo | ROS 2 |
|---|---|---|
| Bladder volume | `gz topic -e -t /model/glider_nautilus/buoyancy_engine/current_volume` | `ros2 topic echo /model/glider_nautilus/buoyancy_engine/current_volume` |
| Depth (z, m, up is +) | `gz topic -e -t /model/glider_nautilus/odometry` | `ros2 topic echo /model/glider_nautilus/odometry --field pose.pose.position.z` |
| Full pose and twist | `gz topic -e -t /model/glider_nautilus/odometry` | `ros2 topic echo /model/glider_nautilus/odometry` |
| Joint states | `gz topic -e -t /world/oceans_waves/model/glider_nautilus/joint_state` | `ros2 topic echo /world/oceans_waves/model/glider_nautilus/joint_state` |
| Oil mass position | see [section 4](#how-to-check-it-is-moving), step 2 | `ros2 topic echo /world/oceans_waves/model/glider_nautilus/joint_state --field position` (order as in `name`) |

The joint-state message covers: `ACU_pitch_joint`, `ACU_roll_joint`,
`oil_transfer_joint`, and the fixed joints `bladder_joint`, `LeftWing_joint`,
`RightWing_joint`, `oil_tank_mass_joint`, `forward_trim_weight_joint` and
`aft_trim_weight_joint`.

### Listing topics

```bash
gz topic -l | grep glider_nautilus          # Gazebo side
ros2 topic list | grep -E 'bcu|glider'      # ROS side
gz topic -i -t TOPIC                        # who publishes/subscribes (Gazebo)
ros2 topic info -v TOPIC                    # who publishes/subscribes (ROS)
```

---

## 7. Model notes

### Buoyancy balance

The BuoyancyEngine adds `fluid_density * g * (V - neutral_volume)` of lift.
With `<neutral_volume>` at `0.001`, the bladder adds nothing at 1 L. The hull
(53.00 kg displaced) and all link masses (54.00 kg) are balanced so the
vehicle is neutral at **V = 2.0 L**. Over the bridge's 10–2450 mL range,
the net vertical force runs from about −19.5 N (sinking) to +4.4 N (rising).
**If you change any mass or `neutral_volume`, re-check this balance.**

### Bladder floor: physical, not operational

The bridge's lower clamp is `rig.plant.bladder_min_m3 = 1.0e-5` (10 mL),
set in the scenario YAML (`nominal.yaml`, `baseline.yaml`) and in
`PlantSpec`. It sits just above the physical empty (0) on purpose: **the
simulation models the plant, and how far to drain is the control stack's
decision** (`bcu_node`'s tank-limit guard). It used to be 1.0 L (the deepest
lake-test excursion), which quietly did the control stack's job for it.

The synthesized tank pressure (`/bcu/pressure`) is unchanged above about
0.97 L. Below that it stays at the calibrated "tank full" reading
(190 kPa), which is where the control stack's guard will stop draining. At
startup the bridge logs a `gaslaw tank map ... output clamped` warning
about this; it is expected.

### Topic names and ROS 2

Gazebo's default joint-controller topics contain a `/0/` segment. ROS 2
rejects names with a segment starting with a digit, so any joint that a ROS
bridge drives needs a `<sub_topic>` in its `JointPositionController`, as
`oil_transfer_joint` has. **The ACU joints still use the default and will
need the same change before an ACU bridge can drive them.**

---

## 8. Not available yet

| Item | Status |
|---|---|
| ACU bridge (`/acu/pitch`, `/acu/roll` → joints) | Not written; drive the ACU joints with `gz topic` ([section 5](#5-direct-gazebo-commands-no-bridge)) |
| IMU sensor | Not in the current SDF; `/model/glider_nautilus/imu` and `/imu` stay silent |
| Sea-pressure sensor | Not in the current SDF; `/model/glider_nautilus/sea_pressure` and `/external/pressure` stay silent |
| `HeaveAugmentPlugin` | Not in the current SDF |

---

## 9. Troubleshooting

| Symptom | Likely cause |
|---|---|
| `/bcu/volume` doesn't change after an RPM command | Motor valve closed: publish `/bcu/valves` `1`. Or the bridge hasn't had Gazebo's first volume reading yet (world paused?) |
| `/bcu/volume` stuck at 10 or 2450 | At the bridge's clamp; `/bcu/flow_rate` will read 0 |
| Oil mass sits at link x ≈ 0.375 and never moves | That's the correct spawn position. Either `bcu_sim_bridge` isn't running or the pump isn't moving oil (valve closed?). If the bladder *does* change, your Gazebo was started before the oil topic was added to `robot_config.py`: restart `dave_robot.launch.py` ([section 4](#how-to-check-it-is-moving), step 3) |
| Oil mass seems frozen while pumping | It only moves ≈2.4 mm/s; check the number ([section 4](#how-to-check-it-is-moving)) |
| Manual `gz topic` bladder/oil commands snap back | `bcu_sim_bridge` is running and owns those topics |
| Nothing moves at all | World is paused: unpause it ([section 2](#2-starting-the-simulation)) |
| A ROS node crashes with `topic name token must not start with a number` | You used a `/0/` Gazebo topic from ROS; see [section 7](#7-model-notes) |
| `gaslaw tank map ... output clamped` warning at bridge startup | Expected with the 10 mL floor ([section 7](#7-model-notes)) |
| Joint states or odometry missing | Check that `JointStatePublisher` / `OdometryPublisher` are still in `model.sdf` |
