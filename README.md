# SoftWorld

SoftWorld is a ROS 2 Humble package for simulating a constant-curvature,
multi-disc soft limb in NVIDIA Isaac Sim. The active **working** configuration
contains one physical leader limb in Isaac Sim, six simulated strain gauges,
and an RViz model reconstructed from the live sensor readings.

The previous configuration with both leader and follower limbs in Isaac Sim is
retained as a backup.

## System overview

```text
Position or torque command
          |
          v
Isaac Sim leader limb
          |
          v
Six pose-based strain gauges
          |
          v
Curvature reconstruction
          |
          v
/joint_states -> robot_state_publisher -> /tf -> RViz limb
```

The RViz limb does not receive the leader's command messages. Its shape is
calculated from sensor measurements, so moving the Isaac Sim limb manually
while simulation is running also updates the RViz model.

## Requirements

- Ubuntu 22.04
- ROS 2 Humble
- NVIDIA Isaac Sim 4.5.0 (location configured with `ISAAC_SIM_PATH`)
- A working NVIDIA driver and display
- `colcon`
- ROS packages `rviz2`, `robot_state_publisher`, `tf2_ros`, `sensor_msgs`,
  and `std_msgs`
- Python 3 Matplotlib with the Tk backend
- Python 3 SciPy for the constrained minimum-energy circle solver

For a standard ROS 2 Humble installation, source:

```text
/opt/ros/humble/setup.bash
```

If ROS was built from source, replace that path with the `setup.bash` in that
ROS installation. Do not copy another user's absolute home-directory path.

Set the Isaac Sim installation directory before launching. For example:

```bash
export ISAAC_SIM_PATH="$HOME/isaacsim"
```

The working launch defaults to `$HOME/isaacsim` when this variable is omitted.

For a standard binary ROS 2 Humble installation, install the additional
packages with:

```bash
sudo apt update
sudo apt install python3-colcon-common-extensions python3-matplotlib \
  python3-tk python3-scipy ros-humble-rviz2 ros-humble-robot-state-publisher \
  ros-humble-tf2-ros ros-humble-sensor-msgs ros-humble-std-msgs
```

## Build

### Preparing the ZIP archive

The sender should create the archive from the directory containing the
`soft_world` folder. Do not include generated ROS build products because they
can contain absolute paths and symlinks from the original computer:

```bash
zip -r soft_world.zip soft_world \
  -x 'soft_world/build/*' \
     'soft_world/install/*' \
     'soft_world/log/*' \
     'soft_world/**/__pycache__/*' \
     'soft_world/.pytest_cache/*'
```

The source scripts, launch files, Python package, USD assets, `package.xml`,
`setup.py`, and this README must remain in the archive.

### Extracting and building

Place `soft_world.zip` in the directory where the project should live, then
extract it. The archive should produce a folder named `soft_world`:

```bash
unzip soft_world.zip
cd soft_world
export SOFT_WORLD_WS="$PWD"
```

`SOFT_WORLD_WS` records the extracted location without assuming a user name
or home-directory layout. Then build the package:

```bash
cd "$SOFT_WORLD_WS"
source /opt/ros/humble/setup.bash
colcon build --packages-select soft_world
source install/setup.bash
```

Source both setup files in every new terminal:

```bash
source /opt/ros/humble/setup.bash
export SOFT_WORLD_WS="/path/where/you/extracted/soft_world"
cd "$SOFT_WORLD_WS"
source install/setup.bash
```

## Launch the working system

```bash
cd "$SOFT_WORLD_WS"
source /opt/ros/humble/setup.bash
source install/setup.bash
export ISAAC_SIM_PATH="$HOME/isaacsim"
ros2 launch soft_world soft_world_working.launch.py
```

This starts:

- the leader limb in Isaac Sim;
- `robot_state_publisher` with the generated limb description;
- the static transform `map -> soft_limb_disk_00`;
- RViz2 with incompatible Snap paths removed from its environment;
- the Matplotlib window containing all six live strain-gauge graphs.

The limb starts with zero bend targets. Start a controller only after the
simulation has loaded.

The six-disc working limb now has a 125 mm base-to-tip centerline: five
25 mm intervals, with a 20 mm clear gap between 5 mm-thick discs. Runtime
base stiffness is 6400 and damping 240; split A/B joint gains remain twice
the base values. Body damping,
gravity compensation, solver settings, sensor topics, and graphing are retained.
The original twelve-disc USDs remain unchanged for backup; the launch loads
the dedicated six-disc hanging USD directly, without runtime disc removal.

## Display the limb in RViz

The working launch opens RViz automatically.

1. Expand **Global Options** and set **Fixed Frame** to `map`.
2. Click **Add** at the bottom of the Displays panel.
3. Select **RobotModel** and click **OK**.
4. Expand the new **RobotModel** display.
5. Confirm **Description Source** is `Topic`.
6. On **Description Topic**, double-click the value cell on the right and
   enter `/robot_description`.
7. Ensure **Visual Enabled** is checked.

The Description Topic row can be expanded to show QoS settings, but expanding
it does not edit the topic. If its value cell is hidden, drag the divider
between the property and value columns toward the left.

If the model is outside the view, select RobotModel, press `F`, and zoom with
the mouse wheel. The expected model is a downward chain of 6 discs with a
blue base, gray body, orange one-third gauges, and cyan two-thirds gauges.
In Isaac Sim the free final disc is red. The RViz reconstruction currently
renders that final disc gray; this color difference is not a tracking error.

## Position control

For the six-disc limb, use **`control_soft_limb_working.py`**, not
`control_soft_limb.py`. The original controller is a preserved twelve-disc
backup: it divides phi by 11 and previously produced only about 81.8° on five
intervals for a 180° request. The working controller divides by 5: base 36°,
then four serial A/B pairs at 18° per joint. The final (sixth) disc is
`Disk_05`, because numbering starts at zero. Stop old controllers before
starting the working controller; do not run both together.

The working loader now also recognizes the original position controller's
complete twelve-disc publisher topology and converts its joint bend targets
by 11/5 before applying the six-disc limits. A warning reports this conversion.
It does not rescale the six-disc working controller, manual joint commands,
or hybrid torque. If duplicate controllers share the same node name, conversion
is ambiguous: stop the duplicates rather than relying on automatic conversion.
After changing loader code, rebuild with `colcon build --packages-select soft_world`,
source `install/setup.bash` in both terminals, and restart the simulator.

From the extracted repository root, after rebuilding and sourcing the install:

```bash
ros2 launch soft_world soft_world_working.launch.py
```

In another sourced terminal, from that same repository root:

```bash
python3 scripts/control_soft_limb_working.py --ros-args \
  -p phi_position:=180.0 -p theta_position:=0.0
```

The working loader rejects assets that do not contain exactly six discs,
and uses an explicitly ordered six-disc view and explicit `Disk_05` tip.

In a second terminal:

```bash
cd "$SOFT_WORLD_WS"
source /opt/ros/humble/setup.bash
source install/setup.bash
python3 scripts/control_soft_limb_working.py --ros-args \
  -p phi_position:=10.0 \
  -p theta_position:=90.0
```

- `phi_position`: total bend magnitude in degrees.
- `theta_position`: bend direction around the limb in degrees.

The total bend is distributed over 5 disc intervals. Each dual-D6 A/B joint
receives half of its interval angle. The requested angle stays as the PhysX
drive target while the acceleration drive generates mass-dependent corrective
torque from position and velocity error. Targets ramp at no more than 30°/s to
avoid exciting flexible modes. Because each later physical joint combines its
A and B compatibility commands, each half ramps at 15°/s; their sum therefore
matches the base joint's 30°/s rate. All five physical intervals consequently
advance together instead of bending segment by segment. Change parameters
while running with:

```bash
ros2 param set /soft_limb_position_controller phi_position 15.0
ros2 param set /soft_limb_position_controller theta_position 180.0
```

Run only one soft-limb controller at a time.

The current position source default is `phi_position=90.0` and
`theta_position=0.0`. Supplying explicit command-line parameters is therefore
recommended. The hybrid script defaults to `0.0 N·m`, so it does not actuate
the limb automatically; pass `phi_torque` explicitly for a reproducible
experiment.

The position controller accepts total phi up to ±180°. At 180° the five
intervals each receive 36°: the base D6 receives 36°, and each later serial
A/B joint receives 18°. Physical X/Y joint limits are ±80° to accommodate
the extended torque-admittance range. Larger position requests are clamped;
theta still selects directions around the full circumference.

Commanded phi is the orientation change between the base and tip discs, not
the angle of the straight base-to-tip chord. For an ideal 90° circular arc,
the tip disc rotates 90° while that chord lies at approximately 45°.

Verify the physical response with:

```bash
ros2 topic echo /soft_limb/measured_tip/phi
ros2 topic echo /soft_limb/measured_tip/theta
ros2 topic echo /soft_limb/measured_tip/orientation
```
## Hybrid torque/direction control (calibrated admittance)

```bash
cd "$SOFT_WORLD_WS"
source /opt/ros/humble/setup.bash
source install/setup.bash
python3 scripts/control_soft_limb_hybrid_working.py --ros-args \
  -p phi_torque:=0.5 \
  -p theta_position:=90.0
```

- `phi_torque`: torque-command input in N·m for the calibrated admittance.
- `theta_position`: bend direction in degrees.

The working hybrid controller is a calibrated torque-to-curvature admittance
controller. It accepts torque in N·m and maps the requested quasi-static
equilibrium bend linearly:

```text
total phi = 180 degrees * torque / 1.0 N*m
```

Consequently, 0.1, 0.5, and 1.0 N·m request approximately 18°, 90°, and
180°. Negative torque reverses the bend. The command is clamped to ±1.0 N·m,
so larger magnitudes cannot request a bend beyond 180°. This is a 100×
rescaling of the command interface; the simulated
equilibrium behavior is unchanged. The range corresponds to approximately
0--10.2 kgf·cm and is easier to compare with compact actuator ratings, but it
is not a measured torque requirement for the physical limb.
Headless Isaac regressions measured 18.0000°, 90.0000°, and 179.9999° at
those three commands, with equal bend across all five intervals.
An explicit 1.5 N·m over-limit regression was clipped to 1.0 N·m and measured
179.9999°, confirming that the active controller cannot request more than 180°.

Measured phi is now the sum of the local bend vectors between adjacent discs.
A single base-to-tip quaternion uses the shortest rotation and would fold
angles above 180° back toward zero. The active controller is now intentionally
limited to 180°.

This is not raw open-loop torque actuation and it is not a physical
torque-versus-angle calibration. The acceleration drives enforce the uniform
constant-curvature equilibrium derived from the torque command. This behavior
was selected because raw body torque depended strongly on gravity and joint
inertia and did not reproduce the position-controlled constant-curvature shape.
The former 1000 N·m example was also far beyond the useful range and forced
joints against their limits. The USD still contains the historical serial A/B
joints for compatibility, but the loader deactivates those constraints and
creates one direct D6 joint per disc interval before PhysX initializes. The
loader vector-sums the two legacy A/B half-angle commands into that direct
joint's full interval target. This removes the serial pair's former
52° ceiling. A prior development configuration demonstrated a repeatable 270°
result, but the active working controller now stops at 180°. The virtual helper
links are retained as kinematic compatibility objects.

While a nonzero torque command is active, bend-position callbacks are ignored;
this prevents a stale position controller from cancelling torque at 20 Hz.
The loader warns once when it rejects such a position command. Publish zero
torque before returning to position control. Running one controller at a time
is still required for reproducible experiments.

## Constant-curvature convention

Theta chooses the bending plane; it is not physical twist. Z twist is locked.
The controller uses the Webster–Jones convention:

```text
rotX = -phi * sin(theta)
rotY =  phi * cos(theta)
```

Theta wraps around the circumference. For example, 0°, 90°, 180°, and 270°
select four transverse bending directions.
This two-axis drive mapping is approximate at large diagonal bends. A headless
180° test at theta=0 measured 179.9996° with a steady final angle; at theta=45°
it measured about 178.93° but retained about 10.25° of full tip-orientation error.
Exact large-angle diagonal constant-curvature tracking remains a limitation.

## ROS 2 interface summary

The supplied control scripts publish at 20 Hz. The simulator node
`/soft_limb_command_subscriber` consumes:

| Joint group | Position mode | Hybrid mode |
|---|---|---|
| Base | `/soft_limb/pair_00/base/roll/position`, `/yaw/position` | `/soft_limb/pair_00/base/roll/torque`, `/yaw/position` |
| A half, pairs 01–04 | `/soft_limb/pair_XX/d6_a/roll/position`, `/yaw/position` | `/soft_limb/pair_XX/d6_a/roll/torque`, `/yaw/position` |
| B half, pairs 01–04 | `/soft_limb/pair_XX/d6_b/roll/position`, `/yaw/position` | `/soft_limb/pair_XX/d6_b/roll/torque`, `/yaw/position` |

Normal operation should use the supplied controller parameters rather than
publishing all of these low-level topics individually.

## Simulated strain gauges

| Station | Disc | Circumferential positions | Color |
|---|---:|---|---|
| `one_third` | `Disk_02` | 0°, 120°, 240° | Orange |
| `two_thirds` | `Disk_03` | 180°, 300°, 60° | Cyan |

The second ring is offset 180° from the first. Since each ring repeats every
120°, this is visible geometrically as a 60° stagger.

For six discs, the exact thirds fall between discs. These rings are on the
nearest symmetric pair at 40% and 60% of the base-to-tip centerline. Topic
station names are preserved for compatibility.

Readings are calculated from live disc poses, not control targets. They respond
to position control, torque control, gravity/contact, and manual manipulation.

### Sensor topics

```text
/soft_limb/sensors/<station>/strain
/soft_limb/sensors/<station>/orientation
/soft_limb/sensors/<station>/phi
/soft_limb/sensors/<station>/theta
/soft_limb/sensors/<station>/gauge_1/strain
/soft_limb/sensors/<station>/gauge_2/strain
/soft_limb/sensors/<station>/gauge_3/strain
/soft_limb/sensors/<station>/bridge_voltage
/soft_limb/sensors/<station>/bridge_valid
/soft_limb/sensors/<station>/gauge_1/bridge_voltage
/soft_limb/sensors/<station>/gauge_1/bridge_valid
```

- `strain`: three-element `Float64MultiArray` in microstrain.
- `orientation`: relative quaternion `[w, x, y, z]` from the base.
- `phi`: measured bend magnitude in degrees.
- `theta`: measured bend direction in degrees.
- `bridge_voltage`: three ideal quarter-bridge outputs in volts.
- `bridge_valid`: three values, where `1.0` is within the configured foil-gauge
  and DAQ range and `0.0` is outside it. Individual gauge validity is also
  available as a `Bool` topic.

Inspect the streams with:

```bash
ros2 topic echo /soft_limb/sensors/one_third/strain
ros2 topic echo /soft_limb/sensors/two_thirds/orientation
ros2 topic echo /soft_limb/sensors/one_third/bridge_voltage
ros2 topic echo /soft_limb/sensors/one_third/bridge_valid
ros2 topic echo /joint_states --once
ros2 topic echo /robot_description --once
ros2 topic echo /tf --once
```

### Live strain graphs

The working launch starts `plot_strain_gauges_working.py`, which displays six
independent plots in a two-by-three window. The top row is the one-third ring,
the bottom row is the two-thirds ring, the horizontal axis is a rolling
20-second window, and the vertical axis is microstrain (µε).

To run only the plotter manually after starting the simulation:

```bash
cd "$SOFT_WORLD_WS"
source /opt/ros/humble/setup.bash
source install/setup.bash
python3 scripts/plot_strain_gauges_working.py
```

The microstrain is a kinematic emulation derived from live disc poses and the
assumed 20 mm gauge radius. It is suitable for reconstruction and controller
testing, but is not a calibrated prediction for a particular physical gauge,
material, or adhesive system.

### Virtual Wheatstone-bridge voltage

Each of the six existing virtual gauges now also feeds an ideal independent
quarter-Wheatstone bridge. The current research assumptions are a 350 ohm foil
gauge, nominal gauge factor 2.0, and 2.5 V excitation. For the simulated
surface strain `epsilon`, the output is:

```text
Vout = -Vexc * (GF * epsilon) / (4 + 2 * GF * epsilon)
```

The sign depends on which bridge arm the physical gauge occupies; this working
convention must be retained or changed consistently in hardware and ROS. A
second six-graph window opens with output volts. It plots the ideal circuit
value even when the reading is invalid; inspect the `bridge_valid` topic before
interpreting a value as hardware-feasible.

At compressive strain of $-50\%$, the ideal active-gauge resistance reaches
zero and the ROS bridge-voltage topic becomes `NaN`; this is intentionally not
presented as a valid electrical measurement. To prevent Matplotlib from making
the trace disappear, the voltage graph alone displays non-finite samples at
the dashed +1.25 V (`Vexc/2`) invalid-model boundary and logs a warning. The
underlying ROS value remains `NaN`, and `bridge_valid` remains false. Voltage
plots use 0.02 V minimum padding instead of the strain plot's 1.0-unit padding,
so finite changes between 1.0 and 1.25 V remain visible.

`bridge_valid=1.0` currently requires both `abs(epsilon) <= 3%` and
`abs(Vout/Vexc) <= 25 mV/V`. These are deliberately conservative nominal foil
gauge/DAQ assumptions, not a purchased part's calibration. The current limb's
high-bend virtual strains can exceed this range, so its voltage output is a
virtual circuit model until a physical limb material, mounting layer, selected
gauge, and DAQ are validated.
adhesive layer, or limb material.

### RViz reconstruction

The two gauge rings reconstruct local X/Y curvature. Curvature is interpolated
over 5 intervals. Each RViz interval uses an exact symmetric circular-arc
transform: direction rotation, half-spacing translation, bend rotation,
half-spacing translation, and inverse direction rotation. This uses 15 RViz
joints and makes the extended radial disc lines share a common curvature
center when the measured curvature is constant. Arbitrary shapes between the
two stations are still approximated because two measurement sections cannot
uniquely determine every possible deformation along the limb.

## Three-module hanging snake (`soft_3_working`)

The next working configuration places three six-disc modules in series. It has
18 physical discs, 15 actuated bending intervals, two rigid inter-module
connectors, three independent phi-torque inputs, three independent theta
directions, and 18 virtual strain gauges (six per module). The first disc is
fixed in the air, so the complete chain hangs under gravity.

Build and launch it from the extracted repository root:

```bash
cd "$SOFT_WORLD_WS"
source /opt/ros/humble/setup.bash
colcon build --packages-select soft_world
source install/setup.bash
export ISAAC_SIM_PATH="$HOME/isaacsim"
ros2 launch soft_world soft_3_working.launch.py
```

This launch starts both Isaac Sim and the Matplotlib window containing all 18
live bridge-voltage graphs. The plotter may appear before Isaac Sim finishes
loading; its traces begin updating as soon as the simulator publishes sensor
data. Do not start a second voltage plotter unless a separate window is
intended.

In a second sourced terminal, publish one torque and direction pair for each
module. For example:

```bash
python3 scripts/control_soft_3_working.py --ros-args \
  -p module_1_phi_torque:=0.50 -p module_1_theta_position:=0.0 \
  -p module_2_phi_torque:=0.75 -p module_2_theta_position:=90.0 \
  -p module_3_phi_torque:=1.00 -p module_3_theta_position:=-90.0
```

Each module uses the same active single-module mapping,
`phi = 180 degrees * torque / 1.0 N*m`, with torque limited to plus or minus
1.0 N*m and bend magnitude limited to 180 degrees per module. The five
interval targets inside a module advance together. Theta selects its bending
direction independently of the other two modules.

Commands use these topic pairs:

```text
/soft_snake/module_1/phi_torque
/soft_snake/module_1/theta_position
/soft_snake/module_2/phi_torque
/soft_snake/module_2/theta_position
/soft_snake/module_3/phi_torque
/soft_snake/module_3/theta_position
```

Measured module bend and direction are available under
`/soft_snake/module_N/{measured_phi,measured_theta}`. Sensor topics use
`/soft_snake/module_N/sensors/{one_third,two_thirds}/gauge_G/` followed by
`strain`, `bridge_voltage`, or `bridge_valid`, where `N` and `G` are 1--3.
This gives 18 channels for each reported sensor quantity.

### Minimum-energy horizontal tip circle

The new circular-path launch starts the three-module simulator, all 18 voltage
plots, and the minimum-energy circle controller together:

```bash
cd "$SOFT_WORLD_WS"
source /opt/ros/humble/setup.bash
source install/setup.bash
export ISAAC_SIM_PATH="$HOME/isaacsim"
ros2 launch soft_world soft_3_circle_working.launch.py
```

The default path is a horizontal circle centered on the fixed base axis:

- limb base-to-tip centerline length: `0.425` m (17 disc pitches);
- radius: `0.2125` m, exactly half the modeled limb length;
- world height: `0.40` m;
- one revolution: `54.0` s;
- initial settling time: `6.0` s.

Change those values through launch arguments:

```bash
ros2 launch soft_world soft_3_circle_working.launch.py \
  circle_radius_m:=0.2125 \
  circle_height_m:=0.40 \
  circle_period_s:=54.0 \
  settle_seconds:=6.0
```

Do not run `control_soft_3_working.py` at the same time, because it publishes
to the same module command topics.

The model includes all 15 constant-curvature intervals and both rigid
inter-module connector spans. At startup it solves

```text
minimize  0.5 * sum(weight_i * torque_i^2)
subject to modeled tip radius = requested radius
           modeled tip height = requested height
           |torque_i| <= 1.0 N m
```

It then holds the optimized torque magnitudes constant and rotates the common
bending plane around the vertical axis. Rotational symmetry therefore keeps
the modeled radius, height, and energy proxy constant around the circle. For
the default 212.5 mm radius at 0.40 m height, the solution is approximately
`[0.12543, 0.12008, 0.04245]` N m for modules 1--3. The radius is derived as
`0.5 * (3 * 5 + 2) * 0.025 m`, so it includes all 15 actuated intervals and
both connector spans. The initial shape settles
before angular motion begins.

Monitor the actual and requested path with:

```bash
ros2 topic echo /soft_snake/tip/world_position
ros2 topic echo /soft_snake/circle/target_tip_position
ros2 topic echo /soft_snake/circle/tip_position_error
ros2 topic echo /soft_snake/circle/normalized_command_energy
```

This is a normalized command/elastic-energy proxy based on the existing
torque-to-bend mapping. It is not measured electrical energy, actuator work,
or calibrated mechanical energy in joules. A slower circle reduces dynamic
motion, but true hardware minimum-energy control will require actuator power
and material-loss measurements.

The bounded headless regression can be repeated with:

```bash
source /opt/ros/humble/setup.bash
"$ISAAC_SIM_PATH/python.sh" scripts/verify_soft_3_circle_working.py
```

The recorded default regression passed with a 212.34 mm mean radius, 0.76 mm
radius peak-to-peak variation, 0.39987 m mean height, 0.71 mm height
peak-to-peak variation, 27.25 mm RMS time-indexed target error, and a maximum
command of 0.12543 N m. The trajectory completed one full revolution. These are current
simulation results, not physical-hardware validation.

Open all 18 strain plots in another sourced terminal:

```bash
python3 scripts/plot_soft_3_working.py
```

To open an additional bridge-voltage plot window manually:

```bash
SOFT_SNAKE_PLOT_SIGNAL=bridge_voltage \
  python3 scripts/plot_soft_3_working.py
```

The headless three-module regression can be repeated with:

```bash
"$ISAAC_SIM_PATH/python.sh" scripts/verify_soft_3_working.py \
  --torques 0.5 0.75 1.0 --thetas 0 90 -90 --seconds 12
```

The verified run measured 90.0047, 134.9999, and 179.9999 degrees for the
three modules, respectively, reported all 18 sensor publishers, and passed
the synchronized-interval and rigid-connector checks. These are simulation
results for the implemented admittance law, not hardware torque calibration.

The generated asset is `usd/soft_3_working.usd`. Regenerate it only through
Isaac Sim's Python environment:

```bash
"$ISAAC_SIM_PATH/python.sh" scripts/soft_3_working.py
```

The three-module loader selects Isaac Sim's **Grey Studio** viewport light rig
and uses the same rig for documented simulation screenshots.

## In-simulation follower backup

The earlier physical follower is preserved in:

```text
scripts/load_soft_limb_in_simulation_working.py
launch/soft_world_in_simulation_working.launch.py
```

Run the backup with:

```bash
cd "$SOFT_WORLD_WS"
source /opt/ros/humble/setup.bash
source install/setup.bash
ros2 launch soft_world soft_world_in_simulation_working.launch.py
```

## Troubleshooting

### RViz reports a GLIBC or `libpthread` symbol error

Snap-installed VS Code can inject incompatible Core20 GTK/GIO paths. The
working launch removes them automatically. For manual RViz startup use:

```bash
env -u SNAP \
  -u SNAP_LIBRARY_PATH \
  -u GTK_PATH \
  -u GIO_MODULE_DIR \
  XDG_DATA_DIRS=/usr/local/share:/usr/share:/var/lib/snapd/desktop \
  rviz2
```

Warnings about `canberra-gtk-module` are harmless.

### RViz says `Frame [map] does not exist`

Restart the working launch. It starts `soft_limb_map_transform`. Verify it:

```bash
ros2 run tf2_ros tf2_echo map soft_limb_disk_00
```

### RobotModel does not appear

Verify RViz uses `map` and `/robot_description`, then check:

```bash
ros2 topic echo /robot_description --once
ros2 topic echo /joint_states --once
ros2 topic echo /tf --once
```

### Strain plots are missing or empty

If the window does not open, check the launch terminal for a Tk or Matplotlib
error and install `python3-matplotlib python3-tk`. If it opens without data,
make sure Isaac Sim is playing and check both streams:

```bash
ros2 topic hz /soft_limb/sensors/one_third/strain
ros2 topic hz /soft_limb/sensors/two_thirds/strain
```

### Limb bends without starting a controller

A controller can survive a closed VS Code window and continue publishing its
last command. Inspect active nodes and processes:

```bash
ros2 node list
pgrep -af 'control_soft_limb'
```

Normally there should be no `soft_limb_position_controller` or
`soft_limb_hybrid_controller` before you start one. Stop only the confirmed
stale PID:

```bash
kill <PID>
```

### Launch cannot find a script

```bash
cd "$SOFT_WORLD_WS"
source /opt/ros/humble/setup.bash
colcon build --packages-select soft_world
source install/setup.bash
```

### Python cannot import Isaac Sim modules

Run simulation and USD generator scripts through
`$ISAAC_SIM_PATH/python.sh`. The normal system Python does not include modules
such as `pxr` and `isaacsim`.

## Soft quadruped

The active working quadruped retains the old 12-disc grounded robot's USD,
positions, `INITIAL_HEIGHT = 1.0`, attachments, locked body, split D6 joints,
drive stiffness/damping, friction, solver settings, and camera. The one
authorized mounting configuration keeps the left legs at 180 degrees about
their local length axes and applies an additional 180-degree turn to the right
legs, giving the right legs a net 360-degree rotation. The simulator maps phi
torque to a slewed equilibrium bend target while theta remains position
controlled. Linear damping 5.0 and angular damping 25.0 are applied to the
quadruped rigid bodies. For an immensely stiff, high-pressure-like response,
the torque-command slew is 10.0 N m/s, theta target speed is 120 degrees/s,
roll stiffness/damping are 20,000,000/42,000, and yaw stiffness/damping are
30,000,000/51,000. Relative to the preceding pressure-like configuration,
stiffness was multiplied by four while damping was doubled. In the simplified
second-order interpretation, this doubles natural frequency while retaining a
similar nominal damping ratio. The superseded six-disc quadruped was
overwritten as requested.
The active quadruped uses 120 Hz physics and 60 Hz rendering. The former
240 Hz physics rate made the five-limb, 12-disc model expensive to display and
could make GUI motion appear slower than real time. The 120 Hz setting and
24/6 position/velocity solver iterations reduce that workload while preserving
the damped joint and contact model. The GUI renders once per two physics steps,
enforcing the intended 60 Hz display target instead of issuing 120 render calls
per simulated second.

Build and launch the working quadruped:

```bash
cd "$SOFT_WORLD_WS"
source /opt/ros/humble/setup.bash
colcon build --packages-select soft_world
source install/setup.bash
ros2 launch soft_world soft_quadraped_working.launch.py
```

In another sourced terminal, start its hybrid controller. This example applies
0.1 N·m to the front-left phi input and holds its theta at 5 degrees:

```bash
cd "$SOFT_WORLD_WS"
source /opt/ros/humble/setup.bash
source install/setup.bash
python3 scripts/control_quadraped_working.py --ros-args \
  -p front_left.phi_torque:=0.1 \
  -p front_left.theta:=5.0
```

Parameters follow `<limb>.phi_torque` and `<limb>.theta`, where `<limb>` is
`front_left`, `front_right`, `rear_left`, `rear_right`, or `body`. The left
legs have a net 180-degree axial rotation and the right legs a net 360-degree
rotation after their additional turn. Neutral theta remains zero. Use positive
torque on all four legs for the downward-bending standing posture. Phi torque is
clipped to ±1.0 N·m and mapped by the simulation admittance law so that 1.0 N·m
requests 180 degrees total bend, distributed over the 11 intervals. This is a
command scaling, not calibrated raw physical torque. Theta remains a held
position command. Default leg torque is +0.50 N·m, default theta and body
torque are zero, and body bending remains locked.

Each leg now closes an outer bend loop around the equilibrium targets. The
measured bend is accumulated from the relative orientations of its 12 discs,
low-pass filtered, and compared with `180 degrees * torque / 1.0 N·m`. A
bounded PI correction (`Kp = 1.2`, `Ki = 4.0 /s`, maximum correction 90
degrees) raises the internal equilibrium target to compensate gravity and
contact loading. The maximum compensated total target is 250 degrees, keeping
the base-joint share below its 25-degree limit. With the immense-stiffness
tuning, a 600-step, 5-second test measured 89.36, 89.23, 90.07, and 90.03
degrees. At 1200 steps/10 seconds, the four legs measured 89.95, 89.87, 89.34,
and 89.46 degrees for front-left, front-right, rear-left, and rear-right. The
maximum final absolute error was 0.66 degrees. These gains emulate a highly
pressurized stiff actuator response; they are not a calibrated pneumatic
material model.

### Independent torque-controlled quadruped

Run this standalone Isaac Sim model from the repository root.

```bash
cd ~/soft_world
~/isaacsim/python.sh scripts/torque_quadruped_working.py
```

It builds a new free-base articulation in memory, rises from a flat pose
and starts a repeating crawl at five simulated seconds. No ROS setup,
saved limb USD or separate control process is required. Append `--stand`
to hold stance, or `--headless --seconds 17` to test three walking cycles.
Pause then Play resumes the current step. Stop then Play resets the
physics views and starts a fresh stand-up sequence in the same window.

**Pressure-assisted walking and COG tracking**

Run `~/isaacsim/python.sh scripts/torque_quadruped_working.py --pneumatic`
to open Isaac Sim and a separate pressure window. Each leg has three
command traces in kPa over the last ten simulation seconds. Pause freezes
the traces and Stop then Play starts a new history. Closing the plot leaves
the robot running. The window uses Ubuntu's `python3-tk` and also opens
for fixed pressures. Use `--no-pressure-plot` to hide it. Headless runs
skip it automatically.

The default remains direct torque feedback. To use the October 2026 pressure
handoff and record three cycles, choose fresh CSV names and run

```bash
~/isaacsim/python.sh scripts/torque_quadruped_working.py --pneumatic --seconds 17 --pressure-csv air_working.csv --cog-csv cog_working.csv
python3 research_documentation/plot_cog_working.py cog_working.csv walk_path_working
```

The plotter uses NumPy and Matplotlib. It saves PNG and PDF files after
the run, using complete cycles from 5 s onward. Use `--trial 2` after a
Stop and Play restart. [View the recorded path and figure eight](research_documentation/cog_path_working.png).

For a fixed pressure test, supply four triplets in kPa in front-left,
front-right, rear-left, rear-right order. Each triplet follows chamber order
P1, P2, P3. This replaces the walking sequence with a 3.5 s ramp and hold.

```bash
~/isaacsim/python.sh scripts/torque_quadruped_working.py --pressures-kpa 0 150 150 0 150 150 0 150 150 0 150 150
```

Simulation inputs are limited to 0–350 kPa and steering to ±65°. These are
simulation settings only. Fixed tests accept `--no-shape-feedback` to remove
active bend tracking while retaining steering, gravity compensation, damping
and passive stiffness. The robot may lose stance. Automatic walking relies
on per-hinge shape feedback. Pressure dynamics and hardware calibration remain open.

Each of the 60 discs contributes 10 g. The rigid trunk and each leg
weigh 120 g apiece, for a simulated total of 600 g. The foot pads do
not add separate mass. The controller prints the PhysX mass at startup.
The 12-disc legs use 11 bending hinges each. The controller sends bounded
φ torques from joint feedback at 480 Hz. Four axial θ position drives aim
the bending planes. The gait planner in `scripts/torque_gait_working.py`
updates at 120 Hz. It plans a 32 mm stride on level ground. Body sway
continues across all four foot handoffs. Each one-second swing overlaps
the weight shift, with a 0.5-second blend into the first step. Ground contact
and gravity determine the actual motion. Timing is open loop at the gait
level. Each foot uses a 15 mm radius hemispherical pad with a flat base
at the red disc and a rounded ground-facing surface when standing.
PhysX uses the convex hull of that mesh. Self-collision is disabled.

The green sphere tracks the whole robot's center of gravity. The gold line
and dot show its projection on the floor. Cyan connects the centers of
loaded feet at 60 Hz. Expect a triangle during swing and a four-sided
outline when all four pads carry weight. The SUPPORT log reports the COG,
loaded feet and signed edge margin in mm. Positive means inside the outline.

The WALK log reports time, swing index, trunk position, orientation,
vertical pad loads, pad heights and forward coordinates. Leg indices
0 to 3 mean front left, front right, rear left and rear right. A swing
index of -1 means all four feet are commanded in stance. The swing index
identifies the planned leg. Check pad loads to determine actual contact.

### Standalone dynamic reference crawl

#### One front-right step

```bash
cd ~/soft_world
source ~/ros2_humble/install/setup.bash
SOFT_ONE_STEP=1 ~/isaacsim/python.sh scripts/run_dynamic_crawl_working.py
```

Run this alone. The robot stands, transfers its weight, lifts the
front-right foot, swings it toward a 32 mm forward target and lowers it.
After confirmed contact and forward progress, the cyan triangle expands
to the four-foot footprint. The controller eases out of the transfer and
accepts a stable resting region within this new footprint. Orange marks
the original COG for comparison. DONE requires balanced loads, adequate
edge clearance and speed below 3 mm/s for one second. The sequence runs
only once. FAILED or ABORT means a guard stopped the sequence.

#### Transfer only

To stand and move the projected COG into the front-left, rear-left and
rear-right triangle, run this from the ROS-sourced workspace root.

```bash
SOFT_SHIFT_ONLY=1 ~/isaacsim/python.sh scripts/run_dynamic_crawl_working.py
```

This mode waits at least 12 simulated seconds for standing. All four feet
remain commanded in stance. The front-right foot is excluded only from the
triangle calculation. TRANSFER reports signed edge clearance, COG displacement
and maximum horizontal foot drift in mm. No stepping follows.
The angled perspective view draws a cyan triangle through the moving
front-left, rear-left and rear-right Disk_11 centers in 3D at 60 Hz. The orange marker
captures the projected COG at transfer onset. Green tracks the live
projection. The markers overlap before transfer. Only the COG markers are
elevated for visibility. The stability calculation uses the horizontal projection.
The transfer target is the 25.04 mm planar body-center displacement in the
original calibration model from 11 to 12 seconds, before the front-right swing.
The physical controller tracks that magnitude with rearward steering.
HOLD requires one second within 1 mm of the target, with at least
3.5 mm of clearance inside the triangle and planar speed below 5 mm/s.
The controller resumes transfer if the error exceeds 1.5 mm or clearance
drops below 3 mm. It aborts if any foot center moves more than 20 mm,
the four-foot centroid moves more than 5 mm in the horizontal plane,
any filtered foot load falls below 0.2 N or COG height drops over 15 mm.
In a 45 s headless test the COG traveled 25.28 mm and the largest
final individual foot-center displacement was 19.56 mm. The feet can move
inward while loaded, so this test does not demonstrate fixed contacts.
The COG transfer panel reports current versus target distance, peak planar travel and signed
margin in mm. ABORT indicates a gradual return to neutral steering.

For a standing-only test, use the following in a ROS-sourced terminal.

```bash
SOFT_STAND_ONLY=1 ~/isaacsim/python.sh scripts/run_dynamic_crawl_working.py
```

The standing controller increases each leg's bend target under load, then
holds the correction. POSTURE reports mean body disc height in mm, measured
bends in degrees and distal normal loads in N (FL, FR, RL, RR). Body height
differs from the whole-robot center of gravity reported by GAIT.
The robot remains dynamic. The crawl experiment below requests recovery if
any planted foot center moves over 8 mm horizontally from its stance anchor.

Run this experiment from the repository root with the ROS environment sourced.

```bash
~/isaacsim/python.sh scripts/run_dynamic_crawl_working.py
```

The new runner reuses the working quadruped assembly and drives its free
rigid bodies through PhysX. It needs no separate ROS command publisher.
This runner uses 480 Hz physics, 60 Hz rendering and 30 Hz control. The
headless step limit counts physics ticks (480 per simulated second).
Standing-only mode reports the largest one-axis range of any disc center
over one second at physics and display sampling rates after five seconds.
Each JITTER line gives time, phase, body and foot RMS second differences
in mm, then COG height in metres. These values measure changes in motion
at 30 Hz and include intentional acceleration.
The controller samples the reference trajectory for desired foot displacement.
GAIT reports time, mass-weighted center of gravity, filtered normal loads,
signed support margin and the selected foot position. PHASE reports transitions.
TRACE includes the current and projected margin, horizontal COG velocity,
tip position, normal load and bend command. LAND separates motion from
liftoff to first contact from drift during unloading. Check both quantities
before interpreting a phase change as a successful reference step.
Recovery ends the attempt. Repeated physical walking remains unverified.

### Physics crawl experiment

From the workspace root with ROS sourced, run

```bash
SOFT_PHYSICS_WALK=1 ~/isaacsim/python.sh scripts/soft_quadraped_grounded_working.py
```

This mode runs the controller inside Isaac Sim. Close other command publishers.
It uses the dynamic quadruped, ground contact, measured mass-weighted COG,
and filtered distal contact forces. The bend servo remains active alongside
explicit torque couples. Watch the GAIT and PHASE lines. Recovery requests
stance and latches until restart. Forward travel alone can reflect a fall.
Repeatable walking remains experimental.

### Video reference walk in Isaac Sim

From the repository root in a ROS-sourced terminal run

```bash
SOFT_REFERENCE_WALK=1 ~/isaacsim/python.sh scripts/soft_quadraped_grounded_working.py
```

This standalone kinematic preview starts flat, rises in two seconds and repeats
a 12-second crawl. Each foot swings for three seconds while the other
three tip centers stay planted. The body shifts continuously through
foot handoffs. The physics controller retains its original calibration.
No controller is needed. Prescribed USD transforms allow variable disc spacing
and bypass dynamics. For torque experiments use the usual launch without the flag.

### Experimental diagonal trot (November 23, 2026)

Start the quadruped simulator above, stop both manual and crawl controllers,
then run `python3 scripts/control_quadraped_trot_working.py` in the sourced
workspace terminal. The pairs are front-left/rear-right and front-right/rear-left.
There is a five-second minimum four-foot transfer between pairs. Lift/place
ramps take 10 seconds and sweep takes 6 seconds, with inherited command rate limits.
This is an initial interrupted-trot experiment; dynamic stability and forward
locomotion have not been validated. A diagonal line has no positive-area static
support polygon. Distance to that line is only a monitoring heuristic.
Lift requires COG distance below 10 mm; distance above 25 mm, excessive speed,
support-foot elevation, or a 20 mm body drop triggers latched recovery.
Foot heights are contact proxies. Recovery returns toward standing commands;
restart the controller after inspecting the cause. `/quadruped/trot_state`
contains time, pair index, phase index, diagonal distance, COG speed, and count.

### COG-aware static crawl

The working simulator now publishes a mass-weighted whole-robot center of
gravity on `/quadruped/cog` as `[simulation_time, x, y, z]`. It publishes the
ordered distal foot centers on `/quadruped/feet` as `[simulation_time,
front_left_xyz, front_right_xyz, rear_left_xyz, rear_right_xyz]`. Feedback is
produced at 30 Hz from all disc and virtual-link rigid-body masses and poses.
Measured leg bends are published on `/quadruped/bends` as `[simulation_time,
front_left, front_right, rear_left, rear_right]` in degrees.
The measured base pose of every leg is published on `/quadruped/leg_bases` as
`[simulation_time, front_left_xyz_quat, front_right_xyz_quat,
rear_left_xyz_quat, rear_right_xyz_quat]`, using scalar-first `wxyz`
quaternions. This lets the gait controller express foot targets in each
moving leg frame.

Start the simulator with the launch command above. In a second sourced
terminal, run the walking controller instead of the manual standing
controller:

```bash
cd "$SOFT_WORLD_WS"
source /opt/ros/humble/setup.bash
source install/setup.bash
python3 scripts/control_quadraped_walk_working.py
```

Do not run `control_quadraped_working.py` at the same time. The crawl
controller settles the robot, evaluates every possible three-foot support
triangle, selects the safest next swing leg, and executes shift, lift, swing,
place, reload, and recovery phases. The active controller targets the three-foot triangle
incenter and permits at most 100 mm of slowly integrated virtual stance offset,
with actual loaded-pose corrections bounded to ±0.080 N·m and ±3.5 degrees.
It waits 15 seconds in neutral four-foot stance before applying any correction,
and freezes correction whenever the signed stability reserve is adequate. The
selected foot follows a measured lift--advance--lower sequence; the three
stance legs can continue margin regulation during that sequence. The installed Isaac Sim
Spot example was used as an architecture reference: it observes body motion
and the previous action on each physics callback. Its learned rigid-joint
policy was not copied. Instead, this soft controller estimates filtered planar
COG speed and uses zero-slope cubic command ramps plus an independent hard
command-rate limiter. Lift/unload takes 20.0 s, swing takes 6.0 s, placement
takes 20.0 s, and reload adds at least a 1.0 s
confirmation hold. Time values are
minimum hold/ramp times, not phase-completion triggers. Fifteen consecutive 30-Hz
feedback samples must confirm the requested bend, foot motion, and COG speed at
or below 0.015 m/s before the next command is issued. An unconfirmed action is
held indefinitely and produces a diagnostic warning instead of advancing. The
walking-only limits are 0.020 N m/s for torque and 0.20 degrees/s for theta.
The lift target is 0.30 N m (54 degrees), the theta sweep is 0.5 degrees, and
the nominal baby step is 3 mm. When
a leg command falls to 0.40 N m or below, the simulator disables its
weight-bearing PI compensation and clears that leg's integrator. The airborne
leg then tracks one direct constant-curvature equilibrium instead of bouncing
between loaded and unloaded equilibria. Weight-bearing legs retain PI load
compensation. A continuum foot retracts along an arc during unloading, so the
lift confirmation permits a bounded 0.20 m planar arc while still requiring
at least 1.5 mm vertical clearance, a quiet COG, and a safe support margin.

The active pre-lift support margin is strictly positive at +0.020 m. The
in-motion emergency reserve is +0.005 m; a 25 mm drop in settled COG height
also causes immediate foot replacement/recovery. A negative margin is never
accepted for lift. The red `Disk_11` foot on every leg has a dedicated physics
material (`static friction = 3.0`, `dynamic friction = 2.5`, max combine); the
floor uses 1.5/1.2. `/quadruped/walk_state` publishes 20 values:
simulation time, gait/phase indices, support margin, COG xy, support-target xy,
confirmation count, selected-leg bend, selected-foot z, planar COG speed,
selected-leg torque/theta, desired-foot xyz, Cartesian tip error, and active
COG-shift xy.

A bounded 20-s simulated integration run completed five lift/swing/place/
reload cycles without bypassing the support gate. It ended with measured leg
bends of 89.30, 88.46, 90.33, and 90.21 degrees and an observed COG x
displacement of +0.133264 m. That displacement includes coupled settling and
contact effects and is not an isolated locomotion-efficiency measurement. The
large z displacement in that run mainly reflects settling from the authored
1.0 m initial height. Those results used the superseded timer-driven phase
logic. With the active rate-limited slow-motion controller, a bounded 7200-step
(60 simulated second) installed-code test confirmed one complete front-right
shift/lift/swing/place/reload sequence. It then confirmed front-left lift and
swing and entered placement before bounded shutdown. Isaac Sim exited normally
and no timer-only phase advance was observed. This is staged sequential crawl
evidence, not yet a complete repeatable four-leg cycle, dynamic walking,
hardware stability, or validation over every terrain/contact condition.

November 5, 2026 stability regressions rejected the earlier claim that the
robot was walking reliably. The failure image was reproduced as loss of COG
reserve and stance-foot sliding. The old −40 mm lift tolerance was identified
as unsafe. With the active positive-margin controller, one trial locked a
+15.1 mm reserve, completed lift, and entered swing; the +5 mm guard then
replaced the foot before the COG crossed the support boundary. A final bounded
run could establish only +11.4 mm against the active +20 mm requirement, so it
remained in four-foot stance and did not fall. This validates fail-safe gating,
not repeatable walking. The remaining research problem is a body/stance
controller capable of reliably generating the required positive COG reserve.

On November 2, 2026, an additional 12,000-step installed-code trial exposed a
stale walking controller that had remained alive since October 22. Its old
9-field state publisher and commands conflicted with the current 20-field
controller. After stopping only that stale process, the current controller
completed front-left lift, swing, place, and reload, selected front-right, and
entered its lift before bounded shutdown. Isaac Sim exited normally. Before
starting a gait trial, verify that only one walking controller exists:

```bash
pgrep -af control_quadraped_walk_working.py
```

If more than one real Python controller is listed, stop the stale terminal or
process before launching the experiment. Do not blindly kill all Python or ROS
processes.

## Project layout

### Active working files

- `launch/soft_world_working.launch.py` — Isaac Sim, robot-state publisher,
  map transform, and sanitized RViz launch.
- `scripts/load_soft_limb_working.py` — leader physics, command subscriber,
  sensors, curvature reconstruction, and `/joint_states`.
- `scripts/control_soft_limb_working.py` — position controller.
- `scripts/control_soft_limb_hybrid_working.py` — hybrid controller.
- `scripts/plot_strain_gauges_working.py` — six live microstrain graphs.
- `soft_world/robot_description_working.py` — generated 6-disc RViz URDF.
- `usd/soft_limb_hanging_6_disc_working.usd` — active six-disc hanging asset.
- `usd/soft_limb_position_control_6_disc_working.usd` — six-disc position asset.
- `scripts/create_six_disc_assets_working.py` — regenerates both variants using
  Isaac Sim's fully initialized native generators (requires a working GPU).
- `scripts/verify_bend_working.py` — bounded headless physical bend/stability
  verification, using the active loader's drives and compensation.
- `scripts/update_six_disc_geometry_working.py` — updates authored native
  six-disc spacing, anchors, and limits using a USD-enabled interpreter.
- `scripts/soft_limb_hang_working.py` and `scripts/soft_limb_working.py` — USD
  generators.
- `usd/soft_3_working.usd` — active three-module hanging snake asset.
- `launch/soft_3_working.launch.py` — three-module simulator
  launch.
- `launch/soft_3_circle_working.launch.py` — simulator plus minimum-energy
  horizontal circular-tip controller.
- `scripts/load_soft_3_working.py` — three-module physics,
  independent control, measured bends, and 18-sensor publication.
- `scripts/control_soft_3_working.py` — three independent
  phi-torque/theta command pairs.
- `scripts/minimum_energy_circle_working.py` — constant-curvature forward
  model and constrained minimum-command-energy solver.
- `scripts/control_soft_3_circle_working.py` — circular target and optimized
  torque/direction publisher.
- `scripts/test_minimum_energy_circle_working.py` — offline solver and flat
  circle tests.
- `scripts/verify_soft_3_circle_working.py` — bounded Isaac Sim full-circle
  radius, height, tracking, and torque regression.
- `scripts/plot_soft_3_working.py` — 18 strain or bridge-voltage
  plots.
- `scripts/verify_soft_3_working.py` — bounded headless
  three-module regression.
- `scripts/soft_3_working.py` — `soft_3_working.usd`
  generator.
- `launch/soft_quadraped_working.launch.py` — launches the 12-disc hybrid
  quadruped in Isaac Sim.
- `scripts/soft_quadraped_grounded_working.py` — original five-limb 12-disc
  assembly plus phi-torque/theta-position subscribers.
- `scripts/control_quadraped_working.py` — publishes independent hybrid
  commands for the body and four legs.
- `scripts/control_quadraped_walk_working.py` — COG-aware quasi-static crawl,
  adaptive support-triangle selection, and gait diagnostics.

### Backup files

- `scripts/load_soft_limb_in_simulation_working.py` — two-limb Isaac version.
- `launch/soft_world_in_simulation_working.launch.py` — backup launch.

Files without `_working` are preserved older versions.

## Safe shutdown

Stop the controller first with `Ctrl+C`, then stop the launch with `Ctrl+C`.
Closing VS Code may leave terminal processes running. After a forced close:

```bash
ros2 node list
pgrep -af 'control_soft_limb|load_soft_limb|isaacsim'
```

Terminate only a confirmed stale PID.

## Working-file policy

Current development changes belong in files containing `_working`. Files
without `_working` remain unchanged unless shared package infrastructure must
be updated explicitly.
