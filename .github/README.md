# Cascade Lift Robot: Particle Filter Localization

## Before running: confirm or change these exact settings

The line numbers below refer to the current source; confirm the values against
the actual robot before relying on localization.

- **Ports:** confirm motors and Distance Sensors in `src/robot-config.cpp:12-24`,
  then confirm the Inertial Sensor and tracking Rotation Sensor ports in
  `src/main.cpp:53,87`.
- **Starting pose:** change `src/autons.cpp:152` to the robot's actual X, Y
  (inches), and heading (degrees).
- **Distance Sensors:** measure and set positions at `src/autons.cpp:144-147`;
  confirm sensor 1 faces back (`180°`) and sensor 2 right (`90°`) at
  `src/autons.cpp:148-149`.
- **Tracking pod:** measure wheel diameter and signed offset in
  `src/main.cpp:90,95` and `src/particle_filter.cpp:32-33`. The off-center
  rotation correction may have a sign error, so use a near-centerline pod and
  near-zero filter offset until a turn-in-place test confirms it.
- **Field and tuning:** check field dimensions and filter defaults in
  `src/particle_filter.cpp:26-74`.

Allow the Inertial Sensor to finish startup calibration before testing.

This document describes the particle-filter localization code, where its
hardware and tuning values are configured, and how to run its diagnostic
autonomous. The diagnostic reports localization; it does not drive the robot.

> **Before relying on the estimate:** verify that the hardware ports match the
> robot, set the actual starting pose and sensor mounting geometry, and
> calibrate the motion and measurement noise. The values currently in the code
> are starting defaults, not verified measurements of the physical robot.
> A successful build does not verify sensor wiring or localization accuracy.

## Quick start: run the diagnostic autonomous

1. Connect the robot to the V5 Brain and verify that the configured ports
   below match the actual devices.
2. Set the robot's actual starting pose in `particle_filter_test()` in
   `src/autons.cpp`. It currently uses `(12.0, 12.0, 0.0)`.
3. Configure both Distance Sensor mounting positions and verify their angles
   in that same function. The test currently assumes sensor 1 faces backward
   (`180°`) and sensor 2 faces right (`90°`); the explicit positions are
   currently zero placeholders and must be measured.
4. Build and upload the project with the VEX VS Code extension.
5. Before starting autonomous, tap the Brain screen to cycle through the
   choices until **Particle Filter Test** appears (the ninth menu choice).
6. Start autonomous. The screen shows X, Y, heading, estimated standard
   deviations, and effective-sample-size ratio. Move the robot by hand to
   observe the estimate; this routine does not command the drivetrain.

The test loop ends when the competition is no longer enabled in autonomous
mode, then stops the filter task.

## Project file map

Paths below are relative to the project root.

| File | Purpose |
| --- | --- |
| `src/particle_filter.cpp` | Particle initialization, wheel/IMU motion prediction, distance-to-wall likelihoods, weighting, resampling, pose and uncertainty estimates, task lifecycle. |
| `include/particle_filter.h` | Public pose/configuration structures and `ParticleFilter` API. |
| `src/autons.cpp` | `particle_filter_test()`: connects the filter to the configured robot sensors, sets the initial pose, starts the filter, and displays results. |
| `include/autons.h` | Declares the auton routines, including `particle_filter_test()`. |
| `src/main.cpp` | Configures the JAR chassis and inertial/tracking ports, cycles the auton menu, and dispatches the selected auton. |
| `src/robot-config.cpp` | Declares the motors and the two Distance Sensor hardware objects. |
| `include/robot-config.h` | Exports the robot hardware objects for use in other source files. |
| `include/JAR-Template/drive.h` | Declares the JAR `Drive` object, including its public `Gyro` and `R_ForwardTracker` sensor objects. |
| `vex/mkenv.mk` | Build configuration; sets the V5 target and C++11 compiler flags. |
| `.github/README.md` | This configuration and usage guide. |

## Hardware port configuration

The current port assignments in the source are:

| Device | Port | Where configured |
| --- | --- | --- |
| Left front motor | `PORT1` | `src/robot-config.cpp` |
| Left back motor | `PORT2` | `src/robot-config.cpp` |
| Right front motor | `PORT3` | `src/robot-config.cpp` |
| Right back motor | `PORT4` | `src/robot-config.cpp` |
| Lift motors | `PORT5`, `PORT6` | `src/robot-config.cpp` |
| Inertial Sensor | `PORT7` | JAR `Drive` constructor in `src/main.cpp` |
| Forward tracking-wheel Rotation Sensor | `8` (JAR's smart-port argument) | JAR `Drive` constructor in `src/main.cpp` |
| Distance Sensor 1 | `PORT9` | `src/robot-config.cpp` |
| Distance Sensor 2 | `PORT10` | `src/robot-config.cpp` |

The inertial and tracking Rotation Sensor are owned by the JAR `chassis`
object. The filter uses pointers to `chassis.Gyro` and
`chassis.R_ForwardTracker`; it does not make duplicate instances. The Distance
Sensors are global objects named `DistanceSensor1` and `DistanceSensor2`.

If a device is moved, update its port at its source of truth:

- Motors and Distance Sensors: `src/robot-config.cpp`; also keep the matching
  declarations in `include/robot-config.h`.
- Inertial Sensor and tracking-wheel Rotation Sensor: the JAR `Drive`
  constructor arguments in `src/main.cpp`.

Do not assign two physical smart-port devices to the same port. Check every
port against the actual robot before downloading the program.

## Robot and field coordinates

All distances and positions in the particle-filter configuration are in
**inches**. The frame follows the JAR Template convention:

- The field origin is `(field_origin_x, field_origin_y)`; defaults are `(0,0)`.
- Positive X points to the robot's right when it is facing forward at heading
  `0°`.
- Positive Y points forward at heading `0°`.
- Heading is reported in **degrees**, clockwise-positive, with `0°` pointing
  along positive Y. Internally, particle headings and trigonometric
  calculations use radians.
- The default field model is a 144-by-144-inch rectangle. Change it if the
  field dimensions or chosen origin differ.

Sensor mounting offsets are robot-relative: `mount_x` is the lateral/right
offset and `mount_y` is the forward offset, both measured from the robot's
rotation center. Mounting angles are degrees relative to the robot's forward
direction: `0°` faces forward, `90°` faces right, `180°` faces backward, and
`270°` faces left.

## What must be configured and where

### 1. Physical sensor ports

Confirm the port map above against the robot. Edit the corresponding
configuration source files; do not compensate for a wrong port by tuning the
filter.

### 2. Starting pose

In `src/autons.cpp`, inside `particle_filter_test()`:

```cpp
filter.setPose(12.0, 12.0, 0.0);
```

Replace these three values with the robot's known position and heading when
the diagnostic starts. The X/Y values use the field frame described above;
heading is clockwise-positive degrees. This is an initial estimate, not an
automatic field-position detector. A poor starting pose can make the filter
start in the wrong region.

### 3. Distance Sensor mounting geometry

In `particle_filter_test()` in `src/autons.cpp`, the sensor pointers are
connected to the filter here:

```cpp
config.distance1.sensor = &DistanceSensor1;
config.distance2.sensor = &DistanceSensor2;
```

Set each sensor's physical location and facing direction in the same function.
For example, these values are placeholders until measured:

```cpp
config.distance1.mount_x = 0.0;
config.distance1.mount_y = 0.0;
config.distance1.mount_angle_deg = 180.0; // facing backward

config.distance2.mount_x = 0.0;
config.distance2.mount_y = 0.0;
config.distance2.mount_angle_deg = 90.0; // facing right
```

Measure each offset from the robot's rotation center to the sensor's sensing
origin. Measure the sensor's facing direction relative to the robot's forward
axis. The code currently leaves both offsets at `0.0`; those are not measured
mounting positions. In this example, replace the zero offsets with measured
values. A backward sensor will typically have a negative `mount_y`; a
right-side sensor will typically have a positive `mount_x`.

### 4. Tracking wheel and inertial sensor setup

In `particle_filter_test()`, the filter reuses:

```cpp
config.tracking_wheel = &chassis.R_ForwardTracker;
config.inertial_sensor = &chassis.Gyro;
```

The JAR chassis constructor in `src/main.cpp` currently specifies a 2.75-inch
tracking-wheel diameter and `-2` inches for the forward tracker's center
distance. The filter's defaults also use `2.75` inches and `-2.0` inches.
Measure these on the actual robot and make the filter settings agree:

```cpp
config.tracking_wheel_diameter = 2.75;
config.tracking_wheel_offset = -2.0;
config.tracking_wheel_direction = 1;
config.tracking_wheel_distance_scale = 1.0;
config.heading_offset_deg = 0.0;
config.heading_direction = 1;
```

These are example assignments of the current defaults, not proof that the
physical wheel is 2.75 inches or that both sensor directions are correct.
`tracking_wheel_offset` is signed: positive is to the robot's right, negative
to its left. `tracking_wheel_direction` and `heading_direction` should be `1`
or `-1`, chosen so forward tracking-wheel travel and clockwise heading changes
have the expected signs. The heading offset calibrates the sensor's zero
relative to the field heading used by `setPose()`.

The tracking-wheel displacement includes a correction for rotation about the
robot center. The inertial sensor provides heading change; there is no second
tracking wheel, so sideways movement is not directly measured.

### 5. Field and filter tuning

`ParticleFilter::defaultConfig()` in `src/particle_filter.cpp` contains the
starting configuration. `particle_filter_test()` creates a copy and is the
place to override any value before constructing `ParticleFilter filter(config)`.

| `ParticleFilterConfig` field | Default | Meaning / how to set it |
| --- | ---: | --- |
| `field_width`, `field_height` | 144, 144 in | Actual field rectangle dimensions. |
| `field_origin_x`, `field_origin_y` | 0, 0 in | Coordinates of the lower/left field boundary in the selected frame. |
| `tracking_wheel` | null | Set to `&chassis.R_ForwardTracker` in the auton. |
| `tracking_wheel_diameter` | 2.75 in | Measure the tracking wheel's effective rolling diameter. |
| `tracking_wheel_offset` | -2.0 in | Signed lateral distance from robot center to wheel contact line. |
| `tracking_wheel_direction` | 1 | Set sign from an observed forward roll. |
| `tracking_wheel_distance_scale` | 1.0 | Extra multiplicative calibration factor for encoder distance. |
| `inertial_sensor` | null | Set to `&chassis.Gyro` in the auton. |
| `heading_offset_deg` | 0 deg | Adjust if IMU zero and field heading zero differ. |
| `heading_direction` | 1 | Set sign to match clockwise-positive heading. |
| `distance1.sensor`, `distance2.sensor` | null | Set to pointers to `DistanceSensor1` and `DistanceSensor2`. |
| Distance `mount_x`, `mount_y` | 0, 0 in | Measure each sensor origin relative to robot center. |
| Distance `mount_angle_deg` | 0 / 180 deg | Measure each sensor's direction relative to forward. |
| Distance `measurement_sigma` | 2 in | Expected standard deviation of valid wall-distance readings; tune against repeated measurements. |
| Distance `min_valid_inches` | 2 in | Ignore closer readings. Set for actual sensor reliability and robot geometry. |
| Distance `max_valid_inches` | 70 in | Ignore farther readings. Confirm the sensor's usable range and field visibility. |
| `particle_count` | 160 | Number of pose hypotheses; clamped to 1–256. Higher costs more CPU and memory. |
| `update_interval_ms` | 20 ms | Background task interval; values below 5 ms are raised to 5 ms. |
| `resampling_threshold` | 0.5 | Resample if ESS falls below this fraction of particle count. |
| `initial_x_std`, `initial_y_std` | 6 in | Initial spread around the supplied starting position. |
| `initial_heading_std_deg` | 5 deg | Initial heading spread. |
| `wheel_noise_per_inch` | 0.025 | Distance-dependent forward motion noise multiplier. |
| `wheel_noise_at_rest` | 0.02 in | Forward motion noise floor per update. |
| `lateral_noise_per_inch` | 0.035 | Distance-dependent lateral uncertainty multiplier. |
| `lateral_noise_at_rest` | 0.03 in | Lateral uncertainty floor per update. |
| `heading_noise_per_deg` | 0.002 | Heading-change-dependent angular noise multiplier. |
| `heading_noise_at_rest_deg` | 0.15 deg | Angular noise floor per update. |
| `wheel_reset_jump_inches` | 12 in | Larger encoder jumps are treated as a reset and discarded for that update. |
| `outlier_probability` | 0.05 | Mixture-model probability assigned to readings not explained by a wall. |
| `resample_position_jitter` | 0.03 in | Small position spread added after resampling. |
| `resample_heading_jitter_deg` | 0.10 deg | Small heading spread added after resampling. |

The noise values are tuning parameters, not hardware measurements. Increase
motion noise if the robot slips or estimates become overconfident; excessive
noise makes the estimate wander. Increase distance sigma if valid readings
vary more than expected; excessive sigma weakens wall corrections. Do not
lower uncertainty below what testing supports.

## How localization works

The filter stores a fixed-size array of particles. Each particle represents a
possible `(x, y, heading)` pose and a probability weight.

At each update:

1. The filter reads the forward tracking-wheel position and calculates its
   displacement since the prior update.
2. It reads inertial heading and uses the wrapped difference between readings
   as heading change. Wrapping handles transitions across 0/360 degrees.
3. It predicts each particle's movement, adding configured forward, lateral,
   and angular uncertainty. Translation is transformed into field coordinates
   using midpoint heading integration.
4. Each configured Distance Sensor reading is compared with the predicted
   first wall intersection of a ray from that sensor's particle-specific
   mounting pose.
5. A Gaussian measurement likelihood mixed with a uniform outlier likelihood
   updates the particle weights. Invalid/unconfigured readings contribute no
   wall correction.
6. The weights are normalized. Effective sample size is
   `1 / sum(weight * weight)`. If it falls below the configured threshold,
   systematic resampling replaces low-weight particles with copies of
   higher-weight particles, followed by small configured jitter.
7. The estimate is the weighted mean of particle X/Y and a circular weighted
   heading mean. The uncertainty fields report weighted standard deviations.

The field ray model assumes the only relevant obstacles are the four
boundaries of a rectangle. Field structures, game objects, people, or anything
else blocking a sensor can produce a distance that is not a wall reading. The
outlier mixture reduces the impact of such readings but cannot identify every
obstacle or guarantee a correct wall association.

## API reference

`include/particle_filter.h` declares the public types and methods:

- `ParticleFilterConfig::defaultConfig()` supplies default field and noise
  values. Hardware pointers must still be assigned by the caller.
- `ParticleFilter filter(config)` constructs the filter.
- `filter.setPose(x, y, heading_deg)` sets the starting estimate, initializes
  particles around it, and records current wheel/heading baselines.
- `filter.start()` starts the background task. If no pose has been set, the
  implementation initializes at the configured field origin and zero heading.
- `filter.stop()` stops the background task.
- `filter.update()` performs one update, but only while the filter is marked
  running and initialized.
- `filter.getPose()` returns `ParticlePose` with X/Y in inches and heading in
  degrees.
- `filter.getUncertainty()` returns X/Y standard deviations in inches, heading
  standard deviation in degrees, and the effective sample ratio.
- `filter.getEffectiveSampleSize()` returns ESS as a particle count, not a
  ratio.
- `filter.isInitialized()` and `filter.isRunning()` report lifecycle state.
- `filter.reset()` stops the filter and clears initialization; call
  `setPose()` again before restarting if a specific pose is needed.

Only one filter instance should be run at a time: the background task uses a
static active-filter pointer.

## Calibration checklist

Perform these checks with the robot safely supported or moved by hand, and
record actual values:

1. **Ports:** confirm every device is connected to its configured port.
2. **Heading:** rotate the robot clockwise by a known amount. Confirm the IMU
   increases in the expected direction and that the field heading is aligned
   with the selected coordinate frame.
3. **Tracking direction:** roll the robot forward. The converted tracking
   displacement should be positive; flip `tracking_wheel_direction` if not.
4. **Wheel scale:** roll a measured distance and compare with encoder distance.
   Adjust effective diameter or `tracking_wheel_distance_scale` as needed.
5. **Wheel offset:** measure the lateral position of the tracking wheel
   relative to robot center; use right-positive, left-negative inches.
6. **Distance sensors:** measure each sensor's position and facing angle from
   the robot center. Confirm that it sees a field wall over the intended range.
7. **Noise:** collect repeated stationary and moving readings. Tune sensor
   sigma and motion noise from observed variation rather than guessing.
8. **Pose estimate:** begin from a measured field pose. Compare displayed
   position and heading with tape-measure measurements after straight, reverse,
   and turning movements. Test near corners and with each distance sensor
   temporarily obstructed.

## Current limitations and cautions

- The diagnostic's `(12,12,0°)` starting pose is a placeholder and must be
  changed to the actual starting position.
- Sensor mounting offsets in the diagnostic are still zero defaults.
- The filter models a rectangular empty field and does not model field objects.
- One forward tracking wheel cannot directly measure sideways travel; lateral
  motion is represented as uncertainty instead.
- When both Distance Sensors are invalid or obstructed, the filter continues
  motion prediction but cannot make wall-based position corrections.
- A symmetric field and limited sensor directions can leave multiple plausible
  locations. A single weighted mean may not describe a multimodal distribution.
- The current implementation stores normalized linear weights in a member
  named `log_weight`; it does not use a log-domain likelihood calculation.
- Distance readings are requested inside each particle's likelihood
  calculation rather than being captured once per update. This adds sensor
  polling work and can make readings within one update non-identical. Treat
  runtime efficiency and sensor consistency as items to validate or improve
  before relying on high-rate operation.
- Pose getters share state with the background update task and do not use a
  lock. The diagnostic reads them for display; applications needing strict
  cross-task consistency should address synchronization.
- No on-robot accuracy or runtime benchmark is documented here. The project
  has compiled with the installed VEX toolchain, but compilation is not
  physical validation.
