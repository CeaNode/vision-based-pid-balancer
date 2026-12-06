# Software

## Plate coordinate system

The ball position is reported relative to the center of the plate, as seen
**from above** (from the ball's side):

| Property | Value |
|----------|-------|
| Origin | plate center |
| `x` axis | to the right, as seen from above |
| `y` axis | forward (away from the viewer), as seen from above |
| `z` axis | up (right-handed system) |
| Units | millimeters (`x_mm`, `y_mm`) |
| Normalized | `x_norm`, `y_norm` = position / plate radius (`-1 … 1` on the plate) |

The camera is mounted **below** the plate and looks up, so its image is a
mirror image of the top view. The conversion from image pixels `(u, v)`
(`u` to the right, `v` down, origin in the top-left corner) is:

```
dx = u - center_x          # pixels, image right
dy = center_y - v          # pixels, image up
if mirror_x: dx = -dx      # undo the mirror of the bottom view
(dx, dy) rotated by rotation_deg (counter-clockwise, as seen from above)
x_mm = dx * mm_per_px
y_mm = dy * mm_per_px
mm_per_px = (diameter_mm / 2) / radius_px
```

A ball farther than `diameter_mm / 2` from the center gets the status
`outside_plate`. Its position is still reported (values beyond ±1 in
normalized coordinates), so the controller can tell in which direction it left.

### Ball status

| Status | Meaning |
|--------|---------|
| `on_plate` | ball detected inside the plate area |
| `outside_plate` | ball detected, but outside the plate radius |
| `not_detected` | no ball in the frame |

## Calibration (`config/vision.yaml`)

```yaml
plate:
  center_px: [320, 240]   # plate center in the camera image (pixels)
  radius_px: 400          # plate radius in the camera image (pixels)
  diameter_mm: 100        # physical plate diameter
  mirror_x: true          # camera below the plate looks at a mirror image
  rotation_deg: 0         # rotate axes to align x with the robot
```

How to calibrate:

1. Run `python -m src.main` and open the stream. The overlay shows the plate
   circle and the `x` / `y` axes.
2. Put the ball (or a marker) in the middle of the plate and set `center_px`
   to its pixel position (shown in the overlay as `pixels: (u, v)`).
3. Put the ball at the plate edge and set `radius_px` to its distance from
   `center_px` in pixels. If the plate edge is outside the camera view,
   measure a known distance instead and scale it (e.g. ball 25 mm from the
   center at 200 px → `radius_px = 200 * 50 / 25 = 400`).
4. Move the ball to the right (as seen from above) and check that `x` grows.
   If it decreases, change `mirror_x`.
5. Set `rotation_deg` so that the `x` axis points in the chosen robot
   direction (e.g. towards servo 0).

## Servo controller (`src/hardware/servo_controller.py`)

`ServoController` owns the PCA9685 (I2C) and runs in its own thread. Other
components only set targets:

```python
servos.set_targets([10.0, -5.0, 0.0])   # offsets from neutral, degrees
servos.set_target(1, 8.0)
servos.center()
```

- Targets are offsets from neutral: `0` = crank horizontal, positive = crank tip up.
- Targets are clamped to the servo angle limits (`min_angle_deg`, `max_angle_deg`) and returned clamped.
- The thread moves the servos towards the targets at most `max_speed_deg_s`,
  `update_rate_hz` times per second.
- If the PCA9685 is missing or an I2C write fails, the error is logged and
  the controller retries every 2 s; the rest of the application keeps running.
- On stop (Ctrl+C, error or normal exit) the servos move to neutral and the
  PWM output is turned off.

## Servo configuration (`config/servo.yaml`)

The servo settings are loaded and validated by `src/config/loader.py` before
any hardware is touched (`Core.add_servo_controller()`); an invalid file stops
the program with a message naming the wrong key, e.g.
`config/servo.yaml: servos[1].neutral_deg 130 must be within min_angle_deg 55 and max_angle_deg 125`.

| Key | Required | Meaning |
|-----|----------|---------|
| `pca9685.address` | yes | I2C address (usually `0x40`) |
| `pca9685.frequency_hz` | yes | PWM frequency, 24-1526 Hz (servos: 50) |
| `pca9685.i2c_bus` | no (1) | I2C bus number |
| `movement.update_rate_hz` | no (50) | how often the servo positions are updated |
| `movement.max_speed_deg_s` | no (200) | maximum position change rate |

Each of the three servos:

| Key | Meaning |
|-----|---------|
| `channel` | PCA9685 output (0-15), no duplicates |
| `neutral_deg` | servo angle (0-180) at which the crank is horizontal |
| `direction` | `1` or `-1`, use `-1` if positive offsets move the crank down |
| `min_angle_deg`, `max_angle_deg` | allowed servo angle range; `neutral_deg` must be inside |
| `min_pulse_us`, `max_pulse_us` | pulse width for servo angle 0 and 180 (100-3000 us) |
| `name` | optional, default `servo_N` |

Unknown keys are rejected, so typos do not go unnoticed. Use
`python -m src.main --servo-config path/to/file.yaml` to try another file.

Manual test and calibration: `python -m scripts.test_servos` (commands
`K OFFSET`, `a OFFSET`, `n`, `w`, `p`, `q`). Run the main program without
servos with `python -m src.main --no-servos`.

## Inverse kinematics (`src/kinematics/`)

Converts the desired plate tilt into the angles of the three servos. The
module does not touch hardware or threads and keeps no state, so it can be
tested on any computer (`pytest tests/unit/test_kinematics.py`).

```python
from src.kinematics.inverse_kinematics import PlateKinematics
from src.kinematics.kinematics_config import load_kinematics_config

kinematics = PlateKinematics(load_kinematics_config())
result = kinematics.solve_limited(roll_deg=3.0, pitch_deg=-2.0)
result.angles_deg   # (servo_0, servo_1, servo_2)
```

### Conventions

| Value | Meaning |
|-------|---------|
| Frame | same as the ball position: x right, y forward (seen from above), z up; origin under the plate center, `z = 0` at the servo shafts |
| `roll_deg` | positive roll lifts the **+X** edge of the plate |
| `pitch_deg` | positive pitch lifts the **+Y** edge of the plate |
| Servo angle | crank angle from horizontal; `0` = crank horizontal along `arm_direction_deg`, positive = crank tip up |

Servo angles are mechanism angles, not PWM values. Mapping them to pulse
widths (offsets, direction of each servo) belongs to servo calibration.

### Geometry (`config/kinematics.yaml`)

Each servo has its own entry, so mechanical asymmetries can be entered
directly:

| Key | Meaning |
|-----|---------|
| `pivot_mm` | position of the servo shaft axis |
| `arm_direction_deg` | horizontal direction of the crank at angle 0 |
| `arm_length_mm` | crank length (shaft → hinge) |
| `rod_length_mm` | rod length (hinge → ball joint center) |
| `plate_point_mm` | ball joint center in the plate frame (relative to the plate center) |
| `angle_limits_deg` | allowed servo angle range `[min, max]` |

`plate_center_height_mm` is the plate center height at zero tilt and
`limits` sets the allowed roll and pitch. The config is validated on load;
errors name the wrong key, e.g. `servos[1].pivot_mm must be [x, y, z] in mm`.
The geometry must reach zero tilt within the servo limits. The neutral angles
are available as `kinematics.neutral_angles_deg`.

The current values come from the CAD model; measure the real robot and update
them.

### Out-of-range requests

- `solve(roll, pitch)` is strict: a tilt beyond `limits`, a servo angle beyond
  `angle_limits_deg` or an unreachable position raises `UnreachableTiltError`.
- `solve_limited(roll, pitch)` is meant for the controller: roll and pitch are
  first clamped to `limits`; if a servo still cannot reach its angle, the tilt
  is scaled down in the same direction to the largest reachable value. The
  result has `limited = True` and contains the tilt that was actually applied.