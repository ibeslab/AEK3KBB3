# Arm3D viewer (UDP and legacy serial)

Launch for two battery-powered ESP8266 trackers: `python3 laptop/arm3d.py --udp`

Upper tracker: `IMU_UPPER`, UDP port 5001. Forearm tracker: `IMU_FOREARM`, UDP port 5002. Both streams are raw 6-axis IMU data at 100 Hz, sent by subnet broadcast over Wi-Fi; no IP arguments are required.

USB serial mode with the original firmware is preserved: `python3 laptop/arm3d.py --upper /dev/ttyUSB0 --forearm /dev/ttyUSB1`. Use `python3 laptop/arm3d.py --demo` for a graphics-only test.

UI controls: press C to calibrate with upper arm and forearm extended downward; press keys **1–9** or click the 3×3 camera button panel to switch to one of nine presets (0.45 s smooth transitions). Mouse drag switches back to free orbit; mouse wheel zooms; Esc quits. Camera presets do not change tracking or calibration.

Camera presets use the virtual calibration frame (+X forward, +Y left, +Z up):

| Key | Preset | Camera position relative to model |
| --- | --- | --- |
| 1 | Front | +X |
| 2 | Back | −X |
| 3 | Left | +Y |
| 4 | Right | −Y |
| 5 | Top | +Z |
| 6 | Bottom | −Z |
| 7 | ISO Front | Az 45°, El 30° |
| 8 | ISO Back | Az 225°, El 30° |
| 9 | ISO Side | Az 135°, El 30° |

The names are relative to the **initial calibration pose**, not to a compass heading. With a 6-axis MPU6050 absolute yaw is not observable. To obtain physically intuitive "front" and "back" views, face the intended forward direction when you press C.
 The display uses 3D shaded cylinders, not lines. Gyro/accelerometer fusion uses independent Madgwick filters in Python. The arm is drawn with `.35` and `.29` **arbitrary scene-unit lengths**; current CLI does not have segment-length options.

If the wireless stream drops, the viewer marks it STALE and keeps the socket open for automatic recovery. It shows approximate packet loss from sequence gaps. If device sequence resets after a firmware reboot, the viewer clears references and requests calibration.

Orientation limitation: 6-axis IMU does not provide drift-free absolute yaw; this is a classroom demonstration, not validated clinical motion capture.

## Guided calibration for left arm

Press **M** for the five-pose wizard (Down; Sideways Left with palm down;
Forward with palm facing right/thumb up; Overhead with palm facing head;
Bent Elbow 90° with forearm forward/thumb up). Keep both IMUs stationary
before and during each 1.4 s capture. The first four poses produce a
preliminary fit. The bent-elbow pose is checked independently against this
four-pose fit, then all **five** poses are used for the final sensor-to-bone
and session-heading calibration. If pose 5 disagrees substantially, the wizard
requests a recapture. The **Start twist check** button compares virtual
forearm direction and wrist location during palm rotation. The forearm IMU
is not a hand IMU. **C** retains the original quick straight-down calibration.

Physical arm lengths are now supported (metres) using
`--upper-length 0.31 --forearm-length 0.26`.  Yaw drift remains without a
magnetometer; perform the guided sequence again after a tracker reboot.


## Anatomical-style human arm / engineering modes

The updated viewer starts in the human arm mode. Press **H** or click the
**View: Human [H]** button to show the original blue/green engineering
cylinders; press again to return. Use `--view-mode engineering` to start
with cylinders. Human mode builds the arm, elbow, wrist and **neutral**
left hand with fingers from procedural skin-colored polygon surfaces.
The hand follows the estimated forearm orientation; actual wrist rotation
and finger movement are **not** measured by the two IMUs.

No new Python packages or firmware changes are needed. The renderer is a
stylized anatomical approximation, not a photographic rigged avatar.
