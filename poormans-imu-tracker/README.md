# Poor Man's IMU-Based Motion Tracking — Wi-Fi UDP edition

Two battery-powered **ESP8266 D1 Mini + MPU6050 (GY-521)** trackers: one upper arm and one forearm. The devices sample six-axis motion at **100 Hz** and broadcast UDP packets over the same **2.4 GHz Wi-Fi** network as an Ubuntu laptop. The laptop runs two independent 6-axis Madgwick filters and the anatomically shaped procedural left-arm renderer, with an optional original cylinder engineering view.

__Prototype:__

<img width="300" alt="prototype_photo" src="https://github.com/user-attachments/assets/91d9c0cb-edab-460d-8eb6-6d8047626808" />

__Demonstration:__

<img width="600" alt="demo" src="https://github.com/user-attachments/assets/25bea7fc-3968-4c6c-9d15-6ff82e9fac0c" />


BLE is **not supported** by ESP8266; `IMU_UPPER` and `IMU_FOREARM` are identifiers inside UDP packets, not BLE advertising names.

## Wiring

| MPU6050 GY-521 | ESP8266 D1 Mini |
|---|---|
| VCC | 3V3 |
| GND | GND |
| SDA | D2 / GPIO4 |
| SCL | D1 / GPIO5 |

Wear both IMUs on the left arm: sensor **+X forward**, **+Y downward toward the wrist** in the straight-down reference pose. Keep both sensors securely attached, with consistent axis alignment, and place them near their respective proximal joints where practical.

**Battery safety:** Provide regulated 3.3 V power to the ESP8266 3V3 pin, or a suitable regulated input through the board's designated power path. Do not connect a bare 3.7 V LiPo directly to the 3V3 rail. Confirm the power board's protection, regulation, and USB/backfeed behavior before wearing the devices.

## Wi-Fi network

Connect your **laptop and both ESP8266s to the same 2.4 GHz Wi-Fi LAN**, e.g. a personal hotspot/router configured for 2.4 GHz. ESP8266 cannot join a 5 GHz-only network. Avoid campus/guest Wi-Fi with wireless client isolation, which may block station-to-station broadcasts. Wi-Fi UDP packets are unencrypted (Wi-Fi link encryption can protect the radio hop), so use a trusted private network for classroom experiments. Internet access is not required.

## 1. Set credentials once

```bash
cd firmware
cp include/wifi_credentials.example.h include/wifi_credentials.h
```

Edit `firmware/include/wifi_credentials.h`:

```c
#define IMU_WIFI_SSID "YOUR_2_4_GHZ_WIFI_SSID"
#define IMU_WIFI_PASSWORD "YOUR_WIFI_PASSWORD"
```

`wifi_credentials.h` is intentionally ignored by Git and omitted from the ZIP. Use your own Wi-Fi settings; never commit real credentials.

## 2. Flash different PlatformIO environments

With both trackers connected by USB temporarily (only for flashing):

```bash
cd firmware
pio run -e upper   -t upload --upload-port /dev/ttyUSB0
pio run -e forearm -t upload --upload-port /dev/ttyUSB1
```

Swap ports as appropriate. The builds differ only by firmware identity/UDP port and share the same source file. Check the device identity at 115200 baud before disconnecting USB (or use `pio device monitor -p /dev/ttyUSB0 -b 115200`).

| PlatformIO environment | Tracker ID in packet | Destination UDP port |
|---|---|---|
| `upper` | `IMU_UPPER` | 5001 |
| `forearm` | `IMU_FOREARM` | 5002 |

After power-up, hold each tracker **stationary during ~1.5 seconds of gyro bias estimation**, then allow Wi-Fi connection time. The sensors run with the previous baseline's MPU6050 setup: 100 Hz, 100 kHz I²C, accel ±2g, gyro ±250 deg/s, DLPF ~42 Hz.

## 3. Run the wireless viewer

From the project root:

```bash
python3 laptop/arm3d.py --udp
```

UDP mode uses only Python standard libraries (`tkinter`, `socket`, etc.); no `pyserial` is required. If Tkinter is missing on Ubuntu, install `python3-tk` with your system package manager.

The Python viewer binds UDP ports **5001 and 5002** on all local network interfaces; no laptop IP address needs to be hardcoded into firmware. Broadcast destination is computed from the current Wi-Fi address and subnet mask. Keep the laptop on the same LAN as the ESP8266 boards. Allow inbound UDP 5001 and 5002 through any enabled firewall.

Wait until both **UPPER** and **FOREARM** sample counts are increasing and neither is **STALE**. Hold your left arm **straight downward and stationary**, then press **C** (or click Calibrate). Move your arm to animate the human left arm. Press **H** to switch between the anatomical-style arm and the original engineering cylinders. Use camera keys **1–9**, drag to orbit, scroll to zoom; Esc to quit. Press **M** for the guided five-pose left-arm calibration.

**If packets stop**, the viewer displays STALE but keeps listening. Firmware attempts to rejoin Wi-Fi and resume without USB replugging. The viewer counts dropped packet sequence numbers. After a detected full tracker reboot, the viewer requires pressing **C** to recalibrate. As with the original demo, the 6-axis IMUs cannot correct independent absolute yaw drift.

## Packet protocol

Each UTF-8/ASCII UDP packet contains one CSV sample, without a newline:

```
IMU_UPPER,1042,15234,0.012,-0.998,0.031,0.42,0.11,-0.25
```

Fields: `device_id,seq,millis,ax,ay,az,gx,gy,gz`. Acceleration is **g**, gyro **deg/s**, `seq` is a monotonically increasing uint32 sampling sequence (also increments while the Wi-Fi link is down). `millis` is local sensor time. The laptop uses sensor timestamps rather than Wi-Fi arrival jitter for the Madgwick update, while rejecting duplicates/out-of-order packets. Trackers do not need synchronized clocks for this visualization; comparing the two at the exact same acquisition time would need extra timestamp synchronization and buffering.

## 4. Test Python without hardware

Terminal 1:

```bash
python3 laptop/arm3d.py --udp
```

Terminal 2:

```bash
python3 laptop/simulate_udp.py
```

Both synthetic streams use localhost UDP. Initially the mock arm stays straight downward for 2 s, then simulates arm movement. Press **C** after the streams appear. Also retains original 3D synthetic mode:

```bash
python3 laptop/arm3d.py --demo
```

Python UDP regression test:

```bash
python3 -m unittest discover -s tests -v
```

## Legacy USB serial mode (kept)

Install `pyserial` as before:

```bash
python3 -m pip install -r laptop/requirements.txt
python3 laptop/arm3d.py --upper /dev/ttyUSB0 --forearm /dev/ttyUSB1
```

This mode works with your **old USB serial firmware**. Its original PlatformIO source is saved at `firmware/legacy_usb/main_usb.cpp` and the Arduino sketch remains under `firmware/arduino/MPU6050Serial/`. The new `upper`/`forearm` firmware builds use Wi-Fi UDP, not CSV over USB.

## Limitations

- The IMUs estimate tilt relative to gravity; *absolute yaw* is not observable using only a 6-axis MPU6050 and will drift. A common reference pose calibrates display alignment, but cannot fix absolute heading drift.
- Under fast accelerations, the accelerometer is not a pure gravity reference. Joint-proximal placement reduces rotation-induced acceleration relative to the proximal joint's axis; it cannot eliminate translations of the entire arm.
- Anatomical joint constraints, actual arm segment lengths, and synchronized acquisition are not implemented in this revision. As before, cylinder lengths are `.35` and `.29` scene units in `arm3d.py`.
- UDP has no delivery guarantee. Sequence counters expose loss; the viewer continues to work through short link dropouts. At larger outages, the orientation may be inaccurate and recalibration may be beneficial.

For the ESP8266 UDP API, see https://arduino-esp8266.readthedocs.io/en/latest/esp8266wifi/udp-class.html .


## Nine camera viewpoints (new)

The 3D viewer now offers a 3 × 3 panel at top-right; click a camera name
or press **1–9** for Front (+X), Back (-X), Left (+Y), Right (-Y),
Top (+Z), Bottom (-Z), ISO Front, ISO Back, and ISO Side. The camera frame 
is relative to the initial arm pose; 6-axis MPU6050s cannot establish 
absolute compass heading.

## NEW: Guided five-pose LEFT-arm calibration

The nine-viewpoint wireless/USB viewer includes a second calibration mode:

- **M** or **Guided LEFT arm [M]** opens the calibration wizard.
- **C** or **Quick zero [C]** retains the original single arm-down zero (replaces a guided fit).
- Hold each pose still for ~2 seconds before clicking **Capture pose [Space]** in the wizard; the program collects another **1.4 seconds** of fresh quaternions. It rejects stale/rebooted IMUs, too few samples, or excessive angular movement during capture (>4° deviation).
- The first four poses create a **preliminary fit**. The fifth (bent-elbow) pose is first independently checked against that preliminary model, then **all five poses are included in the final sensor-to-bone and session heading calibration**. This separates validation from the final fit.
- A preliminary four-pose or final five-pose fit with RMS directional error above **15°** for either tracker is rejected. If the fifth pose differs too much from the preliminary model (greater than 30° in the expected bone directions or elbow angle), it must be repeated. The wizard reports final fitting errors and the independent pre-refit elbow check.
- **Start twist check** from the elbow-bent pose, hold the upper arm and forearm in position, then pronate/supinate the hand. The wizard shows estimated forearm-axis deviation and virtual wrist displacement (including peak). A significant displacement suggests mounting/alignment errors or genuine bone/soft-tissue movement; it is **not** a measurement of hand rotation.
- Guide fitting is deliberately **per runtime session**; after an IMU reset, **recalibrate**. Saving a sensor bone axis alone cannot preserve absolute world heading without a magnetometer/external heading reference.

### Left-arm calibration poses (world +X forward, +Y left, +Z up)

| Sequence | Upper arm | Forearm | Palm/wrist cue |
|---|---|---|---|
| 1. Down | Down | Down | Palm inward, facing right thigh; thumb forward |
| 2. Sideways LEFT | Left horizontally | Left horizontally | Palm faces floor; wrist neutral |
| 3. Forward | Forward horizontally | Forward horizontally | Palm faces right; thumb up |
| 4. Up | Up vertically | Up vertically | Palm faces head; raise through front |
| 5. Elbow 90° | Down | Forward horizontally | Palm faces right; thumb up |

**All poses use the LEFT arm.** Keep the elbow straight for poses 1–4, then flex to ~90° only for pose 5. The IMU is attached near the elbow to the **forearm**, not the palm; palm instructions ensure repeatable natural pronation/supination but **do not constitute a separately observed hand orientation**. Straps and the forearm's two bones are not perfectly rigid to each other.

The display stays in the same calibrated world axes while camera view presets 1–9 are switched. Guided fitting uses the two Madgwick quaternion streams and **does not change ESP8266 firmware** or the UDP packet protocol. The per-session yaw correction is not absolute magnetic heading and can drift thereafter.

For measured lengths, in metres:

```bash
python3 laptop/arm3d.py --udp --upper-length 0.31 --forearm-length 0.26
```

Defaults remain 0.35 m and 0.29 m. Use your own joint-centre-to-joint-centre lengths to interpret the palm-twist virtual wrist shift in cm.

Test the numerical pose fitter and existing UDP reader with:

```bash
python3 -m unittest discover -s tests -v
```

The new `laptop/left_arm_calibration.py` is independent of Tkinter and requires no additional pip packages.

## Human left-arm visualization (new)

By default the Tkinter viewer now draws a skin-colored, tapered **left upper arm,
elbow, forearm, wrist and neutral hand with fingers** using dynamically
constructed 3D polygon meshes. The existing *Engineering* view (blue/green
cylinders and joint markers) is preserved. Press **H** or click the
**View: Human [H] / View: Cylinders [H]** button to switch; use
`--view-mode engineering` to start in the original style.

The renderer uses only Python's standard library (Tkinter), with no new
pip dependency, networking or IMU firmware changes. Example commands:

```bash
python3 laptop/arm3d.py --demo
python3 laptop/arm3d.py --udp
python3 laptop/arm3d.py --udp --view-mode engineering \
  --upper-length 0.31 --forearm-length 0.26
```

The five-pose left-arm calibration continues to use palm position as a human
instruction, not a separately observed hand orientation.
