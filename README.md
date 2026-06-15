# OAK-D-W + VINS-Fusion Setup Notes

This documents all changes made to adapt `oak_d_vins_cpp` (originally written for the
OAK-D) and `VINS-Fusion` to work correctly on the **OAK-D-W** with **depthai 3.x**.

---

## Installation

### System dependencies

```bash
sudo apt update
sudo apt install -y \
    build-essential cmake git pkg-config \
    libusb-1.0-0-dev \
    libopencv-dev \
    libceres-dev \
    curl zip unzip tar
```

- `libusb-1.0-0-dev` — USB communication with the OAK-D
- `libopencv-dev` — used by both `feature_tracker` and `vins_estimator`
- `libceres-dev` — nonlinear solver used by VINS-Fusion
- `curl zip unzip tar` — needed by depthai's bundled vcpkg on first build

### 1. Clone this repo

```bash
git clone https://github.com/Keithleezx123/vio-stereo-imu.git
cd vio-stereo-imu
```

### 2. Build depthai-core (3.x)

depthai-core is a large build dependency (~7 GB after build) and is not included in
this repo. Build it once and place it **at the repo root level** (alongside
`oak_d_vins_cpp/`) so the relative path `../depthai-core` resolves correctly.

The first build downloads vcpkg dependencies and takes 20–40 minutes on a Pi.

```bash
git clone https://github.com/luxonis/depthai-core --recursive
cd depthai-core
cmake -S. -Bbuild \
    -DCMAKE_INSTALL_PREFIX=build/install \
    -DDEPTHAI_BUILD_EXAMPLES=OFF
cmake --build build --target install -j$(nproc)
cd ..
```

After the build you should have:
- `depthai-core/build/install/lib/cmake/depthai/` — cmake config files
- `depthai-core/build/install/lib/libdynamic_calibration.so`
- `depthai-core/build/vcpkg_installed/arm64-linux/lib/` — static vcpkg libs

### 3. Build feature_tracker

```bash
cd oak_d_vins_cpp
cmake -S. -B. -Ddepthai_DIR=../depthai-core/build/install/lib/cmake/depthai
make -j$(nproc)
cd ..
```

This produces four binaries in `oak_d_vins_cpp/`: `feature_tracker`, `imu_check`,
`imu_axes`, and `imu_log`.

### 4. Build VINS-Fusion

```bash
cd VINS-Fusion/vins_estimator
cmake -S. -B.
make -j2
cd ../..
```

Use `-j2` rather than `-j$(nproc)` — the VINS-Fusion build is memory-heavy and can
OOM-kill on a Pi with more parallel jobs.

This produces `VINS-Fusion/vins_estimator/vins_fusion`.

### 5. Build mavlink-udp-proxy (optional — ArduPilot integration only)

```bash
cd mavlink-udp-proxy
git submodule update --init --recursive
./build_it
cd ..
```

### 6. Build ground station ROS bridge (optional — visualisation via RViz)

Run these steps on the **ground station PC**, not the Pi.

```bash
mkdir -p catkin_ws/src
cd catkin_ws/src
git clone https://github.com/chobitsfan/my_udp_ros.git
cd ../..
catkin_make
```

Edit the launch file and set the IP address to the Pi's IP:

```bash
nano catkin_ws/src/my_udp_ros/src/udp_ros.launch
```

Then to run:

```bash
source catkin_ws/devel/setup.bash
roslaunch catkin_ws/src/udp_ros/src/udp_ros.launch
```

---

### Running

Open three terminals from the repo root:

**Terminal 1 — VINS estimator** (start this first):
```bash
cd VINS-Fusion/vins_estimator
./vins_fusion oak_d.yaml
```

**Terminal 2 — feature tracker** (plug in the OAK-D first):
```bash
cd oak_d_vins_cpp
./feature_tracker
```

**Terminal 3 — ArduPilot bridge** (optional):
```bash
cd mavlink-udp-proxy
./mavlink_udp
```

Before the first run, verify the IMU is healthy with the device stationary:
```bash
cd oak_d_vins_cpp && ./imu_check
```

---

## 1. Build System — CMakeLists.txt

The original 7-line CMakeLists.txt was completely rewritten. depthai 3.x ships a broken
cmake install that does not re-export its vcpkg transitive dependencies, so every
dependency must be manually declared as an imported target before `find_package(depthai)`.

Key fixes:
- All vcpkg static libs declared as `STATIC IMPORTED` targets before `find_package`
- `libcpr.a` was built against the **system** GnuTLS curl, not vcpkg curl — must link
  `/lib/aarch64-linux-gnu/libcurl-gnutls.so.4` directly
- `libcpr.a` / OpenSSL: same issue — must link system `libssl.so.3` / `libcrypto.so.3`
- All vcpkg `.a` files are linked inside `--start-group / --end-group` to resolve
  circular dependencies between abseil and protobuf
- Two diagnostic tools were added to the build: `imu_check` and `imu_axes`

---

## 2. feature_tracker.cpp — depthai 3.x API Migration

The original code targeted depthai 2.x. All 2.x API calls were replaced:

| Old (2.x) | New (3.x) |
|---|---|
| `dai::Device device(pipeline)` | `pipeline.build(); pipeline.start(); pipeline.getDefaultDevice()` |
| `device.getOutputQueue(...)` | `node->output.createOutputQueue(size, blocking)` — called **before** `pipeline.build()` |
| `device.getQueueEvent(...)` + event loop | `MessageQueue::waitAny(vector<reference_wrapper<MessageQueue>>)` |
| `XLinkOut` nodes | Removed entirely — output queues attach directly to node outputs |
| `data->getData()` → `std::vector` | `data->getData()` returns `dai::span` — use `.assign(raw.begin(), raw.end())` |
| `initialConfig.setMedianFilter(...)` | `initialConfig->setMedianFilter(...)` (shared_ptr, dereference with `->`) |
| `StereoDepth::PresetMode::HIGH_ACCURACY` | `StereoDepth::PresetMode::ACCURACY` (renamed) |
| `dai::RawStereoDepthConfig::AlgorithmControl::DepthAlign` | `dai::StereoDepthConfig::AlgorithmControl::DepthAlign` |
| `setCamera("left") / setCamera("right")` | `setBoardSocket(CAM_B)` / `setBoardSocket(CAM_C)` |

The `setCamera("right")` string lookup returns socket -1 on depthai 3.x with OAK-D-W,
causing an immediate crash. Always use explicit `CameraBoardSocket` enum values.

---

## 3. IMU Axis Mapping

The original repo only handled the OAK-D's IMU frame. The OAK-D-W has a different
physical IMU orientation. The native sensor axes were measured empirically using
`./imu_axes` (see §6) and confirmed with three axis tests:

| Test | Observation | Conclusion |
|---|---|---|
| Normal forward position | Y = −9.81, X ≈ 0, Z ≈ +1.5 | Native Y points **down** |
| 90° pitch up (lens to ceiling) | Z = +9.81 | Native Z points **forward** (camera optical axis) |
| 90° roll right (right side down) | X = −9.81 | Native X points **right** |

The corrected body-frame mapping (ROS convention: x-forward, y-left, z-up):

```
body_x = +acc.z    (forward = native Z)
body_y = -acc.x    (left    = -native X)
body_z = -acc.y    (up      = -native Y)
```

Same rotation applies to the gyroscope axes.

The old `OAK_D_PRO` branch had `(-z, -y, -x)` which put gravity in body_Y
causing VINS to initialise with the camera lying on its side in RViz.

The `dev_type` check in `main()` explicitly handles the `"OAK-D"` name for the
original and groups everything else (OAK-D-W, OAK-D-Pro, OAK-D-Pro-W) under
`OAK_D_PRO`. If you add a new device, run `./imu_axes` and re-derive the mapping.

---

## 4. Stereo Matching Threshold

```cpp
#define PAIR_DIST_SQ 9    // original (3-pixel radius)
#define PAIR_DIST_SQ 25   // current  (5-pixel radius)
```

The original 3-pixel tolerance for disparity-based left-right feature pairing was too
strict. With the OAK-D-W's shorter focal length (f ≈ 258 px vs ~440 px on OAK-D), the
same physical uncertainty maps to a larger pixel error. Relaxing to 5 pixels improved
matched feature count from **5–14 per frame to 24–30 per frame** — a 3× improvement
that directly reduces VINS drift.

---

## 5. VINS-Fusion Config — oak_d.yaml

### Stereo baseline (body_T_cam)

The original yaml used 75 mm (37.5 mm each side) — the nominal OAK-D spec.
The actual OAK-D-W baseline was extracted from the device calibration at runtime:

```
baseline = -P2[0,3] / f / 100   (getCameraExtrinsics returns cm)
         = 75.68 mm
```

Updated translation: `±0.0378387 m` (was `±0.0375 m`). Every time you build, the
program prints the measured value and the exact yaml lines to paste:

```
Rectified: f=258.522  cx=302.755  cy=236.362  baseline=75.68 mm
  yaml body_T_cam0 y=  0.0378387
  yaml body_T_cam1 y= -0.0378387
```

### Extrinsic and time-offset estimation

```yaml
estimate_extrinsic: 1   # was 0
estimate_td: 1          # was 0
```

- `estimate_extrinsic: 1` — VINS refines `body_T_cam` online from the initial guess.
  Critical because the x (depth) and z (height) offsets between the IMU chip and the
  camera optical centres are not measured and were left at 0.
- `estimate_td: 1` — VINS estimates any residual timestamp offset between camera frames
  and IMU samples. Even though both use the device monotonic clock, pipeline processing
  latency can introduce a small bias.

**After a well-converged run**, VINS prints the refined extrinsic to stdout. Copy those
values back into the yaml and set `estimate_extrinsic: 0` to lock them in.

---

## 6. Diagnostic Tools

Two standalone programs are built alongside `feature_tracker`:

### `./imu_check`
Collects 5 seconds of IMU data and reports pass/fail for:
- Sample rate (target 100 Hz)
- Gravity magnitude (expected 9.81 ± 0.5 m/s²)
- Gyroscope bias (expected < 0.05 rad/s stationary)
- Dropped packets, stuck values, noise levels, accuracy ratings

Keep the device **stationary** while it runs.

### `./imu_axes`
Prints a 1-second rolling average of raw accelerometer and gyroscope readings.
Use this to identify the IMU axis mapping on a new device:

1. Hold device in its **normal working position** → note which axis reads ~−9.81
2. **Pitch 90° up** (lens to ceiling) → note which axis jumps to +9.81
3. **Roll 90° right** (right side down) → note which axis jumps to −9.81

From those three readings you can derive the full x/y/z permutation and sign flip
needed in the `else` branch of the IMU remapping block in `feature_tracker.cpp`.

---

## 7. Hardware Switching — Checklist

When you swap to a different OAK-D variant (OAK-D, OAK-D-Pro, OAK-D-Pro-W, etc.):

### 7.1 Re-run the IMU axis test
```bash
pkill feature_tracker
./imu_axes
```
Hold the device in the three orientations from §6. If the readings differ from the
current mapping, update the `else` branch in `feature_tracker.cpp`:
```cpp
big_buf[1] = acc.z;   // body_x — forward
big_buf[2] = -acc.x;  // body_y — left
big_buf[3] = -acc.y;  // body_z — up
big_buf[4] = gyro.z;
big_buf[5] = -gyro.x;
big_buf[6] = -gyro.y;
```

### 7.2 Update the device type check
If the new device has the same IMU orientation as OAK-D (unlikely but possible),
change the `if` condition in `main()` accordingly.

### 7.3 Verify stereo baseline in yaml
Run `feature_tracker` once — it prints the measured baseline and the exact yaml lines.
Paste those into `oak_d.yaml` under `body_T_cam0` / `body_T_cam1`.

### 7.4 Re-enable extrinsic estimation
When switching hardware, always set:
```yaml
estimate_extrinsic: 1
estimate_td: 1
```
Run a session with varied motion (rotations + translations) for at least 1–2 minutes,
then copy the converged extrinsic from the VINS log back into the yaml and set
`estimate_extrinsic: 0`.

### 7.5 Run `./imu_check`
Verify the IMU hardware health on the new device before running VINS.

### 7.6 Check feature count
After starting `feature_tracker`, watch the "N features" output. Healthy range is
20–50 per frame. If you see fewer than 15:
- Increase `PAIR_DIST_SQ` (try 36 or 49)
- Increase `setNumTargetFeatures` beyond 80
- Check that the scene has enough texture

---

## 8. Known Crash Behaviour

depthai 3.x logs a crash dump under `.cache/depthai/crashdumps/` whenever the host
process disconnects without calling `pipeline.stop()`. This is **not a hardware fault**
— it is errorId 9001 (XLink host-disconnect). It appears when `feature_tracker` is
killed with `kill -9`. The `imu_check` tool calls `pipeline.stop()` cleanly before
exiting.

---

## 9. Migrating to a Different Sensor or IMU

This section describes the full process for swapping out the OAK-D-W for a different
stereo camera or a different IMU.

### The two-layer model

The system has two independent layers. Each needs its own migration work:

**Layer 1 — Sensor interface (`feature_tracker.cpp`)**
What you are replacing:
- The depthai pipeline (camera nodes, stereo depth node, IMU node)
- The axis remapping for the new IMU frame
- Baseline and intrinsics extraction from the new camera's calibration

What must stay the same:
- The socket IPC format that VINS-Fusion's `main.cpp` expects (see below)
- The loop structure: IMU packets first, feature packet second, per frame

**Layer 2 — Calibration (`oak_d.yaml`)**
What changes for any new sensor:
- `body_T_cam0` / `body_T_cam1` — new extrinsic rotation matrix and baseline
- `acc_n`, `gyr_n`, `acc_w`, `gyr_w` — new IMU noise parameters
- Possibly `num_of_cam: 1` if switching to a monocular + external IMU setup

---

### Socket buffer format — do not break this

`feature_tracker.cpp` sends data to VINS-Fusion over a Unix socket. The binary layout is
fixed by `vins_estimator/src/main.cpp` and must be preserved exactly:

**IMU packet** (7 × `double`, sent once per IMU sample before each frame):
```
big_buf[0]  = timestamp (seconds)
big_buf[1]  = acc_x  (body frame: forward)
big_buf[2]  = acc_y  (body frame: left)
big_buf[3]  = acc_z  (body frame: up)
big_buf[4]  = gyro_x
big_buf[5]  = gyro_y
big_buf[6]  = gyro_z
```

**Feature packet** (N × 13 × `double` per stereo feature):
```
buf[0]   = feature count (N)
buf[1]   = timestamp (seconds)
buf[2..] = N features, each 13 doubles:
             [feature_id, x_l, y_l, vx_l, vy_l, x_r, y_r, vx_r, vy_r,
              undist_x_l, undist_y_l, undist_x_r, undist_y_r]
```

If you replace the camera with a non-depthai device, your new producer must fill exactly
this layout. Do not reorder fields or change types — VINS-Fusion reads them positionally
with no header.

---

### Step-by-step migration procedure

**Step 1 — IMU axis test**

Run `./imu_axes` with the new device stationary, then hold it in three positions:

1. Normal working position → note which raw axis reads ≈ −9.81 (that axis points **down**)
2. Pitch 90° up (lens toward ceiling) → note which axis jumps to +9.81 (points **forward**)
3. Roll 90° right (right side down) → note which axis jumps to −9.81 (points **right**)

From those three readings, derive the remapping for `big_buf[1..6]` in `feature_tracker.cpp`:

```
native_down_axis  → body_z = -(that axis)   [up = -down]
native_fwd_axis   → body_x = +(that axis)   [forward = forward]
native_right_axis → body_y = -(that axis)   [left = -right]
```

Apply the same permutation to the gyroscope axes.

**Step 2 — IMU health check**

Run `./imu_check` with the new device stationary. All checks should PASS before
you proceed. Pay attention to:
- Sample rate (should match what you configured — 100 Hz recommended)
- Gravity magnitude (should be within ±0.5 of 9.81)
- Gyro bias (should be < 0.05 rad/s at rest)
- Accuracy level (should reach HIGH or MEDIUM within a few seconds)

**Step 3 — Camera intrinsics and baseline**

If using a depthai camera: `feature_tracker` already prints the rectified intrinsics and
baseline at startup. Paste the printed yaml lines into `oak_d.yaml`.

If using a non-depthai camera: calibrate with a checkerboard using OpenCV or Kalibr and
extract `f`, `cx`, `cy`, and `baseline_m`. The yaml fields map directly:
```yaml
# in cam0/cam1 intrinsics section:
projection_parameters: {fx: f, fy: f, cx: cx, cy: cy}
# in body_T_cam0/body_T_cam1 translation:
y = +baseline_m/2   (cam0)
y = -baseline_m/2   (cam1)
```

**Step 4 — Extrinsic rotation matrix**

The rotation block in `body_T_cam` maps the camera frame (x-right, y-down, z-forward)
to the body frame (x-forward, y-left, z-up):

```
body_R_cam = [ cam_z_in_body | cam_x_in_body | cam_y_in_body ]
           = [ 0  0  1 ]
             [-1  0  0 ]
             [ 0 -1  0 ]
```

This is correct as long as the camera's optical axis (z) points in the body's forward
direction, which is the case for any forward-facing stereo camera. If your camera is
mounted at a different angle (e.g., downward-facing), re-derive this matrix from the
physical mounting orientation.

**Step 5 — Enable online refinement**

Always start with these two flags when using new hardware:
```yaml
estimate_extrinsic: 1
estimate_td: 1
```
Run a session with varied motion (figure-8 path, or rotations + translations) for at
least 1–2 minutes. Once VINS converges, it prints the refined extrinsic to stdout.
Copy those values back into the yaml and set `estimate_extrinsic: 0` to lock them in.

**Step 6 — IMU noise parameters (Allan variance)**

The default noise params (`acc_n: 0.2`, `gyr_n: 0.05`) are conservative and work for
most IMUs, but are not optimal. For best drift performance, measure them properly:

```bash
./imu_log imu_data.csv    # run for 2+ hours, device stationary
python3 allan_variance.py imu_data.csv
```

The script prints the exact yaml values to paste. Only update noise params after getting
reliable Allan variance results — guessing tighter values without data causes filter
divergence in motion (the filter rejects valid IMU measurements as outliers).

---

### Quick reference — what changes for a new sensor

| What | File | How |
|---|---|---|
| IMU axis remapping | `feature_tracker.cpp` `big_buf[1..6]` | Step 1 above |
| Device type detection | `feature_tracker.cpp` `devName` check | Add new device name if needed |
| Stereo baseline | `oak_d.yaml` `body_T_cam0/1` translation y | Step 3 — printed at startup |
| Camera intrinsics | `oak_d.yaml` (currently hardcoded in cpp) | Step 3 |
| Extrinsic rotation | `oak_d.yaml` `body_T_cam0/1` rotation block | Step 4 |
| IMU noise params | `oak_d.yaml` `acc_n/gyr_n/acc_w/gyr_w` | Step 6 (Allan variance) |
| Online refinement flags | `oak_d.yaml` `estimate_extrinsic/td` | Step 5 |
| Camera API / pipeline | `feature_tracker.cpp` pipeline setup | Rewrite sensor-specific section only |

---

## 10. IMU Noise Calibration Tools

Three tools support IMU calibration:

### `./imu_log [output_file]`
Records raw IMU data to CSV for Allan variance analysis. Keep the device completely
stationary. Recommended duration: 2+ hours (overnight is ideal).
```
Output columns: t_s, ax, ay, az, gx, gy, gz
```

### `python3 allan_variance.py imu_log.csv`
Computes overlapping Allan deviation for all 6 axes and extracts:
- `acc_n` — accelerometer noise density (slope −0.5 region, τ = 0.01–1 s)
- `gyr_n` — gyroscope noise density (slope −0.5 region, τ = 0.01–1 s)
- `acc_w` — accelerometer random walk (slope +0.5 region, τ > 100 s)
- `gyr_w` — gyroscope random walk (slope +0.5 region, τ > 100 s)

Saves a log-log Allan deviation plot to `imu_log_allan.png` if matplotlib is installed.

---

## 11. File Locations

| File | Purpose |
|---|---|
| `oak_d_vins_cpp/feature_tracker.cpp` | Main camera + IMU data pipeline |
| `oak_d_vins_cpp/CMakeLists.txt` | Build system with manual depthai 3.x dep wiring |
| `oak_d_vins_cpp/imu_check.cpp` | IMU hardware health diagnostic |
| `oak_d_vins_cpp/imu_axes.cpp` | Live IMU axis display for deriving frame mapping |
| `oak_d_vins_cpp/imu_log.cpp` | Records IMU CSV for Allan variance |
| `oak_d_vins_cpp/allan_variance.py` | Computes noise params from IMU CSV |
| `VINS-Fusion/vins_estimator/oak_d.yaml` | VINS-Fusion config (extrinsics, noise, flags) |
