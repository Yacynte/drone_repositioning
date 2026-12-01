# drone_repositioning

This vision-based fine repositioning system for the ENGEL drone takes a **target image**
from an earlier flight, compares it with the live camera image, and streams rotation and
velocity corrections until the drone and gimbal see the scene the same way again. A new
capture can then be compared pixel-for-pixel with the old one.

The system runs on the Jetson on board the drone and is started and driven by
[DroneManager](https://github.com/Yacynte/DroneManager) (the `engel` mission). DroneManager
flies the drone to the rough position, then hands over to this system for the last metres
and degrees.

- [How it works](#how-it-works)
- [Working with DroneManager](#working-with-dronemanager)
- [Setup](#setup)
- [Running it without DroneManager](#running-it-without-dronemanager)
- [Outputs and logs](#outputs-and-logs)
- [Repository layout](#repository-layout)
- [Troubleshooting](#troubleshooting)

## How it works

```mermaid
flowchart LR
    subgraph PC["Ground PC"]
        DM["DroneManager<br/>engel mission"]
    end
    subgraph Jetson["Jetson (on the drone)"]
        IM["ImageMatcher (C++)<br/>build/ImageMatcher"]
        PY["matches_onnx.py<br/>SuperPoint + LightGlue"]
        CAM["Camera / stream"]
    end
    PX4["Drone (PX4) + gimbal"]

    DM -- "SSH: launch / kill" --> IM
    DM -- "UDP 9020: start, stop, ..." --> IM
    IM -- "UDP 9020: corrections" --> DM
    CAM --> IM
    IM -- "shared memory: frame" --> PY
    PY -- "shared memory: matches" --> IM
    DM -- "MAVLink: velocity + gimbal rates" --> PX4
```

The work on the Jetson is split into two processes:

1. **`ImageMatcher`** (C++, `src_cpp/`) owns the loop. It reads frames from the camera
   (`--mode live`) or a network stream (`--mode stream`). It writes the newest grayscale
   frame into the shared-memory segment `single_frame_shm` and starts the Python matcher
   itself.
2. **`src_py/matches_onnx.py`** waits for a new frame, then:
   - runs **SuperPoint** for keypoints and **LightGlue** to match them against the target
     image, whose features it computes once at start-up;
   - filters the matches over a grid and refines them to sub-pixel accuracy with
     Lucas-Kanade;
   - writes them to the shared-memory segment `sp_sg_matches`.

   It uses TensorRT engines when they exist (`weights/trt/*.engine`), otherwise ONNX
   Runtime. Its output appears in ImageMatcher's log as `[python]` lines.

For every new match set, ImageMatcher then:

1. **Estimates the rotation** between the current view and the target from the matched
   bearings. PNEC is the default; `--rot-estimator nec|e` selects the alternative
   estimators used in the ablations.
2. **Estimates the translation error** from the matches once the rotation is removed:
   - `flow` (default): a signed fit of the matched points' remaining motion;
   - `ecc`: dense image alignment;
   - `parallax`: the earlier median-parallax gate.
3. **Decides per axis whether it has settled**, using a median over a time window. A
   settled axis gets zero command, so noise does not keep the drone moving.
4. **Turns the errors into commands** with a saturating control law (`tanh` by default,
   or `linear`, `pd`, `pid`):
   - rotation rates up to 5 deg/s;
   - velocities up to 50 cm/s, with a limit on how fast the command can change.
5. **Sends one UDP message per frame** to DroneManager (format below).
6. **Arrival:** once both rotation and translation have held at the target for about 1 s,
   it saves an end image, sends the "arrived" message and exits.

The method is described in detail in
[docs/thesis_methodology_implementation.md](docs/thesis_methodology_implementation.md)
and [PNEC_explained.md](PNEC_explained.md).

## Working with DroneManager

In normal operation ImageMatcher is not started by hand: DroneManager's `engel` mission
(`src/dronemanager/missions/engel.py`) launches it over SSH, talks to it over UDP and
stops it again. ImageMatcher itself does not know about DroneManager: it only reads its
command-line flags, listens for UDP commands, and answers whoever sent the last one.

A test goes through these steps:

1. **`engel-test-init`** (on the PC). DroneManager:
   - closes any previous test;
   - SSHes into the Jetson, `cd`s to the repo, activates `.venv` and starts
     `build/ImageMatcher` with the flags below;
   - checks the process is still alive after 1 s;
   - binds UDP port 9020 on the PC.

   ImageMatcher opens the camera, starts the Python matcher, computes the target's
   features, then waits for `start`.
2. **`engel-test-start`:**
   - DroneManager sends `start`;
   - ImageMatcher streams one correction per frame;
   - DroneManager turns them into velocity setpoints and gimbal rates.
3. **End.** ImageMatcher sends a final message (arrived, stopped or timeout) and exits.
   DroneManager holds position, closes the UDP channel and the SSH session, and kills the
   process if it is still running.

ImageMatcher's own output goes to DroneManager's debug log, prefixed `[ImageMatcher]`.
DroneManager also logs a warning with the exit code if the process ends unexpectedly.

### Configuration

The defaults for `test-init` are stored in DroneManager's `config.json`, so the command
can be called without arguments:

```json
"plugin_settings": {
  "engel": {
    "repositioning": {
      "ip": "192.168.0.10",          "data_port": 9020,
      "ssh_user": "dronetrekkers",   "binary": "build/ImageMatcher",
      "target_image": "controls/imagesGT1/GT1_Capture_20260629_153019.png",
      "target_dir": "targets",       "mode": "live",
      "stream": "tcp://10.116.88.38:9000",
      "imgWidth": 1920, "imgHeight": 1080, "simulation": 0, "timeout": 90,
      "camera": "auto",
      "extra_args": []
    }
  }
}
```

- `extra_args` is passed straight to ImageMatcher, e.g. `["--control", "pid"]`.
- The remote folder defaults to `/home/<ssh_user>/drone_repositioning`; set `home_dir` to
  change it.
- The SSH password is kept out of `config.json`, which is in git. It is read from an
  environment variable set before starting DroneManager:

  ```powershell
  $env:ENGEL_SSH_PASSWORD = "..."
  ```

### What DroneManager runs on the Jetson

With the config above, `engel-test-init` runs:

```bash
cd /home/dronetrekkers/drone_repositioning && source .venv/bin/activate && \
exec /home/dronetrekkers/drone_repositioning/build/ImageMatcher \
    --imgWidth 1920 --imgHeight 1080 --unreal 0 \
    --target /home/dronetrekkers/drone_repositioning/controls/imagesGT1/GT1_Capture_20260629_153019.png \
    --rtsp tcp://10.116.88.38:9000 --mode live --timer 90 --cmd_port 9020 --camera auto <extra_args...>
```

Each flag comes from a config key. Every key can be overridden for one call with the
`engel-test-init` option of the same name, e.g. `engel-test-init --timeout 120`:

| ImageMatcher flag | Config key / `test-init` option | Default | Notes |
|---|---|---|---|
| *(program)* | `binary` | `build/ImageMatcher` | Relative to `home_dir` |
| `--imgWidth`, `--imgHeight` | `imgWidth`, `imgHeight` | 1920, 1080 | Camera frame size |
| `--unreal` | `simulation` | 0 | 1 = Unreal Engine simulation. DroneManager then also forwards poses to `sim_ip:sim_port` |
| `--target` | `target_image`, or `target_dir` + `capture_idx` | see config | Prefixed with `home_dir`. With `capture_idx` (or during a replay) it becomes `<target_dir>/<file name of that capture's reference image>` |
| `--rtsp` | `stream` | `tcp://10.116.88.38:9000` | Only used with `--mode stream` |
| `--mode` | `mode` | `live` | `live` = camera on the Jetson, `stream` = URL in `--rtsp` |
| `--timer` | `timeout` | 90 | Seconds after `start` before ImageMatcher gives up with the *timeout* flag (`-3`) |
| `--cmd_port` | `data_port` | 9020 | UDP port for commands and corrections. It is the same number on both sides: DroneManager binds it on the PC and sends to it on the Jetson |
| `--camera` | `camera` | `auto` | Live camera: `auto`, `0`, `1` or a device path (see [Camera](#camera)), e.g. `engel-test-init --camera 1` |
| anything else | `extra_args` (config only) | `[]` | Appended unchanged, e.g. `["--control", "pid", "--trans-source", "ecc"]` |

The connection itself uses `ip` (the Jetson's address), `ssh_user`, the password and
`home_dir` (default `/home/<ssh_user>/drone_repositioning`).

Everything DroneManager does not pass runs with ImageMatcher's defaults (see
[ImageMatcher flags](#imagematcher-flags)). That includes:

- `--log ~/drone_repositioning/data/`;
- all the estimator and controller settings.

Ablation runs from DroneManager pass their flags through `extra_args`; they are recorded
in that run's `config_<stamp>.txt`.

### Commands (DroneManager CLI)

| Command | What it does |
|---|---|
| `engel-test-init` | Closes any previous test, starts ImageMatcher on the Jetson over SSH, waits until it is running and opens the UDP channel. Every config value can be overridden, e.g. `--target_image ... --timeout 120`. `--capture_idx N` uses the reference image of capture N from the loaded capture file (looked up by name in `target_dir`); during a replay the current capture is used automatically. |
| `engel-test-start` | Sends `start`. Corrections now flow to the drone and gimbal, and a motion log is written. |
| `engel-test-command <cmd>` | Sends `pause`, `resume`, `rotation_only`, `translation_only` or `stop`. |
| `engel-test-stop` | Sends `stop`. The drone holds position and the test shuts down. |
| `engel-test-close` | Stops and kills the remote process. |
| `engel-ssh-copy to/from <local> <remote>` | Copies files or folders to or from the Jetson, e.g. target images. |

A typical manual test:

```
engel-test-init
engel-test-start
...                       # watch the drone converge
engel-test-stop           # or wait for "Position correction target reached!"
```

During `engel-replay`, DroneManager does this on its own for every capture:

1. It flies to the stored GPS position and points the gimbal roughly.
2. It calls `test-init` and `test-start` with that capture's reference image.
3. It waits for the final message, then takes the new capture. If the correction ended
   with *stopped* or *timeout*, it skips the capture.

### UDP protocol (port 9020)

**DroneManager → ImageMatcher:** one command per line.

| Command | Effect |
|---|---|
| `start` | Begin repositioning. Until then ImageMatcher only waits. |
| `stop` | End, and reply with the *stopped* final message. |
| `pause` / `resume` | Freeze and continue. |
| `rotation_only`, `translation_only`, `resume_both` | Restrict which corrections are sent. |

**ImageMatcher → DroneManager:** one line per processed frame.

```
roll_rate,pitch_rate,yaw_rate,vx,vy,vz,flag
```

- Rates are in deg/s; velocities are in cm/s in the camera frame (x forward, y right,
  z down).
- DroneManager rotates the velocities into NED using the gimbal heading, limits them,
  sends them as velocity setpoints, and sends pitch/yaw rates to the gimbal.
- During normal operation `flag` is `0`. The last message of a run has all zeros and a
  negative flag:

| flag | Meaning | DroneManager reaction |
|---|---|---|
| `-1` | **arrived**: held the target pose | hold position, stop the test, take the capture |
| `-2` | **stopped**: `stop` command received | hold position, stop the test |
| `-3` | **timeout**: `--timer` ran out | hold position, stop the test, skip the capture during replay |

These values are defined in two places, `kFlag*` in `src_cpp/main.cpp` and `FLAG_*` in
DroneManager's `engel.py`, and must be kept in sync.

## Setup

### Building ImageMatcher (C++)

ImageMatcher is built on the Jetson itself. It only builds on Linux, because it uses POSIX
sockets, shared memory (`shm_open`/`mmap`), `fork`/`exec` for the Python process, and V4L2
for the camera. On a Windows PC it can be built inside WSL for offline tests.

#### Dependencies

| Dependency | Version | Used for |
|---|---|---|
| C++ compiler | C++17 (GCC 9 or newer) | the whole program (`std::filesystem`, `std::optional`, structured bindings) |
| CMake | ≥ 3.10 | build |
| OpenCV | 4.x, with the modules `core`, `imgproc`, `features2d`, `calib3d`, `video`, `videoio` | image processing, LK/ECC (`video`), essential matrix and pose (`calib3d`), capture (`videoio`) |
| OpenCV video backends | V4L2; FFmpeg for `--mode stream` | live USB camera (`CAP_V4L2`), RTSP/TCP streams (`CAP_FFMPEG`) |
| Eigen | ≥ 3.3 (header-only) | rotation estimation (PNEC), linear algebra |
| pthreads, librt | system | capture and UDP threads, shared memory |

No other third-party libraries are required. The PNEC estimator is part of the sources
(`include/pnec*.hpp`).

#### Installing the dependencies

On the Jetson (JetPack 5/6, Ubuntu 20.04/22.04), OpenCV is provided by JetPack:

```bash
sudo apt update
sudo apt install build-essential cmake git pkg-config libeigen3-dev
sudo apt install nvidia-opencv-dev      # JetPack's OpenCV; skip if `nvidia-jetpack` is installed
```

On a plain Ubuntu machine or WSL:

```bash
sudo apt install build-essential cmake git pkg-config libeigen3-dev libopencv-dev
```

The installed OpenCV must have the needed video backends. `opencv_version -v` lists them
under *Video I/O*; V4L/V4L2 must be `YES`, and FFMPEG must be `YES` for `--mode stream`:

```bash
opencv_version              # e.g. 4.8.0
opencv_version -v | grep -A12 "Video I/O"
```

If FFmpeg is missing, OpenCV has to be built from source with `-DWITH_FFMPEG=ON`
(and `libavcodec-dev libavformat-dev libswscale-dev` installed). `--mode live` works
without it.

#### Building

```bash
git clone --recursive https://github.com/Yacynte/drone_repositioning.git ~/drone_repositioning
cd ~/drone_repositioning
cmake -S . -B build
cmake --build build -j$(nproc)      # -> build/ImageMatcher
```

- `--recursive` also fetches the `controls` submodule (evaluation scripts). It is not
  needed for the build; it can be fetched later with `git submodule update --init`.
- The build type is fixed to **Release** in `CMakeLists.txt` (`set(CMAKE_BUILD_TYPE
  Release)`), so `-DCMAKE_BUILD_TYPE=Debug` on the command line has no effect. A debug
  build requires changing that line.
- After changing the sources, only `cmake --build build -j$(nproc)` has to be run again.
- DroneManager starts the binary at `build/ImageMatcher` relative to the repository
  (config key `binary`), so the build folder must keep that name.

Quick check after building. It should start, open the camera and wait for `start`; stop it
with Ctrl+C:

```bash
./build/ImageMatcher --mode live --target targets/<image>.png --timer 30
tail -f ~/drone_repositioning/data/log_*.txt
```

#### Camera

In `--mode live`, the camera is chosen at start-up by `findCamera()`
(`src_cpp/CameraFinder.cpp`), controlled by `--camera`:

| `--camera` | Behaviour |
|---|---|
| `auto` (default) | Tries `/dev/video0`, then `/dev/video1`; the first that opens **and delivers a frame** of the right size is used. Other devices (`/dev/video2`, ...) are never tried, because the drone can carry other cameras. |
| `0`, `1`, ... | `/dev/video0`, `/dev/video1`, ... |
| `/dev/...` | That device path |

A device only counts if it delivers a frame of the configured size (`--imgWidth` x
`--imgHeight`, 1920x1080 by default), because the shared-memory frame buffer only accepts
that size. This rules out:

- the metadata node of a USB camera (on the Jetson one camera usually creates two nodes,
  `video0` for images and `video1` for metadata);
- a camera that is busy, i.e. held by another process (it opens but gives no frames; the
  log line names the process, e.g. `in use by process 1234 (python3)`);
- a camera with a different resolution.

A camera at any other device has to be selected explicitly, e.g. `--camera 2` or its
`/dev/v4l/by-id/...` path.

The UltraSemi camera is slow to start and delivers no frames for about a second after its
format is set. Each candidate is therefore given 1 s after opening, then up to 5 s more for
a first frame, so the search takes a few seconds before the system is ready.

The working camera is left open and handed to the capture code, so it is not opened a
second time (re-opening a UVC camera right after closing it can hang). Its stable
`/dev/v4l/by-id/...` name is also used by the reader thread to reconnect, so a replugged
camera is found again even if its `videoN` number changed. If no camera works,
ImageMatcher logs `No working camera found` and exits.

When started from DroneManager, the launch script first stops any ImageMatcher and Python
matcher still running from an earlier run (e.g. after DroneManager was closed without
`engel-test-close`), since a leftover process holds the camera and port 9020.

The candidates and the selected camera are written to the log (`[Camera] ...` lines). To
check the cameras on the Jetson without starting the system:

```bash
./build/ImageMatcher --list-cameras 1                 # same search as --camera auto
./build/ImageMatcher --list-cameras 1 --camera 1      # test one camera
```

```
[Camera] /dev/v4l/by-id/usb-UltraSemi_USB3_Video_20210623-video-index0: OK 1920x1080
Selected: /dev/v4l/by-id/usb-UltraSemi_USB3_Video_20210623-video-index0
```

Other results: `can't open`, `opens but gives no frames (busy? ...)` and
`wrong size 1920x1200, needs 1920x1080`. A manually started ImageMatcher that is still
running makes the camera busy; it is stopped with `pkill ImageMatcher; pkill -f matches_onnx.py`.

The exit code is 0 when a camera works and 1 when none does. From DroneManager, the
camera is set with the config key `camera` (see
[What DroneManager runs on the Jetson](#what-dronemanager-runs-on-the-jetson)).

### Jetson: Python environment

DroneManager runs ImageMatcher from `~/drone_repositioning` with `.venv` activated, and
ImageMatcher calls `python3` from it. The `onnxruntime-gpu` wheel must match the JetPack
and Python version:

```bash
python3 -m venv ~/drone_repositioning/.venv
source ~/drone_repositioning/.venv/bin/activate
python3 --version          # e.g. 3.10
dpkg -l | grep jetpack     # e.g. JetPack 6.1 -> CUDA 12.6
# https://github.com/microsoft/onnxruntime/releases -> onnxruntime_gpu-<ver>-cp<py>-cp<py>-linux_aarch64.whl
pip install <onnxruntime_gpu wheel> -r requirements-cuda.txt
pip install cuda-python    # for the TensorRT engines (or pycuda)
```

The `tensorrt` Python package and `trtexec` come with JetPack. If the venv cannot see
`tensorrt`, it has to be created with `--system-site-packages`.

One-time system settings on the Jetson:

```bash
sudo timedatectl set-ntp on      # log timestamps are compared with DroneManager's
sudo usermod -aG video $USER     # camera access
echo 'options usbcore autosuspend=-1' | sudo tee /etc/modprobe.d/usb-autosuspend.conf  # USB camera dropouts
```

### Models: export on the PC, build engines on the Jetson

The models are exported to ONNX on a PC, where torch and LightGlue are easier to install;
ONNX does not depend on the Python or PyTorch version. The TensorRT engines are then built
on the Jetson, because they are tied to its GPU and TensorRT version.

**1. PC, one-time:**

```powershell
python -m venv .venv-export
.venv-export\Scripts\pip install torch --index-url https://download.pytorch.org/whl/cpu
.venv-export\Scripts\pip install -r requirements-export.txt
```

**2. PC, export, check and copy:**

```powershell
.venv-export\Scripts\python src_py/export_models.py --copy-to dronetrekkers@192.168.0.10:drone_repositioning/weights
```

This writes `weights/superpoint_640x480_k512.onnx` and
`weights/lightglue_640x480_k512.onnx`:

- **SuperPoint:** fixed 640×480 input and exactly 512 keypoints, spread over a 4×4 grid
  inside the model.
- **LightGlue:** fixed 512×512.

Faster variants are `--keypoints 256` (LightGlue's cost grows with K²), `--height 360`
(fits the 16:9 camera) and `--layers 6`. The accuracy (settle-px noise in the logs) should
be re-checked after any change.

**3. Jetson, build the engines** with the same numbers:

```bash
sudo nvpmodel -m 0 && sudo jetson_clocks       # full clocks
scripts/build_trt_engines.sh 640 480 512       # W H K [fp16|fp32]
```

This writes `weights/trt/superpoint.engine` and `weights/trt/lightglue.engine` and prints
the GPU time of each model. `matches_onnx.py` uses them automatically and logs
`TensorRT (native engine)` at start-up.

Other ways to run the matcher:
- `--backend onnx` forces ONNX Runtime with the old models (`superpoint.onnx`,
  `lightglue_patched.onnx`).
- `--sp-model` / `--lg-model` pick specific `.onnx` or `.engine` files.

### Target images

The target image must be on the Jetson. Its path is relative to `~/drone_repositioning`:

- `--target_image` gives a single file.
- With `--capture_idx`, DroneManager looks up the image by name in `targets/`.

Targets are copied over from DroneManager:

```
engel-ssh-copy to <local folder> targets --ssh_password ...
```

## Running it without DroneManager

For bench tests, ImageMatcher can be run directly, with commands sent from any UDP tool
(e.g. `src_test_py/flagctl.py`):

```bash
cd ~/drone_repositioning && source .venv/bin/activate
./build/ImageMatcher --mode live --target targets/target.png --timer 90
```

Alternatively, the launcher also starts the command console (`flagctl.py`, in tmux) and
the relay to the Unreal Engine simulation (`receive_msg.py`):

```bash
python src_test_py/launchRepositioning.py --mode live --target target_lab3.png
tmux attach -t flagctl
```

### ImageMatcher flags

| Flag | Default | Meaning |
|---|---|---|
| `--mode` | `stream` | `live`: V4L2 camera chosen by `--camera`; `stream`: URL in `--rtsp` |
| `--camera` | `auto` | Live camera: `auto`, an index (`0`, `1`) or a device path (see [Camera](#camera)) |
| `--list-cameras` | 0 | `1`: print which cameras deliver frames, then exit |
| `--camera-test` | 0 | `1`: open the camera once per capture-settings variant (size only, + FPS, + buffer counts) and print which deliver frames, then exit |
| `--cam-fps`, `--cam-buffers` | 0, 0 | Also set the camera FPS / OpenCV buffer count (0 = leave unset; setting them stopped the UltraSemi camera from delivering frames with the Jetson's OpenCV) |
| `--rtsp` | | Stream URL (`rtsp://...` or `tcp://...`) |
| `--target` | `../target.png` | Target image. `--targetIndex N` uses `targets/targetImageN.jpg` instead |
| `--imgWidth`, `--imgHeight` | 1920, 1080 | Camera frame size |
| `--timer` | 300 | Seconds after `start` before giving up (final flag `-3`) |
| `--unreal` | 0 | 1 = Unreal Engine simulation (its axis convention and frame source) |
| `--cmd_ip`, `--cmd_port` | 0.0.0.0, 9020 | UDP command and correction port |
| `--log` | `~/drone_repositioning/data/` | Log folder |
| `--trans-source` | `flow` | Translation error: `flow`, `ecc` or `parallax` |
| `--settle-px`, `--axis-settle-px` | 1.5, 1.5/√3 | Arrival thresholds (px) for the flow/ecc gate |
| `--osc-arrival` | 1 | Also accept a settled oscillation as arrival |
| `--control` | `tanh` | Control law: `tanh`, `linear`, `pd`, `pid` (`--pd-td`, `--pid-ti`, `--pid-izone`) |
| `--rot-estimator` | `pnec` | Rotation estimator: `pnec`, `nec`, `e` |
| `--cov` | `tensor` | Keypoint covariance for PNEC: `tensor` or `identity` |
| `--lk` | 1 | Lucas-Kanade sub-pixel refinement of the matches |
| `--ecc-log` | 0 | Also compute the ECC estimate for the log |

## Outputs and logs

Each run writes these files to `--log` (default `~/drone_repositioning/data/`), all with
the same timestamp:

| File | Content |
|---|---|
| `log_<stamp>.txt` | Text log of ImageMatcher and the Python matcher (`[python]` lines, including per-stage timings) |
| `dataLog_<stamp>.csv` | Per-frame estimates, gate decisions and commands |
| `config_<stamp>.txt` | The settings of the run, used to group ablation results |
| `matches_<stamp>.npz` | Last match set sent to C++ |
| `images/` | Saved camera frames, including `imageEnd<stamp>.png` at arrival |

The logs are copied back with `engel-ssh-copy from <local folder> data` and plotted with
`plot_results.py`. While a test runs, DroneManager also writes its own `motion_log_*.csv`
(drone and gimbal pose) in its `engel_data_captures` log folder.

## Repository layout

| Path | Content |
|---|---|
| `src_cpp/`, `include/` | ImageMatcher: camera selection (`CameraFinder.cpp`), capture (`RstpReader.cpp`), rotation/translation estimation (`ImageMatcher.cpp`, `pnec*.hpp`), UDP I/O (`MetadataClient.cpp`), main loop and controllers (`main.cpp`) |
| `src_py/` | Python matcher (`matches_onnx.py`, `trt_runner.py`) and the ONNX export scripts (`export_models.py`, `export_*_static.py`) |
| `scripts/` | `build_trt_engines.sh` (runs on the Jetson) |
| `weights/` | ONNX models; `weights/trt/` holds the engines built on the Jetson |
| `targets/` | Target images on the Jetson |
| `src_test_py/` | Launcher, command console, Unreal Engine relay, and dev/benchmark tools |
| `controls/` | Submodule: simulation controller and the evaluation/plotting scripts |
| `docs/` | Method write-up |

## Troubleshooting

- **`test-init` reports "No SSH password".** `ENGEL_SSH_PASSWORD` was not set before
  starting DroneManager; alternatively, `--ssh_password` can be passed.
- **"ImageMatcher exited right after launch".** The end of the newest `log_*.txt` on the
  Jetson shows the reason. The usual causes are a wrong target path, a camera that cannot be opened,
  or port 9020 still in use by an old run (`pkill ImageMatcher`).
- **No corrections arrive after `test-start`.** The PC firewall must allow incoming UDP on
  port 9020, where DroneManager listens.
- **Matching is slow.** The `[python] timing ...` lines show the time per stage. If the log
  does not mention `TensorRT`, the engines are missing (see above); the `nvpmodel` and
  `jetson_clocks` settings should also be checked.
- **The engine does not load ("built with another TensorRT version").** Engines have to be
  rebuilt with `scripts/build_trt_engines.sh` on the Jetson after every JetPack update.
