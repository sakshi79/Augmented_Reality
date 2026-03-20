# Camera Calibration & Augmented Reality

A real-time AR pipeline built with OpenCV. One binary, four tasks — detect a
checkerboard target, calibrate the camera, estimate pose, and render a virtual
3-D object that tracks the board as the camera or target moves.

---

## Project structure

```
.
├── main.cpp          # Entry point — parses task number, dispatches to task runner
├── config.h          # Shared constants (board size, square size, sub-pixel params)
├── task1.h / .cpp    # Detect and extract checkerboard corners
├── task2.h / .cpp    # Camera calibration (saves calibration.yml)
├── task3.h / .cpp    # Pose estimation with solvePnP, draws board axes
├── task4.h / .cpp    # Projects a virtual wireframe cube onto the board
└── CMakeLists.txt
```

Each task has its own `.h`/`.cpp` pair. `main.cpp` includes all four headers
and routes to the correct `runTaskN()` function based on the first argument.

---

## Prerequisites

OpenCV 4.x with development headers.

**macOS (Homebrew)**
```bash
brew install opencv
```

**Ubuntu / Debian**
```bash
sudo apt update && sudo apt install libopencv-dev
```

**Windows**
Download the installer from https://opencv.org/releases and ensure
`pkg-config` is on your PATH, or point CMake at your OpenCV install directory.

---

## Build

**CMake (recommended — works on all platforms)**
```bash
cmake -B build
cmake --build build
```
Binary: `build/ar_project` (or `build/ar_project.exe` on Windows)

**Direct compile (Linux / macOS)**
```bash
g++ -std=c++17 main.cpp task1.cpp task2.cpp task3.cpp task4.cpp \
    -o ar_project $(pkg-config --cflags --libs opencv4)
```

---

## Usage

```
./ar_project <task> [camera_index | video_file]
```

| Argument | Meaning |
|----------|---------|
| `1` | Task 1 — detect and display checkerboard corners |
| `2` | Task 2 — collect calibration frames, calibrate, save `calibration.yml` |
| `3` | Task 3 — estimate pose and draw world axes *(requires `calibration.yml`)* |
| `4` | Task 4 — render virtual cube on board *(requires `calibration.yml`)* |
| *(optional)* numeric | Webcam index to use (default `0`) |
| *(optional)* string | Path to a video file instead of webcam |

**Examples**
```bash
./ar_project 1                    # Task 1, default webcam
./ar_project 2 1                  # Task 2, webcam index 1
./ar_project 3 recording.mp4      # Task 3, from a video file
./ar_project 4                    # Task 4, default webcam
```

---

## Keyboard shortcuts (all tasks)

| Key | Action |
|-----|--------|
| `q` or `ESC` | Quit |
| `s` | Save current annotated frame to `taskN_frame_M.png` *(Tasks 1 & 2)* |
| `c` | Capture calibration frame *(Task 2 only, requires corners detected)* |

---

## Task details

### Task 1 — Corner detection (`task1.h / task1.cpp`)

Detects the checkerboard in real time and refines corners to sub-pixel accuracy.

**Key functions**

| Function | Purpose |
|----------|---------|
| `detectCorners(gray, corners)` | Runs `findChessboardCorners()` + `cornerSubPix()`, returns `true` if all corners found |
| `drawCornersOverlay(frame, corners, found)` | Annotates the frame with colour-coded corners, count, and first-corner coordinates |
| `runTask1(argc, argv)` | Interactive loop |

**Detection flags used inside `findChessboardCorners()`**
- `CALIB_CB_ADAPTIVE_THRESH` — local thresholding, robust to uneven lighting
- `CALIB_CB_NORMALIZE_IMAGE` — compensates for ambient brightness variation
- `CALIB_CB_FAST_CHECK` — skips full search when no corners are likely present

**Sub-pixel refinement** (`cornerSubPix`)
- Search window: 11 × 11 px
- Termination: ε < 0.001 or 30 iterations

**Board configuration** (edit in `config.h` to change)
```cpp
constexpr int BOARD_COLS = 9;       // internal corners, horizontal
constexpr int BOARD_ROWS = 6;       // internal corners, vertical
constexpr float SQUARE_SIZE = 1.0f; // each square = 1 world unit
```

`corner_set[0]` is the **upper-left** internal corner when the board's long
axis is horizontal.

---

### Task 2 — Camera calibration (`task2.h / task2.cpp`)

Collects board-detected frames, runs `cv::calibrateCamera()`, and saves
results to `calibration.yml`.

**Key functions**

| Function | Purpose |
|----------|---------|
| `buildObjectPoints()` | Generates the 54 3-D board-space corner coordinates (Z = 0 plane) |
| `collectCalibrationFrames(...)` | Interactive capture: press `c` when corners are shown |
| `calibrateCamera(...)` | Runs OpenCV calibration, prints RMS error, saves YAML |
| `loadCalibration(filename, ...)` | Reads `calibration.yml` for use in Tasks 3 & 4 |

**Recommended workflow**
1. Run `./ar_project 2`
2. Move the board to ~15 distinct positions / angles and press `c` each time
3. The program calibrates automatically once 15 frames are captured
4. Check the printed RMS error — values below ~0.5 px are good

**Output file: `calibration.yml`**
```yaml
camera_matrix: [fx, 0, cx, 0, fy, cy, 0, 0, 1]
dist_coeffs:   [k1, k2, p1, p2, k3]
rms_error:     0.312
image_width:   1280
image_height:  720
```

---

### Task 3 — Pose estimation (`task3.h / task3.cpp`)

Uses `solvePnP()` each frame to find the rotation and translation that maps
the board to the camera. Draws X / Y / Z axes on the board origin.

**Key functions**

| Function | Purpose |
|----------|---------|
| `estimatePose(corners, K, D, rvec, tvec)` | Calls `cv::solvePnP()`, returns rotation + translation vectors |
| `drawAxes(frame, K, D, rvec, tvec, len)` | Projects and draws RGB axis arrows via `projectPoints()` |
| `runTask3(argc, argv)` | Interactive loop (loads `calibration.yml` on startup) |

Axis colours: **X = red**, **Y = green**, **Z = blue** (pointing out of board toward camera).

---

### Task 4 — Virtual object (`task4.h / task4.cpp`)

Projects a wireframe cube anchored to the board. The cube automatically
moves and re-orients as the camera or board moves, because it is redrawn
each frame using the current `rvec` / `tvec` from `solvePnP()`.

**Key functions**

| Function | Purpose |
|----------|---------|
| `drawVirtualCube(frame, K, D, rvec, tvec, col, row, side)` | Projects 8 cube corners via `projectPoints()` and draws 12 edges |
| `runTask4(argc, argv)` | Interactive loop (loads `calibration.yml` on startup) |

Edge colours: bottom face **green**, top face **cyan**, vertical pillars **white**.
Default cube: 2 × 2 × 2 board units, base at board origin (col 0, row 0).

---

## Limitations

- **Partial occlusion** — all 54 corners must be visible simultaneously;
  any occlusion causes detection to fail for that frame
- **Oblique angles** — detection degrades beyond roughly 70° from frontal
- **Screen glare** — displaying the board on a phone / tablet can introduce
  glare that obscures parts of the pattern at certain angles
- **Symmetry ambiguity** — the checkerboard is symmetric under 180° rotation,
  so corner ordering can flip between detections; using an ArUco pattern
  avoids this
- **Distance extremes** — board partially out of frame (too close) or too
  small in the image (too far) both prevent detection
- **Calibration quality** — Tasks 3 and 4 depend on a good calibration;
  ensure diverse board poses and a low RMS error (< 0.5 px recommended)
