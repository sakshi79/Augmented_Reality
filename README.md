# Camera Calibration & Augmented Reality

A real-time AR pipeline built with OpenCV. One binary, eight tasks — detect a
checkerboard target, calibrate the camera, estimate pose, and render virtual
3-D objects that track the board as the camera or target moves. Includes Harris
corner detection and ORB-based AR on arbitrary flat targets.

---

## Project structure

```
.
├── main.cpp              # Entry point — parses task number, dispatches to task runner
├── config.h              # Shared constants (board size, square size, sub-pixel params)
├── task1.h / .cpp        # Detect and extract checkerboard corners
├── task2.h / .cpp        # Collect calibration images (saves calib_N.png)
├── task3.h / .cpp        # Camera calibration (loads calib_N.png, saves calibration.yml)
├── task4.h / .cpp        # Camera position via solvePnP (prints R/T vectors)
├── task5.h / .cpp        # Reproject outside corners (reprojection check)
├── task6.h / .cpp        # Virtual 3-D shapes: wireframe + OpenGL shaded rendering
├── task7.h / .cpp        # Harris corner feature detection with live controls
├── task8.h / .cpp        # Custom target AR via ORB feature matching
├── ball.png              # Reference image for custom target (Task 8)
├── teabag.png            # Reference image for custom target (Task 8)
└── CMakeLists.txt
```

Each task has its own `.h`/`.cpp` pair. `main.cpp` includes all eight headers
and routes to the correct `runTaskN()` function based on the first argument.

---

## Prerequisites

OpenCV 4.x with development headers, plus OpenGL and GLFW (required by Task 6).

**macOS (Homebrew)**
```bash
brew install opencv glfw
```

**Ubuntu / Debian**
```bash
sudo apt update && sudo apt install libopencv-dev libglfw3-dev libglu1-mesa-dev
```

**Windows**
Download the OpenCV installer from https://opencv.org/releases and install GLFW
from https://www.glfw.org. Ensure `pkg-config` is on your PATH, or point CMake
at each install directory manually.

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
    task5.cpp task6.cpp task7.cpp task8.cpp \
    -o ar_project \
    $(pkg-config --cflags --libs opencv4) \
    -lGL -lGLU -lglfw
```

---

## Usage

```
./ar_project <task> [camera_index | video_file]
```

| Argument | Meaning |
|----------|---------|
| `1` | Task 1 — detect and display checkerboard corners |
| `2` | Task 2 — collect calibration images, save `calib_N.png` |
| `3` | Task 3 — calibrate camera, save `calibration.yml` *(requires calib images)* |
| `4` | Task 4 — estimate current camera position, print R/T *(requires `calibration.yml`)* |
| `5` | Task 5 — reproject outside board corners *(requires `calibration.yml`)* |
| `6` | Task 6 — render virtual 3-D shapes on board *(requires `calibration.yml`)* |
| `7` | Task 7 — Harris corner feature detection with live controls |
| `8` | Task 8 — AR on a custom flat target *(requires `calibration.yml`)* |
| *(optional)* numeric | Webcam index to use (default `0`) |
| *(optional)* string | Path to a video file or image instead of webcam |

**Examples**
```bash
./ar_project 1                    # Task 1, default webcam
./ar_project 2 1                  # Task 2, webcam index 1
./ar_project 3                    # Task 3, calibrate from saved images
./ar_project 4                    # Task 4, default webcam
./ar_project 5                    # Task 5, default webcam
./ar_project 6                    # Task 6, default webcam
./ar_project 7                    # Task 7, default webcam
./ar_project 8 recording.mp4      # Task 8, from a video file
```

---

## Keyboard shortcuts (all tasks)

| Key | Action |
|-----|--------|
| `q` or `ESC` | Quit |
| `s` | Save current annotated frame to a PNG snapshot |
| `c` | Capture calibration frame *(Task 2 only, requires corners detected)* |
| `1`–`4` | Select shape *(Task 6 only)* |
| `Tab` | Toggle wireframe / shaded render mode *(Task 6 only)* |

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
constexpr int   BOARD_COLS  = 9;    // internal corners, horizontal
constexpr int   BOARD_ROWS  = 6;    // internal corners, vertical
constexpr float SQUARE_SIZE = 1.0f; // each square = 1 world unit
```

`corner_set[0]` is the **upper-left** internal corner when the board's long
axis is horizontal.

---

### Task 2 — Collect calibration images (`task2.h / task2.cpp`)

Captures board-detected frames and saves them as `calib_1.png`, `calib_2.png`, …
for use by Task 3.

**Recommended workflow**
1. Run `./ar_project 2`
2. Move the board to distinct positions and orientations
3. Press `c` each time the corners are detected to save a frame
4. Collect at least 15 frames covering a variety of angles and distances
5. Press `q` when done — the images are ready for Task 3

---

### Task 3 — Camera calibration (`task3.h / task3.cpp`)

Loads the saved `calib_N.png` images, runs `cv::calibrateCamera()`, and writes
intrinsics and distortion coefficients to `calibration.yml`.

**Key functions**

| Function | Purpose |
|----------|---------| 
| `buildObjectPoints()` | Generates the 54 3-D board-space corner coordinates (Z = 0 plane) |
| `calibrateCamera(...)` | Runs OpenCV calibration, prints RMS error, saves YAML |
| `loadCalibration(filename, ...)` | Reads `calibration.yml` for use in Tasks 4–8 |

Check the printed RMS reprojection error — values below ~0.5 px indicate a
good calibration.

**Output file: `calibration.yml`**
```yaml
camera_matrix: [fx, 0, cx, 0, fy, cy, 0, 0, 1]
dist_coeffs:   [k1, k2, p1, p2, k3]
rms_error:     0.312
image_width:   1280
image_height:  720
```

---

### Task 4 — Camera position (`task4.h / task4.cpp`)

Loads `calibration.yml`, then each frame runs `solvePnP()` on the detected
checkerboard to compute the rotation and translation that maps board-space to
camera-space. The resulting R and T vectors are printed to the terminal.

**Key functions**

| Function | Purpose |
|----------|---------| 
| `estimatePose(corners, K, D, rvec, tvec)` | Calls `cv::solvePnP()`, returns rotation + translation vectors |
| `runTask4(argc, argv)` | Interactive loop (loads `calibration.yml` on startup) |

---

### Task 5 — Reproject outside corners (`task5.h / task5.cpp`)

Uses `projectPoints()` to reproject the four extreme internal corners of the
board (TL, TR, BL, BR) back onto the image each frame and verifies that they
land on the correct physical locations. This is a direct visual sanity-check
that calibration and pose estimation are correct.

A connecting outline rectangle is drawn between the four reprojected points and
each is labelled. *Requires `calibration.yml`.*

---

### Task 6 — Virtual 3-D shapes (`task6.h / task6.cpp`)

Renders one of four selectable shapes floating above the checkerboard in two
switchable render modes. *Requires `calibration.yml`.*

**Shapes** (press `1`–`4` or click on-screen)

| Key | Shape |
|-----|-------|
| `1` | Cube |
| `2` | Sphere |
| `3` | Icosahedron |
| `4` | Octahedron |

**Render modes** (press `Tab` or click on-screen)

- **Wireframe** — pure OpenCV: `projectPoints()` + `cv::line()`, no extra dependencies
- **Shaded** — OpenGL fixed-function Phong shading via GLFW offscreen render,
  composited back onto the webcam frame with `glReadPixels`

**Key functions**

| Function | Purpose |
|----------|---------| 
| `buildCube / buildSphere / buildIcosahedron / buildOctahedron(...)` | Return `vector<Line3D>` wireframe geometry |
| `drawVirtualObject(frame, lines, K, D, rvec, tvec)` | Projects and draws all line segments |
| `runTask6(argc, argv)` | Interactive loop |

---

### Task 7 — Harris corner detection (`task7.h / task7.cpp`)

Implements Harris corner detection on a live video stream with three parameters
adjustable in real time via clickable ▲ / ▼ buttons drawn on the video frame.

**Harris response formula per pixel:**

```
R = det(M) - k × trace(M)²
```

where M is the local gradient auto-correlation matrix, R >> 0 indicates a corner,
R << 0 indicates an edge, and R ≈ 0 indicates a flat region.

**Adjustable parameters**

| Parameter | Range | Effect |
|-----------|-------|--------|
| Block size | 2–15 | Neighbourhood size for gradient matrix M |
| Aperture | 3 / 5 / 7 | Sobel kernel size for computing image gradients |
| Threshold % | 0–100 | Fraction of peak response required to count as a corner |

Two windows are shown simultaneously:
- **"Task 7 – Live Features"** — frame with detected corner dots and the control panel
- **"Task 7 – Response Map"** — Harris R map false-coloured as a heat-map

**Key functions**

| Function | Purpose |
|----------|---------| 
| `detectHarrisCorners(gray, blockSize, apertureSize, kHarris, threshold)` | Returns vector of detected corner pixel positions |
| `drawHarrisResults(frame, corners, response, responseVis)` | Annotates frame and produces heat-map |
| `runTask7(argc, argv)` | Interactive loop with ▲/▼ buttons |

---

### Task 8 — Custom target AR (`task8.h / task8.cpp`)

Tracks any flat, texture-rich target using ORB feature matching and a RANSAC
homography, then overlays virtual 3-D objects anchored to the target.
*Requires `calibration.yml`.*

**Pipeline per frame**
```
ORB(reference) ── kNN match (Lowe ratio 0.75) ──► good matches
ORB(frame)                                         ↓
                                       findHomography (RANSAC)
                                                    ↓
                     refCorners [TL,TR,BR,BL] ──► trackedCorners
                                                    ↓
             worldPts (flat plane, physW × physH) ──► solvePnP
                                                    ↓
                          drawAxes + drawVirtualObject (pyramid + cube)
```

**Good targets:** book covers, posters, magazines, printed photos, box faces.

**Poor targets:** plain coloured walls, reflective or transparent surfaces,
objects with no texture or contrast.

Two reference images are included: `ball.png` and `teabag.png`.

**Key functions**

| Function | Purpose |
|----------|---------| 
| `loadCustomTarget(imagePath, physW, physH)` | Loads reference image, applies CLAHE, computes ORB features |
| `detectCustomTarget(frame, gray, target, K, D, rvec, tvec, trackedCorners)` | kNN + ratio test + RANSAC homography + solvePnP |
| `drawTargetOverlay(frame, corners, K, D, rvec, tvec)` | Draws boundary quad, axis labels, and board axes |
| `runTask8(argc, argv)` | Interactive loop |

---

## Calibration-dependent task summary

| Task | Needs `calibration.yml` |
|------|------------------------|
| 1 | No |
| 2 | No |
| 3 | No (produces it) |
| 4 | Yes |
| 5 | Yes |
| 6 | Yes |
| 7 | No |
| 8 | Yes |

---

## Limitations

- **Partial occlusion** — all 54 corners must be visible simultaneously for
  checkerboard-based tasks; any occlusion causes detection to fail for that frame
- **Oblique angles** — checkerboard detection degrades beyond roughly 70° from frontal
- **Screen glare** — displaying the board on a phone / tablet can introduce glare
  that obscures parts of the pattern at certain angles
- **Symmetry ambiguity** — the checkerboard is symmetric under 180° rotation,
  so corner ordering can flip between detections; using an ArUco pattern avoids this
- **Distance extremes** — board partially out of frame (too close) or too small
  in the image (too far) both prevent detection
- **Calibration quality** — Tasks 4–6 and 8 depend on a good calibration;
  ensure diverse board poses and a low RMS error (< 0.5 px recommended)
- **Task 8 target texture** — targets with low contrast or repetitive texture
  will produce insufficient ORB matches and tracking will fail
- **Task 6 OpenGL dependency** — GLFW and OpenGL must be installed for the
  shaded render mode; the wireframe mode works without them