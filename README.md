# FanucBlockConstruct — Fanuc M-6iB Domino Game

Industrial Robotics (University of Aveiro) project implementing an interactive MATLAB domino game between a human player and a **Fanuc M-6iB** industrial manipulator (TCP/IP via `RobCOMM` / `INITSERVER`), using computer vision to detect `60 × 30 × 30 mm` dominoes (pip values `1` to `5`) and pneumatic *Pick & Place* manipulation.

---

## Project Structure

```text
FanucBlockConstruct/
├── domino_game.m                        # Main game script (vision + decision logic + Pick & Place)
├── README.md                            # Project documentation
├── .gitignore
├── calibration/
│   ├── capture_calibration_photos.m     # Step 1: capture checkerboard photos for intrinsic calibration
│   ├── detect_table_corners.m           # Step 2: detect outer checkerboard corners P1..P4 on the table
│   ├── compute_table_homography.m       # Step 3: compute pixel->mm homography & save table_homography.mat
│   ├── camera_calib.mat                 # Camera intrinsic parameters (cameraParams)
│   ├── table_homography.mat             # Projective homography (tform) + calibrated Z heights & W/P/R
│   └── calibration_photos/              # Checkerboard images used in the Camera Calibrator app
├── tests/
│   ├── test_vision.m                    # Standalone vision test (dominoes, pips, centers in mm, angles)
│   ├── test_pixel_to_mm.m               # Quick single-domino centroid pixel->mm test
│   └── test_fanuc_comm.m                # RobCOMM TCP connection, joint/Cartesian motion & gripper test
└── fanuctoolbox/                        # MATLAB TCP/IP minitoolbox for Fanuc RobCOMM
```

---

## Requirements

- **MATLAB** with:
  - Image Processing Toolbox
  - Computer Vision Toolbox
  - MATLAB Support Package for USB Webcams (`webcam`, `webcamlist`) — on Windows, Image Acquisition Toolbox (`winvideo`)
- **Fanuc M-6iB** running the KAREL **`INITSERVER` (`RobCOMM`)** server on TCP port `4900` (default IP: `192.168.0.230`).

---

## 1. Calibration Guide (Camera + Table)

> If the camera and table have not moved, `calibration/camera_calib.mat` and `calibration/table_homography.mat` are already ready to use. Only repeat these steps if you reposition the camera or worktable.

### Step 1 — Intrinsic Camera Calibration (`camera_calib.mat`)
1. Run `calibration/capture_calibration_photos.m` in MATLAB and capture ~15–20 checkerboard photos at different positions and tilt angles (saved to `calibration/calibration_photos/`).
2. Open MATLAB's **Camera Calibrator** app (`cameraCalibrator`), load the images from `calibration/calibration_photos/`, enter the real square size in mm, and click **Calibrate**.
3. Export `cameraParams` to the Workspace and save it:
   ```matlab
   save('calibration/camera_calib.mat', 'cameraParams');
   ```

### Step 2 — Detect the 4 Table Corners (`P1` to `P4`)
1. Place the checkerboard flat on the worktable and **do not move it** until Step 3 is finished.
2. Run `calibration/detect_table_corners.m`.
3. The script displays the 4 extreme inner corners labeled **`P1`, `P2`, `P3`, `P4`** and saves their pixel coordinates to `calibration/temp_checkerboard_corners.mat`.

### Step 3 — Record Teach Pendant Coordinates & Generate `table_homography.mat`
1. Jog the robot in `T1` (`WORLD` frame) and touch the closed gripper tip to each corner **`P1`, `P2`, `P3`, `P4`**, recording `[X, Y]` in mm.
2. Touch the top surface of a domino on the table with the gripper vertical and record:
   - `Z_domino_top`
   - `W_vertical`, `P_vertical`, `R_base`
3. Update those values in `calibration/compute_table_homography.m` and run it.
4. Verify the mean reprojection error in the console (~`< 2 mm`) and confirm `calibration/table_homography.mat` was saved.

---

## 2. Testing Guide

### A) Test Fanuc Communication & Gripper (`tests/test_fanuc_comm.m`)
1. On the Fanuc controller:
   - Turn **`STEP` OFF** (LED off) and set a low **Speed Override** (`15%–20%`).
   - Start **`INITSERVER`** (`AUTO` + Teach Pendant `OFF` + `RESET` + `CYCLE START`, or in `T1` holding **Deadman + `SHIFT`** and pressing `FWD`).
2. Verify the controller IP in `tests/test_fanuc_comm.m` (`192.168.0.230`) and run:
   ```matlab
   run('tests/test_fanuc_comm.m')
   ```
3. It should read joints/Cartesian pose, lift `+20 mm` in Z, and open/close the gripper with no errors or timeouts.

### B) Test Computer Vision Standalone (`tests/test_vision.m`)
1. Place several dominoes on the matte black table.
2. Run:
   ```matlab
   run('tests/test_vision.m')
   ```
3. Verify the detected pip values (`1`–`5`), `(X, Y)` centers in mm, and world angles in the figure and console table.

### C) Test the Game in Simulation Mode (No Robot Motion)
1. In `domino_game.m` (`createConfig`), temporarily set:
   ```matlab
   cfg.simulationMode = true;
   ```
2. Place available pieces (including `[5|5]`) on the **left half** and leave the **right half** empty (or with a horizontal line of pieces).
3. From the repository root, run `domino_game` and press **`[ENTER]`** in the Command Window.
4. Verify the detected bank table, chosen piece, and green target overlay on the figure. Type `q` + `[ENTER]` to exit.

---

## 3. Running the Live Game (`domino_game.m`)

1. In `domino_game.m`, ensure `cfg.simulationMode = false;`.
2. Park the robot arm outside the camera field of view with the pneumatic gripper hoses untwisted.
3. With `INITSERVER` **`RUNNING`** and a safe Teach Pendant speed override (`15%–30%` for initial runs), run from the repository root:
   ```matlab
   domino_game
   ```
4. **Turn loop:**
   - **Left Half:** available pieces (piece bank).
   - **Right Half:** assembly board (pieces are always placed strictly horizontally in a straight line along the robot `Y` axis; the initial piece is `[5|5]` at `X = 776.395 mm, Y = 226.375 mm`).
   - Make your move manually on the right half (leaving ~`4 mm` gap between pieces), move your hand clear, and press **`[ENTER]`** for the robot's turn.
   - Type **`q`** + `[ENTER]` to exit and close TCP communication (`Comm_Close`).

### Key Configuration Parameters (`domino_game.m` -> `createConfig`)
- `cfg.robotIP` / `cfg.robotPort`: Fanuc controller IP and port (`'192.168.0.230'`, `4900`).
- `cfg.gripperAngleOffsetDeg`: change from `0.0` to `90.0` if the gripper jaws close across the domino length (`60 mm`) instead of its width (`30 mm`).
- `cfg.initialPiece` / `cfg.initialBoardPosMM`: first piece and `[X, Y]` placement position (`[5, 5]` at `[776.395, 226.375]`).
- `cfg.zSafe` / `cfg.zPick` / `cfg.zPlace`: safe travel height (`~200 mm`), pick height, and release height (loaded automatically from `calibration/table_homography.mat`).
