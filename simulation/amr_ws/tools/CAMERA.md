# OV3660 calibration

The PDF is a 9 × 6 inner-corner board with 18 mm squares. Print at actual size on A4, measure the 100 mm scale, and keep the board flat. Use the final lens focus, mount, resolution and unenhanced stream. Repeat after changing any of them.

From the workspace root, with the local camera gateway running, capture 15–25 sharp views. Tilt the board in both axes and move it across the field of view, keeping every corner visible. Press Space to save and Q to exit.

```bash
python3 tools/calibrate_camera.py capture board_views
python3 tools/calibrate_camera.py capture floor_views
```

For the second command use the mounted camera with the robot level and stationary. Mark two columns 15 cm to either side of the robot centerline on level ground. Measure all distances forward from the ground projection of the base_link origin. Mark rows at 35, 45, 85, 120 and 170 cm. Capture one clear frame with all ten markers visible. Replace FRAME.png below with its filename.

```bash
python3 tools/calibrate_camera.py solve board_views --floor floor_views/FRAME.png --out ov3660
```

Click the undistorted image at each prompt. Select left then right at 35, 85 and 170 cm, then left and right at 45 and 120 cm. The last two rows independently check the lookahead distances. Backspace undoes a click. The solver rejects fits over 1 pixel lens RMS or 40 mm marker error. These are screening thresholds, not a guarantee of lane accuracy. Review the reported errors and check a separate measured tape layout before driving.

The solver creates a new directory with lens.json, near.json and far.json. Simulation files stay unchanged. Run the calibrated camera node alone for a stationary preview.

```bash
source /opt/ros/jazzy/setup.bash
source install/local_setup.bash
ros2 run amr_description esp32_vision_node.py --ros-args -p source:=http -p calibration_dir:="$PWD/ov3660"
```

Inspect /camera/processed and /camera/birdseye. Confirm a 40 cm lane has the expected width and the lateral error is close to zero when centered. Check both lookaheads at known offsets. The calibration has only been tested with synthetic inputs until real views are captured.
