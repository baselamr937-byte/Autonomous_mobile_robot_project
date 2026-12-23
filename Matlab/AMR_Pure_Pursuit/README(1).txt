AMR  |  Known lane centres

Extract the ZIP. Set MATLAB's Current Folder to the extracted folder.
Open amr_centreline.slx, double-click Course while stopped, then press Run.

  Upper input    Task 1    Straight lane at y = 0 m
  Lower input    Task 2    Start at -0.20 m, change to +0.20 m, then return

Stop before switching courses. Leave Fast Restart off.
Keep the meshes folder next to the model. No setup script is required.

Optional plots
  run_amr_centreline       % selected course
  run_amr_centreline(1)    % straight lane, with a millimetre-scale plot
  run_amr_centreline(2)    % obstacle avoidance

The Stateflow chart selects known lane centres. The trajectory function
joins them smoothly when the ultrasonic sensor triggers a lane change.
The controller follows the reference using only the wheel and IMU pose
estimate. True position is logged for verification and used by the
simulated ultrasonic sensor to calculate obstacle returns.

The model starts from a known pose. It assumes fixed encoder calibration
factors of 0.990 and 0.988 and a gyro zero offset of 0.18 deg/s. These
match the nominal simulated wheel losses and gyro bias. A complementary
filter gives rapid turn changes to the gyro and slow changes to odometry.
Sensor noise, gyro drift, encoder quantization and motor variation remain
active. There is no external correction of accumulated position error.

Requires MATLAB, Simulink, Stateflow, Simscape and Simscape Multibody.
Built in R2023a.
