AMR | Pure Pursuit

Extract the ZIP, set the extracted folder as the MATLAB Current Folder,
open amr_pursuit.slx and use the Course switch before pressing Run.
Choose the lower input (Task 2) to see both lane changes.

Open Steering > Pure Pursuit. Stateflow commands a nonzero lateral step
during ChangeLeft and ChangeRight. Trajectory passes the lane geometry
to Steering. Pure Pursuit finds a target on the cosine path or the straight
continuation of the destination lane. The target is measured from the
estimated rear axle. The yaw command is 2*v*lateral/(distance squared).
The Lane change switch selects that command during both shifts and the
existing PID plus heading controller elsewhere. Both paths share the
yaw limit and stop interlock.

P.lookahead in the Model Workspace sets the lookahead radius in metres.
Default 0.28 m. Localization uses only wheel odometry and the IMU.

Optional plot commands
  run_amr_pursuit(1)
  run_amr_pursuit(2)

After an interactive run, result.pursuitActive shows controller selection,
result.pursuitRate shows the raw pursuit command and result.turn is the
applied yaw command. Leave the meshes directory beside the model.

Requires MATLAB, Simulink, Stateflow, Simscape and Simscape Multibody.
Built for R2023a.
