# YuMi camera calibration

This is a ROS 2 Jazzy package for a stationary camera and a ChArUco board rigidly
attached to one YuMi end effector. The board mounting transform is unknown.

- Read `.agents/skills/code-comment-standard/SKILL.md` and its Python reference
  when editing Python, and inspect affected comments after each change. These
  files are copied unchanged from `wrap_the_bear` at the user's request.
- Keep mathematical code independent of ROS and hardware. Use meters, radians,
  quaternion xyzw, and `T_A_B` to map B coordinates into A coordinates.
- Collection initializes both arms once via the existing dual-arm trajectory
  action using saved calibration positions, reads streams and TF
  and offers a capture service. Do not start drivers. After start checks,
  menu choices 1–4 close only the left gripper before arm motion. Choices 1–2
  then zero effort, while 3–4 and standalone automatic execution hold 5 N
  inward. Preview and manual capture must not command grippers.
- Keep the 14 saved initialization angles in robot.joint_names order. The board
  is on the left arm; the right arm uses the live-read reference in
  `robot.fixed_arm` as its one-time startup target. For the full-joint controller, keep right targets constant throughout automatic collection. Do not track or correct right-arm deviations. Preserve named
  joint order. Read board selection and metric sizes
  from `config/calibration.yaml`; the current board has 7 columns and 5 rows, 22 mm square
  length, and 16 mm marker length.
- Do not overwrite datasets, calibration results, or `wrap_the_bear` calibration.
- Agent verification is limited to syntax, pure functions, synthetic images,
  and synthetic mathematical data unless the user authorizes hardware testing.
- Document sample schema, transform directions, and checks in `README.md`.
- Report checks actually run separately from ROS/hardware checks not run.
