# 6-DOF Robotic Arm Simulator (Three.js + Vite)
Interactive 3D robotic arm simulator with forward and inverse kinematics, collision-aware motion, joint controls, and a ball-pickup demo.

## Getting started

```sh
npm install
npm run dev
npm run test:fk
npm run test:ik
npm run test:collision
npm run test:pickup
npm run test:floor
```

## Project structure

| File | Purpose |
|---|---|
| `public/config/robot.json` | DH parameters, joint limits, TCP, STL part poses, and presets |
| `public/models/centralization_arm/*.stl` | 3D model files (STL, mm) |
| `src/gripper.js` | Gripper mechanism: gears, links, and fingers (parallelogram) |
| `src/collision.js` | Fast check of the arm's lowest point (floor clearance) |
| `src/kinematics.js` | Forward kinematics (DH, modified/Craig), RPY — no Three.js |
| `src/ik.js` | IK controller: target marker, multiple solutions, workspace, trajectory export |
| `src/robot.js` | DH scene: joint groups, STL loading, and joint frames |
| `src/pickup.js` | Safe IK-driven demo that reaches for and attaches the sample ball |
| `src/ui.js` | Joint controls and data panel (angles, X/Y/Z, Roll/Pitch/Yaw) |
| `src/events.js` | Event bus (UI ↔ 3D without direct dependencies) |
| `src/main.js` | Scene, camera, OrbitControls, lighting, and main loop |

## DH table (modified convention, mm)

^{i-1}T_i = Rx(α_{i-1}) · Tx(a_{i-1}) · Rz(θ_i) · Tz(d_i), θ_i = q_i + offset_i

| i | α(i-1) | a(i-1) | d_i | offset | Joint |
|---|---|---|---|---|---|
| 1 | 0 | 0 | 90.236 | 0 | Base (yaw) |
| 2 | -90° | 23.142 | 15.749 | -90° | Shoulder (pitch) |
| 3 | 0 | 113.118 | 0 | +90° | Elbow (pitch) |
| 4 | +90° | 0 | 129.3 | +90° | Wrist 1 (forearm roll) |
| 5 | -90° | 0 | 0 | 0 | Wrist 2 (gripper tilt; axis is perpendicular to the fingers) |

Wrist 2 (J5) is mechanically limited to ±90° to prevent wrist over-rotation.

The sixth actuator (Wrist 3 · Gripper) opens the fingers (0–20 mm jaw spacing); it does not affect the TCP.
TCP is the grasp point between the closed fingers (`tool.matrix` in `robot.json`, frame 5):
Z = finger direction (approach), X = closing direction.

## Rotating plate and shoulder (v4)

`base_link_upper.stl` (blue) is a ⌀98 mm rotating plate resting on the base (z = 50.9 mm), with a shoulder mount.
The shoulder opening is offset 23.17 mm from the J1 axis (= DH `a` for J2), placing the shoulder at z = 90.236 mm
(J1 `d`). Therefore, all parts above the shoulder are raised by 39.7 mm compared with v3.

## Gripper (v4)

The gripper STL parts each use their own coordinate frame and are assembled in `src/gripper.js`
(parameters in `robot.json → gripper.mechanism`, in the `gripper_base.stl` frame):
- The right gear is on the servo axis and the left gear is on the pivot; they rotate in opposite directions (mirrored).
- Gear lever (31.1 mm) + link (31 mm) + finger form a parallelogram, keeping the fingers parallel.
- Opening o = 2·L·(cos θc − cos θ), θc = −124.2° (closed), L = lever length.
- `parts[].assembly` (gearL, gearR, linkL, linkR, fingerL, fingerR, sleeve) identifies each part.
- `mechanism.side`: `bottom` = mechanism below the plate, on the side of the servo housing (current setup);
  `top` = above the plate. `mountZ` = the surface where the gears and links attach; the fingers hang below them,
  with the thicker side of the jaws facing the plate. The TCP is centered between the jaws.
- The cyan plate (`gripper_base.stl`) is rotated 180° around its y-axis (through the midpoint between the gears),
  so the servo housing is on the opposite side of the mechanism; the leg rests on the purple joint,
  and the gripper is centered above the joint.

## Floor collision guard (v4)

Configured by `robot.json → collision` (`floorZ`, `margin`). Every movement (slider, number input, preset,
animation, IK) is checked along its path (≤ 1 mm estimated movement per step + bisection) and stops just before a floor collision.
About 300 convex-hull vertices are stored per part, making the check fast and accurate
(the test compares against every vertex). IK rejects solutions that hit the floor, and the workspace
shows only safe poses. The “Readouts → Floor clearance” panel displays the lowest point.

Non-adjacent part envelopes are also checked during manual movement and IK; parts within two joint frames are treated as
one connected assembly. The base is anchored to the scene and cannot tip, but this kinematic simulator does not model
gravity, mass, or load-dependent real-world stability.

## If a part is not aligned correctly

Each STL pose is a 4×4 matrix (`parts[].matrix`, row-major, in mm, at the home pose)
in `robot.json`. Gripper parts are positioned through `gripper.mechanism` (hole coordinates); code changes are not needed.

## Inverse kinematics (IK tab)

- Method: numerical damped least squares with a geometric Jacobian (`kinematics.js → solveIK`), subject to joint limits.
- Input: X, Y, Z (mm), with optional Roll/Pitch/Yaw. 55 initial configurations are tried to find distinct solutions.
- The robot has 5 rotary joints: position is exact when reachable; orientation may not always be achievable
  (the solver minimizes and displays the orientation error).
- Unreachable target: the marker turns red, the error is displayed, and the robot moves to the nearest pose.
- The Jacobian (6×5) and singularity analysis (σmin, manipulability) are shown in the right panel.
- Workspace: Monte Carlo point cloud (the “Workspace point cloud” option). Trajectory: CSV/JSON export.

## Environment and sample pickup

The scene uses a generated cube-texture sky, a workbench, and a ball on a small stand within the reachable workspace.
Use **Try pickup** to open the gripper, approach the ball with IK, close the gripper, and attach the ball to the tool.
Use **Reset ball** to return it to the stand.
The tabletop is aligned with the robot's Z = 0 collision plane; the table and stand are scene props, not physical bodies.
