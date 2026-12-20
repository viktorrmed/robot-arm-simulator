# Robot Arm Simulator

An interactive 3D workspace for exploring a six-actuator robotic arm. Built with Three.js, the simulator combines STL model visualization, forward and inverse kinematics, collision-aware motion, live telemetry, and a sample ball-pickup task.

## What you can do

| Explore | Control |
|---|---|
| View the arm in a generated skybox scene with a workbench and ball target. | Adjust each joint and the gripper with sliders or numeric inputs. |
| Inspect joint coordinate frames and the tool-center-point (TCP) pose. | Use presets or move to the yellow IK target. |
| Analyze the Jacobian, manipulability, and near-singular poses. | Try the scripted pickup sequence and reset the ball. |
| Visualize the reachable workspace. | Export the recorded trajectory as CSV or JSON. |

## Start the simulator

Requirements: Node.js and npm.

```sh
npm install
npm run dev
```

Open the local URL printed by Vite. To create a production build, run `npm run build`.

## Using the interface

- **Forward (FK):** Move the joints directly and read their current angles, the TCP position, and its Roll/Pitch/Yaw orientation.
- **Inverse (IK):** Enter a target position and optionally an orientation. The solver searches for safe joint configurations and animates toward a solution.
- **Demo:** Move to the current yellow target marker using inverse kinematics.
- **Workspace point cloud:** Show reachable, collision-safe sample positions.
- **Try pickup / Reset ball:** Run the IK-driven grasp sequence or return the ball to its stand.
- **Trajectory export:** Download the most recent animated motion as CSV or JSON.

## Kinematic model

The arm has five rotary joints and a sixth actuator for opening the gripper. Forward kinematics use the modified Denavit–Hartenberg convention:

`T(i-1, i) = Rx(alpha) · Tx(a) · Rz(theta) · Tz(d)`, where `theta = joint angle + offset`.

| Joint | alpha | a (mm) | d (mm) | Offset |
|---|---:|---:|---:|---:|
| J1 · Base | 0° | 0 | 90.236 | 0° |
| J2 · Shoulder | -90° | 23.142 | 15.749 | -90° |
| J3 · Elbow | 0° | 113.118 | 0 | +90° |
| J4 · Wrist 1 | +90° | 0 | 129.3 | +90° |
| J5 · Wrist 2 | -90° | 0 | 0 | 0° |

J5 is limited to ±90°. The gripper opens from 0 to 20 mm; it does not change the TCP. The TCP is the grasp point between the fingers, with Z along the approach direction and X along the closing direction.

Inverse kinematics use numerical damped least squares and a geometric Jacobian. The solver tries 55 initial configurations, returns up to six distinct safe solutions, and supports optional orientation matching. Because the arm has five rotary joints, a requested position may be reachable even when its full orientation is not; the interface reports the resulting error.

## Motion safety and limitations

- Motion is checked along its path against the floor and conservative oriented bounding-box estimates for self-collision.
- When a path reaches a limit, the simulator stops at the last safe position. IK and workspace samples also exclude unsafe poses.
- Connected parts within two joint frames are treated as one assembly, so designed overlaps are allowed.
- The base is fixed. This is a kinematic simulator, not a physics model: it does not simulate gravity, mass, loads, or real-world tipping.
- Table and pedestal geometry are visual props; the virtual floor guard uses the robot's Z = 0 plane.

## Model and configuration

`public/config/robot.json` contains the DH parameters, joint limits, tool transform, STL placements, gripper mechanism, presets, and collision settings. The original STL parts are stored in `public/models/centralization_arm/`.

Gripper links and fingers are assembled as a parallelogram so the jaws remain parallel. To adjust a model part's home pose, edit its 4×4 transform in the JSON configuration; gripper linkage placement is configured there as well.

## Project layout

| Path | Responsibility |
|---|---|
| `src/kinematics.js` | Forward/inverse kinematics, Jacobian, and workspace sampling |
| `src/robot.js` | STL loading, joint scene graph, motion, and collision limits |
| `src/gripper.js` | Gear, link, and finger transforms |
| `src/collision.js` | Geometry support points and floor-clearance calculations |
| `src/pickup.js` | Ball-pickup task sequence |
| `src/ui.js` | Joint controls, IK inputs, and telemetry panels |
| `src/main.js` | Three.js scene, camera, lighting, and animation loop |
| `public/config/robot.json` | Robot geometry, kinematics, and motion settings |
| `public/models/centralization_arm/` | STL model files in millimeters |

## Tests

Run the focused checks with:

```sh
npm run test:fk
npm run test:ik
npm run test:collision
npm run test:pickup
npm run test:floor
```
