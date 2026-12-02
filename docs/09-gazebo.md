# Gazebo: table and banana

The Gazebo backend extends the existing MoveIt/web workflow with a physical arm
model on a separate stand, a table, floor and a curved banana. It uses the same
`/arm_controller/follow_joint_trajectory` action as the simple simulator and the NanoBee bridge.
The default simple simulator remains available without launching Gazebo.

## Install and launch

Use the Gazebo version paired with your ROS distribution: Lyrical + Jetty
(the current development environment), or Jazzy + Harmonic.

```bash
source /opt/ros/lyrical/setup.bash
rosdep install --from-paths src --ignore-src -y
colcon build --symlink-install
source install/setup.bash
ros2 launch arm_start arm.launch.py simulator:=gazebo
```

Gazebo, RViz and the panel at http://localhost:8080 start together. The launch
spawns the arm, activates the joint state broadcaster and trajectory controller,
then installs the environment into MoveIt. The panel waits for confirmation of
the collision scene before allowing planning or execution.

For a server without GUI windows:

```bash
ros2 launch arm_start arm.launch.py simulator:=gazebo gazebo_gui:=false rviz:=false
```

`web_port:=8081` changes the panel port. `model:=arm.urdf.xacro` selects the primitive
arm model. `use_hardware:=true` and `simulator:=gazebo` are rejected together.
Do not run another arm backend in the same ROS domain at the same time.

If the panel cannot open port 8080, stop the previous launch or use a free port
such as `web_port:=8082`. Open the address shown in the `Web viewer at` log line.

## Camera in the web panel

The **Cameras** section follows the order of the `cameras` list in
`src/arm_gazebo/config/scene.yaml`. The default scene has three RGB cameras at
640 × 480 and 15 frames per simulated second.

| Panel | Default view | Raw ROS topic |
| --- | --- | --- |
| Camera 1 | Along local `tool0` +Z, 5 mm in front of the flange. | `/camera_1/image_raw` |
| Camera 2 | Fixed oblique view of the arm and table. | `/camera_2/image_raw` |
| Camera 3 | Fixed view straight down over the centre of the default table. | `/camera_3/image_raw` |

Each entry specifies a `parent` (`world` or a robot link) and a
`pose: [x, y, z, roll, pitch, yaw]` in metres and radians in that frame.
Gazebo cameras look along their local +X. Add, remove or reorder entries to
change the panel and ROS topics. For a custom scene use `scene_config:=/path/to/scene.yaml`.
An empty list or `camera:=false` disables the cameras. The panel also works with
`gazebo_gui:=false` on systems that support Gazebo sensor rendering.
The simple joint simulator has no rendered camera inputs.

## Banana model

With the default banana dimensions, Gazebo renders the textured mesh in
`src/arm_gazebo/arm_gazebo/models/banana/`. Open `banana.blend` to edit the
mesh or inspect its UV layout. The Blender file contains the skin texture, and
Gazebo loads the separate `banana.obj` and `banana_skin.png` from the installed
package. The OBJ uses metres and Z up, with its origin at the configured banana
position.

Gazebo and MoveIt share seven convex collision sections derived from the
textured mesh. The wider centre section gives the pads a continuous contact
surface around the usual grip point. The crushed model applies the same scale
to its visual and collision sections. `banana.position` is its spawn pose in
world. Changing `half_length`, `bend`, or `radius` selects a parametric visual and
collision profile. With `banana.dynamic` enabled, Gazebo supplies the current
pose and the approach target follows it.

## Rubik’s cube task

Run `ros2 launch arm_start arm.launch.py simulator:=gazebo scene:=rubik`.
Use `scene:=banana` to return to the original preset, which is also the default.

The 40 mm cube is a dynamic rigid body with six coloured 3 × 3 faces. The
82.5 × 82.5 mm teal platform is 100 mm tall. Both are represented in the MoveIt
collision scene. Use the gripper-centre TCP for pickup and placement. The
platform target in the panel is at X=460, Y=0, Z=122 mm, 2 mm above the
nominal resting centre of the cube. Align the cube with the platform, lower
it over the centre and release it. The panel shows **Placed on platform**
once the released cube stays over the platform and at rest height.

## Arm stand

The stand is centred under `base_link` at the world origin. Its 240 × 240 mm
plate is level with the tabletop and its four legs reach the shared floor.
The 40 mm gap separates the stand from the table. Both objects are included in
the MoveIt planning scene, with base contact allowed for the stand.
Set `stand.size` to change the plate dimensions in metres. Scene files without
`stand` use the original table-mounted layout.

## First task: approach the banana

1. Open the panel and wait for **Gazebo tabletop ready** and fresh joint/TCP state.
2. Choose **tool0**, or an existing TCP offset appropriate to your tool.
3. Click **Use target above banana**. The target describes the selected TCP
   origin in `world` and sits 100 mm above the top of the banana's collision
   model.
4. Click **Preview TCP plan** and review the animation and environment in RViz.
5. Click **Execute TCP plan**. Observe the physical model move in Gazebo and check
   the TCP readout against the requested target. Repeat the preview and execution
   to test repeatability.
6. **STOP** cancels the trajectory controller's action goals; the controller holds
   position. A new preview is required after STOP.

The tool0 frame is the flange endpoint. To plan using the centre of the
gripper pads, save a TCP offset with X=0, Y=0, Z=72 mm and zero rotation.
Orientation remains free for the 5-DOF arm.

## Gripper

The **Gripper** card controls two simulated linear jaws. Use **Open**, **Close**
or **Set opening** to command a gap between 16 and 64 mm. The opening readout
comes from joint feedback. STOP cancels both arm and gripper motion.

**Grip and hold** closes gently until both pads touch the object, then applies
the selected force (up to 15 N per jaw). Start with **4 N**. The command confirms
after a steady load on both pads and times out if it cannot establish a grip.
Use **Open** to release the object. **Close** and **Set opening** also switch to a hold if both
pads contact the banana during closing. These commands use `banana.hold_force_n`
(4 N by default) and keep the requested opening as the minimum permitted gap.
A blocked jaw without two-pad banana contact remains a motion error.
The panel reports each pad separately. If only one pad touches and the other
reaches its limit, open the jaws, centre the pads around the thicker middle
of the fruit, and turn the jaws so they close across its width.
Before lifting, wait for **Grip loaded**, which requires a steady load on both
pads in force mode.
MoveIt plans using the current jaw positions and tracks the
fruit as an attached object while it is lifted with contact on both pads.
Gazebo still holds the fruit through physical contact and friction.

The default scene starts with a 0.14 kg banana. An 8 N load on both pads for
0.18 s exchanges it for a flattened model with matching collisions. These
values are tunable in `scene.yaml` and have not been calibrated against a real
banana. The panel marks a load estimated from the motor effort with **≈** when
Gazebo reports contact without usable wrenches. Restart the launch for a fresh
whole banana.

For demonstration logs, record `/arm_gazebo/banana_state` and `/joint_states`
along with the camera topics and commanded actions. The banana status records
simulation time, target and reported load, the load source, pad contact, and
the latest grasp outcome (held, slipped, released or crushed). Set
`banana.dynamic: false` to use a static fruit with position-only jaw controls.

The Gazebo backend supports planned joint/TCP motion, joint Jog and STOP. Gamepad,
direct target moves and homing are unavailable in this mode. The simple simulator
and the NanoBee bridge keep their controls.

## Joint Jog

Hold the minus or plus button in the **Jog** column. Release the pointer/key or
leave the browser window to stop. The speed slider and the simulation-only URDF
velocity limits are 120 degrees/s in Gazebo. Physical-arm URDF velocity limits
remain unchanged. Each joint also obeys its position limits. Jog moves
directly without MoveIt collision checking.

Jog commands are refreshed while held. After 0.3 seconds without a command, the
adapter stops jogging. Every command has a bounded 0.12-second trajectory horizon,
so even a stopped adapter cannot leave an unbounded velocity command running.
Stale joint state also stops command generation. Pausing Gazebo does not accumulate
movement against wall time.

Jog invalidates an existing preview. Release Jog and wait briefly for the arm to
stop before previewing another plan. While a plan executes, Jog is rejected.
STOP clears jogging and cancels the planned trajectory, including a plan whose
controller acceptance is still pending. A held external `/jog` publisher must send
a neutral command before resuming after STOP; the web panel does this automatically.

The motion adapter owns the public `/arm_controller/follow_joint_trajectory`
action. It forwards plans to the internal `gazebo_arm_controller` and sends short
jog segments to that controller only while no plan owns it. Avoid commanding the
internal controller directly: that bypasses this arbitration.

## Scene and coordinate conventions

`src/arm_gazebo/config/scene.yaml` sets the placements for both Gazebo and
MoveIt. The scene uses local assets. The table and floor use boxes. RViz shows
the same banana collision sections that Gazebo uses.

- `world` is at the robot mounting plane, with the tabletop at **z=0**.
- The floor is at **z=-0.75 m**; the robot base is fixed to the world.
- The banana model origin defaults to **(0.28, 0, 0.021) m**; its curved centreline
  bends toward positive Y.
- Only the base/table mounting contact is allowed in MoveIt. The other arm links
  must avoid the table. Existing robot self-collision rules are preserved.
- All scene geometry and ROS positions use metres; the panel accepts millimetres.

To try another banana position, copy the YAML, edit `banana.position` and restart:

```bash
ros2 launch arm_start arm.launch.py simulator:=gazebo scene_config:=/absolute/path/scene.yaml
```

The table, banana and floor are deliberately **static** in this first version.
Their poses are loaded at startup; do not reposition them through the Gazebo GUI,
because GUI edits are not synchronized back into MoveIt. Restart after scene
changes. The scene manager reapplies the static collision scene periodically,
including after MoveIt restarts. Moving objects, perception and physical grasping
are future extensions.

The server and GUI run as separate processes managed directly by launch. Each run
uses a unique Gazebo transport partition so it does not connect to an old world.
The clock bridge reads `/world/tabletop/clock` and publishes ROS `/clock`.
Gazebo uses ROS domain 42 by default so its clock, joint states, and TF are
isolated from the regular arm launch. Set `gazebo_ros_domain_id:=N` to use another
domain. In a separate terminal use `ROS_DOMAIN_ID=42` for ROS tools or set it to
the domain printed by the launcher. Stop a previous Gazebo launch before
starting another in the same domain.

Gazebo supplies `/clock`; MoveIt, TF, controllers, panel and RViz use simulation
time in this mode. Pausing Gazebo also pauses motion. Restart the launch to reset
the demo; resetting time through the GUI during execution is not supported.

## Validation

```bash
python3 -m pytest src/arm_gazebo/test src/arm_web/test src/arm_sim/test src/arm_teleop/test -q
ROS_DOMAIN_ID=42 ros2 control list_controllers
ROS_DOMAIN_ID=42 ros2 topic echo /arm_gazebo/scene_ready --once
```

The controller list should contain active `joint_state_broadcaster` and
`gazebo_arm_controller`; scene readiness should be `true`. Offline tests check shared
geometry, approach clearance, preservation of collision rules, readiness gating
and panel behavior, as well as jogging limits, release/watchdog stops, pause,
STOP, action forwarding and plan/Jog arbitration. The SDF world can also be
validated with `gz sdf -k`.

At implementation time, package builds, offline tests and SDF/URDF conversion were
checked. An additional offline check with MoveIt's collision engine found 24
collision-free tool0 solutions for the default approach target, including sampled
joint-space paths from home. Full Gazebo motion remains to be validated on the local desktop: the
execution sandbox blocks the network sockets used by Gazebo transport and ROS DDS.

Official references:
- [Gazebo / ROS compatibility](https://gazebosim.org/docs/latest/ros_installation/)
- [gz_ros2_control](https://control.ros.org/lyrical/doc/gz_ros2_control/doc/index.html)
- [MoveIt collision objects](https://moveit.picknik.ai/main/doc/tutorials/planning_around_objects/planning_around_objects.html)
