# System architecture and data flow

Updated: 2026-11-25

## 1. System boundary

Sections 1 through 9 describe teleoperation in Isaac Sim. Section 10 describes the joint display. Section 11 describes physical robot control.
The right hand controls the position or orientation of the point between the fingertips.
The left hand opens or closes the gripper. The operator uses the camera views to correct the movement.

```mermaid
flowchart TD
    Operator["Operator"] --> Camera["RealSense D435i: color and depth"]
    Camera --> Vision["Vision process: Python 3.11"]
    Vision -->|Hand data| Transport["ZeroMQ on this computer"]
    Transport --> Isaac["Isaac process: Python 3.12, Isaac Sim 6.2"]
    Isaac --> Robot["Simulated arm, gripper, and block"]
    Robot -->|Actual joint state| Isaac
    Robot --> Views["Overview and wrist camera"]
    Vision --> Preview["RealSense preview"]
    Views --> Operator
    Preview --> Operator
```

The two feedback paths have different users. The operator sees the images. The arm controller reads the actual joints from Isaac.
The vision process does not receive robot state. The wrist camera supplies a view for the operator.

**Verification status:** The automated Isaac test passed for grasp, lift, hold, and release of the orange block.
The test used preset targets. Live hand control for a complete pick-and-place task still requires operator acceptance.
The project does not implement data recording, policy training, or real-robot control.

## 2. Components and startup

In hand control mode, the [launcher](../scripts/run_isaac_teleop.sh) starts two processes from the project directory.
Each process uses its own Python environment. The launcher closes the other process if one process exits.

| Component | Input | Function and output |
| --- | --- | --- |
| [camera.py](../src/vision_teleop/camera.py) | RealSense color and depth streams | Read a frame set, align depth, and supply images and camera parameters. |
| [hands.py](../src/vision_teleop/hands.py) | One frame set and the hand model | Find hands, classify each hand, and calculate its palm position. |
| [hand_stream.py](../src/vision_teleop/hand_stream.py) | Hand observations or a received message | The vision process publishes valid inputs. The Isaac process checks incoming messages. |
| [pose_control.py](../src/vision_teleop/pose_control.py) | Right-hand observation and actual grasp-point pose | Calculate the target position and orientation. A pose contains both. |
| [isaac_simulation.py](../src/vision_teleop/isaac_simulation.py) | Accepted inputs and simulated robot state | Set arm and finger targets, advance the physics simulation, and display the scene. |

```mermaid
flowchart TD
    Launcher["Launcher"] --> Publisher["Vision: hand_stream.main"]
    Launcher --> Simulation["Isaac: isaac_simulation.main"]
    Publisher --> Capture["capture_frames: run the camera loop"]
    Capture --> Detect["HandTracker.detect_frame"]
    Model["hand_landmarker.task"] -.-> Detect
    Detect --> Send["HandPublisher.send"]
    Send --> Receiver["HandReceiver.receive"]
    Simulation --> Receiver
    Receiver --> Robot["IsaacRobot.accept_observation"]
    Robot --> Mapper["RightHandPoseControl.update"]
    Robot --> Closure["set_gripper_closure"]
```

MediaPipe runs the hand model on the CPU. OpenCV displays the vision preview.
Isaac loads the UR5e and Hand-E USD assets for the physical robot.
RMPflow uses [URDF](../models/ur5e_isaac/robot.urdf) for link and joint geometry.
It uses [XRDF](../models/ur5e_isaac/robot.xrdf) for the joint set, tool frame, and collision spheres.
Its [YAML file](../models/ur5e_isaac/rmp_flow.yaml) supplies motion parameters. The current motion calculation uses CPU arrays.

## 3. Data pipeline: from one frame to one motion update

Keep three positions separate: the observed palm, the target grasp point, and the actual grasp point.
The first is in camera coordinates. The other two are in Isaac world coordinates.

| Stage | Data at the output | Next use |
| --- | --- | --- |
| Camera | Color image, aligned depth image, depth in meters, camera parameters, frame receipt time | Find hands and measure palm position. |
| Hand tracker | Up to two records: hand label, shape, palm pixel, and optional camera XYZ | Select a valid input for each hand. |
| Message | Frame receipt time, right-hand list, optional finger closure ratio | Check the message in Isaac. |
| Right-hand mapping | World position in meters and a 3 by 3 orientation matrix | Calculate six arm joint targets. |
| Left-hand mapping | Two finger joint targets in meters | Set the two finger drives. |
| Physics step | Actual joint positions, velocities, and block motion | Supply feedback for the next step and images for the operator. |

### Frame preparation and hand recognition

```mermaid
flowchart TD
    Frame["Read color and depth; record receipt time"] --> Align["Align depth to color pixels and convert depth to meters"]
    Frame --> RGB["Color image"]
    RGB --> Model["MediaPipe: hand label and 21 landmarks per hand"]
    Model --> Angles["Use model 3D landmarks to measure finger angles"]
    Angles --> Shape["OPEN, FIST, or UNKNOWN"]
    Model --> Pixel["Average the image positions of the wrist and four finger bases"]
    Pixel --> Depth["Read depth near this pixel"]
    Align --> Depth
    Depth --> XYZ["Use median depth and camera parameters to calculate palm XYZ"]
    Shape --> Select["Check each hand separately"]
    XYZ --> Select
    Model -->|Left or right label| Select
```

The camera requests 640 by 480 color and depth frames at 60 Hz. This rate does not specify the hand recognition rate.
`read_frame()` records `received_at_ns` after frame retrieval. This timestamp is not the camera exposure time.
The color array has three 8-bit channels. The aligned depth array contains 16-bit values.
The program multiplies depth by the device scale to get a 32-bit floating-point array in meters.

`calculate_palm_position()` averages landmarks 0, 5, 9, 13, and 17 to select the palm pixel.
`pixel_to_point()` reads a 5 by 5 depth window and clips it at the image edge.
At least half of the available pixels must have finite, positive depth. A full window requires 13 valid pixels.
The function uses their median and the camera parameters to calculate XYZ. Otherwise, it returns no position.

`classify_hand_shape()` checks two angles on each of the four long fingers. It does not use the thumb.
For OPEN, both angles on every finger must be at least 130 degrees.
For FIST, at least one angle on each finger must be at most 110 degrees.
Other results are UNKNOWN. These angles use model landmarks; the control position uses RealSense depth.

## 4. Input selection and communication

A valid right input requires exactly one right hand, OPEN or FIST, and three finite position values.
A valid left input requires exactly one left hand with OPEN or FIST. It does not require depth.

| Valid input in this frame | Message contents |
| --- | --- |
| Both hands | One right record and a closure ratio in the same message |
| Right only | One right record; no closure field |
| Left only | An empty right list and a closure ratio |
| Neither | No message |

Example: the right hand requests position control. The left hand requests closure. The timestamp is illustrative.

```json
{
  "received_at_ns": 123456789,
  "hand_positions": [
    {
      "hand_label": "Right",
      "hand_shape": "OPEN",
      "camera_position_meters": [0.01, -0.02, 0.50]
    }
  ],
  "gripper_closure": 1.0
}
```

```mermaid
flowchart LR
    Select["Select valid hand inputs"] --> Valid{"Any valid input?"}
    Valid -->|Yes| Send["Publish one JSON message"]
    Valid -->|No| Draw["Draw preview"]
    Send --> Draw
    Send --> Queue["ZeroMQ: keep latest queued message"]
    Queue --> Check["Read without waiting; check age, order, fields, and values"]
    Check -->|Valid| Accept["Update only the controls present"]
    Check -->|Invalid| Drop["Discard; renew neither timer"]
```

The publisher binds to `tcp://127.0.0.1:8765`. The subscriber connects to it.
Both sockets use `CONFLATE`. A new arrival can replace an unread message before validation.
The protocol has no delivery confirmation or history replay. It sends no images.
Drawing starts after publication and still takes time before the next frame.

The receiver checks up to 128 messages per call and returns the latest valid result from that call.
It rejects messages larger than 16,384 bytes, invalid fields, and nonfinite position or closure values.
Closure must be a number from 0 to 1. The right list must contain zero or one record.
Frame age must be from 0 to 200 ms. The timestamp must exceed the previous accepted timestamp.
Both processes use the monotonic clock on the same computer.

## 5. Right hand: from palm displacement to grasp-point target

The grasp point is a reference point between the fingers, 0.15 m from the wrist along its local positive Z axis.
`read_pose()` calculates its actual world position from the wrist position, wrist orientation, and this fixed offset.
The grasp point has the same orientation as the wrist.

On the first valid right input, save the palm position and the actual grasp-point pose.
Save new values when the mode changes or right input resumes after timeout. These saved values form the anchor.
Use the same anchor while the mode continues. This makes the first displacement in a new mode zero.

```mermaid
flowchart TD
    Input["Valid right input and actual grasp-point pose"] --> New{"New mode or no anchor?"}
    New -->|Yes| Save["Save palm position and actual pose"]
    New -->|No| Keep["Keep anchor"]
    Save --> Delta["Subtract starting palm position from current palm position"]
    Keep --> Delta
    Delta --> Open["OPEN: change target position; keep starting orientation"]
    Delta --> Fist["FIST: change target orientation; keep starting position"]
```

Camera X points right in the image. Camera Y points down. Camera Z points away from the camera.
The mapping uses relative movement. It does not require an absolute camera-to-robot calibration.

| Right-hand movement | OPEN: position target | FIST: orientation target |
| --- | --- | --- |
| Right | Decrease world X | Increase yaw |
| Away from camera | Decrease world Y | Increase roll |
| Up | Increase world Z | Increase pitch |

OPEN maps displacement to `[-dx, -dz, -dy]` with a scale of 2. The total radius from the anchor is at most 0.5 m.
FIST maps displacement to roll, pitch, and yaw with `5 * [dz, -dy, dx]` in radians.
Each increment has a limit of 80 degrees in either direction.
The target matrix is `Rz(yaw) * Ry(pitch) * Rx(roll) * starting orientation`.
For example, moving a fist 1 cm to the right requests about 2.86 degrees of yaw. The operator need not turn the palm.

During rotation, the **target** grasp-point position stays fixed. The wrist can move to compensate for its offset.
The **actual** grasp point can have a tracking error, especially near an obstacle.

## 6. Two execution paths in Isaac

```mermaid
flowchart TD
    Right["Right: grasp-point target"] --> Motion["RMPflow: calculate six arm joint targets"]
    State["Actual arm joint angles and velocities"] --> Motion
    Obstacles["Table and leg obstacle geometry"] --> Motion
    Motion --> Arm["apply_action: six arm positions and velocities"]
    Left["Left: closure ratio"] --> Sliders["Set two slider position targets"]
    Sliders --> Fingers["apply_action: two finger joints"]
    Arm --> Physics["Advance physics one step"]
    Fingers --> Physics
    Physics --> State
```

**Arm.** `joint_state()` reads the six actual joint angles and velocities.
`target_state()` converts the target matrix to a quaternion for the motion interface.
RMPflow uses the actual state, target, and obstacles to calculate joint positions and velocities.
`step()` submits these values through `ArticulationAction`. The drives move the arm; arrival is not guaranteed.

**Gripper.** `set_gripper_closure()` sets each slider target to `-closure_ratio * 0.025` m.
Left OPEN requests 0: a 50 mm gap. Left FIST requests 1: full closure.
The joint drives have a limit of 20 N per slider. RMPflow does not control these joints.
An object can stop the fingers before they reach the target. The force limit is a simulation setting, not a measured grip force.

**Loop timing.** The camera and Isaac do not wait for each other.
Each Isaac iteration checks for new input, checks for timeout, submits both sets of joint targets, and advances physics.
Physics uses a 1/120 s step. The main loop requests display updates at about 30 Hz.
Control and rendering share this loop. A slow render can delay the next input check.
If RMPflow returns no joint target, the program clears the pose target and uses the arm hold path.

## 7. Missing input and recovery

UNKNOWN is a recognition result. The vision program sends no input for that hand.
A short gap does not cancel the target. The **age check** in section 4 rejects old frames.
The **input timers** below cancel old targets. Each timer starts from the last input that Isaac accepted for that hand.

```mermaid
flowchart TD
    Input["Accepted observation"] --> Right["Right record: renew right timer only"]
    Input --> Left["Closure field: renew left timer only"]
    Step["Each physics step: check both timers"] --> Arm["Right gap at least 200 ms: cancel pose target and clear anchor"]
    Step --> Grip["Left gap at least 200 ms: cancel closure target"]
    Arm --> HoldArm["Hold actual six arm joint positions"]
    Grip --> HoldGrip["Hold actual two finger positions"]
    HoldArm --> Resume["Next valid right input: start from actual grasp-point pose"]
```

Isaac captures each set of hold positions once and requests zero joint velocity.
Actual velocity can take time to reach zero. Holding finger positions does not guarantee a constant grip force.
Isaac also checks for expiry before it accepts a new observation.
For example, a stream of left FIST inputs keeps the closing target active while missing right input can stop the arm.

## 8. Scene, physical contact, and operator views

```mermaid
flowchart LR
    Table["Fixed tabletop and legs"] --> Avoid["RMPflow: avoid fixed obstacles"]
    Table --> Support["Physics: support the block"]
    Block["Independent 0.05 kg block"] --> Contact["Physics: finger contact and friction"]
    Finger["Hand-E finger collision shapes"] --> Contact
    Contact --> Lift["Block rises if contact supports its weight"]
    Scene["Simulated scene"] --> Overview["Overview: arm and table"]
    Scene --> Wrist["Wrist camera: fingertips and object"]
```

The planner uses a fixed set of spheres around the gripper. It can limit motion before the fingers touch the table.
The block is not a fixed planner obstacle. Finger contact and friction can lift it. The program does not attach it to the gripper.
The finger collision model uses several convex shapes to preserve the recess behind each tip.
The table, block, and Hand-E collision shapes use a 2 mm contact offset and zero rest offset.
Finger static friction is 1.0 and dynamic friction is 0.8. These values are not measurements from the real fingers.

The wrist camera moves with the wrist and supplies a second 640 by 480 view.
Its housing has no mass or collision shape. The lights and target marker are display aids.
The scene has no floor or background dome. The physical robot base in the simulation stays at the world origin.

## 9. Operation, diagnostics, and evidence

```mermaid
sequenceDiagram
    participant V as Vision process
    participant I as Isaac process
    participant P as Physics simulation
    V->>V: Read frame, detect hands, select valid inputs
    opt At least one valid hand input
        V-->>I: Publish observation before drawing
    end
    V->>V: Draw camera preview
    I->>I: Read available input and check both timers
    I->>P: Submit arm and finger targets
    P-->>I: Actual state after the physics step
    I->>I: Render overview and wrist view when due
```

Press q in the active RealSense preview to stop the paired run. Closing Isaac or pressing Ctrl+C also ends the run.
The launcher does not restart a failed process.
Use the [development handbook](development_handbook.md) for setup and operating commands.

With `--measure-latency`, the programs record frame receipt, detection completion, publication, acceptance, and command submission.
Each process prints a summary at shutdown. The publication-to-acceptance interval includes transport, scheduling, and validation.
Command submission time does not measure arrival at the target.

The [communication tests](../tests/test_hand_stream.py) check input selection, message validity, motion mapping, and timeout behavior.
The [Isaac acceptance test](../tests/isaac_acceptance.py) uses the simulated joint drives and physical contact.
In the recorded run, the block rose 0.154839 m. Its maximum drift during the 3 s hold was 0.00000421 m.
The gripper lowered the block, opened, and moved away. The block stayed on the table.
This verifies the preset sequence in simulation. It does not verify live hand-driven pick-and-place or real hardware.

## 10. Read-only arm display

Use `bash scripts/run_isaac_teleop.sh --mirror-joints` for the arm display.
Start the UR driver on segbot first. Check the workstation route to segbot.
This mode starts Isaac and a receiver on the workstation. It sends no motion commands.

```mermaid
flowchart LR
    Driver["UR driver on segbot"] -->|"/joint_states"| Receiver["Workstation receiver"]
    Receiver -->|"Latest valid sample"| Arm["Six simulated arm joints"]
    Arm --> Views["Overview and wrist view"]
```

The receiver uses the ROS master at `http://10.66.171.191:11311` by default.
Set `ROS_MASTER_URI` to select a different master.
The receiver finds `/ur_hardware_interface` and requests a TCPROS subscription.
It pairs each name with its angle in radians. It rejects missing names, duplicate names, invalid angles, and old or repeated time stamps.
The receiver keeps one sample. Isaac uses the same sample for all six arm joints.
The Hand-E display starts open. The arm display has no measurement of finger position.

Read the state in the terminal. `WAITING` means that no sample is available.
`LIVE` means that a valid sample arrived within the last 200 ms.
At 200 ms, the next display update reports `STALE` and holds the last displayed pose.
The timer uses the workstation clock. A new valid sample restores the live display.
Close the window or press Ctrl+C to exit.

On 2026-11-11, Isaac displayed 961 distinct samples in 10.009 s.
The maximum readback error was 0 rad for each of the six joints at the reported precision.
Each comparison used the measurement selected for that display update.
The first stale update occurred at 202.30 ms. The arm held its displayed pose through 601.02 ms.
The receiver then opened a new subscription. Isaac displayed a measurement with a later source time stamp.

## 11. Physical robot control

Run the ROS 1 receiver on segbot. By default, it reads the pose and prints targets. Enable each motion mode separately.
Run the camera and the ROS 1 sender on the workstation.
This path uses TCPROS and standard String messages with JSON data.

| Topic under `/ur5e_preview/` | Sender | Data |
| --- | --- | --- |
| `current_pose` | segbot | Measured grasp-point pose and clock probe |
| `clock_reply` | Workstation | Probe number and workstation wall time |
| `right_target` | Workstation | Observation time, hand shape, target XYZ in meters, quaternion XYZW |
| `left_target` | Workstation | Observation time and closure (0 for open, 1 for closed) |

Use the MoveIt group `manipulator`. Read `get_current_pose()` for `tool0` in
`base_footprint`. Rotate the tool offset into the base frame and add it to the
tool position. The default offset is 0.15 m along local positive Z. This is the
simulation value. Use `--grasp-offset X Y Z` for a measured hardware offset.

The workstation uses the first right-hand sample in each mode as the start
point. OPEN changes position. FIST changes orientation about the grasp point.
An unknown or missing hand produces no target for that side.

The receiver measures the wall-clock offset during a round trip. It uses the
round-trip uncertainty when it checks the age of a target. Each side keeps
its last accepted observation timestamp. Reject repeated, older and expired
samples. Clear a target after 200 ms without a valid update for that side.
Measure this interval with the receiver's monotonic clock. Keep the timestamp
after a timeout to reject replayed samples.

```mermaid
flowchart LR
    Pose["MoveIt: measured tool0 pose"] -->|Grasp point| Workstation["Workstation: hand targets"]
    Workstation -->|Right OPEN or FIST| Plan["segbot: MoveIt Cartesian path"]
    Plan --> Arm["scaled_pos_joint_traj_controller"]
    Workstation -->|Left OPEN or FIST| Grip["segbot: /Robotiq2FGripperRobotOutput"]
    Grip --> Fingers["Hand-E"]
```

For preview, run these commands on segbot.

```bash
source ~/catkin_ws/devel/setup.bash
python -Bu ~/ur5e-vision-teleop/robot/ros1_executor.py
```

For motion, stop the preview receiver. Run the following command in the same terminal.

```bash
python -Bu ~/ur5e-vision-teleop/robot/ros1_executor.py --enable-open --enable-fist --enable-gripper
```

OPEN retains the starting orientation. Use `--open-step-mm` to set the maximum translation per path. The default is 5 mm.
FIST retains the starting grasp point. Move the fist away, up, or right to change roll, pitch, or yaw.
The workstation uses 7.5 rad/m for the physical arm. A 5 cm movement along one axis requests 21.5 degrees.
Each axis has an 80-degree target limit. Each FIST path covers at most 5 degrees.
MoveIt sets the path timing. The velocity and acceleration factors are both 1.0.
The receiver rejects the complete path if any joint moves more than 0.30 rad from its path start.
A right-hand timeout cancels the active arm goal. A left-hand timeout clears the stored closure request.
The Hand-E receives no stop command on timeout.

On the workstation, activate the project environment. For a new environment,
install the ROS 1 Python client and standard messages from the ROS Python
wheel index (`rospy==1.15.11` and `std-msgs==0.5.13.post0`).
The sender uses the segbot master by default. It selects the local IP address from the route to that master.

```bash
conda activate ur5e-vision-teleop
python -m vision_teleop.ur5e_teleop
```

On 2026-11-24, segbot received all four targets from the workstation camera.
With the other hand active, the left target expired after 200.746 ms. The right
target expired after 200.695 ms. Both receivers rejected duplicate, out-of-order
and delayed samples. Each receiver accepted a fresh sample after the timeout.
