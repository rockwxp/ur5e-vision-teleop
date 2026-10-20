"""Control a simulated UR5e with cuMotion RMPflow and local hand observations."""

import argparse
import signal
import sys
import time
from pathlib import Path

import numpy

PROJECT_ROOT = Path(__file__).resolve().parents[2]
# The Isaac environment does not install the Python 3.11 camera package.
sys.path.insert(0, str(PROJECT_ROOT / "src"))

from vision_teleop.hand_stream import HandReceiver, print_latency_summary  # noqa: E402
from vision_teleop.pose_control import RightHandPoseControl  # noqa: E402

ASSET_URL = (
    "https://omniverse-content-production.s3-us-west-2.amazonaws.com/"
    "Assets/Isaac/6.2/Isaac/Robots/UniversalRobots/ur5e/ur5e.usd"
)
JOINT_NAMES = [
    "shoulder_pan_joint",
    "shoulder_lift_joint",
    "elbow_joint",
    "wrist_1_joint",
    "wrist_2_joint",
    "wrist_3_joint",
]
INITIAL_JOINTS = numpy.array(
    [-numpy.pi / 2, -numpy.pi / 2, numpy.pi / 2, -numpy.pi / 2, -numpy.pi / 2, 0.0]
)


class IsaacRobot:
    """Load the arm, read its state, and apply one motion update."""

    def __init__(self):
        self.measure_latency = False
        self.last_command_applied_at_ns = None
        import omni.kit.app

        manager = omni.kit.app.get_app().get_extension_manager()
        manager.set_extension_enabled_immediate("isaacsim.robot_motion.cumotion", True)
        from isaacsim.core.api import World
        from isaacsim.core.api.objects import VisualCuboid
        from isaacsim.core.prims import SingleArticulation, SingleRigidPrim
        from isaacsim.core.utils.stage import add_reference_to_stage
        from isaacsim.robot_motion.cumotion import (
            CumotionWorldInterface,
            RmpFlowController,
            load_cumotion_robot,
        )
        from pxr import UsdPhysics

        self.world = World(stage_units_in_meters=1.0, physics_dt=1 / 120, rendering_dt=1 / 60)
        add_reference_to_stage(ASSET_URL, "/World/ur5e")
        self.create_workspace()
        self.target_marker = VisualCuboid(
            prim_path="/World/target", name="target", size=0.025, color=numpy.array([0.1, 0.8, 0.2])
        )
        # The bare-arm asset contains an unused gripper attachment to world.
        # Disable it in this unsaved stage, never in the shared asset.
        joint = UsdPhysics.Joint(
            self.world.stage.GetPrimAtPath("/World/ur5e/joints/robot_gripper_joint")
        )
        if joint:
            joint.GetJointEnabledAttr().Set(False)
        self.robot = self.world.scene.add(SingleArticulation(prim_path="/World/ur5e", name="ur5e"))
        self.world.reset()
        # The asset defaults oscillate at 120 Hz. Use damped position drives.
        self.robot.get_articulation_controller().set_gains(
            kps=numpy.array([20000.0, 20000.0, 20000.0, 5000.0, 5000.0, 5000.0]),
            kds=numpy.array([1000.0, 1000.0, 1000.0, 100.0, 100.0, 100.0]),
        )
        self.indices = [self.robot.get_dof_index(name) for name in JOINT_NAMES]
        if self.robot.num_dof != 6:
            raise RuntimeError("Expected six UR5e joints")
        self.robot.set_joint_positions(INITIAL_JOINTS, joint_indices=self.indices)
        self.robot.set_joint_velocities(numpy.zeros(6), joint_indices=self.indices)
        from isaacsim.core.utils.types import ArticulationAction

        self.robot.apply_action(
            ArticulationAction(joint_positions=INITIAL_JOINTS, joint_indices=self.indices)
        )
        self.wrist = SingleRigidPrim("/World/ur5e/wrist_3_link", name="wrist")
        self.wrist.initialize()
        self.configuration = load_cumotion_robot(PROJECT_ROOT / "models/ur5e_isaac")
        self.obstacles = CumotionWorldInterface(device="cpu")
        self.register_workspace_obstacles()
        self.controller = RmpFlowController(
            self.configuration,
            self.obstacles,
            robot_joint_space=JOINT_NAMES,
            robot_site_space=["wrist_3_link"],
            tool_frame="wrist_3_link",
            maximum_substep_size=1 / 240,
        )
        self.pose_control = RightHandPoseControl()
        self.target = None
        self.following = False
        self.reset_controller = True
        self.hold_positions = INITIAL_JOINTS.copy()
        self.simulation_time = 0.0
        for _ in range(120):
            self.world.step(render=False)
        self.update_marker()

    def create_workspace(self):
        """Build a fixed table and floor without moving the robot base."""
        import carb
        from isaacsim.core.api.materials import PreviewSurface
        from isaacsim.core.api.objects import FixedCuboid
        from isaacsim.core.utils.viewports import set_camera_view
        from pxr import Gf, UsdGeom, UsdLux

        # Name, center, and full dimensions in world meters.
        self.workspace_boxes = [
            ("Floor", [0.0, 0.0, -0.80], [200.0, 200.0, 0.10]),
            ("Tabletop", [0.0, -0.25, -0.03], [1.6, 1.2, 0.06]),
        ]
        for index, (horizontal, forward) in enumerate(
            [(-0.70, -0.75), (0.70, -0.75), (-0.70, 0.25), (0.70, 0.25)]
        ):
            self.workspace_boxes.append(
                (f"TableLeg{index + 1}", [horizontal, forward, -0.405], [0.06, 0.06, 0.69])
            )
        for name, center, dimensions in self.workspace_boxes:
            shade = 0.4 if name == "Floor" else 0.25
            material = PreviewSurface(
                prim_path=f"/World/Materials/{name}",
                color=numpy.array([shade, shade, shade]),
                roughness=0.85,
                metallic=0.0,
            )
            self.world.scene.add(
                FixedCuboid(
                    prim_path=f"/World/Workspace/{name}",
                    name=name,
                    position=numpy.array(center),
                    size=1.0,
                    scale=numpy.array(dimensions),
                    visual_material=material,
                )
            )
        settings = carb.settings.get_settings()
        settings.set_int("/rtx/background/source/type", 2)
        settings.set("/rtx/background/source/color", [0.18, 0.18, 0.18])
        # Background color is separate from the light that illuminates the arm.
        ambient = UsdLux.DomeLight.Define(self.world.stage, "/World/Light")
        ambient.CreateIntensityAttr(600.0)
        ambient.CreateColorAttr(Gf.Vec3f(0.7, 0.7, 0.7))
        light = UsdLux.RectLight.Define(self.world.stage, "/World/KeyLight")
        light.CreateIntensityAttr(3000.0)
        light.CreateWidthAttr(2.0)
        light.CreateHeightAttr(2.0)
        UsdGeom.Xformable(light).AddTranslateOp().Set(Gf.Vec3d(0.0, -0.3, 2.2))
        set_camera_view(eye=numpy.array([2.0, -2.3, 1.5]), target=numpy.array([0.0, -0.25, -0.05]))

    def register_workspace_obstacles(self):
        """Give RMPflow the same fixed boxes used by the physics scene."""
        import warp

        count = len(self.workspace_boxes)
        self.obstacles.add_cubes(
            prim_paths=[f"/World/Workspace/{box[0]}" for box in self.workspace_boxes],
            sizes=warp.array(numpy.ones(count), dtype=warp.float32, device="cpu"),
            scales=warp.array(
                [box[2] for box in self.workspace_boxes], dtype=warp.float32, device="cpu"
            ),
            safety_tolerances=warp.array(numpy.full(count, 0.01), dtype=warp.float32, device="cpu"),
            poses=(
                warp.array(
                    [box[1] for box in self.workspace_boxes], dtype=warp.float32, device="cpu"
                ),
                warp.array([[1.0, 0.0, 0.0, 0.0]] * count, dtype=warp.float32, device="cpu"),
            ),
            enabled_array=warp.array(numpy.ones(count, dtype=bool), dtype=warp.bool, device="cpu"),
        )

    def read_pose(self):
        from isaacsim.core.utils.rotations import quat_to_rot_matrix

        position, quaternion = self.wrist.get_world_pose()
        return numpy.asarray(position), quat_to_rot_matrix(quaternion)

    def update_marker(self):
        from isaacsim.core.utils.rotations import rot_matrix_to_quat

        if self.target is None:
            position, orientation = self.read_pose()
        else:
            position = self.target["position_meters"]
            orientation = self.target["orientation_matrix"]
        self.target_marker.set_world_pose(position, rot_matrix_to_quat(orientation))

    def joint_state(self):
        import isaacsim.robot_motion.experimental.motion_generation as motion
        import warp

        return motion.RobotState(
            joints=motion.JointState.from_name(
                robot_joint_space=JOINT_NAMES,
                positions=(
                    JOINT_NAMES,
                    warp.array(
                        self.robot.get_joint_positions(joint_indices=self.indices),
                        dtype=warp.float32,
                        device="cpu",
                    ),
                ),
                velocities=(
                    JOINT_NAMES,
                    warp.array(
                        self.robot.get_joint_velocities(joint_indices=self.indices),
                        dtype=warp.float32,
                        device="cpu",
                    ),
                ),
            )
        )

    def target_state(self, target):
        import isaacsim.robot_motion.experimental.motion_generation as motion
        import warp
        from isaacsim.core.utils.rotations import rot_matrix_to_quat

        return motion.RobotState(
            sites=motion.SpatialState.from_name(
                spatial_space=["wrist_3_link"],
                positions=(
                    ["wrist_3_link"],
                    warp.array([target["position_meters"]], dtype=warp.float32, device="cpu"),
                ),
                orientations=(
                    ["wrist_3_link"],
                    warp.array(
                        [rot_matrix_to_quat(target["orientation_matrix"])],
                        dtype=warp.float32,
                        device="cpu",
                    ),
                ),
            )
        )

    def accept_observation(self, observation):
        position, orientation = self.read_pose()
        previous_mode = self.pose_control.current_mode
        self.target = self.pose_control.update(observation["hand_positions"], position, orientation)

        if self.pose_control.current_mode != previous_mode:
            self.reset_controller = True

    def step(self, render=False):
        from isaacsim.core.utils.types import ArticulationAction

        if self.target is None:
            if self.following:
                self.hold_positions = self.robot.get_joint_positions(
                    joint_indices=self.indices
                ).copy()
            self.following = False
            self.reset_controller = True
            positions = self.hold_positions
            velocities = numpy.zeros(6)
        else:
            state = self.joint_state()
            target = self.target_state(self.target)
            if self.reset_controller:
                if not self.controller.reset(state, target, self.simulation_time):
                    raise RuntimeError("RMPflow reset failed")
                self.reset_controller = False
            desired = self.controller.forward(state, target, self.simulation_time)
            if desired is None or desired.joints.positions is None:
                self.target = None
                self.pose_control.reset()
                return self.step(render)
            positions = numpy.asarray(desired.joints.positions.numpy()).reshape(-1)
            velocities = numpy.asarray(desired.joints.velocities.numpy()).reshape(-1)
            if not numpy.isfinite(positions).all() or not numpy.isfinite(velocities).all():
                raise RuntimeError("RMPflow returned a non-finite command")
            self.following = True
        self.robot.apply_action(
            ArticulationAction(
                joint_positions=positions, joint_velocities=velocities, joint_indices=self.indices
            )
        )
        if self.measure_latency:
            self.last_command_applied_at_ns = time.monotonic_ns()
        self.world.step(render=render)
        self.simulation_time += 1 / 120


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--headless", action="store_true")
    parser.add_argument("--steps", type=int, default=None)
    parser.add_argument("--measure-latency", action="store_true")
    arguments = parser.parse_args()
    if arguments.steps is not None and arguments.steps <= 0:
        parser.error("--steps must be positive")
    from isaacsim import SimulationApp

    application = SimulationApp({"headless": arguments.headless})
    # Kit initialization can replace signal handlers. Restore graceful exit afterward.
    signal.signal(signal.SIGINT, signal.default_int_handler)
    signal.signal(signal.SIGTERM, signal.default_int_handler)
    receiver = None
    exit_code = 0
    samples = {
        "frame_to_detection": [],
        "detection_to_publish": [],
        "publish_to_receive": [],
        "receive_to_command": [],
        "frame_to_command": [],
        "control_step": [],
        "render": [],
    }
    try:
        robot = IsaacRobot()
        robot.measure_latency = arguments.measure_latency
        receiver = HandReceiver(measure_latency=arguments.measure_latency)
        print("UR5e ready. Subscribed to hand observations at tcp://127.0.0.1:8765.", flush=True)
        steps = 0
        previous_mode = None
        next_step = time.monotonic()
        next_render = next_step
        while application.is_running() and (arguments.steps is None or steps < arguments.steps):
            started = time.monotonic()
            if robot.world.is_stopped():
                break
            if not robot.world.is_playing():
                robot.target = None
                robot.pose_control.reset()
                robot.world.render()
                time.sleep(0.01)
                next_step = time.monotonic()
                continue
            if started - next_step > 0.1:
                next_step = started
            observation = receiver.receive()
            if observation is not None:
                robot.accept_observation(observation)
            step_started_at = time.monotonic_ns() if arguments.measure_latency else None
            robot.step(render=False)
            if arguments.measure_latency:
                samples["control_step"].append(time.monotonic_ns() - step_started_at)
                if observation is not None and "published_at_ns" in observation:
                    samples["frame_to_detection"].append(
                        observation["detection_completed_at_ns"] - observation["received_at_ns"]
                    )
                    samples["detection_to_publish"].append(
                        observation["published_at_ns"] - observation["detection_completed_at_ns"]
                    )
                    samples["publish_to_receive"].append(
                        observation["accepted_at_ns"] - observation["published_at_ns"]
                    )
                    samples["receive_to_command"].append(
                        robot.last_command_applied_at_ns - observation["accepted_at_ns"]
                    )
                    samples["frame_to_command"].append(
                        robot.last_command_applied_at_ns - observation["received_at_ns"]
                    )
            if not arguments.headless and started >= next_render:
                render_started_at = time.monotonic_ns() if arguments.measure_latency else None
                robot.update_marker()
                robot.world.render()
                if arguments.measure_latency:
                    samples["render"].append(time.monotonic_ns() - render_started_at)
                next_render = time.monotonic() + 1 / 30
            mode = "NO INPUT" if robot.target is None else robot.target["mode"]
            if mode != previous_mode:
                print("mode:", mode, flush=True)
                previous_mode = mode
            steps += 1
            next_step += 1 / 120
            time.sleep(max(0.0, next_step - time.monotonic()))
    except KeyboardInterrupt:
        pass
    except Exception:
        import traceback

        traceback.print_exc()
        exit_code = 1
    finally:
        if receiver is not None:
            receiver.close()
        if arguments.measure_latency:
            print_latency_summary("isaac", samples)
        application.close(exit_code=exit_code)


if __name__ == "__main__":
    main()
