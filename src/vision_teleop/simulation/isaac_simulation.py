"""Control a simulated UR5e with cuMotion RMPflow and local hand observations."""

import argparse
import signal
import sys
import time
from pathlib import Path

import numpy

PROJECT_ROOT = Path(__file__).resolve().parents[3]
# The Isaac environment does not install the Python 3.11 camera package.
sys.path.insert(0, str(PROJECT_ROOT / "src"))

from vision_teleop.pose_control import RightHandPoseControl  # noqa: E402
from vision_teleop.simulation.hand_stream import HandReceiver, print_latency_summary  # noqa: E402

ASSET_URL = (
    "https://omniverse-content-production.s3-us-west-2.amazonaws.com/"
    "Assets/Isaac/6.2/Isaac/Robots/UniversalRobots/ur5e/ur5e.usd"
)
HAND_E_ASSET_URL = (
    "https://omniverse-content-production.s3-us-west-2.amazonaws.com/"
    "Assets/Isaac/6.2/Isaac/Robots/Robotiq/Hand-E/Robotiq_Hand_E_base.usd"
)
HAND_E_JOINT_NAMES = ["Slider_1", "Slider_2"]
HAND_E_MOUNT_OFFSET_METERS = 0.091
HAND_E_FINGER_TRAVEL_METERS = 0.025
INPUT_TIMEOUT_NANOSECONDS = 200_000_000
GRASP_POINT_OFFSET_METERS = numpy.array([0.0, 0.0, 0.15])
WRIST_CAMERA_PATH = "/World/ur5e/wrist_3_link/WristCamera"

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
        self.wrist_camera_window = None
        self.gripper_closure = 0.0
        self.gripper_joint_targets = numpy.zeros(2)
        self.last_right_input_at_ns = None
        self.last_left_input_at_ns = None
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
            prim_path="/World/target", name="target", size=0.006, color=numpy.array([0.1, 0.8, 0.2])
        )
        # The bare-arm asset contains an unused gripper attachment to world.
        # Disable it in this unsaved stage, never in the shared asset.
        joint = UsdPhysics.Joint(
            self.world.stage.GetPrimAtPath("/World/ur5e/joints/robot_gripper_joint")
        )
        if joint:
            joint.GetJointEnabledAttr().Set(False)
        self.attach_hand_e()
        self.create_wrist_camera()
        from pxr import Gf, UsdGeom

        grasp_point = UsdGeom.Xform.Define(self.world.stage, "/World/ur5e/wrist_3_link/grasp_point")
        grasp_point.AddTranslateOp().Set(Gf.Vec3d(*GRASP_POINT_OFFSET_METERS))
        self.robot = self.world.scene.add(SingleArticulation(prim_path="/World/ur5e", name="ur5e"))
        self.world.reset()
        self.indices = [self.robot.get_dof_index(name) for name in JOINT_NAMES]
        self.gripper_indices = [self.robot.get_dof_index(name) for name in HAND_E_JOINT_NAMES]
        if self.robot.num_dof != 8:
            raise RuntimeError("Expected six arm joints and two Hand-E joints")
        # Keep arm gains unchanged. Start with the gripper open.
        proportional_gains = numpy.full(8, 1000.0)
        derivative_gains = numpy.full(8, 50.0)
        proportional_gains[self.indices] = [20000, 20000, 20000, 5000, 5000, 5000]
        derivative_gains[self.indices] = [1000, 1000, 1000, 100, 100, 100]
        self.robot.get_articulation_controller().set_gains(
            kps=proportional_gains, kds=derivative_gains
        )
        self.robot.set_joint_positions(
            numpy.zeros(2), joint_indices=self.gripper_indices
        )
        self.robot.set_joint_velocities(numpy.zeros(2), joint_indices=self.gripper_indices)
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
            robot_site_space=["grasp_point"],
            tool_frame="grasp_point",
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

    def attach_hand_e(self):
        """Attach the standard Hand-E asset directly to the wrist flange."""
        from isaacsim.core.utils.stage import add_reference_to_stage
        from pxr import Gf, PhysxSchema, Usd, UsdGeom, UsdPhysics

        stage = self.world.stage
        gripper_path = "/World/ur5e/hand_e"
        gripper = add_reference_to_stage(HAND_E_ASSET_URL, gripper_path)
        # Join the gripper to the existing arm articulation, not a second root.
        gripper.RemoveAPI(UsdPhysics.ArticulationRootAPI)
        gripper.RemoveAPI(PhysxSchema.PhysxArticulationAPI)
        wrist = stage.GetPrimAtPath("/World/ur5e/wrist_3_link")
        wrist_world = UsdGeom.Xformable(wrist).ComputeLocalToWorldTransform(Usd.TimeCode.Default())
        # The asset mounting face is at -Y=-0.091 m. Its fingers point toward +Y.
        mount = Gf.Matrix4d(1.0)
        mount.SetRotate(Gf.Rotation(Gf.Vec3d(1, 0, 0), 90))
        mount.SetTranslateOnly(Gf.Vec3d(0, 0, HAND_E_MOUNT_OFFSET_METERS))
        parent_world = UsdGeom.Xformable(gripper.GetParent()).ComputeLocalToWorldTransform(
            Usd.TimeCode.Default()
        )
        transform = UsdGeom.Xformable(gripper)
        transform.ClearXformOpOrder()
        transform.AddTransformOp().Set(mount * wrist_world * parent_world.GetInverse())

        joint = UsdPhysics.FixedJoint.Define(stage, "/World/ur5e/joints/hand_e_mount")
        joint.CreateBody0Rel().SetTargets([wrist.GetPath()])
        joint.CreateBody1Rel().SetTargets([gripper_path + "/base_link"])
        joint.CreateLocalPos0Attr().Set(Gf.Vec3f(0, 0, HAND_E_MOUNT_OFFSET_METERS))
        joint.CreateLocalRot0Attr().Set(Gf.Quatf(mount.ExtractRotationQuat()))
        joint.CreateLocalPos1Attr().Set(Gf.Vec3f(0))
        joint.CreateLocalRot1Attr().Set(Gf.Quatf(1))
        joint.CreateCollisionEnabledAttr().Set(False)
        for name in HAND_E_JOINT_NAMES:
            slider = stage.GetPrimAtPath(gripper_path + "/" + name)
            # The asset zero pose has a 50 mm fingertip gap.
            # Its positive joint axes move outward. Close with negative travel.
            joint = UsdPhysics.PrismaticJoint(slider)
            joint.CreateLowerLimitAttr().Set(-HAND_E_FINGER_TRAVEL_METERS)
            joint.CreateUpperLimitAttr().Set(0.0)
            drive = UsdPhysics.DriveAPI.Apply(slider, "linear")
            drive.CreateTypeAttr().Set("force")
            drive.CreateStiffnessAttr().Set(1000.0)
            drive.CreateDampingAttr().Set(50.0)
            drive.CreateMaxForceAttr().Set(20.0)
            drive.CreateTargetPositionAttr().Set(0.0)
            drive.CreateTargetVelocityAttr().Set(0.0)

        # Bind friction to the physical finger meshes, not their visual materials.
        from pxr import UsdShade

        finger_material = UsdShade.Material.Define(stage, "/World/Materials/FingerPhysics")
        friction = UsdPhysics.MaterialAPI.Apply(finger_material.GetPrim())
        friction.CreateStaticFrictionAttr().Set(1.0)
        friction.CreateDynamicFrictionAttr().Set(0.8)
        friction.CreateRestitutionAttr().Set(0.0)
        # Local overrides need editable meshes; keep the shared asset unchanged.
        for prim in list(Usd.PrimRange(gripper)):
            if prim.IsInstance():
                prim.SetInstanceable(False)
        for prim in Usd.PrimRange(gripper, Usd.TraverseInstanceProxies()):
            if not prim.HasAPI(UsdPhysics.CollisionAPI):
                continue
            self.configure_contact(prim)
            if str(prim.GetPath()).startswith(
                (gripper_path + "/left_gripper/", gripper_path + "/right_gripper/")
            ):
                # Preserve the recess behind the tip instead of filling it with one hull.
                UsdPhysics.MeshCollisionAPI.Apply(prim).CreateApproximationAttr().Set(
                    "convexDecomposition"
                )
                UsdShade.MaterialBindingAPI.Apply(prim).Bind(
                    finger_material, UsdShade.Tokens.strongerThanDescendants, "physics"
                )

    @staticmethod
    def configure_contact(prim):
        """Use millimeter contact detection without a fixed torsional friction patch."""
        from pxr import PhysxSchema

        contact = PhysxSchema.PhysxCollisionAPI.Apply(prim)
        contact.CreateContactOffsetAttr().Set(0.002)
        contact.CreateRestOffsetAttr().Set(0.0)
        contact.CreateTorsionalPatchRadiusAttr().Set(0.0)
        contact.CreateMinTorsionalPatchRadiusAttr().Set(0.0)

    def create_wrist_camera(self):
        """Attach a side-mounted view aimed at the finger working area."""
        from pxr import Gf, UsdGeom

        camera = UsdGeom.Camera.Define(self.world.stage, WRIST_CAMERA_PATH)
        camera.CreateFocalLengthAttr(12.0)
        camera.CreateHorizontalApertureAttr(20.955)
        camera.CreateVerticalApertureAttr(15.71625)
        camera.CreateClippingRangeAttr(Gf.Vec2f(0.005, 10.0))
        # Wrist-local meters. Keep the lens outside the gripper body.
        view = Gf.Matrix4d().SetLookAt(
            Gf.Vec3d(0.09, 0.0, 0.075),
            Gf.Vec3d(0.0, 0.0, 0.22),
            Gf.Vec3d(1.0, 0.0, 0.0),
        )
        UsdGeom.Xformable(camera).AddTransformOp().Set(view.GetInverse())

    def show_wrist_camera(self):
        """Open a second viewport while keeping the overview camera."""
        from omni.kit.viewport.utility import create_viewport_window
        from pxr import Sdf

        self.wrist_camera_window = create_viewport_window(
            "Wrist Camera", width=640, height=480,
            position_x=20, position_y=80, camera_path=Sdf.Path(WRIST_CAMERA_PATH),
        )
        if self.wrist_camera_window is None:
            raise RuntimeError("Could not open the wrist camera viewport")
        self.wrist_camera_window.viewport_api.resolution = (640, 480)

    def close_wrist_camera(self):
        """Release the optional viewport before the application closes."""
        if self.wrist_camera_window is not None:
            self.wrist_camera_window.destroy()
            self.wrist_camera_window = None

    def create_workspace(self):
        """Build a table and movable pick object without moving the robot base."""
        import carb
        from isaacsim.core.api.materials import PhysicsMaterial, PreviewSurface
        from isaacsim.core.api.objects import DynamicCuboid, FixedCuboid
        from isaacsim.core.utils.viewports import set_camera_view
        from pxr import Gf, UsdGeom, UsdLux

        # Name, center, and full dimensions in world meters.
        self.workspace_boxes = [
            ("Tabletop", [0.0, -0.25, -0.03], [1.6, 1.2, 0.06]),
        ]
        for index, (horizontal, forward) in enumerate(
            [(-0.70, -0.75), (0.70, -0.75), (-0.70, 0.25), (0.70, 0.25)]
        ):
            self.workspace_boxes.append(
                (f"TableLeg{index + 1}", [horizontal, forward, -0.405], [0.06, 0.06, 0.69])
            )
        table_physics = PhysicsMaterial(
            prim_path="/World/Materials/TablePhysics",
            static_friction=0.8, dynamic_friction=0.6, restitution=0.0,
        )
        for name, center, dimensions in self.workspace_boxes:
            color = [0.82, 0.80, 0.74] if name == "Tabletop" else [0.42, 0.44, 0.46]
            material = PreviewSurface(
                prim_path=f"/World/Materials/{name}",
                color=numpy.array(color),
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
                    physics_material=table_physics,
                )
            )
        material = PhysicsMaterial(
            prim_path="/World/Materials/PickObjectPhysics",
            static_friction=0.8,
            dynamic_friction=0.6,
            restitution=0.0,
        )
        self.pick_object = self.world.scene.add(
            DynamicCuboid(
                prim_path="/World/PickObject",
                name="pick_object",
                position=numpy.array([0.25, -0.45, 0.061]),
                size=1.0,
                scale=numpy.array([0.03, 0.03, 0.12]),
                color=numpy.array([0.9, 0.3, 0.04]),
                mass=0.05,
                physics_material=material,
            )
        )
        for name, _, _ in self.workspace_boxes:
            self.configure_contact(self.world.stage.GetPrimAtPath(f"/World/Workspace/{name}"))
        self.configure_contact(self.world.stage.GetPrimAtPath("/World/PickObject"))
        # No floor, background image, or visible dome. Keep only task lighting.
        settings = carb.settings.get_settings()
        settings.set_int("/rtx/background/source/type", 0)
        settings.set("/rtx/background/source/texture/path", "")
        settings.set("/rtx/background/source/color", [0.0, 0.0, 0.0])
        light = UsdLux.RectLight.Define(self.world.stage, "/World/KeyLight")
        light.CreateIntensityAttr(100000.0)
        UsdLux.ShadowAPI.Apply(light.GetPrim()).CreateShadowEnableAttr(True)
        light.CreateWidthAttr(0.35)
        light.CreateHeightAttr(0.35)
        UsdGeom.Xformable(light).AddTranslateOp().Set(Gf.Vec3d(0.0, -0.3, 2.2))
        # Broad fill lights expose the fingers without adding a visible background.
        for name, position, rotation, intensity in (
            ("FrontFill", (0.0, -2.0, 1.2), (60.0, 0.0, 0.0), 900.0),
            ("SideFill", (2.0, 0.0, 1.2), (0.0, 60.0, 0.0), 600.0),
        ):
            fill = UsdLux.RectLight.Define(self.world.stage, f"/World/{name}")
            fill.CreateIntensityAttr(intensity)
            fill.CreateWidthAttr(2.0)
            fill.CreateHeightAttr(2.0)
            transform = UsdGeom.Xformable(fill)
            transform.AddTranslateOp().Set(Gf.Vec3d(*position))
            transform.AddRotateXYZOp().Set(Gf.Vec3f(*rotation))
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
        orientation = quat_to_rot_matrix(quaternion)
        grasp_position = numpy.asarray(position) + orientation @ GRASP_POINT_OFFSET_METERS
        return grasp_position, orientation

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
                spatial_space=["grasp_point"],
                positions=(
                    ["grasp_point"],
                    warp.array([target["position_meters"]], dtype=warp.float32, device="cpu"),
                ),
                orientations=(
                    ["grasp_point"],
                    warp.array(
                        [rot_matrix_to_quat(target["orientation_matrix"])],
                        dtype=warp.float32,
                        device="cpu",
                    ),
                ),
            )
        )

    def set_gripper_closure(self, closure_ratio):
        """Set a closure target: zero is open and one is closed."""
        if type(closure_ratio) not in (int, float) or not numpy.isfinite(closure_ratio):
            raise ValueError("Gripper closure must be a finite number")
        if not 0.0 <= closure_ratio <= 1.0:
            raise ValueError("Gripper closure must be between zero and one")
        self.gripper_closure = float(closure_ratio)
        self.gripper_joint_targets = numpy.full(
            2, -self.gripper_closure * HAND_E_FINGER_TRAVEL_METERS
        )

    def expire_hand_targets(self, now_ns):
        """Cancel each expired input and hold its actual joint positions."""
        if (
            self.last_right_input_at_ns is not None
            and now_ns - self.last_right_input_at_ns >= INPUT_TIMEOUT_NANOSECONDS
        ):
            self.hold_positions = self.robot.get_joint_positions(joint_indices=self.indices).copy()
            self.target = None
            self.following = False
            self.reset_controller = True
            self.pose_control.reset()
            self.last_right_input_at_ns = None
        if (
            self.last_left_input_at_ns is not None
            and now_ns - self.last_left_input_at_ns >= INPUT_TIMEOUT_NANOSECONDS
        ):
            self.gripper_joint_targets = self.robot.get_joint_positions(
                joint_indices=self.gripper_indices
            ).copy()
            self.gripper_closure = None
            self.last_left_input_at_ns = None

    def accept_observation(self, observation):
        now_ns = time.monotonic_ns()
        # Expire before recovery, even if no physics step ran during the gap.
        self.expire_hand_targets(now_ns)
        if "gripper_closure" in observation:
            self.set_gripper_closure(observation["gripper_closure"])
            self.last_left_input_at_ns = now_ns
        if not observation["hand_positions"]:
            return
        self.last_right_input_at_ns = now_ns
        position, orientation = self.read_pose()
        previous_mode = self.pose_control.current_mode
        self.target = self.pose_control.update(observation["hand_positions"], position, orientation)

        if self.pose_control.current_mode != previous_mode:
            self.reset_controller = True

    def mirror_step(self, sample, now_ns):
        """Display the last fresh arm measurement. Advance only the simulated scene."""
        from isaacsim.core.utils.types import ArticulationAction

        if sample is None:
            status = "WAITING"
        elif now_ns - sample.received_at_ns >= INPUT_TIMEOUT_NANOSECONDS:
            status = "STALE"
        else:
            status = "LIVE"
            self.hold_positions = numpy.asarray(sample.angles)

        positions = self.hold_positions
        zeros = numpy.zeros(6)
        self.robot.apply_action(ArticulationAction(
            joint_positions=positions, joint_velocities=zeros, joint_indices=self.indices
        ))
        self.world.step(render=False)
        self.robot.set_joint_positions(positions, joint_indices=self.indices)
        self.robot.set_joint_velocities(zeros, joint_indices=self.indices)
        return status

    def step(self, render=False):
        from isaacsim.core.utils.types import ArticulationAction

        self.expire_hand_targets(time.monotonic_ns())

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
        self.robot.apply_action(
            ArticulationAction(
                joint_positions=self.gripper_joint_targets,
                joint_velocities=numpy.zeros(2),
                joint_indices=self.gripper_indices,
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
    parser.add_argument(
        "--mirror-joints", action="store_true", help="Display measured UR5e joints."
    )
    arguments = parser.parse_args()
    if arguments.mirror_joints and arguments.measure_latency:
        parser.error("--measure-latency requires hand input")
    if arguments.steps is not None and arguments.steps <= 0:
        parser.error("--steps must be positive")
    from isaacsim import SimulationApp

    application = SimulationApp({"headless": arguments.headless})
    # Kit initialization can replace signal handlers. Restore graceful exit afterward.
    signal.signal(signal.SIGINT, signal.default_int_handler)
    signal.signal(signal.SIGTERM, signal.default_int_handler)
    receiver = None
    robot = None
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
        if not arguments.headless:
            robot.show_wrist_camera()
        robot.measure_latency = arguments.measure_latency
        if arguments.mirror_joints:
            from vision_teleop.simulation.robot_state_stream import RobotStateReceiver

            receiver = RobotStateReceiver(JOINT_NAMES)
        else:
            receiver = HandReceiver(measure_latency=arguments.measure_latency)
            print(
                "UR5e ready. Subscribed to hand observations at tcp://127.0.0.1:8765.",
                flush=True,
            )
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
            if arguments.mirror_joints:
                mode = robot.mirror_step(receiver.latest, time.monotonic_ns())
            else:
                observation = receiver.receive()
                if observation is not None:
                    robot.accept_observation(observation)
                step_started_at = time.monotonic_ns() if arguments.measure_latency else None
                robot.step(render=False)
                mode = "NO INPUT" if robot.target is None else robot.target["mode"]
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
        if robot is not None:
            robot.close_wrist_camera()
        application.close(exit_code=exit_code)


if __name__ == "__main__":
    main()
