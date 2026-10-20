"""Run headless UR5e pose and hand-link checks with the Isaac Python interpreter."""

import os
import sys
import time
import traceback
from importlib.metadata import version
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "src"))
os.environ.setdefault("OMNI_KIT_ACCEPT_EULA", "YES")
from isaacsim import SimulationApp

application = SimulationApp({"headless": True})
exit_code = 0
try:
    import numpy
    import yaml
    from pxr import Gf, Usd, UsdGeom, UsdPhysics

    from vision_teleop.hand_stream import HandPublisher, HandReceiver
    from vision_teleop.isaac_simulation import INITIAL_JOINTS, IsaacRobot

    robot = IsaacRobot()
    assert version("isaacsim").startswith("6.2."), version("isaacsim")
    stage = robot.world.stage
    layer_paths = [layer.realPath or layer.identifier for layer in stage.GetUsedLayers()]
    assert any("/Assets/Isaac/6.2/" in path for path in layer_paths), layer_paths
    assert not any("/Assets/Isaac/6.1/" in path for path in layer_paths), layer_paths
    old_installation = "IsaacLab-3.0.0-EA"
    loaded_paths = [str(getattr(module, "__file__", "")) for module in sys.modules.values()]
    assert not any(old_installation in path for path in loaded_paths)
    assert old_installation not in Path("/proc/self/maps").read_text()
    print("isaac_62_runtime_and_assets: passed", flush=True)
    base = stage.GetPrimAtPath("/World/ur5e/base_link")
    initial_base_transform = UsdGeom.Xformable(base).ComputeLocalToWorldTransform(
        Usd.TimeCode.Default()
    )
    numpy.testing.assert_allclose(numpy.array(initial_base_transform), numpy.eye(4), atol=1e-6)
    numpy.testing.assert_allclose(robot.read_pose()[0], [0.1333, -0.4919, 0.4879], atol=0.002)
    assert numpy.max(numpy.abs(robot.robot.get_joint_velocities())) < 0.02
    for name, center, dimensions in robot.workspace_boxes:
        path = f"/World/Workspace/{name}"
        prim = stage.GetPrimAtPath(path)
        assert UsdPhysics.CollisionAPI(prim).GetCollisionEnabledAttr().Get()
        assert path in robot.obstacles._prim_path_to_collision_data
        numpy.testing.assert_allclose(prim.GetAttribute("xformOp:translate").Get(), center)
        numpy.testing.assert_allclose(prim.GetAttribute("xformOp:scale").Get(), dimensions)
    import carb
    from omni.physx import get_physx_scene_query_interface

    physical_hits = set()

    def record_physical_hit(hit):
        physical_hits.add(hit.collision)
        return True

    for name, center, _ in robot.workspace_boxes:
        physical_hits.clear()
        get_physx_scene_query_interface().overlap_box(
            carb.Float3(0.005, 0.005, 0.005),
            carb.Float3(*center),
            carb.Float4(0.0, 0.0, 0.0, 1.0),
            record_physical_hit,
            False,
        )
        assert f"/World/Workspace/{name}" in physical_hits, physical_hits
    print("workspace_physical_colliders: passed", flush=True)
    print("workspace_registered_and_base_unchanged: passed", flush=True)
    collision_description = yaml.safe_load(
        (Path(__file__).resolve().parents[1] / "models/ur5e_isaac/robot.xrdf").read_text()
    )["geometry"]["arm"]["spheres"]

    def tabletop_clearance():
        """Measure sphere-to-table distance for the configured moving links."""
        minimum = float("inf")
        for link, spheres in collision_description.items():
            transform = UsdGeom.Xformable(stage.GetPrimAtPath(f"/World/ur5e/{link}"))
            matrix = transform.ComputeLocalToWorldTransform(Usd.TimeCode.Default())
            for sphere in spheres:
                center = numpy.array(matrix.Transform(Gf.Vec3d(*sphere["center"])))
                distance = numpy.abs(center - [0.0, -0.25, -0.03]) - [0.8, 0.6, 0.03]
                signed_distance = (
                    numpy.linalg.norm(numpy.maximum(distance, 0.0))
                    + min(float(numpy.max(distance)), 0.0)
                    - sphere["radius"]
                )
                minimum = min(minimum, signed_distance)
        return minimum

    assert tabletop_clearance() > 0.0
    # Check the same joint angles in the actual USD and in the planning URDF.
    for offset in (numpy.zeros(6), numpy.array([0.2, -0.1, 0.15, 0.1, -0.2, 0.1])):
        joints = INITIAL_JOINTS + offset
        robot.robot.set_joint_positions(joints, joint_indices=robot.indices)
        robot.robot.set_joint_velocities(numpy.zeros(6), joint_indices=robot.indices)
        robot.hold_positions = joints.copy()
        for _ in range(30):
            robot.step()
        actual_position, actual_orientation = robot.read_pose()
        joints = robot.robot.get_joint_positions(joint_indices=robot.indices)
        pose = robot.configuration.kinematics.pose(joints, "wrist_3_link")
        computed_position = numpy.asarray(pose.translation).reshape(3)
        computed_orientation = numpy.asarray(pose.rotation.matrix())
        numpy.testing.assert_allclose(actual_position, computed_position, atol=1e-5)
        numpy.testing.assert_allclose(actual_orientation, computed_orientation, atol=1e-5)
    print("usd_urdf_pose_agreement: passed", flush=True)

    for axis in range(3):
        position, orientation = robot.read_pose()
        position[axis] += 0.02
        robot.target = {
            "position_meters": position,
            "orientation_matrix": orientation,
            "mode": "OPEN",
        }
        for _ in range(600):
            robot.step()
        actual_position, actual_orientation = robot.read_pose()
        error = numpy.linalg.norm(position - actual_position)
        assert error < 0.005, error
        print(f"translation_axis_{axis}_error_m: {error:.8f}", flush=True)

    from scipy.spatial.transform import Rotation

    for axis in range(3):
        position, orientation = robot.read_pose()
        rotation = numpy.zeros(3)
        rotation[axis] = 0.15
        orientation = Rotation.from_rotvec(rotation).as_matrix() @ orientation
        robot.target = {
            "position_meters": position,
            "orientation_matrix": orientation,
            "mode": "FIST",
        }
        for _ in range(600):
            robot.step()
        actual_position, actual_orientation = robot.read_pose()
        error = numpy.linalg.norm(position - actual_position)
        angle = Rotation.from_matrix(orientation @ actual_orientation.T).magnitude()
        assert error < 0.005 and angle < 0.02, (error, angle)
        print(f"rotation_axis_{axis}_error_m_rad: {error:.8f}, {angle:.8f}", flush=True)

    sender = HandPublisher("tcp://127.0.0.1:*")
    receiver = HandReceiver(sender.endpoint)
    robot.target = None
    robot.pose_control.reset()
    for _ in range(120):
        robot.step()

    def deliver(shape, hand_position):
        if shape not in ("OPEN", "FIST"):
            assert receiver.receive() is None
            return
        message = {
            "received_at_ns": time.monotonic_ns(),
            "hand_positions": [
                {
                    "hand_label": "Right",
                    "hand_shape": shape,
                    "camera_position_meters": hand_position,
                }
            ],
        }
        sender.send(message)
        assert receiver.connection.poll(1000), "No published observation arrived"
        received = receiver.receive()
        assert received is not None
        robot.accept_observation(received)

    # Wait for the asynchronous subscription before motion assertions.
    deadline = time.monotonic() + 3
    while time.monotonic() < deadline:
        sender.send({"received_at_ns": time.monotonic_ns(), "hand_positions": []})
        if receiver.connection.poll(20):
            assert receiver.receive() is None
            break
    else:
        raise AssertionError("The subscriber did not connect")

    for _ in range(120):
        deliver("OPEN", [0, 0, 0.6])
        robot.step()
    assert robot.target is not None
    anchor = robot.read_pose()[0].copy()
    for _ in range(600):
        deliver("OPEN", [0.004, 0, 0.6])
        robot.step()
    assert robot.read_pose()[0][0] > anchor[0] + 0.015
    for _ in range(240):
        deliver("FIST", [0, 0, 0.6])
        robot.step()
    assert robot.pose_control.current_mode == "FIST"
    fixed_position = robot.target["position_meters"].copy()
    for _ in range(600):
        deliver("FIST", [0.0075, 0, 0.6])
        robot.step()
    assert numpy.linalg.norm(robot.read_pose()[0] - fixed_position) < 0.005
    print("zeromq_open_fist_motion: passed", flush=True)
    retained_target = robot.target
    retained_mode = robot.pose_control.current_mode
    time.sleep(0.21)
    for _ in range(120):
        deliver("UNKNOWN", [0, 0, 0.6])
        robot.step()
        assert robot.target is retained_target
        assert robot.pose_control.current_mode == retained_mode
    assert numpy.linalg.norm(robot.read_pose()[0] - fixed_position) < 0.005
    print("silence_retains_orientation_target: passed", flush=True)
    # Reproduce the reported recovery gate: small velocity must not block new input.
    robot.robot.set_joint_velocities(numpy.full(6, 0.0246), joint_indices=robot.indices)
    position_before_resume = robot.read_pose()[0].copy()
    deliver("OPEN", [0, 0, 0.6])
    assert robot.target is not None
    numpy.testing.assert_allclose(robot.target["position_meters"], position_before_resume)
    for _ in range(600):
        deliver("OPEN", [0.004, 0, 0.6])
        robot.step()
    assert robot.read_pose()[0][0] > position_before_resume[0] + 0.015
    deliver("OPEN", [0.008, 0, 0.6])
    retained_target = robot.target
    position_before_silence = robot.read_pose()[0].copy()
    deliver("UNKNOWN", [0, 0, 0.6])
    time.sleep(0.21)
    for _ in range(600):
        robot.step()
        assert robot.target is retained_target
    assert robot.read_pose()[0][0] > position_before_silence[0] + 0.015
    assert numpy.linalg.norm(robot.read_pose()[0] - retained_target["position_meters"]) < 0.005
    settled_position = robot.read_pose()[0].copy()
    for _ in range(120):
        robot.step()
    assert numpy.linalg.norm(robot.read_pose()[0] - settled_position) < 0.005
    print("silence_reaches_and_retains_position_target: passed", flush=True)
    deliver("FIST", [0, 0, 0.6])
    assert robot.target is not None and robot.target["mode"] == "FIST"
    print("input_recovery_without_velocity_gate: passed", flush=True)
    receiver.close()
    sender.close()
    # Request a point inside the table. RMPflow must stop above the surface.
    robot.reset_controller = True
    robot.target = {
        "position_meters": numpy.array([0.25, -0.45, -0.03]),
        "orientation_matrix": robot.read_pose()[1],
        "mode": "OPEN",
    }
    minimum_clearance = float("inf")
    for _ in range(1800):
        robot.step()
        minimum_clearance = min(minimum_clearance, tabletop_clearance())
    assert minimum_clearance > 0.0, minimum_clearance
    assert robot.read_pose()[0][2] > 0.0
    assert numpy.linalg.norm(robot.read_pose()[0] - robot.target["position_meters"]) > 0.03
    numpy.testing.assert_allclose(
        numpy.array(UsdGeom.Xformable(base).ComputeLocalToWorldTransform(Usd.TimeCode.Default())),
        numpy.array(initial_base_transform),
        atol=1e-6,
    )
    print(f"blocked_table_target_minimum_clearance_m: {minimum_clearance:.6f}", flush=True)
    robot.update_marker()
    for _ in range(10):
        robot.world.render()
    print("render_steps: passed", flush=True)
    print("ISAAC_ACCEPTANCE_PASSED", flush=True)
except Exception:
    traceback.print_exc()
    exit_code = 1
finally:
    application.close(exit_code=exit_code)
