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

def check_joint_mirror(robot):
    import struct
    import numpy

    from vision_teleop.simulation.isaac_simulation import JOINT_NAMES
    from vision_teleop.simulation.robot_state_stream import (
        JointSample,
        RobotStateReceiver,
        decode_joint_state,
    )

    def test_packet(names, angles):
        encoded = [name.encode() for name in names]
        header = struct.pack("<5I", 0, 1, 0, 0, len(names))
        fields = b"".join(struct.pack("<I", len(name)) + name for name in encoded)
        return header + fields + struct.pack(f"<I{len(angles)}dII", len(angles), *angles, 0, 0)

    expected = tuple(numpy.asarray(robot.hold_positions) + numpy.arange(6) * 0.02)
    stamp, ordered = decode_joint_state(test_packet(JOINT_NAMES[::-1], expected[::-1]), JOINT_NAMES)
    assert ordered == expected
    for names, angles in [(JOINT_NAMES[:-1], expected[:-1]), (JOINT_NAMES[:1] * 6, expected),
                          (JOINT_NAMES, (float("nan"),) + expected[1:])]:
        try:
            decode_joint_state(test_packet(names, angles), JOINT_NAMES)
        except (KeyError, ValueError):
            continue
        raise AssertionError("Invalid joint state accepted")
    sample = JointSample(0, stamp, ordered)
    assert robot.mirror_step(sample, 199_000_000) == "LIVE"
    assert robot.mirror_step(sample, 200_000_000) == "STALE"

    def read_arm():
        return robot.robot.get_joint_positions(joint_indices=robot.indices).copy()

    numpy.testing.assert_allclose(read_arm(), expected, atol=0.001, rtol=0)
    print("mirror_name_order_invalid_frames_and_timeout_boundary: passed", flush=True)

    def wait_for_sample(receiver, minimum_stamp=0):
        deadline = time.monotonic() + 12
        while time.monotonic() < deadline:
            sample = receiver.latest
            if sample and sample.source_stamp_ns > minimum_stamp:
                if robot.mirror_step(sample, time.monotonic_ns()) == "LIVE":
                    return sample
            time.sleep(0.005)
        raise RuntimeError("No fresh joint state within 12 seconds")

    receiver = RobotStateReceiver(JOINT_NAMES)
    try:
        first = wait_for_sample(receiver)
        start = time.monotonic()
        maximum = numpy.zeros(6)
        previous_stamp = 0
        count = 0
        while time.monotonic() - start < 10:
            sample = receiver.latest
            assert robot.mirror_step(sample, time.monotonic_ns()) == "LIVE"
            robot.world.render()
            maximum = numpy.maximum(maximum, numpy.abs(read_arm() - sample.angles))
            if sample.source_stamp_ns != previous_stamp:
                count += 1
                previous_stamp = sample.source_stamp_ns
            time.sleep(0.005)
        print("mirror_seconds:", time.monotonic() - start, "unique_samples:", count, flush=True)
        assert count > 1 and sample.source_stamp_ns > first.source_stamp_ns
        for name, error in zip(JOINT_NAMES, maximum):
            print(f"mirror_max_error_rad {name}: {error:.10g}", flush=True)
        assert numpy.all(maximum < 0.001)
    finally:
        receiver.close()

    last = receiver.latest
    # Keep the receiver's last measurement and continue the display loop.
    assert robot.mirror_step(last, time.monotonic_ns()) == "LIVE"
    held = read_arm()
    stale_at_ms = None
    while True:
        now = time.monotonic_ns()
        age = now - last.received_at_ns
        status = robot.mirror_step(last, now)
        robot.world.render()
        numpy.testing.assert_allclose(read_arm(), held, atol=1e-6, rtol=0)
        if status == "STALE" and stale_at_ms is None:
            stale_at_ms = age / 1e6
        if age >= 600_000_000:
            break
    assert stale_at_ms is not None and stale_at_ms >= 200
    print("mirror_first_stale_ms:", stale_at_ms, "held_ms:", age / 1e6, flush=True)
    receiver = RobotStateReceiver(JOINT_NAMES)
    try:
        fresh = wait_for_sample(receiver, last.source_stamp_ns)
        robot.world.render()
        numpy.testing.assert_allclose(read_arm(), fresh.angles, atol=0.001, rtol=0)
        print("mirror_resubscribed_new_stamp_and_pose: passed", flush=True)
    finally:
        receiver.close()


mirror_test = "--mirror-joints" in sys.argv
if mirror_test:
    sys.argv.remove("--mirror-joints")
application = SimulationApp({"headless": True})
exit_code = 0
try:
    import numpy
    import yaml
    from pxr import Gf, PhysxSchema, Usd, UsdGeom, UsdPhysics, UsdShade

    from vision_teleop.simulation.hand_stream import HandPublisher, HandReceiver
    from vision_teleop.simulation.isaac_simulation import (
        HAND_E_JOINT_NAMES,
        HAND_E_MOUNT_OFFSET_METERS,
        INITIAL_JOINTS,
        WRIST_CAMERA_PATH,
        IsaacRobot,
    )

    robot = IsaacRobot()
    if mirror_test:
        check_joint_mirror(robot)
        sys.exit(0)
    pick_orientation = robot.read_pose()[1].copy()
    assert version("isaacsim").startswith("6.2."), version("isaacsim")
    stage = robot.world.stage
    layer_paths = [layer.realPath or layer.identifier for layer in stage.GetUsedLayers()]
    assert any("/Assets/Isaac/6.2/" in path for path in layer_paths), layer_paths
    assert not any("/Assets/Isaac/6.1/" in path for path in layer_paths), layer_paths
    old_installation = "IsaacLab-3.0.0-EA"
    loaded_paths = [str(getattr(module, "__file__", "")) for module in sys.modules.values()]
    assert not any(old_installation in path for path in loaded_paths)
    assert old_installation not in Path("/proc/self/maps").read_text()
    assert any("Robotiq/Hand-E/" in path for path in layer_paths)
    assert robot.robot.num_dof == 8
    assert [robot.robot.dof_names[index] for index in robot.gripper_indices] == HAND_E_JOINT_NAMES
    gripper = stage.GetPrimAtPath("/World/ur5e/hand_e")
    assert not gripper.HasAPI(UsdPhysics.ArticulationRootAPI)
    attachment = UsdPhysics.FixedJoint(stage.GetPrimAtPath("/World/ur5e/joints/hand_e_mount"))
    assert str(attachment.GetBody1Rel().GetTargets()[0]) == "/World/ur5e/hand_e/base_link"

    contact_paths = [f"/World/Workspace/{name}" for name, _, _ in robot.workspace_boxes]
    contact_paths.append("/World/PickObject")
    finger_colliders = 0
    for prim in Usd.PrimRange(gripper, Usd.TraverseInstanceProxies()):
        if not prim.HasAPI(UsdPhysics.CollisionAPI):
            continue
        contact_paths.append(str(prim.GetPath()))
        if "/left_gripper/" in str(prim.GetPath()) or "/right_gripper/" in str(prim.GetPath()):
            material, _ = UsdShade.MaterialBindingAPI(prim).ComputeBoundMaterial("physics")
            assert str(material.GetPath()) == "/World/Materials/FingerPhysics"
            friction = UsdPhysics.MaterialAPI(material.GetPrim())
            assert friction.GetStaticFrictionAttr().Get() == 1.0
            assert abs(friction.GetDynamicFrictionAttr().Get() - 0.8) < 1e-6
            assert UsdPhysics.MeshCollisionAPI(prim).GetApproximationAttr().Get() == (
                "convexDecomposition"
            )
            finger_colliders += 1
    assert finger_colliders == 6
    for path in contact_paths:
        contact = PhysxSchema.PhysxCollisionAPI(stage.GetPrimAtPath(path))
        assert abs(contact.GetContactOffsetAttr().Get() - 0.002) < 1e-8
        assert contact.GetRestOffsetAttr().Get() == 0.0
        assert contact.GetTorsionalPatchRadiusAttr().Get() == 0.0
        assert contact.GetMinTorsionalPatchRadiusAttr().Get() == 0.0
    print("contact_offsets_and_finger_material: passed", flush=True)

    camera_prim = stage.GetPrimAtPath(WRIST_CAMERA_PATH)
    assert camera_prim.IsA(UsdGeom.Camera)
    assert str(camera_prim.GetParent().GetPath()) == "/World/ur5e/wrist_3_link"
    camera_local_transform = UsdGeom.Xformable(camera_prim).GetLocalTransformation()

    def check_camera_mount():
        wrist_world = UsdGeom.Xformable(stage.GetPrimAtPath("/World/ur5e/wrist_3_link"))
        wrist_world = wrist_world.ComputeLocalToWorldTransform(Usd.TimeCode.Default())
        camera_world = UsdGeom.Xformable(camera_prim).ComputeLocalToWorldTransform(
            Usd.TimeCode.Default()
        )
        numpy.testing.assert_allclose(
            numpy.array(camera_world * wrist_world.GetInverse()),
            numpy.array(camera_local_transform), atol=1e-6,
        )

    def check_gripper_mount():
        wrist_transform = UsdGeom.Xformable(stage.GetPrimAtPath("/World/ur5e/wrist_3_link"))
        hand_transform = UsdGeom.Xformable(stage.GetPrimAtPath("/World/ur5e/hand_e/base_link"))
        relative = hand_transform.ComputeLocalToWorldTransform(Usd.TimeCode.Default()) * (
            wrist_transform.ComputeLocalToWorldTransform(Usd.TimeCode.Default()).GetInverse()
        )
        expected = Gf.Matrix4d(1)
        expected.SetRotate(Gf.Rotation(Gf.Vec3d(1, 0, 0), 90))
        expected.SetTranslateOnly(Gf.Vec3d(0, 0, HAND_E_MOUNT_OFFSET_METERS))
        numpy.testing.assert_allclose(numpy.array(relative), numpy.array(expected), atol=0.0002)
        wrist_inverse = wrist_transform.ComputeLocalToWorldTransform(
            Usd.TimeCode.Default()
        ).GetInverse()
        bounds = UsdGeom.BBoxCache(Usd.TimeCode.Default(), ["default", "render"])
        body_center = (
            bounds.ComputeWorldBound(stage.GetPrimAtPath("/World/ur5e/hand_e/base_link"))
            .ComputeAlignedRange()
            .GetMidpoint()
        )
        for finger in ("left_gripper", "right_gripper"):
            finger_center = (
                bounds.ComputeWorldBound(stage.GetPrimAtPath("/World/ur5e/hand_e/" + finger))
                .ComputeAlignedRange()
                .GetMidpoint()
            )
            assert (
                wrist_inverse.Transform(finger_center)[2] > wrist_inverse.Transform(body_center)[2]
            )
        positions = robot.robot.get_joint_positions(joint_indices=robot.gripper_indices)
        assert numpy.isfinite(positions).all()
        numpy.testing.assert_allclose(positions, numpy.zeros(2), atol=0.001)

    def fingertip_gap():
        """Measure opposing tip surfaces along the gripper closing axis."""
        base_inverse = UsdGeom.Xformable(stage.GetPrimAtPath("/World/ur5e/hand_e/base_link"))
        base_inverse = base_inverse.ComputeLocalToWorldTransform(
            Usd.TimeCode.Default()
        ).GetInverse()
        tip_positions = []
        tip_centers = []
        for name in ("left_gripper", "right_gripper"):
            vertices = []
            finger = stage.GetPrimAtPath("/World/ur5e/hand_e/" + name)
            for prim in Usd.PrimRange(finger, Usd.TraverseInstanceProxies()):
                if not prim.IsA(UsdGeom.Mesh):
                    continue
                transform = UsdGeom.Xformable(prim).ComputeLocalToWorldTransform(
                    Usd.TimeCode.Default()
                ) * base_inverse
                vertices.extend(
                    transform.Transform(Gf.Vec3d(*point))
                    for point in UsdGeom.Mesh(prim).GetPointsAttr().Get()
                )
            vertices = numpy.array(vertices)
            # The last 3 mm of the standard fingers are their gripping tips.
            tips = vertices[vertices[:, 1] >= vertices[:, 1].max() - 0.0031]
            assert len(tips) > 0
            tip_positions.append(tips[:, 2])
            tip_centers.append((tips.min(axis=0) + tips.max(axis=0)) / 2)
        midpoint = numpy.mean(tip_centers, axis=0)
        midpoint_world = numpy.array(base_inverse.GetInverse().Transform(Gf.Vec3d(*midpoint)))
        assert numpy.linalg.norm(midpoint_world - robot.read_pose()[0]) < 0.001
        return float(tip_positions[1].min() - tip_positions[0].max())

    assert numpy.max(numpy.abs(robot.robot.get_joint_velocities())) < 0.02

    def check_gripper_envelope():
        spheres = yaml.safe_load(
            (Path(__file__).resolve().parents[1] / "models/ur5e_isaac/robot.xrdf").read_text()
        )["geometry"]["arm"]["spheres"]["wrist_3_link"]
        wrist_inverse = UsdGeom.Xformable(stage.GetPrimAtPath("/World/ur5e/wrist_3_link"))
        wrist_inverse = wrist_inverse.ComputeLocalToWorldTransform(
            Usd.TimeCode.Default()
        ).GetInverse()
        mesh_count = 0
        for prim in Usd.PrimRange(gripper, Usd.TraverseInstanceProxies()):
            if not prim.IsA(UsdGeom.Mesh):
                continue
            points = UsdGeom.Mesh(prim).GetPointsAttr().Get()
            if points is None:
                continue
            transform = UsdGeom.Xformable(prim).ComputeLocalToWorldTransform(Usd.TimeCode.Default())
            transform = transform * wrist_inverse
            vertices = numpy.array([transform.Transform(Gf.Vec3d(*point)) for point in points])
            centers = numpy.array([sphere["center"] for sphere in spheres])
            radii = numpy.array([sphere["radius"] for sphere in spheres])
            distances = numpy.linalg.norm(vertices[:, None, :] - centers[None, :, :], axis=2)
            assert numpy.all(numpy.min(distances - radii, axis=1) <= 0.001), str(prim.GetPath())
            mesh_count += 1
        assert mesh_count > 0

    check_gripper_envelope()
    initial_wrist = robot.read_pose()[0].copy()
    open_gap = fingertip_gap()
    assert abs(open_gap - 0.05) < 0.001
    for closure in (1.0, 0.0):
        robot.set_gripper_closure(closure)
        assert robot.target is None
        for _ in range(360):
            robot.step()
        positions = robot.robot.get_joint_positions(joint_indices=robot.gripper_indices)
        numpy.testing.assert_allclose(positions, numpy.full(2, -closure * 0.025), atol=0.001)
        print("fingertip_gap_m:", fingertip_gap(), flush=True)
        check_gripper_envelope()
        if closure == 1.0:
            assert abs(fingertip_gap()) < 0.001
        else:
            assert abs(fingertip_gap() - 0.05) < 0.001
        numpy.testing.assert_allclose(robot.read_pose()[0], initial_wrist, atol=0.002)
        for _ in range(120):
            robot.step()
        assert robot.gripper_closure == closure
        print(f"gripper_closure_{closure}_positions: {positions}", flush=True)
    for closure in (-1.0, 2.0, float("nan"), True):
        try:
            robot.set_gripper_closure(closure)
        except ValueError:
            pass
        else:
            raise AssertionError("Invalid closure accepted")
    print("gripper_open_close_and_silence: passed", flush=True)
    check_gripper_mount()
    print("hand_e_eight_joints_and_fixed_mount: passed", flush=True)
    print("isaac_62_runtime_and_assets: passed", flush=True)
    base = stage.GetPrimAtPath("/World/ur5e/base_link")
    initial_base_transform = UsdGeom.Xformable(base).ComputeLocalToWorldTransform(
        Usd.TimeCode.Default()
    )
    numpy.testing.assert_allclose(numpy.array(initial_base_transform), numpy.eye(4), atol=1e-6)
    numpy.testing.assert_allclose(robot.read_pose()[0], [0.1333, -0.4919, 0.3379], atol=0.002)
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
    assert not stage.GetPrimAtPath("/World/Workspace/Floor").IsValid()
    assert not stage.GetPrimAtPath("/World/Light").IsValid()
    pick_prim = stage.GetPrimAtPath("/World/PickObject")
    assert UsdPhysics.CollisionAPI(pick_prim).GetCollisionEnabledAttr().Get()
    assert UsdPhysics.RigidBodyAPI(pick_prim).GetRigidBodyEnabledAttr().Get()
    object_position, _ = robot.pick_object.get_world_pose()
    numpy.testing.assert_allclose(object_position, [0.25, -0.45, 0.06], atol=0.002)
    assert numpy.linalg.norm(robot.pick_object.get_linear_velocity()) < 0.01
    print("pick_object_settles_on_table_and_floor_removed: passed", flush=True)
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
        pose = robot.configuration.kinematics.pose(joints, "grasp_point")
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
        rotation[axis] = 0.3
        orientation = Rotation.from_rotvec(rotation).as_matrix() @ orientation
        robot.target = {
            "position_meters": position,
            "orientation_matrix": orientation,
            "mode": "FIST",
        }
        maximum_grasp_drift = 0.0
        initial_wrist_position = robot.wrist.get_world_pose()[0].copy()
        for _ in range(600):
            robot.step()
            maximum_grasp_drift = max(
                maximum_grasp_drift, numpy.linalg.norm(robot.read_pose()[0] - position)
            )
        actual_position, actual_orientation = robot.read_pose()
        error = numpy.linalg.norm(position - actual_position)
        print(f"rotation_axis_{axis}_maximum_grasp_drift_m: {maximum_grasp_drift:.8f}", flush=True)
        assert maximum_grasp_drift < 0.005
        if axis < 2:
            wrist_displacement = robot.wrist.get_world_pose()[0] - initial_wrist_position
            assert numpy.linalg.norm(wrist_displacement) > 0.01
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
        deliver("OPEN", [-0.02 / robot.pose_control.movement_scale, 0, 0.6])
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
    sender.send({"received_at_ns": time.monotonic_ns(), "hand_positions": [],
                 "gripper_closure": 1.0})
    assert receiver.connection.poll(1000)
    received = receiver.receive()
    assert received is not None
    robot.accept_observation(received)
    assert robot.target is retained_target
    # Stop during travel, not after the fingers have reached the target.
    for _ in range(2):
        robot.step()
    finger_positions = robot.robot.get_joint_positions(joint_indices=robot.gripper_indices).copy()
    arm_positions = robot.robot.get_joint_positions(joint_indices=robot.indices).copy()
    assert numpy.max(numpy.abs(finger_positions + 0.025)) > 0.001
    time.sleep(0.21)
    robot.step()
    assert robot.target is None
    assert robot.pose_control.current_mode is None
    assert robot.gripper_closure is None
    numpy.testing.assert_allclose(robot.hold_positions, arm_positions, atol=1e-6)
    numpy.testing.assert_allclose(robot.gripper_joint_targets, finger_positions, atol=1e-6)
    for _ in range(240):
        robot.step()
    numpy.testing.assert_allclose(
        robot.robot.get_joint_positions(joint_indices=robot.gripper_indices),
        finger_positions, atol=0.001,
    )
    numpy.testing.assert_allclose(
        robot.robot.get_joint_positions(joint_indices=robot.indices), arm_positions, atol=0.005,
    )
    print("both_timeouts_hold_actual_positions: passed", flush=True)
    position_before_resume, orientation_before_resume = robot.read_pose()
    deliver("OPEN", [0.2, -0.1, 0.8])
    numpy.testing.assert_allclose(robot.target["position_meters"], position_before_resume)
    numpy.testing.assert_allclose(robot.target["orientation_matrix"], orientation_before_resume)
    for _ in range(600):
        deliver("OPEN", [0.2 - 0.02 / robot.pose_control.movement_scale, -0.1, 0.8])
        robot.step()
    assert robot.read_pose()[0][0] > position_before_resume[0] + 0.015
    assert robot.gripper_closure is None
    numpy.testing.assert_array_equal(robot.gripper_joint_targets, finger_positions)
    deliver("OPEN", [0.22, -0.1, 0.8])
    position_before_timeout = robot.read_pose()[0].copy()
    time.sleep(0.21)
    for _ in range(240):
        robot.step()
    assert robot.target is None
    assert numpy.linalg.norm(robot.read_pose()[0] - position_before_timeout) < 0.005
    deliver("FIST", [0.1, 0.2, 0.5])
    numpy.testing.assert_allclose(robot.target["orientation_matrix"], robot.read_pose()[1])
    print("right_timeout_recovery_without_jump: passed", flush=True)
    robot.set_gripper_closure(0.0)
    robot.last_right_input_at_ns = None
    for _ in range(240):
        robot.step()
    receiver.close()
    sender.close()
    # Probe an empty table area so this test does not knock over the pick object.
    robot.reset_controller = True
    robot.target = {
        "position_meters": numpy.array([0.40, -0.30, -0.03]),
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
    # This fixture sends direct pose targets. It does not disable network timeouts.
    # Never move the object by setting its pose or by adding an attachment joint.
    def move_pick_target(position):
        robot.target = {
            "position_meters": numpy.array(position),
            "orientation_matrix": pick_orientation,
            "mode": "OPEN",
        }
        for _ in range(600):
            robot.step()
        assert numpy.linalg.norm(robot.read_pose()[0] - position) < 0.008

    resting_position = robot.pick_object.get_world_pose()[0].copy()
    numpy.testing.assert_allclose(resting_position, [0.25, -0.45, 0.06], atol=0.002)
    move_pick_target([0.25, -0.45, 0.24])
    move_pick_target([0.25, -0.45, 0.095])
    robot.set_gripper_closure(1.0)
    for _ in range(240):
        robot.step()
    assert 0.028 < fingertip_gap() < 0.033
    move_pick_target([0.25, -0.45, 0.25])
    lifted_position = robot.pick_object.get_world_pose()[0].copy()
    lift_height = lifted_position[2] - resting_position[2]
    assert lift_height > 0.14, lift_height
    hold_positions = []
    for _ in range(360):
        robot.step()
        hold_positions.append(robot.pick_object.get_world_pose()[0].copy())
    hold_drift = float(numpy.max(numpy.linalg.norm(
        numpy.array(hold_positions) - lifted_position, axis=1
    )))
    assert hold_drift < 0.002, hold_drift
    assert 0.028 < fingertip_gap() < 0.033
    move_pick_target([0.25, -0.45, 0.095])
    robot.set_gripper_closure(0.0)
    for _ in range(240):
        robot.step()
    move_pick_target([0.25, -0.45, 0.24])
    released_position = robot.pick_object.get_world_pose()[0]
    numpy.testing.assert_allclose(released_position, resting_position, atol=0.003)
    assert numpy.linalg.norm(robot.pick_object.get_linear_velocity()) < 0.01
    assert 0.049 < fingertip_gap() < 0.051
    print(f"physical_pick_lift_m: {lift_height:.6f}", flush=True)
    print(f"physical_pick_hold_3s_drift_m: {hold_drift:.8f}", flush=True)
    print("physical_pick_release_and_retreat: passed", flush=True)

    check_camera_mount()
    print("wrist_camera_fixed_to_moving_wrist: passed", flush=True)
    check_gripper_mount()
    print("hand_e_mount_after_arm_motion: passed", flush=True)
    robot.update_marker()
    for _ in range(10):
        robot.world.render()
    import omni.replicator.core as replicator

    product = replicator.create.render_product(WRIST_CAMERA_PATH, (640, 480))
    image_reader = replicator.AnnotatorRegistry.get_annotator("rgb")
    image_reader.attach(product)
    for _ in range(12):
        robot.world.render()
    pixels = image_reader.get_data()
    assert pixels.shape[:2] == (480, 640)
    assert pixels[:, :, :3].std() > 5.0
    image_reader.detach(product)
    product.destroy()
    print("wrist_camera_rgb_640_480: passed", flush=True)
    print("render_steps: passed", flush=True)
    print("ISAAC_ACCEPTANCE_PASSED", flush=True)
except Exception:
    traceback.print_exc()
    exit_code = 1
finally:
    application.close(exit_code=exit_code)
