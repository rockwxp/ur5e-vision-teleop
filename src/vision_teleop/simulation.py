"""Load the UR5e model and run the simulation."""

import time
from pathlib import Path

import mujoco
import mujoco.viewer
import numpy


PROJECT_ROOT = Path(__file__).resolve().parents[2]
SCENE_PATH = PROJECT_ROOT / "models" / "universal_robots_ur5e" / "scene.xml"

def load_robot() -> tuple[mujoco.MjModel, mujoco.MjData]:
    """Load the robot and set its initial state."""
    robot_model = mujoco.MjModel.from_xml_path(str(SCENE_PATH))
    robot_state = mujoco.MjData(robot_model)

    home_index = mujoco.mj_name2id(
        robot_model,
        mujoco.mjtObj.mjOBJ_KEY,
        "home",
    )

    if home_index < 0:
        raise ValueError("The robot model has no home pose.")

    mujoco.mj_resetDataKeyframe(robot_model, robot_state, home_index)
    mujoco.mj_forward(robot_model, robot_state)

    return robot_model, robot_state

def get_end_effector_pose(robot_model: mujoco.MjModel,robot_state: mujoco.MjData,) -> tuple[numpy.ndarray, numpy.ndarray]:
    """Return the end-effector position and orientation in world coordinates."""
    end_effector_index = mujoco.mj_name2id(robot_model,mujoco.mjtObj.mjOBJ_SITE,"attachment_site")

    if end_effector_index < 0:
        raise ValueError("The robot model has no attachment_site.")

    position_meters = robot_state.site_xpos[end_effector_index].copy()
    orientation_matrix = ( robot_state.site_xmat[end_effector_index].reshape(3, 3).copy())

    return position_meters, orientation_matrix

def solve_joint_positions(robot_model: mujoco.MjModel,robot_state: mujoco.MjData,target_position_meters: numpy.ndarray,target_orientation_matrix: numpy.ndarray,
) -> numpy.ndarray:
    """Find joint positions for the target end-effector pose."""
    position_tolerance_meters = 0.0001
    orientation_tolerance_radians = 0.001
    maximum_iterations = 100
    maximum_joint_change_radians = 0.05
    damping = 0.01

    if not numpy.isfinite(target_position_meters).all():
        raise ValueError("Target position must contain finite values.")

    if not numpy.isfinite(target_orientation_matrix).all():
        raise ValueError("Target orientation must contain finite values.")

    end_effector_index = mujoco.mj_name2id(
        robot_model,
        mujoco.mjtObj.mjOBJ_SITE,
        "attachment_site",
    )

    if end_effector_index < 0:
        raise ValueError("The robot model has no attachment_site.")

    calculation_state = mujoco.MjData(robot_model)
    calculation_state.qpos[:] = robot_state.qpos

    lower_joint_limits = numpy.maximum(
        robot_model.jnt_range[:, 0],
        robot_model.actuator_ctrlrange[:, 0],
    )
    upper_joint_limits = numpy.minimum(
        robot_model.jnt_range[:, 1],
        robot_model.actuator_ctrlrange[:, 1],
    )
    target_orientation_quaternion = numpy.empty(4)
    current_orientation_quaternion = numpy.empty(4)
    local_orientation_error = numpy.empty(3)

    mujoco.mju_mat2Quat(
        target_orientation_quaternion,
        target_orientation_matrix.reshape(9),
    )

    position_jacobian = numpy.zeros((3, robot_model.nv))
    orientation_jacobian = numpy.zeros((3, robot_model.nv))

    for iteration in range(maximum_iterations + 1):
        mujoco.mj_forward(robot_model, calculation_state)

        current_position_meters, current_orientation_matrix = (
            get_end_effector_pose(robot_model, calculation_state)
        )
        position_error_meters = (
            target_position_meters - current_position_meters
        )

        mujoco.mju_mat2Quat(
            current_orientation_quaternion,
            current_orientation_matrix.reshape(9),
        )
        mujoco.mju_subQuat(
            local_orientation_error,
            target_orientation_quaternion,
            current_orientation_quaternion,
        )
        orientation_error_radians = (
            current_orientation_matrix @ local_orientation_error
        )

        position_error_size = numpy.linalg.norm(position_error_meters)
        orientation_error_size = numpy.linalg.norm(
            orientation_error_radians
        )

        if (
            position_error_size <= position_tolerance_meters
            and orientation_error_size <= orientation_tolerance_radians
        ):
            return calculation_state.qpos.copy()

        if iteration == maximum_iterations:
            break

        mujoco.mj_jacSite(
            robot_model,
            calculation_state,
            position_jacobian,
            orientation_jacobian,
            end_effector_index,
        )

        combined_jacobian = numpy.vstack(
            (position_jacobian, orientation_jacobian)
        )
        combined_error = numpy.concatenate(
            (position_error_meters, orientation_error_radians)
        )

        regularized_matrix = (
            combined_jacobian @ combined_jacobian.T
            + damping**2 * numpy.eye(6)
        )
        joint_change_radians = (
            combined_jacobian.T
            @ numpy.linalg.solve(regularized_matrix, combined_error)
        )

        largest_joint_change = numpy.max(
            numpy.abs(joint_change_radians)
        )

        if largest_joint_change > maximum_joint_change_radians:
            joint_change_radians *= (
                maximum_joint_change_radians / largest_joint_change
            )

        calculation_state.qpos[:] = numpy.clip(
            calculation_state.qpos + joint_change_radians,
            lower_joint_limits,
            upper_joint_limits,
        )

    raise RuntimeError(
        "Joint position solve failed: "
        f"position error = {position_error_size:.6f} m; "
        f"orientation error = {orientation_error_size:.6f} rad."
    )

def step_simulation(robot_model: mujoco.MjModel,robot_state: mujoco.MjData,target_joint_positions: numpy.ndarray,) -> None:
    """Advance the simulation by one time step."""
    joint_target_speed_radians_per_second = 0.9
    maximum_target_change = (
        joint_target_speed_radians_per_second * robot_model.opt.timestep
    )

    joint_target_change = target_joint_positions - robot_state.ctrl
    largest_target_change = numpy.max(numpy.abs(joint_target_change))

    if largest_target_change > maximum_target_change:
        joint_target_change *= (
            maximum_target_change / largest_target_change
        )

    robot_state.ctrl[:] += joint_target_change

    mujoco.mj_forward(robot_model, robot_state)
    robot_state.qfrc_applied[:] = robot_state.qfrc_bias
    mujoco.mj_step(robot_model, robot_state)


def run_simulation(robot_model: mujoco.MjModel,robot_state: mujoco.MjData,target_joint_positions: numpy.ndarray,) -> None:
    """Run the simulation until the viewer closes."""

    with mujoco.viewer.launch_passive(robot_model, robot_state) as viewer:
        while viewer.is_running():
            step_started_at = time.monotonic()
            step_simulation(robot_model,robot_state,target_joint_positions,)
            viewer.sync()

            elapsed_seconds = time.monotonic() - step_started_at
            remaining_seconds = robot_model.opt.timestep - elapsed_seconds

            if remaining_seconds > 0:
                time.sleep(remaining_seconds)

def main() -> int:
    """Load the robot and start the simulation."""
    robot_model, robot_state = load_robot()
    initial_position_meters, initial_orientation_matrix = (
        get_end_effector_pose(robot_model, robot_state)
    )

    target_position_meters = initial_position_meters + numpy.array(
        [0.08, 0.2, 0.0]
    )

    target_joint_positions = solve_joint_positions(
        robot_model,
        robot_state,
        target_position_meters,
        initial_orientation_matrix,
    )

    print("initial_position_m:", initial_position_meters)
    print("target_position_m:", target_position_meters)

    run_simulation(
        robot_model,
        robot_state,
        target_joint_positions,
    )    
    mujoco.mj_forward(robot_model, robot_state)
    actual_position_meters, actual_orientation_matrix = (
        get_end_effector_pose(robot_model, robot_state)
    )

    position_error_meters = numpy.linalg.norm(
        target_position_meters - actual_position_meters
    )

    relative_orientation = (
        initial_orientation_matrix @ actual_orientation_matrix.T
    )
    orientation_error_radians = numpy.arccos(
        numpy.clip(
            (numpy.trace(relative_orientation) - 1.0) / 2.0,
            -1.0,
            1.0,
        )
    )

    print("actual_position_m:", actual_position_meters)
    print("position_error_m:", position_error_meters)
    print("orientation_error_rad:", orientation_error_radians)
    print(
        "joint_target_error_rad:",
        numpy.max(numpy.abs(target_joint_positions - robot_state.ctrl)),
    )    
    
    return 0


if __name__ == "__main__":
    raise SystemExit(main())