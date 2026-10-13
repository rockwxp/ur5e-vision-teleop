"""Convert right-hand movement into end-effector position targets."""

import time
from queue import Empty, Full, Queue
from threading import Event,Thread
import cv2
import mujoco
import mujoco.viewer
import numpy
import pyrealsense2
from vision_teleop.camera import read_frame
from vision_teleop.hands import HandTracker
from vision_teleop.simulation import (PROJECT_ROOT, get_end_effector_pose,load_robot,solve_joint_positions,step_simulation)


def publish_latest_frame( latest_frames: Queue, frame_result: dict[str, object],) -> None:
    """Replace an unread result with the latest result."""
    try:
        latest_frames.put_nowait(frame_result)
    except Full:
        try:
            latest_frames.get_nowait()
        except Empty:
            pass

        latest_frames.put_nowait(frame_result)

def read_hand_frames(
    latest_frames: Queue,
    stop_requested: Event,
) -> None:
    """Read camera frames and publish the latest hand result."""
    pipeline = pyrealsense2.pipeline()
    camera_started = False
    hand_tracker = None

    try:
        model_path = PROJECT_ROOT / "models" / "hand_landmarker.task"
        hand_tracker = HandTracker(str(model_path))

        camera_configuration = pyrealsense2.config()
        camera_configuration.enable_stream(
            pyrealsense2.stream.color,
            640,
            480,
            pyrealsense2.format.rgb8,
            30,
        )
        camera_configuration.enable_stream(
            pyrealsense2.stream.depth,
            640,
            480,
            pyrealsense2.format.z16,
            30,
        )

        alignment = pyrealsense2.align(pyrealsense2.stream.color)
        camera_profile = pipeline.start(camera_configuration)
        camera_started = True
        depth_scale = (
            camera_profile.get_device()
            .first_depth_sensor()
            .get_depth_scale()
        )

        if not numpy.isfinite(depth_scale) or depth_scale <= 0:
            raise ValueError("Depth scale must be finite and positive.")

        while not stop_requested.is_set():
            frame = read_frame(pipeline, alignment, depth_scale)
            display_image = hand_tracker.process_frame(frame)

            publish_latest_frame(
                latest_frames,
                {
                    "received_at_ns": frame["received_at_ns"],
                    "hand_positions": hand_tracker.latest_hand_positions,
                    "display_image": display_image,
                },
            )

    except Exception as error:
        publish_latest_frame(latest_frames, {"error": str(error)})
    finally:
        try:
            if camera_started:
                pipeline.stop()
        finally:
            if hand_tracker is not None:
                hand_tracker.close()       

class RightHandPositionControl:
    """Track hand and robot starting positions."""

    def __init__(self) -> None:
        """Set movement limits and clear starting positions."""
        self.movement_scale = 5
        self.maximum_data_age_nanoseconds = 200_000_000
        self.maximum_displacement_meters = 0.3

        self.hand_start_position = None
        self.robot_start_position = None

    def reset(self) -> None:
        """Clear starting positions."""
        self.hand_start_position = None
        self.robot_start_position = None

    def update(
        self,
        hand_positions: list[dict[str, object]],
        received_at_nanoseconds: int,
        current_robot_position: numpy.ndarray,
    ) -> numpy.ndarray | None:
        """Return a position target or None when hand input is invalid."""
        data_age = time.monotonic_ns() - received_at_nanoseconds

        if data_age < 0 or data_age > self.maximum_data_age_nanoseconds:
            self.reset()
            return None

        right_hands = []

        for hand_position in hand_positions:
            if hand_position["hand_label"] == "Right":
                right_hands.append(hand_position)

        if len(right_hands) != 1:
            self.reset()
            return None

        right_hand = right_hands[0]

        if (
            right_hand["hand_shape"] != "OPEN"
            or right_hand["camera_position_meters"] is None
        ):
            self.reset()
            return None

        current_hand_position = numpy.asarray(
            right_hand["camera_position_meters"],
            dtype=float,
        )

        if (
            current_hand_position.shape != (3,)
            or not numpy.isfinite(current_hand_position).all()
        ):
            self.reset()
            return None

        if self.hand_start_position is None:
            self.hand_start_position = current_hand_position.copy()
            self.robot_start_position = current_robot_position.copy()

        hand_displacement = (
            current_hand_position - self.hand_start_position
        )

        robot_displacement = numpy.array(
            [
                hand_displacement[0],
                hand_displacement[2],
                -hand_displacement[1],
            ]
        ) * self.movement_scale

        if (
            numpy.linalg.norm(robot_displacement)
            > self.maximum_displacement_meters
        ):
            self.reset()
            return None

        return self.robot_start_position + robot_displacement

def draw_position_target(color_image: numpy.ndarray,target_position: numpy.ndarray | None,
) -> numpy.ndarray:
    """Draw the current position target on an image copy."""
    display_image = color_image.copy()

    if target_position is None:
        target_lines = ["Target unavailable"]
    else:
        target_lines = [
            f"Target X: {target_position[0]:.3f} m",
            f"Target Y: {target_position[1]:.3f} m",
            f"Target Z: {target_position[2]:.3f} m",
        ]

    text_y = display_image.shape[0] - 65

    for text in target_lines:
        cv2.putText(
            display_image,
            text,
            (10, text_y),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.5,
            (255, 255, 255),
            1,
        )
        text_y += 20

    return display_image


def run_teleoperation(robot_model: mujoco.MjModel,robot_state: mujoco.MjData,latest_frames: Queue,) -> None:
    """Run simulated XYZ control from the latest right-hand data."""
    position_control = RightHandPositionControl()
    target_joint_positions = robot_state.qpos.copy()
    target_position = None
    held_orientation = None
    latest_frame = None
    following_hand = False

    with mujoco.viewer.launch_passive(robot_model, robot_state) as viewer:
        while viewer.is_running():
            step_started_at = time.monotonic()
            new_frame_received = False

            try:
                latest_frame = latest_frames.get_nowait()
                new_frame_received = True
            except Empty:
                pass

            if latest_frame is not None and "error" in latest_frame:
                raise RuntimeError(latest_frame["error"])
            mujoco.mj_forward(robot_model, robot_state)

            if latest_frame is not None:
                data_age = (
                    time.monotonic_ns() - latest_frame["received_at_ns"]
                )
                data_is_fresh = (
                    0 <= data_age
                    <= position_control.maximum_data_age_nanoseconds
                )

                if not data_is_fresh:
                    target_position = None
                    position_control.reset()

                elif new_frame_received:
                    current_position, current_orientation = (
                        get_end_effector_pose(robot_model, robot_state)
                    )
                    starting_follow = (
                        position_control.hand_start_position is None
                    )

                    target_position = position_control.update(
                        latest_frame["hand_positions"],
                        latest_frame["received_at_ns"],
                        current_position,
                    )

                    if target_position is not None:
                        if starting_follow:
                            held_orientation = current_orientation.copy()

                        try:
                            solved_joint_positions = solve_joint_positions(
                                robot_model,
                                robot_state,
                                target_position,
                                held_orientation,
                            )
                        except RuntimeError:
                            target_position = None
                            position_control.reset()
                        else:
                            result_age = (
                                time.monotonic_ns()
                                - latest_frame["received_at_ns"]
                            )

                            if (
                                result_age
                                > position_control.maximum_data_age_nanoseconds
                            ):
                                target_position = None
                                position_control.reset()
                            else:
                                target_joint_positions = solved_joint_positions  
            if target_position is None:
                if following_hand:
                    target_joint_positions = robot_state.qpos.copy()
                    robot_state.ctrl[:] = target_joint_positions

                position_control.reset()
                held_orientation = None
                following_hand = False
            else:
                following_hand = True

            step_simulation(
                robot_model,
                robot_state,
                target_joint_positions,
            )
            viewer.sync()

            if latest_frame is not None:
                if new_frame_received or target_position is None:
                    display_image = draw_position_target(
                        latest_frame["display_image"],
                        target_position,
                    )
                    cv2.imshow(
                        "RealSense RGB",
                        cv2.cvtColor(display_image, cv2.COLOR_RGB2BGR),
                    )

            if cv2.waitKey(1) & 0xFF == ord("q"):
                break

            elapsed_seconds = time.monotonic() - step_started_at
            remaining_seconds = robot_model.opt.timestep - elapsed_seconds

            if remaining_seconds > 0:
                time.sleep(remaining_seconds)

def main() -> int:
    """Control the simulated robot with right-hand movement."""
    robot_model, robot_state = load_robot()
    latest_frames = Queue(maxsize=1)
    stop_requested = Event()
    camera_thread = Thread(
        target=read_hand_frames,
        args=(latest_frames, stop_requested),
    )

    try:
        camera_thread.start()
        run_teleoperation(robot_model, robot_state, latest_frames)
    finally:
        stop_requested.set()

        try:
            if camera_thread.ident is not None:
                camera_thread.join(timeout=10)

                if camera_thread.is_alive():
                    raise RuntimeError("The camera thread did not stop.")
        finally:
            cv2.destroyAllWindows()

    return 0


if __name__ == "__main__":
    raise SystemExit(main())