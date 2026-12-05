"""Read the UR driver joint state through a ROS 1 TCPROS subscription."""

import http.client
import math
import os
import socket
import struct
import threading
import time
from dataclasses import dataclass
from xmlrpc.client import Error, ServerProxy, Transport

TOPIC = "/joint_states"
DRIVER = "/ur_hardware_interface"
CALLER = "/isaac_joint_mirror"
TYPE = "sensor_msgs/JointState"
MD5 = "3066dcd76a6cfaef579bd0f34173e9fd"
MAX_PACKET = 1024 * 1024


class BoundedTransport(Transport):
    def make_connection(self, host):
        return http.client.HTTPConnection(host, timeout=2)


def ros_query(uri, method, *arguments):
    with ServerProxy(uri, transport=BoundedTransport()) as server:
        code, message, result = getattr(server, method)(CALLER, *arguments)
    if code != 1:
        raise RuntimeError(message)
    return result


def read_packet(reader):
    header = reader.read(4)
    if len(header) != 4:
        raise EOFError("Publisher disconnected")
    length, = struct.unpack("<I", header)
    if length > MAX_PACKET:
        raise ValueError("Invalid TCPROS packet length")
    data = reader.read(length)
    if len(data) != length:
        raise EOFError("Incomplete TCPROS packet")
    return data


def decode_joint_state(data, joint_names):
    """Read a JointState header and map its positions to the Isaac joint order."""
    _, seconds, nanoseconds, frame_length = struct.unpack_from("<4I", data)
    offset = 16 + frame_length

    def read_count():
        nonlocal offset
        count, = struct.unpack_from("<I", data, offset)
        offset += 4
        return count

    names = []
    for _ in range(read_count()):
        length = read_count()
        names.append(data[offset:offset + length].decode())
        offset += length
    count = read_count()
    if count != len(names) or len(set(names)) != count:
        raise ValueError("Invalid joint names or position count")
    positions = struct.unpack_from(f"<{count}d", data, offset)
    offset += 8 * count
    for _ in range(2):  # Velocity and effort arrays.
        length = read_count()
        offset += 8 * length
    if offset != len(data) or nanoseconds >= 1_000_000_000:
        raise ValueError("Invalid joint state layout")
    by_name = dict(zip(names, positions))
    ordered = tuple(by_name[name] for name in joint_names)
    if not all(map(math.isfinite, ordered)):
        raise ValueError("Invalid joint position")
    return seconds * 1_000_000_000 + nanoseconds, ordered


@dataclass(frozen=True)
class JointSample:
    received_at_ns: int
    source_stamp_ns: int
    angles: tuple


class RobotStateReceiver:
    def __init__(self, joint_names):
        self.joint_names = joint_names
        self.master = os.environ.get("ROS_MASTER_URI", "http://10.66.171.191:11311")
        self.latest = None
        self.stop_event = threading.Event()
        self.worker = threading.Thread(target=self._run, name="joint-state-reader")
        self.worker.start()

    def _run(self):
        previous_error = None
        while not self.stop_event.is_set():
            try:
                publishers = dict(ros_query(self.master, "getSystemState")[0])
                if DRIVER not in publishers.get(TOPIC, []):
                    raise RuntimeError(f"{DRIVER} does not publish {TOPIC}")
                uri = ros_query(self.master, "lookupNode", DRIVER)
                protocol, host, port = ros_query(uri, "requestTopic", TOPIC, [["TCPROS"]])
                if protocol != "TCPROS":
                    raise ValueError("Expected TCPROS")
                with socket.create_connection((host, port), timeout=2) as connection:
                    fields = [f"callerid={CALLER}", f"topic={TOPIC}", f"type={TYPE}",
                              f"md5sum={MD5}", "tcp_nodelay=1"]
                    header = b"".join(struct.pack("<I", len(f)) + f.encode() for f in fields)
                    connection.sendall(struct.pack("<I", len(header)) + header)
                    with connection.makefile("rb") as reader:
                        reply = read_packet(reader)
                        if (f"md5sum={MD5}".encode() not in reply
                                or f"type={TYPE}".encode() not in reply):
                            raise ValueError("Unexpected ROS publisher header")
                        while not self.stop_event.is_set():
                            data = read_packet(reader)
                            received = time.monotonic_ns()
                            try:
                                stamp, angles = decode_joint_state(data, self.joint_names)
                            except (KeyError, ValueError, struct.error):
                                continue
                            if self.latest is None or stamp > self.latest.source_stamp_ns:
                                self.latest = JointSample(received, stamp, angles)
                                previous_error = None
            except (OSError, EOFError, ValueError, RuntimeError,
                    http.client.HTTPException, Error) as error:
                if str(error) != previous_error and not self.stop_event.is_set():
                    print(f"Joint state connection: {error}", flush=True)
                previous_error = str(error)
                self.stop_event.wait(0.5)

    def close(self):
        self.stop_event.set()
        self.worker.join()
