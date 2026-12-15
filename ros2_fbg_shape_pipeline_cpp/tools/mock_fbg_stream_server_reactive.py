#!/usr/bin/env python3
"""Mock FBG TCP stream server whose needle bends with the robot's motion.

Like mock_fbg_stream_server.py, but instead of a repeating pattern, the curvature at each sensor
comes from a needle-in-tissue model (needle_tissue_model.py) driven by the robot's joints in
/joint_states:

- Insertion: the tissue starts at the skin entry, the point that Slicer sends to trajcontrol on
  /planning/skin_entry (transformed to the robot frame with TF, so with the registration), or
  --tissue-offset-mm past the needle guide if given. Until there is a skin entry the needle stays
  straight. In the tissue, the bevel tip cuts a curved track (--curvature-per-m, toward
  --bend-direction-deg) and the needle follows it, so the bend starts at the tip and more of the
  needle follows as it goes deeper.
- Horizontal and vertical moves: the needle is held by the robot at the hub and at the guide, and
  by the tissue around its track. A lateral move bends it between the guide and the tissue and
  tilts it in the tissue, so the tip moves the opposite way, and the next insertion goes in the
  tilted direction.

The needle's curvatures are turned into the interrogator's per-sensor curvature [1/mm] and angle
[rad] with the needle calibration (orientation sign and offset), so the pipeline reconstructs the
modelled shape. Each sensor reports the mean curvature over the part of the needle that the legacy
reconstruction assigns to it (from the midpoint to the previous sensor to the midpoint to the next).

Needs ROS 2 (rclpy) sourced in the terminal:
    source /opt/ros/jazzy/setup.bash
    python3 mock_fbg_stream_server_reactive.py
"""
import argparse
import math
from pathlib import Path
import runpy
import socket
import struct
import threading
import time

from mock_fbg_stream_server import PEAKS_PER_CORE, SHAPE_ROWS, SPECTRA_CORES, SPECTRUM_SAMPLES, pack_field
from needle_tissue_model import NeedleTissueModel


class RobotListener:
    """Latest robot position (x, insertion, z) [mm] from /joint_states, and the skin entry's insertion
    position y [mm] in the robot frame, received on a background thread."""

    def __init__(self, joint_states_topic, joint_names, skin_entry_topic, base_frame):
        import rclpy
        from rclpy.executors import SingleThreadedExecutor
        from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
        from rclpy.signals import SignalHandlerOptions
        from geometry_msgs.msg import PointStamped
        from sensor_msgs.msg import JointState
        from tf2_ros import Buffer, TransformListener

        self.joint_names = joint_names  # horizontal, insertion, vertical
        self.base_frame = base_frame
        self.position_mm = (0.0, 0.0, 0.0)
        self.received = False
        self.skin_entry_y_mm = None
        self.pending_skin_entry = None  # waiting for its transform
        # Without rclpy's signal handlers, Ctrl+C and kill stop the whole server, not only the ROS listener
        rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
        self.node = rclpy.create_node("mock_fbg_stream_server_reactive")
        self.node.create_subscription(JointState, joint_states_topic, self.on_joint_states, 10)
        # Transient local: also the skin entry sent before this server started (Slicer keeps the last one)
        skin_entry_qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                                    durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.node.create_subscription(PointStamped, skin_entry_topic, self.on_skin_entry, skin_entry_qos)
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self.node)
        self.node.create_timer(0.5, self.transform_skin_entry)
        self.executor = SingleThreadedExecutor()
        self.executor.add_node(self.node)
        threading.Thread(target=self.executor.spin, daemon=True).start()

    def on_joint_states(self, message):
        positions = dict(zip(message.name, message.position))
        if all(name in positions for name in self.joint_names):
            # Joint states are in meters; the robot's joints are its x, y, z
            self.position_mm = tuple(1000.0 * positions[name] for name in self.joint_names)
            self.received = True

    def on_skin_entry(self, message):
        self.pending_skin_entry = message
        self.transform_skin_entry()

    def transform_skin_entry(self):
        # The skin entry in the robot frame: its insertion axis position y is the tissue surface
        message = self.pending_skin_entry
        if message is None:
            return
        try:
            transform = self.tf_buffer.lookup_transform(self.base_frame, message.header.frame_id, rclpy_time_zero())
        except Exception as error:
            self.node.get_logger().warn(f"Skin entry: no transform from {message.header.frame_id} to {self.base_frame} yet ({error})",
                                        throttle_duration_sec=5.0)
            return
        t, q = transform.transform.translation, transform.transform.rotation
        p = message.point
        # y of R(q) p + t, with R(q) the rotation of the unit quaternion q
        y = (2.0 * (q.x * q.y + q.w * q.z) * p.x + (1.0 - 2.0 * (q.x * q.x + q.z * q.z)) * p.y
             + 2.0 * (q.y * q.z - q.w * q.x) * p.z + t.y)
        self.skin_entry_y_mm = 1000.0 * y
        self.pending_skin_entry = None


def rclpy_time_zero():
    from rclpy.time import Time
    return Time()


def segment_boundaries(calibration):
    """Arc lengths [mm] of the needle parts that the legacy reconstruction assigns to each sensor."""
    sensors = calibration["sensor_arc_lengths_mm"]
    middles = [0.5 * (a + b) for a, b in zip(sensors[:-1], sensors[1:])]
    return [0.0] + middles + [calibration["needle_length_mm"]]


def sensor_curvatures(model, boundaries):
    """Curvature vector (kappa_x, kappa_y) [1/mm] at each sensor, in the needle frame.

    The needle frame on the robot (needle_joint in smart_template.xacro) has x = robot -x and
    y = robot +z, and bending toward a direction d moves the tip along d. Integrating
    kappa = (kx, ky, 0) moves the tip along (ky, -kx) (see shape_reconstruction.cpp), so a robot-frame
    curvature (cx, cz) is kappa = (-cz, -cx).
    """
    return [(-cz, -cx) for cx, cz in model.segment_curvatures(boundaries)]


def raw_curvature_and_angle(calibration, kappa, active_areas):
    """Interrogator curvature [1/mm] and angle [rad] per active area, which the pipeline turns back
    into kappa: aligned angle = sign * angle + offset, kappa = curvature * (cos, sin)(aligned angle)."""
    count = len(calibration["sensor_arc_lengths_mm"])
    signs = calibration.get("orientation_sign", [1.0] * count)
    offsets = calibration.get("orientation_offset_rad", [0.0] * count)
    start = int(calibration["first_fbg_index"]) - 1
    curvature = [0.0] * active_areas
    angle = [0.0] * active_areas
    for i, (kx, ky) in enumerate(kappa):
        aligned = math.atan2(ky, kx)
        curvature[start + i] = math.hypot(kx, ky)
        angle[start + i] = math.remainder(signs[i] * (aligned - offsets[i]), 2.0 * math.pi)  # sign is +-1
    return curvature, angle


def make_packet(sample_index, curvature, angle):
    # Same packet layout as mock_fbg_stream_server.py, with the given curvature and angle
    timestamp = time.time()
    fiber_index = 0
    temperature = [22.0] * len(curvature)

    # The interrogator's own shape (field 5). The pipeline reconstructs the shape from the
    # curvature and angle, so this is only a straight placeholder of the right size.
    shape_points = []
    for step in range(SHAPE_ROWS):
        shape_points.extend([0.0, 0.0, step * 0.001])

    payload = struct.pack("<B", fiber_index)
    payload += pack_field(0, struct.pack("<H", 0))
    payload += pack_field(1, struct.pack("<Q", sample_index))
    payload += pack_field(2, struct.pack("<d", timestamp))
    payload += pack_field(4, struct.pack("<I", len(angle)) + struct.pack(f"<{len(angle)}f", *angle))
    payload += pack_field(3, struct.pack("<I", len(curvature)) + struct.pack(f"<{len(curvature)}f", *curvature))
    payload += pack_field(5, struct.pack("<II", SHAPE_ROWS, 3) + struct.pack(f"<{len(shape_points)}f", *shape_points))
    payload += pack_field(6, struct.pack("<I", len(temperature)) + struct.pack(f"<{len(temperature)}f", *temperature))

    spectra_payload = b""
    for channel in range(SPECTRA_CORES):
        spectrum_wl = [1550000 + channel * 10 + j for j in range(SPECTRUM_SAMPLES)]
        spectrum_power = [1000 + j for j in range(SPECTRUM_SAMPLES)]
        peaks_wl = [1550000 + channel * 10 + j * 20 for j in range(PEAKS_PER_CORE)]
        peaks_power = [2000 + j for j in range(PEAKS_PER_CORE)]

        core_payload = struct.pack("<B", channel)
        core_payload += pack_field(0, struct.pack("<d", timestamp))
        core_payload += pack_field(1, struct.pack("<Q", sample_index))
        core_payload += pack_field(2, struct.pack("<H", 0))
        core_payload += pack_field(3, struct.pack("<I", len(spectrum_wl)) + struct.pack(f"<{len(spectrum_wl)}I", *spectrum_wl))
        core_payload += pack_field(4, struct.pack("<I", len(spectrum_power)) + struct.pack(f"<{len(spectrum_power)}H", *spectrum_power))
        core_payload += pack_field(5, struct.pack("<I", len(peaks_wl)) + struct.pack(f"<{len(peaks_wl)}I", *peaks_wl))
        core_payload += pack_field(6, struct.pack("<I", len(peaks_power)) + struct.pack(f"<{len(peaks_power)}H", *peaks_power))
        core_payload += pack_field(7, struct.pack("<I", 2500 + channel))
        spectra_payload += struct.pack("<I", len(core_payload)) + core_payload

    payload += pack_field(7, spectra_payload)
    return struct.pack("<I", len(payload)) + payload


def main():
    parser = argparse.ArgumentParser(description="Mock FBG TCP stream server whose needle bends with the robot's insertion.")
    parser.add_argument("--host", default="127.0.0.1")
    parser.add_argument("--port", type=int, default=50012)
    parser.add_argument("--rate-hz", type=float, default=100.0)
    parser.add_argument("--active-areas", type=int, default=None)
    config_dir = Path(__file__).resolve().parents[1] / "fbg_shape_pipeline_cpp" / "config"
    parser.add_argument("--needle-config", type=Path, default=config_dir / "needle_config.txt")
    parser.add_argument("--joint-states-topic", default="/joint_states")
    parser.add_argument("--horizontal-joint", default="horizontal_joint")
    parser.add_argument("--insertion-joint", default="insertion_joint")
    parser.add_argument("--vertical-joint", default="vertical_joint")
    parser.add_argument("--skin-entry-topic", default="/planning/skin_entry",
                        help="geometry_msgs/PointStamped skin entry (from Slicer), the tissue surface")
    parser.add_argument("--base-frame", default="base_link", help="Robot frame of the joint positions")
    parser.add_argument("--curvature-per-m", type=float, default=1.0,
                        help="How strongly the needle bends: curvature of the track that the bevel tip cuts in the "
                             "tissue [1/m]. The tip deflection grows with it and with the square of the depth "
                             "(default 1.0: about 1.4 mm at 60 mm in the tissue; 0 = no bending)")
    parser.add_argument("--bend-direction-deg", type=float, default=90.0,
                        help="Direction the tip deflects, in the needle frame's x-y plane: 0 = needle +x (robot -x), "
                             "90 = needle +y (robot +z)")
    parser.add_argument("--tissue-offset-mm", type=float, default=None,
                        help="Distance from the needle guide to the tissue surface [mm], instead of the skin entry")
    parser.add_argument("--needle-ei", type=float, default=2.0e4,
                        help="Bending stiffness of the needle [N mm^2] (an 18 G steel needle: about 2.5e4)")
    parser.add_argument("--tissue-stiffness-kpa", type=float, default=100.0,
                        help="Force on the needle per length per mm out of its track [kPa]")
    parser.add_argument("--steering-gain", type=float, default=1.0,
                        help="How much a tilt of the tip from a lateral move turns the track it cuts (0..1)")
    args = parser.parse_args()
    if not math.isfinite(args.rate_hz) or args.rate_hz <= 0 or not 1 <= args.port <= 65535:
        parser.error("rate-hz must be positive and finite; port must be 1..65535")
    calibration = runpy.run_path(str(config_dir / "needle_calibration.py"))["load_needle_config"](args.needle_config)
    required = int(calibration["first_fbg_index"]) - 1 + len(calibration["sensor_arc_lengths_mm"])
    if args.active_areas is None:
        args.active_areas = required
    if args.active_areas < required:
        parser.error(f"Selected calibration requires at least {required} values")

    listener = RobotListener(args.joint_states_topic, (args.horizontal_joint, args.insertion_joint, args.vertical_joint),
                             args.skin_entry_topic, args.base_frame)
    tissue_y = args.tissue_offset_mm  # None: from the skin entry, once there is one
    model = NeedleTissueModel(
        calibration["needle_length_mm"], needle_ei_nmm2=args.needle_ei, tissue_stiffness_kpa=args.tissue_stiffness_kpa,
        bevel_curvature_per_mm=args.curvature_per_m / 1000.0, bevel_direction_rad=math.radians(args.bend_direction_deg),
        steering_gain=args.steering_gain, tissue_y_mm=tissue_y)
    boundaries = segment_boundaries(calibration)
    curvature, angle = raw_curvature_and_angle(calibration, sensor_curvatures(model, boundaries), args.active_areas)
    period = 1.0 / args.rate_hz

    with socket.socket(socket.AF_INET, socket.SOCK_STREAM) as server:
        server.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        server.bind((args.host, args.port))
        server.listen(1)
        print(f"Reactive mock stream listening on {args.host}:{args.port} at {args.rate_hz:.1f} Hz; "
              f"robot position from {args.joint_states_topic}")

        while True:
            client, address = server.accept()
            print(f"Client connected from {address}")
            with client:
                client.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
                sample_index = 0
                deadline = time.monotonic()
                lastReport = 0.0
                try:
                    while True:
                        x, insertion, z = listener.position_mm
                        insertion = min(insertion, calibration["needle_length_mm"])
                        if args.tissue_offset_mm is None and listener.skin_entry_y_mm is not None and listener.skin_entry_y_mm != tissue_y:
                            tissue_y = listener.skin_entry_y_mm
                            model.set_tissue_surface(tissue_y)
                            print(f"Skin entry at insertion {tissue_y:.1f} mm: the tissue starts there")
                            kappa = sensor_curvatures(model, boundaries)
                            curvature, angle = raw_curvature_and_angle(calibration, kappa, args.active_areas)
                        if model.update(x, insertion, z):
                            kappa = sensor_curvatures(model, boundaries)
                            curvature, angle = raw_curvature_and_angle(calibration, kappa, args.active_areas)
                        client.sendall(make_packet(sample_index, curvature, angle))
                        sample_index += 1

                        if time.monotonic() - lastReport > 2.0:
                            lastReport = time.monotonic()
                            if listener.received:
                                tip = model.tip()
                                in_tissue = "no skin entry yet: straight" if tissue_y is None else f"{max(insertion - tissue_y, 0.0):.1f} mm in tissue"
                                print(f"Robot ({x:.1f}, {insertion:.1f}, {z:.1f}) mm, {in_tissue}, "
                                      f"tip ({tip[0]:.2f}, {tip[1]:.1f}, {tip[2]:.2f}) mm")
                            else:
                                print(f"No robot joints in {args.joint_states_topic} yet: straight needle")

                        deadline += period
                        now = time.monotonic()
                        if deadline < now - period:
                            deadline = now
                        time.sleep(max(0.0, deadline - now))
                except (ConnectionResetError, BrokenPipeError):
                    print("Client disconnected")


if __name__ == "__main__":
    try:
        main()
    except KeyboardInterrupt:
        pass
