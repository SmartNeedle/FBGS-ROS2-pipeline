# Ubuntu 24.04 and 3D Slicer Protocol

The ROS stack runs on Ubuntu 24.04 with ROS 2 Jazzy. Run shell commands from
the repository root.

## 1. Install and build

For a system install, configure the ROS package repository using the
[Jazzy Ubuntu guide](https://docs.ros.org/en/jazzy/Installation/Ubuntu-Install-Debs.html).
For an existing Jazzy underlay outside `/opt/ros`, set this variable in the
build terminal, using its actual setup file:

```bash
export FBG_ROS_SETUP="/absolute/path/to/jazzy/setup.bash"
```

Initialize the pinned submodules and install the dependencies. The script
installs the ROS packages when using the system install and Ubuntu libraries
only when `FBG_ROS_SETUP` is set. A custom underlay must supply ROS Base,
`rosidl_default_generators`, `tf2_ros`, and `ament_cmake_gtest`.

```bash
bash scripts/init_dependencies.sh
bash ros2_fbg_shape_pipeline_cpp/scripts/install_linux_dependencies.sh --skip-rosdep-init

cache="$HOME/.cache/fbg_colcon/$(basename "$PWD")_jazzy"
cmake -S "external dependencies/OpenIGTLink" -B "$cache/OpenIGTLink-build" \
  -DBUILD_SHARED_LIBS=ON -DBUILD_TESTING=OFF
cmake --build "$cache/OpenIGTLink-build" -j"$(nproc)"
bash scripts/build_cpp_ros2_stack.sh --openigtlink-dir "$cache/OpenIGTLink-build"
```

The four packages are `fbg_shape_msgs`, `fbg_shape_pipeline_cpp`,
`ros2_igtl_bridge`, and `ros2_smartneedle_adapter`. To update an existing
checkout, run `git pull --ff-only` and the dependency initialization script
again. A build in the same Jazzy cache can use `--no-clean`. Reuse the existing
OpenIGTLink build if it contains `OpenIGTLinkConfig.cmake` and the upstream
revision and toolchain have stayed the same.

For commands that call `ros2` directly, source the underlay and the overlay
in each terminal. Set `FBG_ROS_SETUP` again in new terminals if using a custom
underlay.

```bash
cache="$HOME/.cache/fbg_colcon/$(basename "$PWD")_jazzy"
source "${FBG_ROS_SETUP:-/opt/ros/jazzy/setup.bash}"
source "$cache/install/local_setup.bash"
export LD_LIBRARY_PATH="$cache/OpenIGTLink-build/bin:$cache/OpenIGTLink-build/lib${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}"
```

For automated validation see the
[test protocol](../ros2_fbg_shape_pipeline_cpp/docs/TEST_PROTOCOL.md).

## 2. Run simulated input

Terminal 1:

```bash
python3 ros2_fbg_shape_pipeline_cpp/tools/mock_fbg_stream_server.py \
  --host 127.0.0.1 --port 50012 --rate-hz 100
```

Terminal 2:

```bash
cache="$HOME/.cache/fbg_colcon/$(basename "$PWD")_jazzy"
bash scripts/launch_interrogator_to_slicer_stack.sh \
  --install-setup "$cache/install/setup.bash" --tcp-host 127.0.0.1 --tcp-port 50012
```

The receiver connects to the simulator. The OpenIGTLink server waits for the
Slicer client on port 18944. For a nonstandard OpenIGTLink build directory,
set `FBG_OPENIGTL_DIR` before launching. To process the full raw ROS frame
instead of the compact frame, add `--full-frame-input`.

The simulator derives the sensor count from `needle_config.txt`. If selecting
another probe, pass `--needle-config PATH` to the simulator and set
`FBG_NEEDLE_CONFIG_FILE` to the same file for the pipeline. The default frozen
spatial profile requires the supplied Prostate geometry and channels 3 through 20.
Other probe geometries can use `--reconstruction-mode legacy`.

The 20-value synthetic TCP packet matches the array dimensions and size
(15,767 bytes) of an observed ShapeCore packet. Spectra, temperature, and packet
shape values are synthetic. Reconstruction uses the curvature and angle fields.

## 3. Configure Slicer

1. Install 3D Slicer, SlicerOpenIGTLink (provides OpenIGTLinkIF), and CurveMaker.
2. In **Application Settings**, open **Modules** and add the
   absolute path ending in `external dependencies/SmartNeedleIGTL-3DSlicer/SmartNeedle`,
   under **Additional module paths**, then restart Slicer.
3. Open **SmartNeedle** and select or create its connector.
4. Open **OpenIGTLinkIF** and configure that connector as a **Client** at
   `127.0.0.1:18944` for Slicer running on the ROS host. Use the ROS host's IP
   for a remote Slicer client.
5. Start the connector and start the SmartNeedle display. Confirm the connector
   is **ON**, the needle moves, and the point count is **106**.

## 4. Check the live streams

In a third terminal, source the ROS environment from section 1. Count the points:

```bash
ros2 topic echo /needle/state/current_shape --once --full-length --timeout 10 \
  | grep -Ec '^[[:space:]]*-[[:space:]]+position:'
```

Expect `106` in spatial mode or `19` in legacy mode. Run the rate checks one
at a time. Observe each for about 10 seconds and press **Ctrl+C** to stop it.

```bash
ros2 topic hz /needle/fbg_frame --window 500
ros2 topic hz /needle/state/current_shape --window 500
ros2 topic hz /IGTL_POINT_OUT --window 500
```

The simulated input, reconstruction, and adapter target 100 Hz. The measured
rates depend on scheduling, transport, display load, and the monitoring
subscriber. An adapter output can repeat the latest valid shape. It stops
publishing after 0.5 seconds without a valid new shape; Slicer may retain its
last geometry. Restarting the simulator resumes streaming.

Run `python3 ros2_fbg_shape_pipeline_cpp/tools/latency_probe.py` to measure
latency from ROS receipt through shape delivery to the probe. This measurement
excludes interrogator acquisition, OpenIGTLink delivery, and Slicer rendering.

## 5. Use the interrogator

Start the ShapeCore TCP sender. For a direct Ethernet link, configure both
machines on the same subnet. Use the actual address from Windows `ipconfig`.
On Linux, check the route and port. The address below is an example from a
direct link. Change it for your setup.

```bash
interrogator_ip=10.100.51.10
ip route get "$interrogator_ip"
nc -vz -w 3 "$interrogator_ip" 50012
```

If a firewall rule is needed, scope inbound TCP port 50012 on the Windows
host to the Linux wired address. If the port is reachable and the pipeline is
running, switch only the receiver source:

```bash
ros2 param set /tcp_receiver_node tcp_host "$interrogator_ip"
# Run later to return to simulation.
ros2 param set /tcp_receiver_node tcp_host 127.0.0.1
```

Keep both sources on the same port for a one-parameter switch. The receiver
reconnects while the other nodes and Slicer stay running. A brief gap or change
in geometry can occur. Set `tcp_port` as well if the sources use different ports.

## Troubleshooting

- **ROS CLI fails to import rclpy.** Check that the Jazzy underlay was sourced.
  On Ubuntu 24.04, `liblttng-ust1t64` supplies `liblttng-ust.so.1` and
  `libspdlog1.12` supplies `libspdlog.so.1.12`. The dependency script installs
  both. Use `ldd` on the extension named in the traceback to check for other
  unresolved libraries.
- **The bridge cannot load libOpenIGTLink.** Confirm the library was built for
  the current machine. Use the library path in section 1 or set
  `FBG_OPENIGTL_DIR` for the launcher.
- **Slicer stays in WAIT.** Verify the bridge is running, the client host and
  port match the bridge, and any firewall permits the connection.
- **No reconstructed shape.** Check the receiver logs, the sensor array
  lengths, and the interrogator error flag. The spatial profile also checks
  sensor geometry and channel selection at startup.
- **Slicer shows 19 poses.** Check the launch mode and the bridge input topic.
  The default bridge subscribes to the primary shape. It can also be pointed
  at the [optional comparison topic](SPATIAL_SHAPE_COMPARISON.md).
