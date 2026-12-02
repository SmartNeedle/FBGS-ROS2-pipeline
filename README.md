# FBGS ROS 2 Shape Pipeline

Reconstructs the shape of a fiber Bragg grating (FBG) needle and streams it
to 3D Slicer over OpenIGTLink. The TCP receiver accepts either a ShapeCore
interrogator stream or the included simulator. Both use the same processing
and display pipeline.

## Requirements

- Ubuntu 24.04 (Noble) and ROS 2 Jazzy.
- [3D Slicer](https://www.slicer.org/) with SlicerOpenIGTLink and CurveMaker
  for visualization. The ROS pipeline and automated tests can run without Slicer.
- Git access to the [pinned upstream dependencies](docs/EXTERNAL_DEPENDENCIES.md).

For a system ROS installation, configure the ROS apt repository using the
[ROS 2 Jazzy installation guide](https://docs.ros.org/en/jazzy/Installation/Ubuntu-Install-Debs.html).
The dependency script installs the ROS Base packages. To use an existing Jazzy
installation outside `/opt/ros/jazzy`, first export `FBG_ROS_SETUP` with the
absolute path to its `setup.bash`.

## Build

```bash
git clone https://github.com/SmartNeedle/FBGS-ROS2-pipeline.git
cd FBGS-ROS2-pipeline
bash scripts/init_dependencies.sh
bash ros2_fbg_shape_pipeline_cpp/scripts/install_linux_dependencies.sh --skip-rosdep-init

cache="$HOME/.cache/fbg_colcon/$(basename "$PWD")_jazzy"
cmake -S "external dependencies/OpenIGTLink" -B "$cache/OpenIGTLink-build" \
  -DBUILD_SHARED_LIBS=ON -DBUILD_TESTING=OFF
cmake --build "$cache/OpenIGTLink-build" -j"$(nproc)"
bash scripts/build_cpp_ros2_stack.sh --openigtlink-dir "$cache/OpenIGTLink-build"
```

Use the dependency initialization script for the three direct submodules.
Recursive initialization also visits unused gitlinks that have no URL mapping.

## Run the simulator and display

In a terminal at the repository root:

```bash
python3 ros2_fbg_shape_pipeline_cpp/tools/mock_fbg_stream_server.py \
  --host 127.0.0.1 --port 50012 --rate-hz 100
```

In a second terminal, also at the repository root:

```bash
cache="$HOME/.cache/fbg_colcon/$(basename "$PWD")_jazzy"
bash scripts/launch_interrogator_to_slicer_stack.sh \
  --install-setup "$cache/install/setup.bash" --tcp-host 127.0.0.1 --tcp-port 50012
```

In 3D Slicer, open **Application Settings**, select **Modules**, and add the
absolute path to `external dependencies/SmartNeedleIGTL-3DSlicer/SmartNeedle`
under **Additional module paths**. Restart Slicer. In SmartNeedle, select or
create a connector. Configure it in
**OpenIGTLinkIF** as a client at `127.0.0.1:18944`. Start the connector and the
SmartNeedle display. The simulated needle should move and show **106 points**.

See the [Linux and Slicer protocol](docs/SLICER_ROS2_OPENIGTLINK_PROTOCOL.md)
for hardware input, live source switching, verification commands, and
troubleshooting.

## Data flow

```text
ShapeCore or simulator (TCP :50012)
  -> tcp_receiver_node
       |-> /needle/fbg_frame                 complete FbgFrame
       \-> /needle/fbg_sensor_frame          compact FbgFrame
            -> curvature_processor_node
                 |-> /needle/state/curvatures     calibrated CurvatureFrame
                 \-> /needle/state/current_shape  PoseArray, 106 poses by default
                      -> SmartNeedle adapter (100 Hz target)
                           -> /IGTL_POINT_OUT and /IGTL_STRING_OUT
                                -> OpenIGTLink bridge (TCP :18944)
                                     -> Slicer OpenIGTLinkIF -> SmartNeedle
```

The default spatial reconstruction uses the frozen Prostate calibration
geometry and a fixed map from 18 FBG observations to the dense curvature grid.
It integrates the grid from the needle base to the calibrated tip using
midpoint SE(3) steps of at most 2 mm. The supplied probe configuration selects
channels 3 through 20 and sets the length to 196.391633 mm. Curvature is in
1/mm, angles in radians, and positions in millimeters in the needle-base
frame. Consumers using ROS SI position units must convert the positions to
meters.

To select the previous 19-pose method, pass `--reconstruction-mode legacy`
to the shell launcher, or `reconstruction_mode:=legacy` to the ROS launch
file. See [reconstruction modes](docs/SPATIAL_SHAPE_COMPARISON.md) for
side-by-side comparison and profile provenance.

## Tests

Run the [Jazzy test protocol](ros2_fbg_shape_pipeline_cpp/docs/TEST_PROTOCOL.md)
after building. The tests cover packet parsing, calibration, reconstruction
against numerical references, and synthetic TCP-to-OpenIGTLink operation.
[Architecture](ros2_fbg_shape_pipeline_cpp/docs/ARCHITECTURE.md) and
[workspace layout](docs/WORKSPACE_MAP.md) describe the package boundaries.
