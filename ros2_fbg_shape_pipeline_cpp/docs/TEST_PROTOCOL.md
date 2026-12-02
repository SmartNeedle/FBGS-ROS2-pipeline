# Test Protocol

Use [the canonical protocol](../../docs/SLICER_ROS2_OPENIGTLINK_PROTOCOL.md) for
build, simulation, hardware, source switching, and Slicer setup.

On Ubuntu 24.04, build the Jazzy stack and stop any running test or demo stack.
Run the tests from the repository root. For a custom Jazzy underlay, set
`FBG_ROS_SETUP` to its setup file before running this block.

```bash
cache="$HOME/.cache/fbg_colcon/$(basename "$PWD")_jazzy"
source "${FBG_ROS_SETUP:-/opt/ros/jazzy/setup.bash}"
source "$cache/install/local_setup.bash"
export ROS_DOMAIN_ID=99
export FBG_OPENIGTL_DIR="$cache/OpenIGTLink-build"
python3 -m unittest discover -s tests -v
```

After building and sourcing the full stack, run the registered C++ tests:

```bash
colcon test --base-paths ros2_fbg_shape_pipeline_cpp \
  --build-base "$cache/build" --install-base "$cache/install" --merge-install \
  --packages-select fbg_shape_pipeline_cpp --return-code-on-test-failure
colcon test-result --test-result-base "$cache/build" --verbose
```

The C++ tests cover TCP framing, legacy SE(3) geometry, and spatial centerline
parity with a frozen Python reference. The Python tests check calibration,
simulator packets, and end-to-end ROS and OpenIGTLink streaming. The integration
test checks the 106-point default, 100 Hz target with tolerance, live source
switch, and behavior on invalid or stale input. A separate test checks the
19-point legacy output and its 106-point comparison topic. The ROS-specific
tests need a sourced Linux workspace. GitHub Actions runs them on Jazzy.

On the target machine record source, curvature, shape, and IGTL topic rates;
sequence increments; receipt-to-shape latency; CPU load; Slicer behavior;
disconnect recovery; stale-data pause; and repeated real/simulated switches.
Run for at least 60 seconds after warmup. Do not equate repeated 100 Hz adapter
output with 100 distinct sensor frames or 100 Slicer renders per second.

For a straight frame expect 106 spatial grid points (19 legacy segment
boundaries), first point zero, and final z about 196.391633 mm. For the default
simulator expect a bending shape with fixed
reconstructed arc length. Real validation additionally requires comparing
known physical bends against the calibration and coordinate conventions.
