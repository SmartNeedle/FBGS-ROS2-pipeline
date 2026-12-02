# Reconstruction Modes

The default `spatial` mode publishes **106 poses** on
`/needle/state/current_shape`. The OpenIGTLink adapter uses that topic by
default. The `legacy` mode publishes **19 poses** there using the original
piecewise-constant curvature method for the supplied probe.

## Compare the outputs

With the simulator running and the Jazzy workspace sourced, select legacy
output and enable the additional dense stream:

```bash
ros2 launch ros2_smartneedle_adapter full_pipeline.launch.py \
  tcp_host:=127.0.0.1 tcp_port:=50012 reconstruction_mode:=legacy \
  enable_spatial_shape:=true
```

This publishes legacy poses on `/needle/state/current_shape` and dense poses
on `/needle/state/spatial_shape`. Both carry the ROS receipt timestamp of
their common FBG frame, so they can be paired in a recording. To display
the dense comparison while running legacy mode, add
`bridge_input_topic:=/needle/state/spatial_shape`. The corresponding shell
launcher flags are `--reconstruction-mode legacy`, `--spatial-shape`, and
`--bridge-input-topic /needle/state/spatial_shape`.

## Frozen Prostate profile

- The spatial profile requires channels 3 through 20, their calibrated
  positions, and a needle length of 196.391633064447 mm. Incompatible
  geometry fails at startup. A different probe can use legacy mode until
  a matching spatial model is available.
- `config/prostate_spatial_v5.txt` in the C++ package contains the 18 sensor
  positions from `Package_v5/model.json` and the `nodes_mm` and `weights`
  arrays from `Package_v5/matrices/Prostate.npz` (SHA-256
  `ccd1c0332087b7f57e6044917fdd6144c721675f73d1650a94e6a32082472ca2`).
  It stores a format tag, first channel, sensor positions, 106 grid
  positions, and 212 rows of 36 weights.
- The estimator packs the sine component before the cosine component. Fitted
  components return to the live ROS x/y order before midpoint SE(3)
  integration. Each estimate uses one frame and the live angle calibration.
  The experimental export phase and camera registration are outside this
  reconstruction.
- The C++ regression test compares the full reconstructed centerline with
  frozen Python output on the same synthetic, nonplanar curvature input.
  A physical bend reference is needed to assess accuracy for live data.
