#pragma once

#include <array>
#include <cstddef>
#include <string>
#include <vector>

#include "geometry_msgs/msg/pose_array.hpp"

#include "fbg_shape_pipeline_cpp/frame_types.hpp"

namespace fbg_shape_pipeline_cpp
{

// Reconstruct the centerline using piecewise-constant curvature and an exact
// SE(3) exponential for each interval.
geometry_msgs::msg::PoseArray reconstruct_shape(
  const CurvatureFrameData & frame,
  double needle_length_mm,
  const std::string & frame_id);

geometry_msgs::msg::PoseArray reconstruct_shape(
  const std::vector<double> & arc_lengths,
  const std::vector<double> & kappa_x,
  const std::vector<double> & kappa_y,
  const std::vector<double> & kappa_z,
  double needle_length_mm,
  const std::string & frame_id);

class FrozenSpatialReconstructor
{
public:
  using SensorValues = std::array<double, 18>;

  explicit FrozenSpatialReconstructor(const std::string & model_file);

  bool matches_geometry(
    std::size_t first_fbg_index, const std::vector<double> & sensor_positions_mm,
    double needle_length_mm) const;

  geometry_msgs::msg::PoseArray reconstruct(
    const SensorValues & kappa_x, const SensorValues & kappa_y, const std::string & frame_id) const;

private:
  static constexpr std::size_t kNodeCount = 106;
  static constexpr std::size_t kObservationCount = 2 * std::tuple_size<SensorValues>::value;
  std::size_t first_fbg_index_ {0};
  SensorValues sensor_positions_mm_ {};
  std::array<double, kNodeCount> nodes_mm_ {};
  std::array<std::array<double, kObservationCount>, 2 * kNodeCount> weights_ {};
};

}  // namespace fbg_shape_pipeline_cpp
