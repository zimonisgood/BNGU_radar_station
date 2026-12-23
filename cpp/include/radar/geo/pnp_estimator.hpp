#pragma once

#include <array>
#include <optional>

#include <opencv2/core.hpp>

#include "radar/geo/ground_projector.hpp"

namespace radar
{

enum class PnpStatus
{
  OK, INVALID_GEOMETRY, NO_PHYSICAL_SOLUTION, HIGH_RESIDUAL, AMBIGUOUS
};

struct PnpOptions
{
  double max_rms_px = 2.0;
  double ambiguity_margin_px = 0.25;
  // Optional, independent outward face-normal observation in the camera frame.
  std::optional<cv::Vec3d> outward_normal;
  double normal_gate_rad = 0.35;
  // Optional gravity/installation observation. This constrains tilt, not yaw.
  std::optional<cv::Vec3d> up_in_camera;
  double expected_normal_up = 0.0;
  double normal_up_tolerance = 0.13;
};

struct PnpResult
{
  PnpStatus status = PnpStatus::INVALID_GEOMETRY;
  cv::Vec3d rotation;
  cv::Vec3d translation;
  double rms_px = 0.0;
};

// All object points lie in Z=0. Point order is TL, TR, BR, BL when viewed
// from the visible side; the outward face normal is object -Z.
PnpResult EstimatePlanarPnp(const std::array<cv::Point3d, 4>& object,
                           const std::array<cv::Point2d, 4>& pixels,
                           const CameraIntrinsics& intrinsics,
                           const PnpOptions& options = {});

}  // namespace radar
