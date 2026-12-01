#pragma once

#include "outpost/pnp/solve_pnp.hpp"

#include <optional>

namespace PnP {

using ProjectedCorners = std::optional<Corners>;

std::vector<cv::Point2d> project_points(cv::InputArray objectPoints,
                                        const cv::Vec3d& rvec, const cv::Vec3d& tvec);
std::vector<ProjectedCorners> project_points_img(const std::vector<Pose>& poses);

} // namespace PnP
