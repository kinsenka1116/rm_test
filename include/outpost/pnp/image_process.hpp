#pragma once

#include "outpost/pnp/find_aim.hpp"

#include <string>
#include <variant>

namespace PnP {

struct SolvedCandidate {
    Corners aim_points;
    cv::Point2d center;
    cv::Vec3d tvec;
    cv::Vec3d rvec;
    double reprojection_error;
};

using SolveResult = std::variant<int, SolvedCandidate>;

cv::Point2d mean_corners(const Corners& corners);
Candidates find_candidates(const cv::Mat& img);
SolveResult solve_candidates(const Candidates& candidates);
SolveResult image_process(const cv::Mat& img);
void video_process(const std::string& video_path);

} // namespace PnP
