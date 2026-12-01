#pragma once

#include "outpost/pnp/find_aim.hpp"

namespace PnP {

struct Pose {
    bool ret;
    cv::Vec3d rvec;
    cv::Vec3d tvec;
};

Pose solve_pnp(const Corners& aim_points);
std::vector<Pose> PnP_img(const Candidates& candidates);

} // namespace PnP
