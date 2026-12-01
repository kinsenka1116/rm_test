#include "outpost/pnp/solve_pnp.hpp"

#include "outpost/constants.hpp"

#include <opencv2/core/version.hpp>
#if CV_VERSION_MAJOR >= 5
#include <opencv2/geometry.hpp>
#else
#include <opencv2/calib3d.hpp>
#endif

namespace PnP {

Pose solve_pnp(const Corners& aim_points) {
    const std::vector<cv::Point2d> imagePoints(aim_points.begin(), aim_points.end());
    Pose pose{};
    pose.ret = cv::solvePnP(Const::objectPoints, imagePoints, Const::K, Const::D, pose.rvec, pose.tvec);
    return pose;
}

std::vector<Pose> PnP_img(const Candidates& candidates) {
    std::vector<Pose> poses;
    poses.reserve(candidates.size());
    for (const Corners& aim_points : candidates) {
        poses.push_back(solve_pnp(aim_points));
    }
    return poses;
}

} // namespace PnP
