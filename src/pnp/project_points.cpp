#include "outpost/pnp/project_points.hpp"

#include "outpost/constants.hpp"

#include <opencv2/core/version.hpp>
#if CV_VERSION_MAJOR >= 5
#include <opencv2/geometry.hpp>
#else
#include <opencv2/calib3d.hpp>
#endif

#include <cmath>
#include <limits>

namespace PnP {
namespace {

int truncate_pixel(double value) {
    const double truncated = std::trunc(value);
    if (!(truncated >= std::numeric_limits<int>::min() && truncated <= std::numeric_limits<int>::max())) {
        return std::numeric_limits<int>::min();
    }
    return static_cast<int>(truncated);
}

} // namespace

std::vector<cv::Point2d> project_points(cv::InputArray objectPoints,
                                        const cv::Vec3d& rvec, const cv::Vec3d& tvec) {
    std::vector<cv::Point2d> imagePoints;
    cv::projectPoints(objectPoints, rvec, tvec, Const::K, Const::D, imagePoints);
    return imagePoints;
}

std::vector<ProjectedCorners> project_points_img(const std::vector<Pose>& poses) {
    std::vector<ProjectedCorners> projected;
    projected.reserve(poses.size());
    for (const Pose& pose : poses) {
        if (!pose.ret) {
            projected.push_back(std::nullopt);
            continue;
        }

        const auto imagePoints = project_points(Const::objectPoints, pose.rvec, pose.tvec);
        Corners pixels;
        for (std::size_t i = 0; i < pixels.size(); ++i) {
            pixels[i] = {truncate_pixel(imagePoints[i].x), truncate_pixel(imagePoints[i].y)};
        }
        projected.push_back(pixels);
    }
    return projected;
}

} // namespace PnP
