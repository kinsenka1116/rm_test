#include "outpost/tools.hpp"

#include "outpost/constants.hpp"
#include "outpost/pnp/project_points.hpp"

namespace tools {

bool Same_aim(const cv::Vec3d& point_a, const cv::Vec3d& point_b) {
    return cv::norm(point_a - point_b) < 3 * Const::w;
}

bool check_fitting(const std::array<std::vector<cv::Vec3d>, 3>& data, double fps) {
    const double continuous_time = static_cast<double>(data[0].size() + data[1].size() + data[2].size()) / fps;
    return data[0].size() >= 20 && data[1].size() >= 20 && data[2].size() >= 20 && continuous_time >= 0.5;
}

double normalize_angle(double angle) {
    double wrapped = std::fmod(angle + Const::pi, 2 * Const::pi);
    if (wrapped < 0) {
        wrapped += 2 * Const::pi;
    }
    return wrapped - Const::pi;
}

cv::Point2d projectPoints(const cv::Vec3d& coordinate, const cv::Vec3d& rvec, const cv::Vec3d& tvec) {
    const std::vector<cv::Point3d> point{{coordinate[0], coordinate[1], coordinate[2]}};
    return PnP::project_points(point, rvec, tvec).front();
}

} // namespace tools
